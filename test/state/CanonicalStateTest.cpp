// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CanonicalStateTest.cpp
 * @brief 规范化状态与状态操作的不变量测试。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/numeric/Cnl.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/state/StateOps.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Tests
{
    using State::CanonicalState;
    using State::CanonicalStateSpec;
    using State::RelockInput;
    using State::VelocityVector;

    /** @return 构造一个带给定速度的行走状态。 */
    [[nodiscard]] CanonicalState MakeWalkingState(double InVx, double InVy, double InVz, double InMass)
    {
        CanonicalStateSpec spec{};
        spec.Velocity = VelocityVector{InVx, InVy, InVz};
        spec.MassKilograms = InMass;
        return State::MakeCanonicalState(spec);
    }

    /** @return 方向的实数模长。 */
    [[nodiscard]] double GetDirectionLength(const CanonicalState& InState)
    {
        return std::sqrt(static_cast<double>(State::GetDirectionLengthSquared(InState))) / Fixed::DirectionScale;
    }

    TEST(CanonicalState, LayoutIsFrozen)
    {
        EXPECT_EQ(sizeof(CanonicalState), 48U);
        EXPECT_EQ(alignof(CanonicalState), 8U);
        EXPECT_EQ(offsetof(CanonicalState, PositionX), 0U);
        EXPECT_EQ(offsetof(CanonicalState, Speed), 24U);
        EXPECT_EQ(offsetof(CanonicalState, DirectionX), 40U);
        static_assert(std::is_trivially_copyable_v<CanonicalState>);
        static_assert(std::is_standard_layout_v<CanonicalState>);
    }

    TEST(CanonicalState, VelocityIsSpeedTimesDirection)
    {
        const CanonicalState state{MakeWalkingState(3.0, 4.0, 0.0, 80.0)};
        EXPECT_NEAR(Fixed::DequantizeSpeed(state.Speed), 5.0, Fixed::SpeedQuantum);
        EXPECT_NEAR(Fixed::DequantizeMass(state.MassGram), 80.0, Fixed::MassQuantum);

        const VelocityVector velocity{State::GetVelocity(state)};
        EXPECT_NEAR(velocity.X, 3.0, 1.0e-3);
        EXPECT_NEAR(velocity.Y, 4.0, 1.0e-3);
        EXPECT_NEAR(velocity.Z, 0.0, 1.0e-3);
    }

    TEST(CanonicalState, DegenerateVelocityFallsBackToForward)
    {
        const CanonicalState state{MakeWalkingState(0.0, 0.0, 0.0, 80.0)};
        EXPECT_DOUBLE_EQ(Fixed::DequantizeSpeed(state.Speed), 0.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(state.DirectionX), 32767.0 / 32768.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(state.DirectionY), 0.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(state.DirectionZ), 0.0);
    }

    TEST(CanonicalState, ClampSpeedCapsAtMaximum)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        const CanonicalState clamped{State::ClampSpeed(state, 2.0)};
        EXPECT_LE(Fixed::DequantizeSpeed(clamped.Speed), 2.0);
        EXPECT_NEAR(Fixed::DequantizeSpeed(clamped.Speed), 2.0, Fixed::SpeedQuantum);
    }

    TEST(CanonicalState, ClampSpeedRepairsDegenerateDirection)
    {
        CanonicalState broken{MakeWalkingState(6.0, 1.0, 0.0, 80.0)};
        broken.DirectionX = Numeric::DirectionAxisScalar{};
        broken.DirectionY = Numeric::DirectionAxisScalar{};
        broken.DirectionZ = Numeric::DirectionAxisScalar{};

        const CanonicalState repaired{State::ClampSpeed(broken, 100.0)};
        EXPECT_DOUBLE_EQ(Fixed::DequantizeSpeed(repaired.Speed), 0.0);
    }

    TEST(CanonicalState, NormalizeDirectionProducesUnitLength)
    {
        CanonicalState state{MakeWalkingState(1.0, 0.3, -0.2, 80.0)};
        state.DirectionX = Fixed::QuantizeDirectionAxis(1.0);
        state.DirectionY = Fixed::QuantizeDirectionAxis(0.0);
        state.DirectionZ = Fixed::QuantizeDirectionAxis(0.0);

        const CanonicalState normalized{State::NormalizeDirection(state)};
        EXPECT_NEAR(GetDirectionLength(normalized), 1.0, 2.0 / Fixed::DirectionScale);
    }

    TEST(CanonicalState, NormalizeDirectionFallsBackOnDegenerateInput)
    {
        CanonicalState state{};
        const CanonicalState normalized{State::NormalizeDirection(state)};
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(normalized.DirectionX), 32767.0 / 32768.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(normalized.DirectionY), 0.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(normalized.DirectionZ), 0.0);
    }

    TEST(CanonicalState, RelockDownOnlyFiresOnPeriodBoundary)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        const double working_speed{6.0 + (0.4 * Fixed::SpeedQuantum)};

        RelockInput off_boundary{};
        off_boundary.WorkingSpeed = working_speed;
        off_boundary.WorkingYawRate = 0.0;
        off_boundary.TickIndex = Fixed::RelockPeriodTicks - 1U;
        const CanonicalState untouched{State::RelockDown(state, off_boundary)};
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(untouched.Speed),
                  cnl::to_rep<Numeric::SpeedScalar>{}(state.Speed));

        RelockInput on_boundary{off_boundary};
        on_boundary.TickIndex = Fixed::RelockPeriodTicks;
        const CanonicalState relocked{State::RelockDown(state, on_boundary)};
        EXPECT_LE(Fixed::DequantizeSpeed(relocked.Speed), working_speed);
        EXPECT_LT(working_speed - Fixed::DequantizeSpeed(relocked.Speed), Fixed::SpeedQuantum);
    }

    TEST(CanonicalState, RelockDownNeverTouchesPosition)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        RelockInput input{};
        input.WorkingSpeed = 0.0;
        input.WorkingYawRate = 0.0;
        input.TickIndex = Fixed::RelockPeriodTicks;

        const CanonicalState relocked{State::RelockDown(state, input)};
        EXPECT_EQ(cnl::to_rep<Numeric::PositionScalar>{}(relocked.PositionX),
                  cnl::to_rep<Numeric::PositionScalar>{}(state.PositionX));
        EXPECT_EQ(cnl::to_rep<Numeric::PositionScalar>{}(relocked.PositionY),
                  cnl::to_rep<Numeric::PositionScalar>{}(state.PositionY));
        EXPECT_EQ(cnl::to_rep<Numeric::PositionScalar>{}(relocked.PositionZ),
                  cnl::to_rep<Numeric::PositionScalar>{}(state.PositionZ));
    }

    TEST(CanonicalState, PositionQuantizationIsOddHandedRoundTrip)
    {
        CanonicalStateSpec spec{};
        spec.PositionX = 1.0;
        spec.PositionY = -2.5;
        spec.PositionZ = 0.25;
        spec.MassKilograms = 80.0;
        const CanonicalState state{State::MakeCanonicalState(spec)};

        EXPECT_DOUBLE_EQ(Fixed::DequantizePosition(state.PositionX), 1.0);
        EXPECT_DOUBLE_EQ(Fixed::DequantizePosition(state.PositionY), -2.5);
        EXPECT_DOUBLE_EQ(Fixed::DequantizePosition(state.PositionZ), 0.25);
    }
}  // namespace Cbl::Kernel::Tests
