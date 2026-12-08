// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CanonicalStateTest.cpp
 * @brief 规范化状态与状态操作的不变量测试。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Scalars.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/StateOps.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::RelockInput;
    using Physics::VelocityVector;

    [[nodiscard]] CanonicalState MakeWalkingState(double InVx, double InVy, double InVz, double InMass)
    {
        CanonicalStateSpec spec{};
        spec.Velocity = VelocityVector{InVx, InVy, InVz};
        spec.MassKilograms = InMass;
        return Physics::MakeCanonicalState(spec);
    }

    [[nodiscard]] double GetDirectionLength(const CanonicalState& InState)
    {
        return std::sqrt(static_cast<double>(Physics::GetDirectionLengthSquared(InState))) / Math::DirectionScale;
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
        EXPECT_NEAR(Math::DequantizeSpeed(state.Speed), 5.0, Math::SpeedQuantum);
        EXPECT_NEAR(Math::DequantizeMass(state.MassGram), 80.0, Math::MassQuantum);

        const VelocityVector velocity{Physics::GetVelocity(state)};
        EXPECT_NEAR(velocity.X, 3.0, 1.0e-3);
        EXPECT_NEAR(velocity.Y, 4.0, 1.0e-3);
        EXPECT_NEAR(velocity.Z, 0.0, 1.0e-3);
    }

    TEST(CanonicalState, DegenerateVelocityFallsBackToForward)
    {
        const CanonicalState state{MakeWalkingState(0.0, 0.0, 0.0, 80.0)};
        EXPECT_DOUBLE_EQ(Math::DequantizeSpeed(state.Speed), 0.0);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(state.DirectionX), 32767.0 / 32768.0);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(state.DirectionY), 0.0);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(state.DirectionZ), 0.0);
    }

    TEST(CanonicalState, HorizontalVelocityRoundTripDoesNotDecay)
    {
        // A ground constraint clears the vertical velocity every tick. The Q0.15 direction cannot
        // represent a pure axis exactly, so a plain SetVelocity round trip shortens the horizontal
        // vector by speed/32768 per tick. Ten thousand ticks is a 0.33 m/s sink at walk speed.
        CanonicalState state{MakeWalkingState(1.07, 0.0, 0.0, 80.0)};
        for (std::uint32_t tick{0U}; tick < 10000U; ++tick)
        {
            const VelocityVector velocity{Physics::GetVelocity(state)};
            state = Physics::SetHorizontalVelocity(state, VelocityVector{velocity.X, velocity.Y, 0.0});
        }
        const VelocityVector velocity{Physics::GetVelocity(state)};
        EXPECT_NEAR(velocity.X, 1.07, 2.0 * Math::SpeedQuantum);
        EXPECT_NEAR(velocity.Y, 0.0, 2.0 * Math::SpeedQuantum);
        EXPECT_NEAR(velocity.Z, 0.0, 2.0 * Math::SpeedQuantum);
    }

    TEST(CanonicalState, ClampSpeedCapsAtMaximum)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        const CanonicalState clamped{Physics::ClampSpeed(state, 2.0)};
        EXPECT_LE(Math::DequantizeSpeed(clamped.Speed), 2.0);
        EXPECT_NEAR(Math::DequantizeSpeed(clamped.Speed), 2.0, Math::SpeedQuantum);
    }

    TEST(CanonicalState, ClampSpeedRepairsDegenerateDirection)
    {
        CanonicalState broken{MakeWalkingState(6.0, 1.0, 0.0, 80.0)};
        broken.DirectionX = Math::DirectionAxisScalar{};
        broken.DirectionY = Math::DirectionAxisScalar{};
        broken.DirectionZ = Math::DirectionAxisScalar{};

        const CanonicalState repaired{Physics::ClampSpeed(broken, 100.0)};
        EXPECT_DOUBLE_EQ(Math::DequantizeSpeed(repaired.Speed), 0.0);
    }

    TEST(CanonicalState, NormalizeDirectionProducesUnitLength)
    {
        CanonicalState state{MakeWalkingState(1.0, 0.3, -0.2, 80.0)};
        state.DirectionX = Math::QuantizeDirectionAxis(1.0);
        state.DirectionY = Math::QuantizeDirectionAxis(0.0);
        state.DirectionZ = Math::QuantizeDirectionAxis(0.0);

        const CanonicalState normalized{Physics::NormalizeDirection(state)};
        EXPECT_NEAR(GetDirectionLength(normalized), 1.0, 2.0 / Math::DirectionScale);
    }

    TEST(CanonicalState, NormalizeDirectionFallsBackOnDegenerateInput)
    {
        CanonicalState state{};
        const CanonicalState normalized{Physics::NormalizeDirection(state)};
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(normalized.DirectionX), 32767.0 / 32768.0);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(normalized.DirectionY), 0.0);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(normalized.DirectionZ), 0.0);
    }

    TEST(CanonicalState, RelockDownOnlyFiresOnPeriodBoundary)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        const double WorkingSpeed{6.0 + (0.4 * Math::SpeedQuantum)};

        RelockInput OffBoundary{};
        OffBoundary.WorkingSpeed = WorkingSpeed;
        OffBoundary.WorkingYawRate = 0.0;
        OffBoundary.TickIndex = Math::RelockPeriodTicks - 1U;
        const CanonicalState untouched{Physics::RelockDown(state, OffBoundary)};
        EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(untouched.Speed), cnl::to_rep<Math::SpeedScalar>{}(state.Speed));

        RelockInput OnBoundary{OffBoundary};
        OnBoundary.TickIndex = Math::RelockPeriodTicks;
        const CanonicalState relocked{Physics::RelockDown(state, OnBoundary)};
        EXPECT_LE(Math::DequantizeSpeed(relocked.Speed), WorkingSpeed);
        EXPECT_LT(WorkingSpeed - Math::DequantizeSpeed(relocked.Speed), Math::SpeedQuantum);
    }

    TEST(CanonicalState, RelockDownNeverTouchesPosition)
    {
        const CanonicalState state{MakeWalkingState(6.0, 0.0, 0.0, 80.0)};
        RelockInput input{};
        input.WorkingSpeed = 0.0;
        input.WorkingYawRate = 0.0;
        input.TickIndex = Math::RelockPeriodTicks;

        const CanonicalState relocked{Physics::RelockDown(state, input)};
        EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(relocked.PositionX),
                  cnl::to_rep<Math::PositionScalar>{}(state.PositionX));
        EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(relocked.PositionY),
                  cnl::to_rep<Math::PositionScalar>{}(state.PositionY));
        EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(relocked.PositionZ),
                  cnl::to_rep<Math::PositionScalar>{}(state.PositionZ));
    }

    TEST(CanonicalState, PositionQuantizationIsOddHandedRoundTrip)
    {
        CanonicalStateSpec spec{};
        spec.PositionX = 1.0;
        spec.PositionY = -2.5;
        spec.PositionZ = 0.25;
        spec.MassKilograms = 80.0;
        const CanonicalState state{Physics::MakeCanonicalState(spec)};

        EXPECT_DOUBLE_EQ(Math::DequantizePosition(state.PositionX), 1.0);
        EXPECT_DOUBLE_EQ(Math::DequantizePosition(state.PositionY), -2.5);
        EXPECT_DOUBLE_EQ(Math::DequantizePosition(state.PositionZ), 0.25);
    }
}  // namespace Cbl::Tests
