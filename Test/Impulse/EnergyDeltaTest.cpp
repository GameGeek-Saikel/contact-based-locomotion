// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyDeltaTest.cpp
 * @brief 能量增量度量与冲量全额交付：账本只记账，绝不缩放、截断或闸门冲量。
 */

#include <Cbl/Core/Physics/EnergyDelta.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Quanta.h>

#include <Cbl/Tests/KernelAliases.h>
#include <Cbl/Tests/TestSimulation.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::GetEnergyDelta;
    using Physics::ImpulseVector;
    using Physics::Step;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;

    namespace
    {
        constexpr double Mass{TestMassKilograms};

        /** @return 原点、静止、给定质量的规范化状态。 */
        [[nodiscard]] CanonicalState MakeAtRest(double InMass) noexcept
        {
            CanonicalStateSpec spec{};
            spec.MassKilograms = InMass;
            return Physics::MakeCanonicalState(spec);
        }

        /** @return 在真空中推进一个物理步后的结果。 */
        [[nodiscard]] StepResult StepWithImpulse(const ImpulseVector& InImpulse, double InMass) noexcept
        {
            StepInput input{};
            input.State = MakeAtRest(InMass);
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = InImpulse;
            input.Medium.Gravity = 0.0;
            return Step(input);
        }
    }  // namespace

    TEST(EnergyDelta, IsImpulseDotVelocityPlusQuadraticTerm)
    {
        const ImpulseVector impulse{10.0, 0.0, 0.0};
        const VelocityVector velocity{2.0, 0.0, 0.0};
        // J·v + |J|²/(2m) = 20 + 100/160 = 20.625
        EXPECT_DOUBLE_EQ(GetEnergyDelta(impulse, velocity, Mass), 20.625);
    }

    TEST(EnergyDelta, NonFiniteOrDegenerateInputIsZero)
    {
        const ImpulseVector impulse{10.0, 0.0, 0.0};
        const VelocityVector velocity{1.0, 0.0, 0.0};
        EXPECT_DOUBLE_EQ(
            GetEnergyDelta(ImpulseVector{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, velocity, Mass), 0.0);
        EXPECT_DOUBLE_EQ(
            GetEnergyDelta(impulse, VelocityVector{0.0, std::numeric_limits<double>::infinity(), 0.0}, Mass), 0.0);
        EXPECT_DOUBLE_EQ(GetEnergyDelta(impulse, velocity, 0.0), 0.0);
    }

    // 作者冲量在积分器入口原样并入速度：Δv = J/m，没有任何缩放分支。
    TEST(EnergyDelta, AuthoredImpulseIsDeliveredInFull)
    {
        constexpr double AuthoredImpulse{1.0e6};
        const StepResult result{StepWithImpulse(ImpulseVector{AuthoredImpulse, 0.0, 0.0}, Mass)};
        const double expected{AuthoredImpulse / Mass};
        EXPECT_DOUBLE_EQ(result.Working.VelocityX, expected);
        EXPECT_DOUBLE_EQ(result.Working.VelocityY, 0.0);
        EXPECT_DOUBLE_EQ(result.Working.VelocityZ, 0.0);
        EXPECT_NEAR(Math::DequantizeSpeed(result.State.Speed), expected, Math::SpeedQuantum);
    }

    // 巨大冲量同样全额交付：没有功率上限可以在中途把它截断。
    TEST(EnergyDelta, HugeImpulseIsNotClipped)
    {
        constexpr double AuthoredImpulse{1.0e14};
        const StepResult result{StepWithImpulse(ImpulseVector{AuthoredImpulse, 0.0, 0.0}, Mass)};
        const double expected{AuthoredImpulse / Mass};
        EXPECT_TRUE(std::isfinite(result.Working.VelocityX));
        EXPECT_DOUBLE_EQ(result.Working.VelocityX, expected);
    }
}  // namespace Cbl::Tests
