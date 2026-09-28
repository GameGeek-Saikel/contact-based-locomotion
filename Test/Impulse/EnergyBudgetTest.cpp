// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyBudgetTest.cpp
 * @brief 能量预算投影的验收测试。
 */

#include <Cbl/Core/Physics/EnergyBudget.h>

#include <gtest/gtest.h>

#include <cmath>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::EnergyBudgetInput;
    using Physics::GetEnergyDelta;
    using Physics::ImpulseVector;
    using Physics::ProjectEnergy;
    using Physics::VelocityVector;

    namespace
    {
        constexpr double Mass{80.0};
        constexpr double Delta{1.0 / 60.0};
        constexpr double Budget{1000.0};

        /** @return 以静止起步的预算输入。 */
        [[nodiscard]] EnergyBudgetInput MakeInput(const ImpulseVector& InImpulse, double InPower)
        {
            EnergyBudgetInput input{};
            input.Velocity = VelocityVector{0.0, 0.0, 0.0};
            input.MassKilograms = Mass;
            input.Impulse = InImpulse;
            input.PowerBudgetWatts = InPower;
            input.DeltaSeconds = Delta;
            return input;
        }
    }  // namespace

    TEST(EnergyBudget, UnderBudgetImpulsePassesThrough)
    {
        const ImpulseVector impulse{1.0, 0.0, 0.0};
        const EnergyBudgetInput input{MakeInput(impulse, Budget)};
        const ImpulseVector projected{ProjectEnergy(input)};
        EXPECT_DOUBLE_EQ(projected.X, impulse.X);
        EXPECT_DOUBLE_EQ(projected.Y, impulse.Y);
        EXPECT_DOUBLE_EQ(projected.Z, impulse.Z);
    }

    TEST(EnergyBudget, OverBudgetImpulseIsScaledToConsumeExactlyTheBudget)
    {
        const ImpulseVector impulse{100.0, 0.0, 0.0};
        const EnergyBudgetInput input{MakeInput(impulse, Budget)};
        const ImpulseVector projected{ProjectEnergy(input)};

        EXPECT_LT(std::fabs(projected.X), std::fabs(impulse.X));
        EnergyBudgetInput check{input};
        check.Impulse = projected;
        EXPECT_NEAR(GetEnergyDelta(check), Budget * Delta, 1.0e-9);
    }

    TEST(EnergyBudget, ScaleFactorStaysWithinUnitInterval)
    {
        const ImpulseVector impulse{3.0, -4.0, 0.0};
        const ImpulseVector projected{ProjectEnergy(MakeInput(impulse, 0.5))};
        const double ProjectedNorm{std::sqrt((projected.X * projected.X) + (projected.Y * projected.Y))};
        const double ImpulseNorm{std::sqrt((impulse.X * impulse.X) + (impulse.Y * impulse.Y))};
        EXPECT_GE(ProjectedNorm, 0.0);
        EXPECT_LE(ProjectedNorm, ImpulseNorm);
    }

    TEST(EnergyBudget, BrakingBeyondBudgetCancelsTheImpulse)
    {
        EnergyBudgetInput input{MakeInput(ImpulseVector{-50.0, 0.0, 0.0}, Budget)};
        input.Velocity = VelocityVector{6.0, 0.0, 0.0};

        const ImpulseVector projected{ProjectEnergy(input)};
        EXPECT_DOUBLE_EQ(projected.X, 0.0);
        EXPECT_DOUBLE_EQ(projected.Y, 0.0);
        EXPECT_DOUBLE_EQ(projected.Z, 0.0);
    }

    TEST(EnergyBudget, ZeroBudgetForbidsAccelerationFromRest)
    {
        const ImpulseVector projected{ProjectEnergy(MakeInput(ImpulseVector{10.0, 0.0, 0.0}, 0.0))};
        EXPECT_DOUBLE_EQ(projected.X, 0.0);
    }

    TEST(EnergyBudget, ZeroImpulseAndNonPositiveMassArePassThrough)
    {
        const ImpulseVector zero{0.0, 0.0, 0.0};
        const ImpulseVector ProjectedZero{ProjectEnergy(MakeInput(zero, Budget))};
        EXPECT_DOUBLE_EQ(ProjectedZero.X, 0.0);

        EnergyBudgetInput invalid{MakeInput(ImpulseVector{10.0, 0.0, 0.0}, Budget)};
        invalid.MassKilograms = 0.0;
        const ImpulseVector ProjectedInvalid{ProjectEnergy(invalid)};
        EXPECT_DOUBLE_EQ(ProjectedInvalid.X, 10.0);
        EXPECT_DOUBLE_EQ(GetEnergyDelta(invalid), 0.0);
    }
}  // namespace Cbl::Tests
