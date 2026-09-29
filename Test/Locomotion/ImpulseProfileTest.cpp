// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseProfileTest.cpp
 * @brief 冲量档的验收测试：蓄力曲线、设计包络与牵引混合（规范 §8、§9.6）。
 */

#include <Cbl/Core/Locomotion/ImpulseProfile.h>

#include <Cbl/Tests/KernelAliases.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Tests
{
    using Contacts::ContactBudget;
    using Contacts::TractionBudget;
    using Locomotion::BudgetKind;
    using Locomotion::ComputeBlendedTractionImpulse;
    using Locomotion::ComputeCharge;
    using Locomotion::ComputeGroundAcceleration;
    using Locomotion::EvaluateRelease;
    using Locomotion::HasImpulseProfileFlag;
    using Locomotion::HoldMode;
    using Locomotion::ImpulseProfile;
    using Locomotion::ImpulseProfileFlag;
    using Locomotion::ImpulseRelease;
    using Locomotion::MakeContactBudgetConfig;
    using Locomotion::ReleasePolicy;
    using Physics::ImpulseVector;
    using Physics::VelocityVector;

    namespace
    {
        constexpr double StandardMass{80.0};

        /** @return 一个只按给定力上限与目标速度构造的档位。 */
        [[nodiscard]] ImpulseProfile MakeProfile(double InFMax, double InVTarget, HoldMode InHold) noexcept
        {
            ImpulseProfile profile{};
            profile.Id = 1U;
            profile.FMaxNewtons = InFMax;
            profile.VTargetMps = InVTarget;
            profile.Hold = InHold;
            profile.TMaxSeconds = 0.1;
            return profile;
        }

        [[nodiscard]] TractionBudget MakeTraction(double InEffectiveAccel) noexcept
        {
            TractionBudget budget{};
            budget.ActualTractionNewtons = InEffectiveAccel * StandardMass;
            budget.DesignTractionNewtons = budget.ActualTractionNewtons;
            budget.EffectiveAccelMps2 = InEffectiveAccel;
            return budget;
        }
    }  // namespace

    TEST(ImpulseProfile, HoldModeAndReleasePolicyEnumerationsAreStable)
    {
        EXPECT_EQ(static_cast<std::uint8_t>(HoldMode::Instant), 0U);
        EXPECT_EQ(static_cast<std::uint8_t>(HoldMode::Ramp), 1U);
        EXPECT_EQ(static_cast<std::uint8_t>(HoldMode::Latch), 2U);
        EXPECT_EQ(static_cast<std::uint8_t>(ReleasePolicy::Keep), 0U);
        EXPECT_EQ(static_cast<std::uint8_t>(BudgetKind::Own), 1U);
    }

    TEST(ImpulseProfile, ZeroTMaxChargesInstantly)
    {
        ImpulseProfile profile{MakeProfile(4800.0, 6.0, HoldMode::Instant)};
        profile.TMaxSeconds = 0.0;

        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 0.0), 1.0);
        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 10.0), 1.0);
    }

    TEST(ImpulseProfile, ChargeRampsWithHoldTime)
    {
        const ImpulseProfile profile{MakeProfile(4800.0, 6.0, HoldMode::Ramp)};

        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 0.0), 0.0);
        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 0.05), 0.5);
        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 0.1), 1.0);
        EXPECT_DOUBLE_EQ(ComputeCharge(profile, 1.0), 1.0);
    }

    TEST(ImpulseProfile, GroundAccelerationRespectsForceCap)
    {
        const ImpulseProfile profile{MakeProfile(480.0, 6.0, HoldMode::Ramp)};
        const VelocityVector intent{1.0, 0.0, 0.0};

        // 静止：先撞力上限 480/80 = 6 m/s²，再被 v_target = 6 钳制，取较小者。
        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, VelocityVector{}, intent, StandardMass), 6.0);

        // 已达目标速度：不再请求加速。
        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, VelocityVector{6.0, 0.0, 0.0}, intent, StandardMass), 0.0);

        // 目标速度帽只作用于沿意图方向的分量。
        const VelocityVector lateral{0.0, 4.0, 0.0};
        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, lateral, intent, StandardMass), 6.0);
    }

    TEST(ImpulseProfile, GroundAccelerationRejectsDegenerateInputs)
    {
        const ImpulseProfile profile{MakeProfile(480.0, 6.0, HoldMode::Ramp)};
        const VelocityVector intent{1.0, 0.0, 0.0};
        const VelocityVector zeroIntent{};

        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, VelocityVector{}, zeroIntent, StandardMass), 0.0);
        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, VelocityVector{}, intent, 0.0), 0.0);
        EXPECT_DOUBLE_EQ(ComputeGroundAcceleration(profile, VelocityVector{}, intent, -1.0), 0.0);
    }

    TEST(ImpulseProfile, BlendedTractionImpulseUsesBudgetWhenLower)
    {
        const VelocityVector intent{1.0, 0.0, 0.0};
        const ImpulseVector impulse{
            ComputeBlendedTractionImpulse(MakeTraction(3.0), intent, 6.0, StandardMass, 1.0 / 60.0)};

        EXPECT_NEAR(impulse.X, StandardMass * 3.0 / 60.0, 1.0e-12);
        EXPECT_DOUBLE_EQ(impulse.Y, 0.0);
        EXPECT_DOUBLE_EQ(impulse.Z, 0.0);
    }

    TEST(ImpulseProfile, BlendedTractionImpulseKeepsRequestWhenBudgetIsHigher)
    {
        const VelocityVector intent{1.0, 0.0, 0.0};
        const ImpulseVector impulse{
            ComputeBlendedTractionImpulse(MakeTraction(10.0), intent, 2.0, StandardMass, 1.0 / 60.0)};

        EXPECT_NEAR(impulse.X, StandardMass * 2.0 / 60.0, 1.0e-12);
    }

    TEST(ImpulseProfile, ExhaustedTractionBudgetProducesNoActiveImpulse)
    {
        const VelocityVector intent{1.0, 0.0, 0.0};
        const ImpulseVector impulse{
            ComputeBlendedTractionImpulse(MakeTraction(0.0), intent, 6.0, StandardMass, 1.0 / 60.0)};

        EXPECT_DOUBLE_EQ(impulse.X, 0.0);
        EXPECT_DOUBLE_EQ(impulse.Y, 0.0);
        EXPECT_DOUBLE_EQ(impulse.Z, 0.0);
    }

    TEST(ImpulseProfile, ReleaseBelowMinimumHoldProducesNothing)
    {
        ImpulseProfile profile{MakeProfile(4800.0, 6.0, HoldMode::Ramp)};
        profile.TMinSeconds = 0.05;

        const ImpulseRelease early{EvaluateRelease(profile,
                                                   1.0,
                                                   0.01,
                                                   VelocityVector{1.0, 0.0, 0.0},
                                                   VelocityVector{},
                                                   StandardMass,
                                                   1.0 / 60.0)};
        EXPECT_TRUE(HasImpulseProfileFlag(early.Flags, ImpulseProfileFlag::BelowMinHold));
        EXPECT_DOUBLE_EQ(early.Impulse.X, 0.0);

        const ImpulseRelease held{EvaluateRelease(profile,
                                                  1.0,
                                                  0.05,
                                                  VelocityVector{1.0, 0.0, 0.0},
                                                  VelocityVector{},
                                                  StandardMass,
                                                  1.0 / 60.0)};
        EXPECT_FALSE(HasImpulseProfileFlag(held.Flags, ImpulseProfileFlag::BelowMinHold));
        EXPECT_GT(held.Impulse.X, 0.0);
    }

    TEST(ImpulseProfile, ReleaseScalesWithCharge)
    {
        const ImpulseProfile profile{MakeProfile(4800.0, 6.0, HoldMode::Ramp)};
        const VelocityVector intent{1.0, 0.0, 0.0};

        const ImpulseRelease full{
            EvaluateRelease(profile, 1.0, 0.2, intent, VelocityVector{}, StandardMass, 1.0 / 60.0)};
        const ImpulseRelease half{
            EvaluateRelease(profile, 0.5, 0.1, intent, VelocityVector{}, StandardMass, 1.0 / 60.0)};

        // a = min(F_max/m, v_target) = 6 m/s²；J = a·m·dt = 6·80/60 = 8 kg·m/s，半蓄力折半。
        EXPECT_NEAR(full.Impulse.X, 8.0, 1.0e-9);
        EXPECT_NEAR(half.Impulse.X, 4.0, 1.0e-9);
    }

    TEST(ImpulseProfile, ReleaseProducesNothingAtOrAboveTargetSpeed)
    {
        const ImpulseProfile profile{MakeProfile(4800.0, 6.0, HoldMode::Ramp)};
        const ImpulseRelease release{EvaluateRelease(profile,
                                                     1.0,
                                                     0.1,
                                                     VelocityVector{1.0, 0.0, 0.0},
                                                     VelocityVector{6.0, 0.0, 0.0},
                                                     StandardMass,
                                                     1.0 / 60.0)};

        EXPECT_DOUBLE_EQ(release.Impulse.X, 0.0);
        EXPECT_DOUBLE_EQ(release.Impulse.Y, 0.0);
        EXPECT_DOUBLE_EQ(release.Impulse.Z, 0.0);
    }

    TEST(ImpulseProfile, BudgetConfigPassesValuesThrough)
    {
        const Contacts::ContactBudgetConfig config{MakeContactBudgetConfig(StandardMass, 9.81, 2.5, 0.5)};

        EXPECT_DOUBLE_EQ(config.MassKilograms, StandardMass);
        EXPECT_DOUBLE_EQ(config.Gravity, 9.81);
        EXPECT_DOUBLE_EQ(config.RequestedAcceleration, 2.5);
        EXPECT_DOUBLE_EQ(config.LateralAcceleration, 0.5);
        EXPECT_EQ(config.Model, Contacts::BudgetModel::LoadShare);
    }
}  // namespace Cbl::Tests
