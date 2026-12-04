// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LocomotionPatternTest.cpp
 * @brief 运动模式表与地形牵引混合的验收测试（规范 §6.3、§9.6、§9.10）。
 */

#include <Demo/Reference/Locomotion/LocomotionPattern.h>

#include <Cbl/Tests/KernelAliases.h>

#include <gtest/gtest.h>

#include <cstdint>

namespace Cbl::Tests
{
    using Contacts::ContactBudget;
    using Locomotion::BalanceConstraint;
    using Locomotion::ComputeTractionAcceleration;
    using Locomotion::ComputeTurnYawRate;
    using Locomotion::LocomotionPattern;
    using Locomotion::MakeFlightPattern;
    using Locomotion::MakeHexapodPattern;
    using Locomotion::MakeHumanoidGroundPattern;
    using Locomotion::PatternAngular;
    using Locomotion::PatternError;
    using Locomotion::PatternKind;
    using Locomotion::PostureFreedom;
    using Locomotion::TurnConstraint;
    using Locomotion::ValidateLocomotionPattern;

    namespace
    {
        constexpr double StandardMass{80.0};
        constexpr double StandardGravity{9.81};

        /** @return 一族与出厂默认一致的转向约束，允许逐个覆盖。 */
        [[nodiscard]] TurnConstraint MakeTurn() noexcept
        {
            TurnConstraint turn{};
            turn.LateralA0 = 10.0;
            turn.LateralA1 = 0.0;
            turn.LateralA2 = 0.0;
            turn.PivotAccelMps2 = 20.0;
            turn.PivotSpeedMps = 1.5;
            turn.YawRateCapRadPerSec = 30.0;
            return turn;
        }

        /** @return 一条只有牵引力总量的接触预算。 */
        [[nodiscard]] ContactBudget MakeBudgetWithTraction(double InNewtons) noexcept
        {
            ContactBudget budget{};
            budget.TractionForceRaw = Contacts::QuantizeForceRaw(InNewtons);
            budget.Traction.AvailableRaw = budget.TractionForceRaw;
            return budget;
        }
    }  // namespace

    TEST(LocomotionPattern, LayoutIsFrozen)
    {
        // vNext Stage 0.5：新增 Contacts::SupportPolicy Support（24 字节）⇒ 152 → 176。
        // 变更理由见规范 §9.10 与 [ContractGaps.md](../../Docs/Reference/KernelArchitecture.md) 第 33 条。
        EXPECT_EQ(sizeof(LocomotionPattern), 176U);
        EXPECT_EQ(alignof(LocomotionPattern), 8U);
        EXPECT_EQ(offsetof(LocomotionPattern, Support), 148U);
    }

    TEST(LocomotionPattern, SupportPolicyTravelsWithThePattern)
    {
        // vNext Stage 0.5：SupportPolicy 随模式走，不再是全局单例（规范 §9.10）——
        // 甲虫的毫米级台阶与马的 0.4 m 台阶必须能共存。
        const Contacts::SupportPolicy defaults{Contacts::MakeDefaultSupportPolicy()};

        LocomotionPattern walker{MakeHumanoidGroundPattern(StandardMass)};
        LocomotionPattern beetle{MakeHumanoidGroundPattern(StandardMass)};

        // 默认值与内核默认一致 ⇒ 既有行为逐位不变。
        EXPECT_EQ(walker.Support.MaxSlopeCosRaw, defaults.MaxSlopeCosRaw);
        EXPECT_EQ(walker.Support.MaxStepHeight, defaults.MaxStepHeight);
        EXPECT_EQ(walker.Support.SkinWidth, defaults.SkinWidth);
        EXPECT_EQ(beetle.Support.MaxStepHeight, defaults.MaxStepHeight);

        beetle.Support.MaxStepHeight = static_cast<std::uint32_t>(Contacts::QuantizePenetration(0.002));
        LocomotionPattern horse{MakeHumanoidGroundPattern(StandardMass)};
        horse.Support.MaxStepHeight = static_cast<std::uint32_t>(Contacts::QuantizePenetration(0.400));

        EXPECT_LT(beetle.Support.MaxStepHeight, horse.Support.MaxStepHeight);
        EXPECT_NE(beetle.Support.MaxStepHeight, horse.Support.MaxStepHeight);
        EXPECT_EQ(walker.Support.MaxStepHeight, defaults.MaxStepHeight);  // 三者互不影响

        // 附着方式与上限也随模式：
        beetle.Support.MaxSlopeCosRaw = static_cast<std::int16_t>(Contacts::QuantizeNormalAxis(0.34202));  // cos 70°
        EXPECT_LT(beetle.Support.MaxSlopeCosRaw, defaults.MaxSlopeCosRaw);
        EXPECT_EQ(horse.Support.MaxSlopeCosRaw, defaults.MaxSlopeCosRaw);
    }

    TEST(LocomotionPattern, TurnYawRateUsesPivotBelowPivotSpeed)
    {
        const TurnConstraint turn{MakeTurn()};

        // 静止时用原地转向加速度 / pivot 速度：20 / 1.5。
        const double expected{20.0 / 1.5};
        EXPECT_NEAR(ComputeTurnYawRate(turn, 0.0), expected, 1.0e-12);
        EXPECT_NEAR(ComputeTurnYawRate(turn, 1.0), expected, 1.0e-12);
    }

    TEST(LocomotionPattern, TurnYawRateUsesLateralCurveAbovePivotSpeed)
    {
        const TurnConstraint turn{MakeTurn()};

        // 3 m/s：a_lat = 10 ⇒ ω = 10/3。
        EXPECT_NEAR(ComputeTurnYawRate(turn, 3.0), 10.0 / 3.0, 1.0e-12);
        // 5 m/s：ω = 2。
        EXPECT_NEAR(ComputeTurnYawRate(turn, 5.0), 2.0, 1.0e-12);
    }

    TEST(LocomotionPattern, TurnYawRateHonoursTheCap)
    {
        TurnConstraint turn{MakeTurn()};
        turn.YawRateCapRadPerSec = 5.0;

        // 100 m/s 时 a_lat/v 远低于上限，取下限保护；10 m/s 时 10/10 = 1 也不触发。
        EXPECT_DOUBLE_EQ(ComputeTurnYawRate(turn, 1.0), 5.0);
        EXPECT_DOUBLE_EQ(ComputeTurnYawRate(turn, 0.5), 5.0);
    }

    TEST(LocomotionPattern, ContactDrivenPatternWithoutPatternFrictionIsRejected)
    {
        LocomotionPattern pattern{MakeHumanoidGroundPattern(StandardMass)};
        pattern.MuPattern = 0.0;

        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 480.0), PatternError::ContactDrivenMissingAlpha);
    }

    TEST(LocomotionPattern, NonContactPatternWithPatternFrictionIsRejected)
    {
        LocomotionPattern pattern{MakeFlightPattern(StandardMass)};
        pattern.MuPattern = 0.5;

        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 480.0), PatternError::NonContactHasAlpha);
    }

    TEST(LocomotionPattern, EnvelopeCheckComparesThrustSumToMassTimesTargetSpeed)
    {
        const LocomotionPattern pattern{MakeHumanoidGroundPattern(StandardMass)};

        // 校验是 Σ F_max < m·v_target = 80 × 5 = 400：399 不足，400 恰好通过。
        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 399.0), PatternError::EnvelopeExceeded);
        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 400.0), PatternError::None);
    }

    TEST(LocomotionPattern, InvalidValuesAreRejected)
    {
        LocomotionPattern pattern{MakeHumanoidGroundPattern(StandardMass)};

        pattern.Kind = static_cast<std::uint8_t>(PatternKind::Count);
        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 480.0), PatternError::InvalidValue);

        pattern = MakeHumanoidGroundPattern(StandardMass);
        pattern.Alpha = 1.5;
        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 480.0), PatternError::InvalidValue);

        pattern = MakeHumanoidGroundPattern(StandardMass);
        pattern.VTargetMps = 0.0;
        EXPECT_EQ(ValidateLocomotionPattern(pattern, StandardMass, 480.0), PatternError::InvalidValue);

        pattern = MakeHumanoidGroundPattern(StandardMass);
        EXPECT_EQ(ValidateLocomotionPattern(pattern, 0.0, 480.0), PatternError::InvalidValue);
    }

    TEST(LocomotionPattern, ShippedPatternsPassTheirOwnValidation)
    {
        const LocomotionPattern humanoid{MakeHumanoidGroundPattern(StandardMass)};
        const LocomotionPattern hexapod{MakeHexapodPattern(600.0)};
        const LocomotionPattern flight{MakeFlightPattern(StandardMass)};

        EXPECT_EQ(humanoid.Kind, static_cast<std::uint8_t>(PatternKind::ContactDriven));
        EXPECT_EQ(hexapod.Balance, static_cast<std::uint8_t>(BalanceConstraint::SupportPolygon));
        EXPECT_EQ(hexapod.Angular, static_cast<std::uint8_t>(PatternAngular::Full));
        EXPECT_EQ(flight.Kind, static_cast<std::uint8_t>(PatternKind::NonContact));
        EXPECT_EQ(flight.Posture, static_cast<std::uint8_t>(PostureFreedom::Full));

        // 校验口径是 m·v_target（不是 m），因此无接触型也要按它自己的 v_target 给够推力上限。
        EXPECT_EQ(ValidateLocomotionPattern(humanoid, StandardMass, humanoid.FMaxNewtons), PatternError::None);
        EXPECT_EQ(ValidateLocomotionPattern(hexapod, 600.0, hexapod.FMaxNewtons), PatternError::None);
        EXPECT_EQ(ValidateLocomotionPattern(flight, StandardMass, StandardMass * flight.VTargetMps),
                  PatternError::None);
    }

    TEST(LocomotionPattern, ExhaustedTractionAllowsNoAcceleration)
    {
        const LocomotionPattern pattern{MakeHumanoidGroundPattern(StandardMass)};
        const ContactBudget budget{MakeBudgetWithTraction(0.0)};

        EXPECT_DOUBLE_EQ(ComputeTractionAcceleration(budget, pattern, StandardMass, StandardGravity, 6.0), 0.0);
    }

    TEST(LocomotionPattern, TractionAccelerationClampsRequestToAvailableTraction)
    {
        const LocomotionPattern pattern{MakeHumanoidGroundPattern(StandardMass)};
        const ContactBudget budget{MakeBudgetWithTraction(480.0)};

        // B_actual / m = 6 m/s²，请求 10 被钳到 6；请求 2 保持 2。
        EXPECT_NEAR(ComputeTractionAcceleration(budget, pattern, StandardMass, StandardGravity, 10.0), 6.0, 1.0e-9);
        EXPECT_NEAR(ComputeTractionAcceleration(budget, pattern, StandardMass, StandardGravity, 2.0), 2.0, 1.0e-9);
    }

    TEST(LocomotionPattern, AlphaBlendsTowardDesignTraction)
    {
        LocomotionPattern slippery{MakeHumanoidGroundPattern(StandardMass)};
        slippery.Alpha = 0.0;
        LocomotionPattern designed{slippery};
        designed.Alpha = 1.0;

        const ContactBudget ice{MakeBudgetWithTraction(96.0)};  // μ_actual = 0.12 @ 80 kg。

        // α = 0：可用 96 / 80 = 1.2 m/s²。
        EXPECT_NEAR(ComputeTractionAcceleration(ice, slippery, StandardMass, StandardGravity, 100.0), 1.2, 1.0e-9);

        // α = 1：设计牵引 μ_pattern·m·g = 0.9·80·9.81 = 706.32 N ⇒ 8.829 m/s²，与地形无关。
        const double designAcceleration{0.9 * StandardGravity};
        EXPECT_NEAR(ComputeTractionAcceleration(ice, designed, StandardMass, StandardGravity, 100.0),
                    designAcceleration,
                    1.0e-9);
    }

    TEST(LocomotionPattern, NonContactPatternIgnoresTractionBudget)
    {
        const LocomotionPattern flight{MakeFlightPattern(StandardMass)};
        const ContactBudget empty{MakeBudgetWithTraction(0.0)};

        EXPECT_NEAR(ComputeTractionAcceleration(empty, flight, StandardMass, StandardGravity, 4.0), 4.0, 1.0e-12);
    }
}  // namespace Cbl::Tests
