// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LocomotionPattern.cpp
 * @brief 运动模式表与地形牵引混合的实现。
 */

#include <Demo/Reference/Locomotion/LocomotionPattern.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Demo/Reference/Locomotion/ImpulseProfile.h>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        /** @return 有限性判定。 */
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        /** @return @c A0 + A1·v + A2·v²。 */
        [[nodiscard]] double EvaluateCurve(double InA0, double InA1, double InA2, double InSpeed) noexcept
        {
            return InA0 + (InA1 * InSpeed) + (InA2 * InSpeed * InSpeed);
        }

        /** @return 模式的接触门控位掩码：人形 / 六足用脚部接触位。 */
        [[nodiscard]] std::uint32_t FootGateMask() noexcept
        {
            return (static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(Contacts::ContactKind::FootToe)) |
                   (static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(Contacts::ContactKind::FootHeel));
        }
    }  // namespace

    double ComputeTurnYawRate(const TurnConstraint& InConstraint, double InSpeedMps) noexcept
    {
        const double speed{(IsFinite(InSpeedMps) && (InSpeedMps > 0.0)) ? InSpeedMps : 0.0};

        const double pivotSpeed{(IsFinite(InConstraint.PivotSpeedMps) && (InConstraint.PivotSpeedMps > 0.0))
                                    ? InConstraint.PivotSpeedMps
                                    : 0.0};

        double lateralAcceleration{0.0};
        if (speed < pivotSpeed)
        {
            lateralAcceleration = IsFinite(InConstraint.PivotAccelMps2) ? InConstraint.PivotAccelMps2 : 0.0;
        }
        else
        {
            lateralAcceleration =
                EvaluateCurve(InConstraint.LateralA0, InConstraint.LateralA1, InConstraint.LateralA2, speed);
        }
        if (!(lateralAcceleration > 0.0))
        {
            return 0.0;
        }

        // 低速时 v → 0 会把 a/v 推到无穷，按原地转向速度下限求商（物理含义：以 pivot 速度绕圈）。
        const double denominator{(speed > pivotSpeed) ? speed : ((pivotSpeed > 0.0) ? pivotSpeed : speed)};
        if (!(denominator > 0.0))
        {
            return 0.0;
        }

        double yawRate{lateralAcceleration / denominator};
        if (IsFinite(InConstraint.YawRateCapRadPerSec) && (yawRate > InConstraint.YawRateCapRadPerSec))
        {
            yawRate = InConstraint.YawRateCapRadPerSec;
        }
        return (yawRate > 0.0) ? yawRate : 0.0;
    }

    double ComputeTractionAcceleration(const Contacts::ContactBudget& InBudget,
                                       const LocomotionPattern& InPattern,
                                       double InMassKilograms,
                                       double InGravity,
                                       double InRequestedAccelMps2) noexcept
    {
        if (InPattern.Kind == static_cast<std::uint8_t>(PatternKind::NonContact))
        {
            return (IsFinite(InRequestedAccelMps2) && (InRequestedAccelMps2 > 0.0)) ? InRequestedAccelMps2 : 0.0;
        }

        const Contacts::TractionBudget traction{
            Contacts::MakeTractionBudget(InBudget, InMassKilograms, InGravity, InPattern.Alpha, InPattern.MuPattern)};
        if (!(traction.EffectiveAccelMps2 > 0.0))
        {
            return 0.0;
        }
        if (!IsFinite(InRequestedAccelMps2) || !(InRequestedAccelMps2 > 0.0))
        {
            return 0.0;
        }
        return (InRequestedAccelMps2 < traction.EffectiveAccelMps2) ? InRequestedAccelMps2
                                                                    : traction.EffectiveAccelMps2;
    }

    PatternError ValidateLocomotionPattern(const LocomotionPattern& InPattern,
                                           double InMassKilograms,
                                           double InThrustSumNewtons) noexcept
    {
        if ((InPattern.Kind >= static_cast<std::uint8_t>(PatternKind::Count)) ||
            (InPattern.Balance >= static_cast<std::uint8_t>(BalanceConstraint::Count)) ||
            (InPattern.Posture >= static_cast<std::uint8_t>(PostureFreedom::Count)) ||
            (InPattern.Angular >= static_cast<std::uint8_t>(PatternAngular::Count)))
        {
            return PatternError::InvalidValue;
        }

        if (!IsFinite(InPattern.Alpha) || (InPattern.Alpha < 0.0) || (InPattern.Alpha > 1.0) ||
            !IsFinite(InPattern.MuPattern) || (InPattern.MuPattern < 0.0) || !IsFinite(InPattern.VTargetMps) ||
            !(InPattern.VTargetMps > 0.0) || !IsFinite(InPattern.FMaxNewtons) || (InPattern.FMaxNewtons < 0.0) ||
            !IsFinite(InMassKilograms) || !(InMassKilograms > 0.0) || !IsFinite(InThrustSumNewtons) ||
            (InThrustSumNewtons < 0.0))
        {
            return PatternError::InvalidValue;
        }

        const bool contactDriven{InPattern.Kind == static_cast<std::uint8_t>(PatternKind::ContactDriven)};
        if (contactDriven)
        {
            // 校验 1：接触驱动型必须配置 alpha 与 mu_pattern。mu_pattern 为 0 视为未配置。
            if (!(InPattern.MuPattern > 0.0))
            {
                return PatternError::ContactDrivenMissingAlpha;
            }
        }
        else
        {
            // 校验 2：无接触型不得配置 alpha。
            if (InPattern.MuPattern > 0.0)
            {
                return PatternError::NonContactHasAlpha;
            }
        }

        // 校验 3：能力上限 ΣF_max 必须覆盖 m·a_target。a_target 没有独立字段，按设计加速时间
        // 从 v_target 推导：a_target = v_target / T_design，T_design = 1 s。这样量纲是
        // (m/s)/s = m/s²，而不是把 m/s 直接当 m/s² 用。
        constexpr double DesignAccelerationSeconds{1.0};
        const double targetAcceleration{InPattern.VTargetMps / DesignAccelerationSeconds};
        if (InThrustSumNewtons < (InMassKilograms * targetAcceleration))
        {
            return PatternError::EnvelopeExceeded;
        }
        return PatternError::None;
    }

    LocomotionPattern MakeHumanoidGroundPattern(double InMassKilograms) noexcept
    {
        const double mass{(IsFinite(InMassKilograms) && (InMassKilograms > 0.0)) ? InMassKilograms : 80.0};

        LocomotionPattern pattern{};
        pattern.Id = 1U;
        pattern.Kind = static_cast<std::uint8_t>(PatternKind::ContactDriven);
        pattern.Balance = static_cast<std::uint8_t>(BalanceConstraint::None);
        pattern.Posture = static_cast<std::uint8_t>(PostureFreedom::Locked);
        pattern.Angular = static_cast<std::uint8_t>(PatternAngular::None);
        pattern.Alpha = 0.0;
        pattern.MuPattern = 0.9;
        pattern.VTargetMps = 5.0;
        pattern.FMaxNewtons = 6.0 * mass;  // 6.12 m/s² ⇒ 与 §8.5 的「0.10 s 到 6 m/s」同量级。
        pattern.PMaxWatts = 1600.0;
        pattern.Rho = 1.2;
        pattern.Turn.PivotAccelMps2 = 20.0;
        pattern.Turn.PivotSpeedMps = 1.5;
        pattern.Turn.YawRateCapRadPerSec = 30.0;
        pattern.GateMask = FootGateMask();
        return pattern;
    }

    LocomotionPattern MakeHexapodPattern(double InMassKilograms) noexcept
    {
        const double mass{(IsFinite(InMassKilograms) && (InMassKilograms > 0.0)) ? InMassKilograms : 600.0};

        LocomotionPattern pattern{};
        pattern.Id = 2U;
        pattern.Kind = static_cast<std::uint8_t>(PatternKind::ContactDriven);
        pattern.Balance = static_cast<std::uint8_t>(BalanceConstraint::SupportPolygon);
        pattern.Posture = static_cast<std::uint8_t>(PostureFreedom::Full);
        pattern.Angular = static_cast<std::uint8_t>(PatternAngular::Full);
        pattern.Alpha = 0.0;
        pattern.MuPattern = 0.8;
        pattern.VTargetMps = 4.0;
        pattern.FMaxNewtons = 8.0 * mass;
        pattern.PMaxWatts = 6000.0;
        pattern.GateMask = FootGateMask();
        return pattern;
    }

    LocomotionPattern MakeFlightPattern(double InMassKilograms) noexcept
    {
        const double mass{(IsFinite(InMassKilograms) && (InMassKilograms > 0.0)) ? InMassKilograms : 80.0};

        LocomotionPattern pattern{};
        pattern.Id = 3U;
        pattern.Kind = static_cast<std::uint8_t>(PatternKind::NonContact);
        pattern.Balance = static_cast<std::uint8_t>(BalanceConstraint::None);
        pattern.Posture = static_cast<std::uint8_t>(PostureFreedom::Full);
        pattern.Angular = static_cast<std::uint8_t>(PatternAngular::Full);
        pattern.Alpha = 0.0;
        pattern.MuPattern = 0.0;
        pattern.VTargetMps = 12.0;
        pattern.FMaxNewtons = 4.0 * mass;
        pattern.PMaxWatts = 5200.0;
        pattern.Rho = 1.2;
        pattern.DragCoefficient = 0.8;
        pattern.Area = 0.6;
        return pattern;
    }
}  // namespace Cbl::Kernel::Locomotion
