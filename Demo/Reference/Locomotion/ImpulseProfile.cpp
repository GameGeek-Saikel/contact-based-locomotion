// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseProfile.cpp
 * @brief 冲量档的实现：蓄力曲线、地面加速包络与牵引混合。
 */

#include <Demo/Reference/Locomotion/ImpulseProfile.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        /** 把实数限幅到 [0, 1]；NaN 取 0。 */
        [[nodiscard]] double Clamp01(double InValue) noexcept
        {
            if (!(InValue > 0.0))
            {
                return 0.0;
            }
            return (InValue > 1.0) ? 1.0 : InValue;
        }

        /** @return 有限性判定。 */
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        /** @return 单位化方向；退化时返回零向量。 */
        [[nodiscard]] Physics::VelocityVector NormalizeOrZero(const Physics::VelocityVector& InVector) noexcept
        {
            const double length{
                std::sqrt((InVector.X * InVector.X) + (InVector.Y * InVector.Y) + (InVector.Z * InVector.Z))};
            if (!(length > 1.0e-12))
            {
                return Physics::VelocityVector{};
            }
            return Physics::VelocityVector{InVector.X / length, InVector.Y / length, InVector.Z / length};
        }
    }  // namespace

    double ComputeCharge(const ImpulseProfile& InProfile, double InHoldSeconds) noexcept
    {
        if (!IsFinite(InProfile.TMaxSeconds) || !(InProfile.TMaxSeconds > 0.0))
        {
            // t_max = 0（或非法）表示恒满蓄力：按下即最大。
            return 1.0;
        }
        if (!IsFinite(InHoldSeconds) || !(InHoldSeconds > 0.0))
        {
            return 0.0;
        }
        return Clamp01(InHoldSeconds / InProfile.TMaxSeconds);
    }

    double ComputeGroundAcceleration(const ImpulseProfile& InProfile,
                                     const Physics::VelocityVector& InVelocity,
                                     const Physics::VelocityVector& InIntentDir,
                                     double InMassKilograms,
                                     double InDeltaSeconds) noexcept
    {
        if (!IsFinite(InMassKilograms) || !(InMassKilograms > 0.0) || !IsFinite(InProfile.FMaxNewtons) ||
            !(InProfile.FMaxNewtons > 0.0))
        {
            return 0.0;
        }

        // 步长是 v_target 项的除数：a(v) = min(F_max/m, (v_target − v)/dt)（规范 §8.3）。
        // 步长非正或非有限时该项无意义，返回 0，而不是猜一个替代量纲。
        if (!IsFinite(InDeltaSeconds) || !(InDeltaSeconds > 0.0))
        {
            return 0.0;
        }

        const Physics::VelocityVector direction{NormalizeOrZero(InIntentDir)};
        if ((direction.X == 0.0) && (direction.Y == 0.0) && (direction.Z == 0.0))
        {
            return 0.0;
        }

        const double forceLimitAcceleration{InProfile.FMaxNewtons / InMassKilograms};

        // 目标速率帽：只对「沿意图方向的速度分量」设上限，避免把侧向速度也算进去。
        if (IsFinite(InProfile.VTargetMps) && (InProfile.VTargetMps > 0.0))
        {
            const double speedAlongIntent{(InVelocity.X * direction.X) + (InVelocity.Y * direction.Y) +
                                          (InVelocity.Z * direction.Z)};
            // 在 dt 内补齐速度差所需的加速度。旧实现漏了这次除法，返回的是速度差（量纲错误），
            // 使包络恒被 v_target 钳到 v_target·dt 的量级——见 Docs/Reference/KernelArchitecture.md 的实现缺陷记录。
            const double targetAcceleration{(InProfile.VTargetMps - speedAlongIntent) / InDeltaSeconds};
            if (!(targetAcceleration > 0.0))
            {
                return 0.0;
            }
            return (forceLimitAcceleration < targetAcceleration) ? forceLimitAcceleration : targetAcceleration;
        }

        return forceLimitAcceleration;
    }

    Physics::ImpulseVector ComputeBlendedTractionImpulse(const Contacts::TractionBudget& InBudget,
                                                         const Physics::VelocityVector& InIntentDir,
                                                         double InRequestedAcceleration,
                                                         double InMassKilograms,
                                                         double InDeltaSeconds) noexcept
    {
        if (!IsFinite(InMassKilograms) || !(InMassKilograms > 0.0) || !IsFinite(InDeltaSeconds) ||
            !(InDeltaSeconds > 0.0))
        {
            return Physics::ImpulseVector{};
        }

        const Physics::VelocityVector direction{NormalizeOrZero(InIntentDir)};
        if ((direction.X == 0.0) && (direction.Y == 0.0) && (direction.Z == 0.0))
        {
            return Physics::ImpulseVector{};
        }

        double requested{InRequestedAcceleration};
        if (!IsFinite(requested) || !(requested > 0.0))
        {
            return Physics::ImpulseVector{};
        }

        if (IsFinite(InBudget.EffectiveAccelMps2))
        {
            if (!(InBudget.EffectiveAccelMps2 > 0.0))
            {
                // 牵引预算耗尽：本 tick 不允许主动发力，但也不禁止被动支撑。
                return Physics::ImpulseVector{};
            }
            if (InBudget.EffectiveAccelMps2 < requested)
            {
                requested = InBudget.EffectiveAccelMps2;
            }
        }

        const double magnitude{requested * InMassKilograms * InDeltaSeconds};
        return Physics::ImpulseVector{direction.X * magnitude, direction.Y * magnitude, direction.Z * magnitude};
    }

    ImpulseRelease EvaluateRelease(const ImpulseProfile& InProfile,
                                   double InCharge,
                                   double InHoldSeconds,
                                   const Physics::VelocityVector& InIntentDir,
                                   const Physics::VelocityVector& InVelocity,
                                   double InMassKilograms,
                                   double InDeltaSeconds) noexcept
    {
        ImpulseRelease release{};
        release.Charge = Clamp01(InCharge);

        if (HasImpulseProfileFlag(InProfile.Flags, ImpulseProfileFlag::InstantCharge))
        {
            release.Flags |= static_cast<std::uint32_t>(ImpulseProfileFlag::InstantCharge);
        }

        if (IsFinite(InProfile.TMinSeconds) && (InProfile.TMinSeconds > 0.0) &&
            (!IsFinite(InHoldSeconds) || (InHoldSeconds < InProfile.TMinSeconds)))
        {
            release.Flags |= static_cast<std::uint32_t>(ImpulseProfileFlag::BelowMinHold);
            return release;
        }

        if ((!IsFinite(InMassKilograms) || !(InMassKilograms > 0.0)) ||
            (!IsFinite(InDeltaSeconds) || !(InDeltaSeconds > 0.0)) || !(release.Charge > 0.0))
        {
            return release;
        }

        const Physics::VelocityVector direction{NormalizeOrZero(InIntentDir)};
        if ((direction.X == 0.0) && (direction.Y == 0.0) && (direction.Z == 0.0))
        {
            return release;
        }

        // 设计曲线：@c v_target 按蓄力量缩放，得到本次释放的期望速度增量。
        double desiredSpeed{0.0};
        if (IsFinite(InProfile.VTargetMps) && (InProfile.VTargetMps > 0.0))
        {
            desiredSpeed = InProfile.VTargetMps * release.Charge;

            const double speedAlongIntent{(InVelocity.X * direction.X) + (InVelocity.Y * direction.Y) +
                                          (InVelocity.Z * direction.Z)};
            if (speedAlongIntent >= desiredSpeed)
            {
                // 已经达到（或超过）目标速率：本档不产生主动冲量，速度由物理与被动支撑演化。
                return release;
            }
        }

        // @c ComputeGroundAcceleration 已经含 @c F_max 上限与 @c v_target 帽（并已按 dt 折算成加速度），
        // 因此这里只按蓄力量缩放，再折算成冲量 @c J = a·m·dt。蓄力量必须先再乘一次：设计曲线是
        // @c Δv = charge·v_target。
        const double acceleration{
            ComputeGroundAcceleration(InProfile, InVelocity, direction, InMassKilograms, InDeltaSeconds)};
        if (!(acceleration > 0.0))
        {
            return release;
        }

        const double magnitude{acceleration * InMassKilograms * InDeltaSeconds * release.Charge};
        release.Impulse =
            Physics::ImpulseVector{direction.X * magnitude, direction.Y * magnitude, direction.Z * magnitude};
        return release;
    }

    Contacts::ContactBudgetConfig MakeContactBudgetConfig(double InMassKilograms,
                                                          double InGravity,
                                                          double InRequestedAcceleration,
                                                          double InLateralAcceleration) noexcept
    {
        Contacts::ContactBudgetConfig config{};
        config.Model = Contacts::BudgetModel::LoadShare;
        config.MassKilograms = InMassKilograms;
        config.Gravity = IsFinite(InGravity) ? InGravity : 0.0;
        config.RequestedAcceleration = IsFinite(InRequestedAcceleration) ? InRequestedAcceleration : 0.0;
        config.LateralAcceleration = IsFinite(InLateralAcceleration) ? InLateralAcceleration : 0.0;
        return config;
    }
}  // namespace Cbl::Kernel::Locomotion
