// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyBudget.cpp
 * @brief 能量预算投影的实现（规范 §7.1）。
 */

#include <Cbl/Core/Physics/EnergyBudget.h>

#include <cmath>

namespace
{
    /** @return 冲量与速度的点积。 */
    [[nodiscard]] double DotVelocity(const Cbl::Kernel::Physics::ImpulseVector& InImpulse,
                                     const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return (InImpulse.X * InVelocity.X) + (InImpulse.Y * InVelocity.Y) + (InImpulse.Z * InVelocity.Z);
    }

    /** @return 冲量三分量是否全部有限。 */
    [[nodiscard]] bool IsFiniteImpulse(const Cbl::Kernel::Physics::ImpulseVector& InImpulse) noexcept
    {
        return std::isfinite(InImpulse.X) && std::isfinite(InImpulse.Y) && std::isfinite(InImpulse.Z);
    }

    /** @return 速度三分量是否全部有限。 */
    [[nodiscard]] bool IsFiniteVelocity(const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return std::isfinite(InVelocity.X) && std::isfinite(InVelocity.Y) && std::isfinite(InVelocity.Z);
    }

    /** @return 冲量模长平方。 */
    [[nodiscard]] double SquaredNorm(const Cbl::Kernel::Physics::ImpulseVector& InImpulse) noexcept
    {
        return (InImpulse.X * InImpulse.X) + (InImpulse.Y * InImpulse.Y) + (InImpulse.Z * InImpulse.Z);
    }

    /** @return 速度模长平方。 */
    [[nodiscard]] double SquaredSpeed(const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return (InVelocity.X * InVelocity.X) + (InVelocity.Y * InVelocity.Y) + (InVelocity.Z * InVelocity.Z);
    }
}  // namespace

namespace Cbl::Kernel::Physics
{
    double GetEnergyDelta(const EnergyBudgetInput& InInput) noexcept
    {
        if (!(InInput.MassKilograms > 0.0) || !std::isfinite(InInput.MassKilograms))
        {
            return 0.0;
        }
        // 非有限输入返回 0：能量账本不得把 NaN / Inf 带进任何后续比较或统计。
        if (!IsFiniteImpulse(InInput.Impulse) || !IsFiniteVelocity(InInput.Velocity))
        {
            return 0.0;
        }
        return DotVelocity(InInput.Impulse, InInput.Velocity) +
               (SquaredNorm(InInput.Impulse) / (2.0 * InInput.MassKilograms));
    }

    ImpulseVector ProjectEnergy(const EnergyBudgetInput& InInput) noexcept
    {
        // 非有限输入一律**拒绝并置零**：NaN / Inf 绝不透传进工位层。这与内核在量化层对非有限
        // 输入的饱和惯例同口径（见 QuantizationTest 的 NonFiniteAndOutOfRangeInputsSaturate）：
        // 非有限不是物理量，比较与缩放都不可信，只能整条剔除。
        if (!IsFiniteImpulse(InInput.Impulse) || !IsFiniteVelocity(InInput.Velocity) ||
            !std::isfinite(InInput.MassKilograms) || !std::isfinite(InInput.PowerBudgetWatts) ||
            !std::isfinite(InInput.DeltaSeconds))
        {
            return ImpulseVector{};
        }

        // 非正质量时原样透传：冲量不是物理量，缩放它只会掩盖配置错误（既有语义，质量有限）。
        if (!(InInput.MassKilograms > 0.0))
        {
            return InInput.Impulse;
        }

        const double squared_impulse{SquaredNorm(InInput.Impulse)};
        if (!(squared_impulse > 0.0))
        {
            return InInput.Impulse;
        }

        double budget_watt_seconds{InInput.PowerBudgetWatts * InInput.DeltaSeconds};
        if (!(budget_watt_seconds > 0.0) || !std::isfinite(budget_watt_seconds))
        {
            budget_watt_seconds = 0.0;
        }

        const double linear_term{DotVelocity(InInput.Impulse, InInput.Velocity)};
        const double quadratic_term{squared_impulse / (2.0 * InInput.MassKilograms)};

        // 刹车（J·v < 0）且动能已不小于本 tick 预算时，不允许用刹车换取功率。
        // 该规则优先于「预算内直接放行」：否则反向冲量会因为 ΔE 为负而整份生效。
        const double kinetic_energy{0.5 * InInput.MassKilograms * SquaredSpeed(InInput.Velocity)};
        if ((linear_term < 0.0) && (kinetic_energy >= budget_watt_seconds))
        {
            return ImpulseVector{};
        }

        if ((linear_term + quadratic_term) <= budget_watt_seconds)
        {
            return InInput.Impulse;
        }

        const double discriminant{(linear_term * linear_term) + (4.0 * quadratic_term * budget_watt_seconds)};
        double alpha{(-linear_term + std::sqrt(discriminant)) / (2.0 * quadratic_term)};
        if (!std::isfinite(alpha) || (alpha < 0.0))
        {
            alpha = 0.0;
        }
        if (alpha > 1.0)
        {
            alpha = 1.0;
        }

        ImpulseVector projected{};
        projected.X = alpha * InInput.Impulse.X;
        projected.Y = alpha * InInput.Impulse.Y;
        projected.Z = alpha * InInput.Impulse.Z;
        return projected;
    }
}  // namespace Cbl::Kernel::Physics
