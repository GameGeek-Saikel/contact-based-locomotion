// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyBudget.cpp
 * @brief 能量预算投影的实现。
 */

#include <Cbl/Core/Physics/EnergyBudget.h>

#include <cmath>

namespace
{
    [[nodiscard]] double DotVelocity(const Cbl::Kernel::Physics::ImpulseVector& InImpulse,
                                     const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return (InImpulse.X * InVelocity.X) + (InImpulse.Y * InVelocity.Y) + (InImpulse.Z * InVelocity.Z);
    }

    [[nodiscard]] bool IsFiniteImpulse(const Cbl::Kernel::Physics::ImpulseVector& InImpulse) noexcept
    {
        return std::isfinite(InImpulse.X) && std::isfinite(InImpulse.Y) && std::isfinite(InImpulse.Z);
    }

    [[nodiscard]] bool IsFiniteVelocity(const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return std::isfinite(InVelocity.X) && std::isfinite(InVelocity.Y) && std::isfinite(InVelocity.Z);
    }

    [[nodiscard]] double SquaredNorm(const Cbl::Kernel::Physics::ImpulseVector& InImpulse) noexcept
    {
        return (InImpulse.X * InImpulse.X) + (InImpulse.Y * InImpulse.Y) + (InImpulse.Z * InImpulse.Z);
    }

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
        // 非有限不是物理量，比较与缩放都不可信，只能整条剔除。
        if (!IsFiniteImpulse(InInput.Impulse) || !IsFiniteVelocity(InInput.Velocity) ||
            !std::isfinite(InInput.MassKilograms) || !std::isfinite(InInput.PowerBudgetWatts) ||
            !std::isfinite(InInput.DeltaSeconds))
        {
            return ImpulseVector{};
        }

        // 质量非正时原样透传而非置零：属于配置错误，缩放冲量只会掩盖它（此处质量已确保有限）。
        if (!(InInput.MassKilograms > 0.0))
        {
            return InInput.Impulse;
        }

        const double SquaredImpulse{SquaredNorm(InInput.Impulse)};
        if (!(SquaredImpulse > 0.0))
        {
            return InInput.Impulse;
        }

        double BudgetWattSeconds{InInput.PowerBudgetWatts * InInput.DeltaSeconds};
        if (!(BudgetWattSeconds > 0.0) || !std::isfinite(BudgetWattSeconds))
        {
            BudgetWattSeconds = 0.0;
        }

        const double LinearTerm{DotVelocity(InInput.Impulse, InInput.Velocity)};
        const double QuadraticTerm{SquaredImpulse / (2.0 * InInput.MassKilograms)};

        // 刹车（J·v < 0）且动能已不小于本 tick 预算时，不允许用刹车换取功率。
        // 该规则优先于「预算内直接放行」：否则反向冲量会因为 ΔE 为负而整份生效。
        const double KineticEnergy{0.5 * InInput.MassKilograms * SquaredSpeed(InInput.Velocity)};
        if ((LinearTerm < 0.0) && (KineticEnergy >= BudgetWattSeconds))
        {
            return ImpulseVector{};
        }

        if ((LinearTerm + QuadraticTerm) <= BudgetWattSeconds)
        {
            return InInput.Impulse;
        }

        const double discriminant{(LinearTerm * LinearTerm) + (4.0 * QuadraticTerm * BudgetWattSeconds)};
        double alpha{(-LinearTerm + std::sqrt(discriminant)) / (2.0 * QuadraticTerm)};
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
