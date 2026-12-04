// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyDelta.cpp
 * @brief 能量增量度量的实现。
 */

#include <Cbl/Core/Physics/EnergyDelta.h>

#include <cmath>

namespace
{
    [[nodiscard]] bool IsFiniteImpulse(const Cbl::Kernel::Physics::ImpulseVector& InImpulse) noexcept
    {
        return std::isfinite(InImpulse.X) && std::isfinite(InImpulse.Y) && std::isfinite(InImpulse.Z);
    }

    [[nodiscard]] bool IsFiniteVelocity(const Cbl::Kernel::Physics::VelocityVector& InVelocity) noexcept
    {
        return std::isfinite(InVelocity.X) && std::isfinite(InVelocity.Y) && std::isfinite(InVelocity.Z);
    }
}  // namespace

namespace Cbl::Kernel::Physics
{
    double GetEnergyDelta(const ImpulseVector& InImpulse,
                          const VelocityVector& InVelocity,
                          double InMassKilograms) noexcept
    {
        if (!(InMassKilograms > 0.0) || !std::isfinite(InMassKilograms))
        {
            return 0.0;
        }
        // 非有限输入返回 0：能量账本不得把 NaN / Inf 带进任何后续比较或统计。
        if (!IsFiniteImpulse(InImpulse) || !IsFiniteVelocity(InVelocity))
        {
            return 0.0;
        }
        const double dot{(InImpulse.X * InVelocity.X) + (InImpulse.Y * InVelocity.Y) + (InImpulse.Z * InVelocity.Z)};
        const double squared{(InImpulse.X * InImpulse.X) + (InImpulse.Y * InImpulse.Y) + (InImpulse.Z * InImpulse.Z)};
        return dot + (squared / (2.0 * InMassKilograms));
    }
}  // namespace Cbl::Kernel::Physics
