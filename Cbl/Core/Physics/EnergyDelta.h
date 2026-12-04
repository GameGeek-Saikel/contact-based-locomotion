// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyDelta.h
 * @brief 能量增量度量：ΔE = J·v + |J|²/(2m)。只记账，不缩放、不截断、不闸门冲量。
 */

#pragma once

#include <Cbl/Core/Physics/StateOps.h>

namespace Cbl::Kernel::Physics
{
    /** 冲量，单位 kg·m/s。 */
    struct ImpulseVector
    {
        /** X 分量，单位 kg·m/s。 */
        double X{0.0};

        /** Y 分量，单位 kg·m/s。 */
        double Y{0.0};

        /** Z 分量，单位 kg·m/s。 */
        double Z{0.0};
    };

    /**
     * @brief 计算冲量带来的能量增量 ΔE = J·v + |J|²/(2m)。
     *
     * @return 能量增量，单位 J；质量非正或任一分量非有限时返回 0。
     */
    [[nodiscard]] double GetEnergyDelta(const ImpulseVector& InImpulse,
                                        const VelocityVector& InVelocity,
                                        double InMassKilograms) noexcept;
}  // namespace Cbl::Kernel::Physics
