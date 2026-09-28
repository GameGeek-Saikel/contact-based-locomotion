// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EnergyBudget.h
 * @brief 能量预算投影（规范 §7.1）。
 *
 * 主动发力受功率预算限制：ΔE = J·v + |J|²/(2m) 必须不超过 P·dt。
 * 超预算时按标量 α 缩放 J' = αJ，α 取二次方程的根并夹到 [0, 1]。
 * 特殊情形：J 与 v 反向且当前动能已不小于本 tick 预算时，α 直接取 0
 * （不许用刹车来「回收」能量）。
 *
 * **非有限输入**：J、v、质量、预算或步长的任一分量出现 NaN / Inf 时，@ref ProjectEnergy
 * 返回零向量、@ref GetEnergyDelta 返回 0——整条输入被拒绝，绝不透传进工位层。这与内核在
 * 量化层对非有限输入的饱和惯例同口径（非有限不是物理量，比较与缩放都不可信）。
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

    /** 能量预算投影的输入。 */
    struct EnergyBudgetInput
    {
        /** 当前速度，单位 m/s。 */
        Physics::VelocityVector Velocity{};

        /** 质量，单位 kg；非正时原样透传冲量。 */
        double MassKilograms{0.0};

        /** 待投影的冲量，单位 kg·m/s。 */
        ImpulseVector Impulse{};

        /** 本 tick 的功率预算，单位 W。 */
        double PowerBudgetWatts{0.0};

        /** tick 时长，单位 s。 */
        double DeltaSeconds{0.0};
    };

    /**
     * @brief 把冲量投影到能量预算内。
     *
     * @param InInput 速度、质量、冲量、预算与步长。
     * @return 投影后的冲量；α ∈ [0, 1]。
     */
    [[nodiscard]] ImpulseVector ProjectEnergy(const EnergyBudgetInput& InInput) noexcept;

    /**
     * @brief 计算冲量带来的能量增量 ΔE = J·v + |J|²/(2m)。
     *
     * @param InInput 速度、质量与冲量。
     * @return 能量增量，单位 J。
     */
    [[nodiscard]] double GetEnergyDelta(const EnergyBudgetInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Physics
