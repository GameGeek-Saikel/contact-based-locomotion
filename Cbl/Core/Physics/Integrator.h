// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Integrator.h
 * @brief 浮点工位层的恒定物理步求解：能量预算 → 冲量 → 持续加速度与隐式阻尼 → 梯形位移 → 规范化回写与残差。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Time/TickConfig.h>

namespace Cbl::Kernel::Physics
{
    /** 单个恒定物理步的输入。 */
    struct StepInput
    {
        /** 规范化状态（权威位移状态源）。 */
        Physics::CanonicalState State{};

        /** 工位层与残差（跨 tick 保持）。 */
        Physics::WorkingState Working{};

        /** 本 tick 的有理步长。 */
        Time::TickDelta Delta{};

        /** 已由权威仲裁汇总的冲量，单位 kg·m/s。 */
        ImpulseVector Impulse{};

        MediumResponse Medium{};

        /** 本 tick 的功率预算，单位 W。 */
        double PowerBudgetWatts{0.0};

        /** 当前**物理步**序号（不是提交 tick），用于周期性向下重锁。 */
        std::uint64_t StepIndex{0};
    };

    /** 单个恒定物理步的输出。 */
    struct StepResult
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        /**
         * 位置推进实际使用的平均速度，即 (p1 − p0) / dt = ½·(v_冲量后 + v_末)；本步未推进时为零向量。
         *
         * @note 接触扫掠与投影必须与位置推进共用它：若扫掠用末速度，二者会差 ½·a·dt，表现为贴墙/落地时刻偏差。
         */
        Physics::VelocityVector EffectiveVelocity{};
    };

    /**
     * @brief 推进一个恒定物理步；冲量先经能量预算投影。
     *
     * @note Delta 的分母为 0（或分子为 0）时步长无定义，本步不推进：步长按 0 处理，状态与工位层原样返回，
     *       而不是产生 inf 再被量化饱和成极值坐标。
     */
    [[nodiscard]] StepResult Step(const StepInput& InInput) noexcept;

    /**
     * @brief 与 @ref Step 同一积分公式，但不做能量预算投影：冲量必须已由调用方按通道投影。
     *
     * 被动支撑与摩擦约束反力不属于主动发力，不能受功率预算约束（否则预算耗尽时角色会掉穿地面）；
     * 调用方须先把主动通道投影完毕，再与被动相加后传入。除投影外本函数与 @ref Step 逐位相同。
     *
     * @note @p InInput.Impulse 视为已投影（含制动优先语义），本函数不再检查预算；预算字段不参与积分。
     * @note Delta 的分母为 0（或分子为 0）时步长无定义，本步不推进：步长按 0 处理，状态与工位层原样返回，
     *       而不是产生 inf 再被量化饱和成极值坐标。
     */
    [[nodiscard]] StepResult StepAuthorized(const StepInput& InInput) noexcept;

    /** @brief 由规范化状态重建工位层：覆盖位置与速度，保留残差。 */
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::WorkingState& InOutWorking) noexcept;
}  // namespace Cbl::Kernel::Physics
