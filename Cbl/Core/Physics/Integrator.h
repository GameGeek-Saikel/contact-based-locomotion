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

        /** 已由权威仲裁汇总的**瞬时**冲量（步首作用），单位 kg·m/s：主动发力、击飞等。 */
        ImpulseVector Impulse{};

        /**
         * 本 tick 的**持续**冲量，单位 kg·m/s：在整步内均匀作用的接触约束反力（法向支撑 + 摩擦）。
         *
         * 与 @ref Impulse 的区别**只在于作用时机**，不在于大小：
         * - 瞬时冲量在步首完成，位置按全量 (J/m)·dt 计入；
         * - 持续冲量摊在整步，位置按半量 ½·(J/m)·dt 计入（∫a·t dt = ½·a·dt²）。
         *
         * 把**力**当瞬时冲量会每步多算 ½·(J/m)·dt：静止支撑下 J = m·g·dt，正好是 ½·g·dt²
         * （1/60 s 下 1.36 mm/步 ≈ 8.2 cm/s 的抬升），角色会浮起来、脱离接触。
         *
         * @note 由 @c Contacts::StepWithContacts 按**来源**填充（被动通道 → 持续，主动通道 → 瞬时），
         *       不按法向 / 切向切分：方向分解留在 @c SolvePassivePoint 内部，输出仍是单个向量。
         */
        ImpulseVector SustainedImpulse{};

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
