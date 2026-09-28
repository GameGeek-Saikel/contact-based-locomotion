// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Integrator.h
 * @brief 恒定物理步求解：能量预算 → 逐项精确分解 → 梯形位移 → 规范化回写与残差。
 *
 * 覆盖范围：仅实现 §4 的 5.1（重力子集）、5.5、5.6、5.10——介质项中的重力、能量预算、
 * 积分与量化回写；5.2–5.4（接触门控、强制/内部冲量与权威仲裁）属 M0-B。
 *
 * 预算契约：浮点 `Step` **内含 §4 5.5 的能量预算投影**（`StepInput` 带 `PowerBudgetWatts`，
 * 超预算的冲量在步内按 α 缩放）；定点 `FixedStep` 按 §7.1 只吃**已授权冲量**，没有该字段。
 *
 * **内核唯一的积分公式**（逐项精确分解，详见 Integrator.cpp）：
 * @code
 *   v1 = v0 + J/m                     ① 瞬时冲量（步首；不乘 dt）
 *   v2 = (v1 + a·dt) / (1 + k·dt)     ② 持续加速度 + ③ 隐式线性阻尼
 *   p1 = p0 + ½·(v1 + v2)·dt          ④ 梯形位移（恒定加速度下与 Verlet 形式恒等）
 * @endcode
 * 对①②解析精确，对③二阶且无条件稳定；唯一与更新率有关的是步内事件的时刻。
 *
 * 积分器是纯函数：相同输入必然得到相同输出，不读写任何全局状态（规范 §5.1 A1）。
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
        /** 更新后的规范化状态。 */
        Physics::CanonicalState State{};

        /** 更新后的工位层与残差。 */
        Physics::WorkingState Working{};

        /**
         * 本步的有效速度（工位单位，未量化）：位置推进实际使用的平均速度，即
         * `(p1 − p0) / dt = ½·(v_冲量后 + v_末)`。
         *
         * 接触扫掠与投影必须用它，才能与位置推进共用同一个速度；若扫掠用末速度、
         * 位置按平均速度走，二者会差 `½·a·dt`，在接触层表现为"贴墙/落地时刻偏差"。
         * 本步未推进时（质量非正等）为零向量。
         */
        Physics::VelocityVector EffectiveVelocity{};
    };

    /**
     * @brief 推进一个恒定物理步。
     *
     * @param InInput 状态、工位层、恒定物理步长、冲量、介质与预算。
     * @return 新的规范化状态与工位层。
     * @note Delta 的分母为 0（或分子为 0）时步长无定义，本步不推进：步长按 0 处理，状态与工位层原样返回，
     *       而不是产生 inf 再被量化饱和成极值坐标。
     */
    [[nodiscard]] StepResult Step(const StepInput& InInput) noexcept;

    /**
     * @brief 与 @ref Step **同一积分公式**，但**不做**能量预算投影：冲量由调用方按通道自行投影。
     *
     * 供接触组合层（@c Contacts::StepWithContacts）使用：被动支撑 / 摩擦约束反力不属于角色主动
     * 发力，不能受 §7.1 的功率预算约束（否则预算耗尽时角色会掉穿地面）。调用方必须已经把
     * **主动通道**按 §7.1 投影完毕，并把主动与被动相加后交给本函数。
     *
     * **前置条件**：@p InInput.Impulse 已经过投影（含制动优先语义）；本函数不再检查预算。
     * 除投影外，本函数与 @ref Step 逐位相同（同一积分主体、同一量化回写与重锁）。
     *
     * @param InInput 状态、工位层、恒定物理步长、已投影的总冲量、介质与预算（预算字段不参与积分）。
     * @return 新的规范化状态与工位层。
     * @note Delta 的分母为 0（或分子为 0）时步长无定义，本步不推进：步长按 0 处理，状态与工位层原样返回，
     *       而不是产生 inf 再被量化饱和成极值坐标。
     */
    [[nodiscard]] StepResult StepAuthorized(const StepInput& InInput) noexcept;

    /**
     * @brief 由规范化状态重建工位层（只保留残差，位置与速度重新反量化）。
     *
     * @param InState 规范化状态。
     * @param InOutWorking 工位层；位置与速度被覆盖，残差保留。
     */
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::WorkingState& InOutWorking) noexcept;
}  // namespace Cbl::Kernel::Physics
