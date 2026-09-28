// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedIntegrator.h
 * @brief 定点工位层的恒定物理步求解：与 Physics::Step 同一套算法，全程整数。
 *
 * 与浮点路径的差别只在中间量表示：状态演算（瞬时冲量、持续加速度、隐式阻尼、
 * 梯形位移、量化回写、残差回灌、周期重锁）全部用定点整数与 FixedMath 提供的基本操作完成。
 * 规范化状态、量子、重锁周期与残差语义与浮点路径完全一致。
 *
 * 量级校验（|v| ≤ 256 m/s、|p| ≤ 1e6 m、质量 ≤ 1e6 kg）：
 *   - 速度工位值 ≤ 2^32，乘 2^15 的阻尼因子 ≤ 2^47；
 *   - 位置工位值 ≤ 2^44，加一次 2^32 级位移无溢出；
 *   - 冲量原始值 ≤ 2^31，乘 2^8 × 1000 ≤ 2^48。
 * 因此所有中间量都在 64 位内闭合，不需要 128 位（MSVC 也没有 @c __int128）。
 *
 * 预算契约：本函数按 §7.1 **只吃已授权的冲量**，`FixedStepInput` 没有能量预算字段；
 * 与浮点 `Step` 的分工不同——后者内含 §4 5.5 的能量预算投影（`StepInput::PowerBudgetWatts`）。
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
    /** 定点单个恒定物理步的输入。 */
    struct FixedStepInput
    {
        /** 规范化状态（权威位移状态源）。 */
        Physics::CanonicalState State{};

        /** 定点工位层与残差（跨 tick 保持）。 */
        Physics::FixedWorkingState Working{};

        /** 本 tick 的有理步长。 */
        Time::TickDelta Delta{};

        /** 已授权的冲量，单位 kg·m/s；进入演算前会量化到 1/65536 kg·m/s。 */
        ImpulseVector Impulse{};

        /** 介质参数；重力与阻尼每 tick 做一次边界换算。 */
        MediumResponse Medium{};

        /** 当前**物理步**序号（不是提交 tick），用于周期性向下重锁。 */
        std::uint64_t StepIndex{0};
    };

    /** 定点有效速度（工位单位 2^-24）：位置推进实际使用的平均速度。 */
    struct FixedVelocity
    {
        std::int64_t X{0};
        std::int64_t Y{0};
        std::int64_t Z{0};
    };

    /** 定点单个恒定物理步的输出。 */
    struct FixedStepResult
    {
        /** 更新后的规范化状态。 */
        Physics::CanonicalState State{};

        /** 更新后的定点工位层与残差。 */
        Physics::FixedWorkingState Working{};

        /**
         * 本步有效速度（工位单位）：`(p1 − p0) / dt` 的定点表示，与浮点路径同义。
         * 接触扫掠与投影必须与位置推进共用同一个速度。
         */
        FixedVelocity EffectiveVelocity{};
    };

    /**
     * @brief 推进一个恒定物理步（定点工位层）。
     *
     * @param InInput 状态、定点工位层、恒定物理步长、已授权冲量、介质与物理步序号。
     * @return 新的规范化状态与定点工位层。
     * @note Delta 的分母为 0（或分子为 0）时本步不推进：结果原样返回输入的状态与工位层。
     */
    [[nodiscard]] FixedStepResult FixedStep(const FixedStepInput& InInput) noexcept;

    /**
     * @brief 由规范化状态重建定点工位层（位置与速度重新定标，残差保留）。
     *
     * @param InState 规范化状态。
     * @param InOutWorking 定点工位层；位置与速度被覆盖，残差保留。
     */
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::FixedWorkingState& InOutWorking) noexcept;
}  // namespace Cbl::Kernel::Physics
