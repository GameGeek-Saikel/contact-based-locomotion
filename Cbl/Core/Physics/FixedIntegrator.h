// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedIntegrator.h
 * @brief 定点工位层的恒定物理步求解：与浮点 Step 同一算法，演算全程用整数与 FixedMath。
 *
 * 量级校验（|v| ≤ 256 m/s、|p| ≤ 1e6 m、质量 ≤ 1e6 kg）：
 *   - 速度工位值 ≤ 2^32，乘 2^15 的阻尼因子 ≤ 2^47；
 *   - 位置工位值 ≤ 2^44，加一次 2^32 级位移无溢出；
 *   - 冲量原始值 ≤ 2^31，乘 2^8 × 1000 ≤ 2^48。
 * 因此所有中间量都在 64 位内闭合，不需要 128 位（MSVC 也没有 @c __int128）。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/EnergyDelta.h>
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

        /**
         * 持续冲量（接触约束反力、驱动行等），单位 kg·m/s；与浮点 Step 的 SustainedImpulse 同义。
         * 速度拿全量、位置拿半量（梯形平均），与重力同阶。
         */
        ImpulseVector SustainedImpulse{};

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
        Physics::CanonicalState State{};

        Physics::FixedWorkingState Working{};

        /** 本步有效速度（工位单位）：(p1 − p0) / dt 的定点表示；接触扫掠与投影必须与位置推进共用它。 */
        FixedVelocity EffectiveVelocity{};
    };

    /**
     * @brief 推进一个恒定物理步（定点工位层）；冲量视为已授权，不做能量预算投影。
     *
     * @note Delta 的分母为 0（或分子为 0）时本步不推进：结果原样返回输入的状态与工位层。
     */
    [[nodiscard]] FixedStepResult FixedStep(const FixedStepInput& InInput) noexcept;

    /** @brief 由规范化状态重建定点工位层：覆盖位置与速度，保留残差。 */
    void LoadFromCanonical(const Physics::CanonicalState& InState, Physics::FixedWorkingState& InOutWorking) noexcept;
}  // namespace Cbl::Kernel::Physics
