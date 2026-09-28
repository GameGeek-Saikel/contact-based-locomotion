// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StepSchedule.h
 * @brief 恒定物理步长与 tick 调度：把「物理刷新率」与「状态提交率」彻底分开。
 *
 * 步数由闭式整数函数 steps(k) = floor((k + 1) · P / T) − floor(k · P / T) 给出，不持有累加器
 * 状态，因此 N 个 tick 后总步数恒为 floor(N · P / T)，与调用时机、帧耗时、机器负载无关。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Time/TickConfig.h>

namespace Cbl::Kernel::Time
{
    struct PhysicsConfig
    {
        /** 必须 ≥ 1。 */
        std::uint32_t StepsPerSecond{60U};
    };

    inline constexpr std::uint32_t DefaultPhysicsStepsPerSecond{60U};

    [[nodiscard]] inline bool IsValidPhysicsConfig(const PhysicsConfig& InConfig) noexcept
    {
        return InConfig.StepsPerSecond >= 1U;
    }

    /** @return 1 / StepsPerSecond，以有理数给出；配置非法时返回 {0,0,0}，调用方据此判定本步不推进。 */
    [[nodiscard]] TickDelta GetPhysicsDelta(const PhysicsConfig& InConfig) noexcept;

    /** @return 该 tick 的物理步数；P < T 时可以为 0（tick 序号从 0 起）。 */
    [[nodiscard]] std::uint32_t GetPhysicsStepsForTick(std::uint32_t InPhysicsStepsPerSecond,
                                                       std::uint32_t InTickStepsPerSecond,
                                                       std::uint64_t InTickIndex) noexcept;

    /** @return floor(InTickCount × P / T)；参数非法时返回 0。 */
    [[nodiscard]] std::uint64_t GetTotalPhysicsSteps(std::uint32_t InPhysicsStepsPerSecond,
                                                     std::uint32_t InTickStepsPerSecond,
                                                     std::uint64_t InTickCount) noexcept;

    /**
     * @return tick 数；参数非法或时长非正时返回 0。
     * @note 用四舍五入（@c std::llround），与 @ref GetTotalPhysicsSteps 的 floor 口径不同。
     */
    [[nodiscard]] std::uint64_t GetTickCountForSeconds(std::uint32_t InTickStepsPerSecond, double InSeconds) noexcept;
}  // namespace Cbl::Kernel::Time
