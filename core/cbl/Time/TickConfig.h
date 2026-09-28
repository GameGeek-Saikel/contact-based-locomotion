// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickConfig.h
 * @brief 状态提交率（网络 tick）与有理步长类型。
 *
 * **提交率不是物理率**：物理以恒定步长推进（见 StepSchedule.h，默认 60 Hz），
 * tick 率只决定"多久采样/提交一次状态"。20 tps（Minecraft 量级）、64（CS 量级）、
 * 128（Valorant 量级）都能用同一个恒定物理率精确调度。
 *
 * 步长用有理数而不是浮点秒数：1/20 在二进制浮点里是无限循环小数，任何
 * "把 dt 存成浮点再累加" 的做法都会漂移。
 */

#pragma once

#include <cstdint>
#include <numeric>

namespace Cbl::Kernel::Time
{
    /** 有理步长：dt = Numerator / Denominator 秒。 */
    struct TickDelta
    {
        /** 分子，恒为正。 */
        std::uint32_t Numerator{1};

        /** 分母，恒为正。 */
        std::uint32_t Denominator{60};

        /** 保留字段（内核不使用；宿主可自行标注来源）。 */
        std::uint32_t Reserved{0};
    };

    /** 状态提交率配置。 */
    struct TickConfig
    {
        /** 每秒提交 tick 数；必须 ≥ 1。 */
        std::uint32_t TicksPerSecond{60};
    };

    /** @return 20 tps 提交预设。 */
    [[nodiscard]] TickConfig MakeTickConfig20() noexcept;

    /** @return 60 tps 提交预设。 */
    [[nodiscard]] TickConfig MakeTickConfig60() noexcept;

    /** @return 64 tps 提交预设。 */
    [[nodiscard]] TickConfig MakeTickConfig64() noexcept;

    /** @return 128 tps 提交预设。 */
    [[nodiscard]] TickConfig MakeTickConfig128() noexcept;

    /**
     * @brief 自定义提交率配置。
     *
     * @param InTicksPerSecond 每秒提交 tick 数；必须 ≥ 1。
     * @return 对应配置；越界值原样写入，由 @ref IsValidTickConfig 判定。
     */
    [[nodiscard]] TickConfig MakeTickConfig(std::uint32_t InTicksPerSecond) noexcept;

    /** @return 提交率配置是否合法。 */
    [[nodiscard]] inline bool IsValidTickConfig(const TickConfig& InConfig) noexcept
    {
        return InConfig.TicksPerSecond >= 1U;
    }

    /**
     * @brief 一个提交 tick 的时长；仅供宿主做提交边界换算。
     *
     * @param InConfig 提交率配置。
     * @return 1 / TicksPerSecond，以有理数给出。
     */
    [[nodiscard]] TickDelta GetTickDelta(const TickConfig& InConfig) noexcept;

    /**
     * @brief 约分有理数步长。
     *
     * @param InDelta 待约分的步长。
     * @return 约分后的步长；分子分母任一为零时原样返回。
     */
    [[nodiscard]] inline TickDelta NormalizeTickDelta(const TickDelta& InDelta) noexcept
    {
        if ((InDelta.Numerator == 0U) || (InDelta.Denominator == 0U))
        {
            return InDelta;
        }

        const std::uint32_t divisor{std::gcd(InDelta.Numerator, InDelta.Denominator)};
        TickDelta normalized{InDelta};
        normalized.Numerator = InDelta.Numerator / divisor;
        normalized.Denominator = InDelta.Denominator / divisor;
        return normalized;
    }
}  // namespace Cbl::Kernel::Time
