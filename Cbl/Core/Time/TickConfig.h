// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickConfig.h
 * @brief 状态提交率（网络 tick）与有理步长类型。
 *
 * 步长用有理数而不是浮点秒数：1/20 在二进制浮点里是无限循环小数，存成浮点再累加必然漂移。
 */

#pragma once

#include <cstdint>
#include <numeric>

namespace Cbl::Kernel::Time
{
    /** 有理步长：dt = Numerator / Denominator 秒。 */
    struct TickDelta
    {
        /** 恒为正。 */
        std::uint32_t Numerator{1};

        /** 恒为正。 */
        std::uint32_t Denominator{60};

        /** 内核不读取，宿主可自行标注来源。 */
        std::uint32_t Reserved{0};
    };

    struct TickConfig
    {
        /** 必须 ≥ 1。 */
        std::uint32_t TicksPerSecond{60};
    };

    [[nodiscard]] TickConfig MakeTickConfig20() noexcept;

    [[nodiscard]] TickConfig MakeTickConfig60() noexcept;

    [[nodiscard]] TickConfig MakeTickConfig64() noexcept;

    [[nodiscard]] TickConfig MakeTickConfig128() noexcept;

    /** @return 越界值原样写入，由 @ref IsValidTickConfig 判定。 */
    [[nodiscard]] TickConfig MakeTickConfig(std::uint32_t InTicksPerSecond) noexcept;

    [[nodiscard]] inline bool IsValidTickConfig(const TickConfig& InConfig) noexcept
    {
        return InConfig.TicksPerSecond >= 1U;
    }

    /**
     * @brief 有理步长的实数形式。
     *
     * @return 步长，单位 s；分母为 0 时返回 0，让本步不推进——直接相除会得到无穷大，
     *         再经量化饱和成极值坐标，一次配置笔误就变成瞬移。
     */
    [[nodiscard]] inline double GetDeltaSeconds(const TickDelta& InDelta) noexcept
    {
        if (InDelta.Denominator == 0U)
        {
            return 0.0;
        }
        return static_cast<double>(InDelta.Numerator) / static_cast<double>(InDelta.Denominator);
    }

    /**
     * @brief 一个提交 tick 的时长；仅供宿主做提交边界换算。
     *
     * @return 1 / TicksPerSecond，以有理数给出。
     */
    [[nodiscard]] TickDelta GetTickDelta(const TickConfig& InConfig) noexcept;

    /** @return 分子分母任一为零时原样返回。 */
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
