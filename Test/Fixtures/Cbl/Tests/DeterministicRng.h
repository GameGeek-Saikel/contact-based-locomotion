// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DeterministicRng.h
 * @brief 测试共用的确定性随机源：同种子 ⇒ 逐位相同的数列。
 *
 * 不用 @c std::random / @c std::rand：标准库的引擎与分布不保证跨实现一致，而搜索器攻击、
 * 恶意几何与误差账都建立在「同种子、同预算 ⇒ 同结果」之上。
 */

#pragma once

#include <cstdint>

namespace Cbl::Tests
{
    /**
     * @brief 64 位线性同余发生器（Knuth MMIX 乘子）。
     *
     * 不变式：同一种子构造出的实例，第 N 次 @ref Next 的结果只由种子与 N 决定，与调用位置、
     * 平台和同进程内的其它实例无关。
     */
    class TDeterministicRng
    {
    public:
        explicit TDeterministicRng(std::uint64_t InSeed) noexcept
            : State(InSeed ^ 0x9E3779B97F4A7C15ULL)
        {
        }

        [[nodiscard]] std::uint32_t Next() noexcept
        {
            State = (State * 6364136223846793005ULL) + 1442695040888963407ULL;
            return static_cast<std::uint32_t>(State >> 33U);
        }

        /** @return @c [0, InBound) 内的确定性整数；@p InBound 为 0 时返回 0。 */
        [[nodiscard]] std::uint32_t Below(std::uint32_t InBound) noexcept
        {
            return (InBound == 0U) ? 0U : (Next() % InBound);
        }

        [[nodiscard]] std::int32_t Range(std::int32_t InRange) noexcept
        {
            const std::uint32_t span{static_cast<std::uint32_t>((2 * InRange) + 1)};
            return static_cast<std::int32_t>(Next() % span) - InRange;
        }

        /**
         * @return @c [0, 1) 内的确定性均匀数。
         *
         * 注意刻度：@ref Next 只有 31 位，除数是 2^31 而不是 2^32——写错会让返回值落在
         * @c [0, 0.5)，统计量整体减半且不会有断言报错。
         */
        [[nodiscard]] double NextUnit() noexcept { return static_cast<double>(Next()) / 2147483648.0; }

    private:
        std::uint64_t State;
    };
}  // namespace Cbl::Tests
