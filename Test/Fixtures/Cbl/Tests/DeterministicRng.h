// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DeterministicRng.h
 * @brief 测试替身共用的确定性随机源：一个算法、一条播种规则、一条数列。
 *
 * 为什么不用 @c std::random 与 @c std::rand：本仓库要求「同种子 ⇒ 逐位相同」，而标准库的
 * 引擎与分布都不保证跨实现一致；恶意几何场景、搜索器攻击与蒙特卡洛误差账都建立在
 * 「同种子、同预算 ⇒ 同结果」之上。
 *
 * 播种规则（唯一）：内部状态 = 种子 **异或** @c 0x9E3779B97F4A7C15。
 * 数列（唯一）：64 位 Knuth MMIX 线性同余 @c s = s·6364136223846793005 + 1442695040888963407，
 * 取 @c s 的高 31 位作为输出。两个同种子实例的数列逐位相同；不同种子的首项互不相同
 * （异或把不同种子映射到不同内部状态）。
 */

#pragma once

#include <cstdint>

namespace Cbl::Tests
{
    /**
     * @brief 64 位线性同余发生器（Knuth MMIX 乘子）。
     *
     * 不变式：同一种子构造出的实例，第 N 次 @ref Next 的结果只由种子与 N 决定，
     * 与调用位置、平台和同进程内的其它实例都无关。
     */
    class TDeterministicRng
    {
    public:
        /** @param InSeed 种子；内部先做一次雪崩混合。 */
        explicit TDeterministicRng(std::uint64_t InSeed) noexcept
            : State(InSeed ^ 0x9E3779B97F4A7C15ULL)
        {
        }

        /** @return 下一个随机数（内部状态的高 31 位）。 */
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

        /** @return @c [-InRange, InRange] 内的确定性整数。 */
        [[nodiscard]] std::int32_t Range(std::int32_t InRange) noexcept
        {
            const std::uint32_t span{static_cast<std::uint32_t>((2 * InRange) + 1)};
            return static_cast<std::int32_t>(Next() % span) - InRange;
        }

        /**
         * @return @c [0, 1) 内的确定性均匀数。
         *
         * 注意刻度：@ref Next 只有 31 位，所以除数是 2^31 而不是 2^32——写错会让返回值落在
         * @c [0, 0.5)，蒙特卡洛均值与标准差随之整体减半（这类错误不会让任何断言「崩」，
         * 只会让统计量悄悄错一倍）。
         */
        [[nodiscard]] double NextUnit() noexcept { return static_cast<double>(Next()) / 2147483648.0; }

    private:
        /** 当前状态；只由构造函数写入种子混合值，此后每次 @ref Next 前进一步。 */
        std::uint64_t State;
    };
}  // namespace Cbl::Tests
