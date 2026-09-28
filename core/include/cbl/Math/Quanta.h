// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Quanta.h
 * @brief 量子表与量化误差的解析式。
 *
 * 全部量子取 2 的幂（规范附录 A）：这样反量化只是 2 的幂缩放，在二进制浮点里
 * 逐位无损，往返误差完全来自量化那一步。误差公式与规范 §7.2 一致：
 * 最坏全偏置按「每 tick 满量子同向累积」的保守口径给出。
 */

#pragma once

#include <cstdint>

namespace Cbl::Kernel::Math
{
    // 量子一律由对应的 Scale 派生：两者互为倒数，写成两份字面量会各自漂移。

    /** 位置：1/4096 m。 */
    inline constexpr int PositionFractionBits{12};
    inline constexpr double PositionScale{4096.0};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double PositionQuantum{1.0 / PositionScale};

    /** 速率：1/65536 m/s。 */
    inline constexpr int SpeedFractionBits{16};
    inline constexpr double SpeedScale{65536.0};
    inline constexpr double SpeedQuantum{1.0 / SpeedScale};

    /** 方向单轴：Q0.15。 */
    inline constexpr int DirectionFractionBits{15};

    /** Q0.15 的单位长度原始值；int16 装不下，用 int64 做中间量。全内核只此一份定义。 */
    inline constexpr std::int64_t DirectionUnitRaw{32768};

    inline constexpr double DirectionScale{static_cast<double>(DirectionUnitRaw)};
    inline constexpr double DirectionQuantum{1.0 / DirectionScale};

    /** 角速度：1/65536 rad/s。 */
    inline constexpr int YawRateFractionBits{16};
    inline constexpr double YawRateScale{65536.0};
    inline constexpr double YawRateQuantum{1.0 / YawRateScale};

    /** 质量：1 g。 */
    inline constexpr double MassScale{1000.0};
    inline constexpr double MassQuantum{1.0 / MassScale};

    /** 冲量：1/65536 kg·m/s。 */
    inline constexpr int ImpulseFractionBits{16};
    inline constexpr double ImpulseScale{65536.0};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double ImpulseQuantum{1.0 / ImpulseScale};

    /** 功率：1/1024 W。 */
    inline constexpr int PowerFractionBits{10};
    inline constexpr double PowerScale{1024.0};
    inline constexpr double PowerQuantum{1.0 / PowerScale};

    /** 向下重锁周期，单位 tick（规范附录 A）。 */
    inline constexpr std::uint32_t RelockPeriodTicks{60};

    /** @return 2 的若干次幂，编译期可求值。 */
    [[nodiscard]] constexpr double PowerOfTwo(int InExponent) noexcept
    {
        double result{1.0};
        for (int index = 0; index < InExponent; ++index)
        {
            result *= 2.0;
        }
        return result;
    }

    /** @return 平方根；编译期牛顿迭代，std::sqrt 在 C++20 还不是 constexpr。 */
    [[nodiscard]] constexpr double SquareRoot(double InValue) noexcept
    {
        if (!(InValue > 0.0))
        {
            return 0.0;
        }

        double guess{InValue > 1.0 ? InValue : 1.0};
        for (int index = 0; index < 64; ++index)
        {
            guess = (guess + InValue / guess) / 2.0;
        }
        return guess;
    }

    /** @return 舍入到最近的单次量化误差上界：q/2。 */
    [[nodiscard]] constexpr double QuantizationErrorBound(double InQuantum) noexcept
    {
        return InQuantum / 2.0;
    }

    /**
     * @brief 舍入到最近的单次量化误差均方根。
     *
     * @param InQuantum 量子。
     * @return q/sqrt(12)。
     */
    [[nodiscard]] constexpr double QuantizationErrorRms(double InQuantum) noexcept
    {
        // 1/sqrt(12) 写成字面量，因为 std::sqrt 在 C++20 不是 constexpr。
        return InQuantum * 0.288675134594812866;
    }

    /**
     * @brief 最坏全偏置：每 tick 都同向偏满一个量子时的累积值。
     *
     * 规范 §7.2 用这个口径列出「最坏全偏置 10 秒」一列；舍入到最近的
     * 真实上界是它的一半，本函数保留规范口径以便逐值对照。
     *
     * @param InQuantum 量子。
     * @param InTicks 累积的 tick 数。
     * @return 累积偏置，等于 InQuantum × InTicks。
     */
    [[nodiscard]] constexpr double WorstCaseFullBias(double InQuantum, std::uint32_t InTicks) noexcept
    {
        return InQuantum * static_cast<double>(InTicks);
    }

    /**
     * @brief 无偏随机游走的标准差：每 tick 独立均匀舍入误差的累积。
     *
     * @param InQuantum 量子。
     * @param InTicks 累积的 tick 数。
     * @return 无偏随机游走标准差，等于 (q / √12) × √InTicks。
     */
    [[nodiscard]] constexpr double RandomWalkSigma(double InQuantum, std::uint32_t InTicks) noexcept
    {
        return QuantizationErrorRms(InQuantum) * SquareRoot(static_cast<double>(InTicks));
    }

    /**
     * @brief 量子死区对应的最小可动速率。
     *
     * @param InPositionQuantum 位置量子。
     * @param InStepsPerSecond 每秒物理步数。
     * @return 低于该速率时，规范化位置在单个物理步内不会改变。
     */
    [[nodiscard]] constexpr double DeadZoneSpeed(double InPositionQuantum, std::uint32_t InStepsPerSecond) noexcept
    {
        return InPositionQuantum * static_cast<double>(InStepsPerSecond);
    }
}  // namespace Cbl::Kernel::Math
