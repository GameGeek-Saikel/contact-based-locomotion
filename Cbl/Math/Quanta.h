// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Quanta.h
 * @brief 量子表与量化误差的解析式。
 *
 * 全部量子取 2 的幂：反量化只是 2 的幂缩放，在二进制浮点里逐位无损，往返误差完全来自量化那一步。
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

    /** Q0.15 的单位长度原始值；int16 装不下，故全内核只此一份定义。 */
    inline constexpr std::int64_t DirectionUnitRaw{32768};

    /** Q0.15 分量区间的下界，对应 -1.0。 */
    inline constexpr std::int64_t DirectionMinRaw{-32768};

    /** Q0.15 分量区间的上界，对应 +1 的最大可表示值（int16 装不下 1.0）。 */
    inline constexpr std::int64_t DirectionMaxRaw{32767};

    inline constexpr double DirectionScale{static_cast<double>(DirectionUnitRaw)};
    inline constexpr double DirectionQuantum{1.0 / DirectionScale};

    /** 角速度：1/65536 rad/s。 */
    inline constexpr int YawRateFractionBits{16};
    inline constexpr double YawRateScale{65536.0};
    inline constexpr double YawRateQuantum{1.0 / YawRateScale};

    /** 角度：1/65536 rad；与角速度同刻度，差值/积分不需要再换算。 */
    inline constexpr int AngleFractionBits{16};
    inline constexpr double AngleScale{65536.0};
    inline constexpr double AngleQuantum{1.0 / AngleScale};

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

    /** 向下重锁周期，单位 tick。 */
    inline constexpr std::uint32_t RelockPeriodTicks{60};

    [[nodiscard]] constexpr double PowerOfTwo(int InExponent) noexcept
    {
        double result{1.0};
        for (int index = 0; index < InExponent; ++index)
        {
            result *= 2.0;
        }
        return result;
    }

    /** @note 编译期牛顿迭代；std::sqrt 在 C++20 还不是 constexpr。 */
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

    [[nodiscard]] constexpr double QuantizationErrorBound(double InQuantum) noexcept
    {
        return InQuantum / 2.0;
    }

    [[nodiscard]] constexpr double QuantizationErrorRms(double InQuantum) noexcept
    {
        // 1/sqrt(12) 写成字面量，因为 std::sqrt 在 C++20 不是 constexpr。
        return InQuantum * 0.288675134594812866;
    }

    /**
     * @brief 最坏全偏置：每个物理步都同向偏满一个量子时的累积值。
     *
     * 这是保守口径：舍入到最近的真实上界只有它的一半，保留它以便与误差表逐值对照。
     */
    [[nodiscard]] constexpr double WorstCaseFullBias(double InQuantum, std::uint32_t InTicks) noexcept
    {
        return InQuantum * static_cast<double>(InTicks);
    }

    /** @brief 无偏随机游走标准差；设每个物理步的舍入误差独立且均匀分布。 */
    [[nodiscard]] constexpr double RandomWalkSigma(double InQuantum, std::uint32_t InTicks) noexcept
    {
        return QuantizationErrorRms(InQuantum) * SquareRoot(static_cast<double>(InTicks));
    }

    /**
     * @brief 量子死区对应的最小可动速率。
     *
     * @return 速度阈值；低于它时规范化位置在单个物理步内不会改变。
     */
    [[nodiscard]] constexpr double DeadZoneSpeed(double InPositionQuantum, std::uint32_t InStepsPerSecond) noexcept
    {
        return InPositionQuantum * static_cast<double>(InStepsPerSecond);
    }
}  // namespace Cbl::Kernel::Math
