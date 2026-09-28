// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedMath.cpp
 * @brief 定点算术基本操作的实现。
 */

#include <cbl/Math/FixedMath.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    constexpr std::int64_t Int64Max{std::numeric_limits<std::int64_t>::max()};
    constexpr std::int64_t Int64Min{std::numeric_limits<std::int64_t>::lowest()};

    /** @return 按符号饱和到 int64 边界。 */
    [[nodiscard]] std::int64_t Saturate(bool bNegative) noexcept
    {
        return bNegative ? Int64Min : Int64Max;
    }
}  // namespace

namespace Cbl::Kernel::Math
{
    std::uint64_t Magnitude(std::int64_t InValue) noexcept
    {
        if (InValue >= 0)
        {
            return static_cast<std::uint64_t>(InValue);
        }
        return static_cast<std::uint64_t>(-(InValue + 1)) + 1U;
    }

    std::int64_t MulDivRound(std::int64_t InValue, std::int64_t InNumerator, std::int64_t InDenominator) noexcept
    {
        if ((InDenominator <= 0) || (InValue == 0) || (InNumerator == 0))
        {
            return 0;
        }

        const bool bNegative{(InValue < 0) != (InNumerator < 0)};
        const std::uint64_t magnitude_value{Magnitude(InValue)};
        const std::uint64_t magnitude_numerator{Magnitude(InNumerator)};
        const std::uint64_t divisor{static_cast<std::uint64_t>(InDenominator)};

        // 乘积溢出时饱和：先做除法判定，避免未定义的乘法。
        if (magnitude_value > (std::numeric_limits<std::uint64_t>::max() / magnitude_numerator))  // CBL-ALLOW: 溢出检查
        {
            return Saturate(bNegative);
        }

        const std::uint64_t product{magnitude_value * magnitude_numerator};
        std::uint64_t quotient{product / divisor};
        const std::uint64_t remainder{product % divisor};
        if (remainder >= ((divisor + 1U) / 2U))
        {
            ++quotient;
        }

        const std::uint64_t limit{static_cast<std::uint64_t>(Int64Max) + (bNegative ? 1U : 0U)};
        if (quotient > limit)
        {
            return Saturate(bNegative);
        }
        if (bNegative && (quotient == static_cast<std::uint64_t>(Int64Max) + 1U))
        {
            return Int64Min;
        }
        return bNegative ? -static_cast<std::int64_t>(quotient) : static_cast<std::int64_t>(quotient);
    }

    std::int64_t MulShiftRound(std::int64_t InValue, std::int64_t InMultiplier, std::uint32_t InShift) noexcept
    {
        if (InShift >= 62U)
        {
            return 0;
        }
        return MulDivRound(InValue, InMultiplier, static_cast<std::int64_t>(1ULL << InShift));
    }

    std::int64_t ShiftRightRound(std::int64_t InValue, std::uint32_t InBits) noexcept
    {
        if (InBits == 0U)
        {
            return InValue;
        }
        if (InBits >= 63U)
        {
            return (InValue < 0) ? -1 : 0;
        }
        return MulDivRound(InValue, 1, static_cast<std::int64_t>(1ULL << InBits));
    }

    std::int64_t ShiftRightFloor(std::int64_t InValue, std::uint32_t InBits) noexcept
    {
        if (InBits == 0U)
        {
            return InValue;
        }
        if (InBits >= 63U)
        {
            return (InValue < 0) ? -1 : 0;
        }
        // C++20 规定有符号右移是算术移位，因此这就是向下取整。
        return InValue >> InBits;
    }

    std::uint64_t IntegerSqrt(std::uint64_t InValue) noexcept
    {
        if (InValue == 0U)
        {
            return 0U;
        }

        std::uint64_t guess{InValue};
        // 初值是 ceil(guess / 2)。这里不能写成 (guess + 1U) / 2U：InValue 取 uint64 上界时
        // 加法回绕成 0，循环第一轮就把 guess 置 0，下一轮的 InValue / guess 即除零。
        std::uint64_t next{(guess / 2U) + (guess & 1U)};
        while (next < guess)
        {
            guess = next;
            next = (guess + (InValue / guess)) / 2U;
        }
        return guess;
    }

    std::int64_t FromScaledDouble(double InValue, std::uint32_t InFractionBits) noexcept
    {
        if (!std::isfinite(InValue))
        {
            if (InValue > 0.0)
            {
                return Int64Max;
            }
            if (InValue < 0.0)
            {
                return Int64Min;
            }
            return 0;
        }

        const double scale{std::ldexp(1.0, static_cast<int>(InFractionBits))};
        const double scaled{InValue * scale};
        if (scaled >= static_cast<double>(Int64Max))
        {
            return Int64Max;
        }
        if (scaled <= static_cast<double>(Int64Min))
        {
            return Int64Min;
        }
        return static_cast<std::int64_t>(std::round(scaled));
    }
}  // namespace Cbl::Kernel::Math
