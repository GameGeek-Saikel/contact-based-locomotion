// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StepSchedule.cpp
 * @brief 恒定物理步长与闭式调度表的实现。
 */

#include <Cbl/Core/Time/StepSchedule.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    /**
     * @brief floor(InIndex * InNumerator / InDenominator)，乘法不溢出。
     *
     * 拆成 (index/denominator)*numerator + (index%denominator)*numerator/denominator；
     * 后一项的两个因子都不超过 2^32−1，乘积在 uint64 内闭合。前一项溢出时饱和。
     */
    [[nodiscard]] std::uint64_t ScaledFloor(std::uint64_t InIndex,
                                            std::uint64_t InNumerator,
                                            std::uint64_t InDenominator) noexcept
    {
        if (InDenominator == 0U)
        {
            return 0U;
        }

        const std::uint64_t quotient{InIndex / InDenominator};
        const std::uint64_t remainder{InIndex % InDenominator};
        if ((quotient != 0U) &&
            (InNumerator > (std::numeric_limits<std::uint64_t>::max() / quotient)))  // CBL-ALLOW: 乘法溢出饱和
        {
            return std::numeric_limits<std::uint64_t>::max();
        }

        const std::uint64_t base{quotient * InNumerator};
        const std::uint64_t tail{(remainder * InNumerator) / InDenominator};
        if (base > (std::numeric_limits<std::uint64_t>::max() - tail))  // CBL-ALLOW: 加法溢出饱和
        {
            return std::numeric_limits<std::uint64_t>::max();
        }
        return base + tail;
    }
}  // namespace

namespace Cbl::Kernel::Time
{
    TickDelta GetPhysicsDelta(const PhysicsConfig& InConfig) noexcept
    {
        if (!IsValidPhysicsConfig(InConfig))
        {
            return TickDelta{0U, 0U, 0U};
        }
        return NormalizeTickDelta(TickDelta{1U, InConfig.StepsPerSecond, 0U});
    }

    std::uint32_t GetPhysicsStepsForTick(std::uint32_t InPhysicsStepsPerSecond,
                                         std::uint32_t InTickStepsPerSecond,
                                         std::uint64_t InTickIndex) noexcept
    {
        if ((InPhysicsStepsPerSecond == 0U) || (InTickStepsPerSecond == 0U))
        {
            return 0U;
        }

        if (InTickIndex == std::numeric_limits<std::uint64_t>::max())
        {
            return 0U;
        }

        const std::uint64_t physics{static_cast<std::uint64_t>(InPhysicsStepsPerSecond)};
        const std::uint64_t tick{static_cast<std::uint64_t>(InTickStepsPerSecond)};
        const std::uint64_t next{ScaledFloor(InTickIndex + 1U, physics, tick)};
        const std::uint64_t current{ScaledFloor(InTickIndex, physics, tick)};
        if (next <= current)
        {
            return 0U;
        }

        const std::uint64_t steps{next - current};
        if (steps > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max()))  // CBL-ALLOW: 饱和，非恒真
        {
            return std::numeric_limits<std::uint32_t>::max();
        }
        return static_cast<std::uint32_t>(steps);
    }

    std::uint64_t GetTotalPhysicsSteps(std::uint32_t InPhysicsStepsPerSecond,
                                       std::uint32_t InTickStepsPerSecond,
                                       std::uint64_t InTickCount) noexcept
    {
        if ((InPhysicsStepsPerSecond == 0U) || (InTickStepsPerSecond == 0U))
        {
            return 0U;
        }
        return ScaledFloor(InTickCount,
                           static_cast<std::uint64_t>(InPhysicsStepsPerSecond),
                           static_cast<std::uint64_t>(InTickStepsPerSecond));
    }

    std::uint64_t GetTickCountForSeconds(std::uint32_t InTickStepsPerSecond, double InSeconds) noexcept
    {
        if ((InTickStepsPerSecond == 0U) || !(InSeconds > 0.0) || !std::isfinite(InSeconds))
        {
            return 0U;
        }

        const double scaled{InSeconds * static_cast<double>(InTickStepsPerSecond)};
        if (!std::isfinite(scaled))
        {
            return 0U;
        }
        if (scaled >= static_cast<double>(std::numeric_limits<std::int64_t>::max()))  // CBL-ALLOW: llround 量程检查
        {
            // llround 在 long long 量程外是域错误；巨大但有限的时长按饱和处理。
            return std::numeric_limits<std::uint64_t>::max();
        }
        if (scaled < 0.5)
        {
            return 0U;
        }
        return static_cast<std::uint64_t>(std::llround(scaled));
    }
}  // namespace Cbl::Kernel::Time
