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

        // 全程 uint64 整数运算：无浮点、无累加器、无漂移。
        const std::uint64_t physics{static_cast<std::uint64_t>(InPhysicsStepsPerSecond)};
        const std::uint64_t tick{static_cast<std::uint64_t>(InTickStepsPerSecond)};
        const std::uint64_t next{((InTickIndex + 1U) * physics) / tick};
        const std::uint64_t current{(InTickIndex * physics) / tick};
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
        return (InTickCount * static_cast<std::uint64_t>(InPhysicsStepsPerSecond)) /
               static_cast<std::uint64_t>(InTickStepsPerSecond);
    }

    std::uint64_t GetTickCountForSeconds(std::uint32_t InTickStepsPerSecond, double InSeconds) noexcept
    {
        if ((InTickStepsPerSecond == 0U) || !(InSeconds > 0.0))
        {
            return 0U;
        }
        return static_cast<std::uint64_t>(std::llround(InSeconds * static_cast<double>(InTickStepsPerSecond)));
    }
}  // namespace Cbl::Kernel::Time
