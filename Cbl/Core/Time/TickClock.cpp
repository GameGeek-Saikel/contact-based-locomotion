// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickClock.cpp
 * @brief 提交率配置与时钟的实现。
 */

#include <Cbl/Core/Time/TickClock.h>

#include <cstdint>

#include <Cbl/Math/Quanta.h>

namespace Cbl::Kernel::Time
{
    TickConfig MakeTickConfig20() noexcept
    {
        return TickConfig{20U};
    }

    TickConfig MakeTickConfig60() noexcept
    {
        return TickConfig{60U};
    }

    TickConfig MakeTickConfig64() noexcept
    {
        return TickConfig{64U};
    }

    TickConfig MakeTickConfig128() noexcept
    {
        return TickConfig{128U};
    }

    TickConfig MakeTickConfig(std::uint32_t InTicksPerSecond) noexcept
    {
        return TickConfig{InTicksPerSecond};
    }

    TickDelta GetTickDelta(const TickConfig& InConfig) noexcept
    {
        if (!IsValidTickConfig(InConfig))
        {
            return TickDelta{0U, 0U, 0U};
        }
        return NormalizeTickDelta(TickDelta{1U, InConfig.TicksPerSecond, 0U});
    }

    TickClock::TickClock(const TickConfig& InTick, const PhysicsConfig& InPhysics) noexcept
        : Tick{InTick},
          Physics{InPhysics}
    {
    }

    void TickClock::Reset() noexcept
    {
        TickIndex = 0U;
        PhysicsSteps = 0U;
    }

    void TickClock::Reset(const TickConfig& InTick, const PhysicsConfig& InPhysics) noexcept
    {
        Tick = InTick;
        Physics = InPhysics;
        TickIndex = 0U;
        PhysicsSteps = 0U;
    }

    std::uint32_t TickClock::Advance() noexcept
    {
        const std::uint32_t steps{GetPhysicsStepsThisTick()};
        ++TickIndex;
        PhysicsSteps += static_cast<std::uint64_t>(steps);
        return steps;
    }

    std::uint64_t TickClock::GetTickIndex() const noexcept
    {
        return TickIndex;
    }

    std::uint64_t TickClock::GetPhysicsStepCount() const noexcept
    {
        return PhysicsSteps;
    }

    std::uint32_t TickClock::GetPhysicsStepsThisTick() const noexcept
    {
        return GetPhysicsStepsForTick(Physics.StepsPerSecond, Tick.TicksPerSecond, TickIndex);
    }

    TickDelta TickClock::GetPhysicsDelta() const noexcept
    {
        return Time::GetPhysicsDelta(Physics);
    }

    const TickConfig& TickClock::GetTickConfig() const noexcept
    {
        return Tick;
    }

    const PhysicsConfig& TickClock::GetPhysicsConfig() const noexcept
    {
        return Physics;
    }

    bool TickClock::IsRelockBoundary() const noexcept
    {
        return (PhysicsSteps % static_cast<std::uint64_t>(Math::RelockPeriodTicks)) == 0U;
    }
}  // namespace Cbl::Kernel::Time
