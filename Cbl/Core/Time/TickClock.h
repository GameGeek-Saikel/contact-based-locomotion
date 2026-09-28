// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickClock.h
 * @brief 提交 tick 与物理步的计数器。
 *
 * 不读挂钟：物理步数完全由 (物理率, 提交率, tick 序号) 的闭式调度决定，由宿主显式推进。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

namespace Cbl::Kernel::Time
{
    class TickClock
    {
    public:
        TickClock() noexcept = default;

        explicit TickClock(const TickConfig& InTick, const PhysicsConfig& InPhysics = PhysicsConfig{}) noexcept;

        void Reset() noexcept;

        void Reset(const TickConfig& InTick, const PhysicsConfig& InPhysics) noexcept;

        /**
         * @return 该 tick 应推进的物理步数；调用方随后按此数跑物理步。
         * @warning 返回值必须用于实际推进物理步，否则 GetPhysicsStepCount() / IsRelockBoundary() 失效。
         */
        [[nodiscard]] std::uint32_t Advance() noexcept;

        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept;

        [[nodiscard]] std::uint64_t GetPhysicsStepCount() const noexcept;

        [[nodiscard]] std::uint32_t GetPhysicsStepsThisTick() const noexcept;

        [[nodiscard]] TickDelta GetPhysicsDelta() const noexcept;

        [[nodiscard]] const TickConfig& GetTickConfig() const noexcept;

        [[nodiscard]] const PhysicsConfig& GetPhysicsConfig() const noexcept;

        /** @return 是否落在向下重锁边界（每 60 个**物理步**，与提交率无关）。 */
        [[nodiscard]] bool IsRelockBoundary() const noexcept;

    private:
        TickConfig Tick{};
        PhysicsConfig Physics{};
        std::uint64_t TickIndex{0U};
        std::uint64_t PhysicsSteps{0U};
    };
}  // namespace Cbl::Kernel::Time
