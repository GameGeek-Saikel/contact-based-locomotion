// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickClock.h
 * @brief 提交 tick 与物理步的计数器：把「提交率」与「恒定物理率」绑在一个对象上。
 *
 * 时钟只由 tick 推进，**不读挂钟**：物理步数完全由 (物理率, 提交率, tick 序号) 的
 * 闭式调度决定，因此与调用时机、帧耗时、机器负载无关。这是规范 §5.2 D3 的加强版：
 * 不仅渲染帧率不影响位移，连提交率也不影响物理。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

namespace Cbl::Kernel::Time
{
    /** 提交 tick 与物理步的时钟。 */
    class TickClock
    {
    public:
        /** 默认 60 tps 提交率 + 60 Hz 物理率。 */
        TickClock() noexcept = default;

        /**
         * @brief 以提交率与物理率起步。
         *
         * @param InTick 提交率配置。
         * @param InPhysics 物理率配置；默认 60 Hz。
         */
        explicit TickClock(const TickConfig& InTick, const PhysicsConfig& InPhysics = PhysicsConfig{}) noexcept;

        /** @brief 复位到 tick 0 与物理步 0，保留配置。 */
        void Reset() noexcept;

        /**
         * @brief 以新配置复位。
         *
         * @param InTick 新的提交率配置。
         * @param InPhysics 新的物理率配置。
         */
        void Reset(const TickConfig& InTick, const PhysicsConfig& InPhysics) noexcept;

        /**
         * @brief 推进一个提交 tick。
         *
         * @return 该 tick 应推进的物理步数；调用方随后按此数跑物理步。
         * @warning 返回值必须用于实际推进物理步，否则 GetPhysicsStepCount() / IsRelockBoundary() 失效。
         */
        [[nodiscard]] std::uint32_t Advance() noexcept;

        /** @return 当前提交 tick 序号（0 起）。 */
        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept;

        /** @return 已推进的物理步数。 */
        [[nodiscard]] std::uint64_t GetPhysicsStepCount() const noexcept;

        /** @return 当前 tick 的物理步数（不推进）。 */
        [[nodiscard]] std::uint32_t GetPhysicsStepsThisTick() const noexcept;

        /** @return 恒定物理步长。 */
        [[nodiscard]] TickDelta GetPhysicsDelta() const noexcept;

        /** @return 提交率配置。 */
        [[nodiscard]] const TickConfig& GetTickConfig() const noexcept;

        /** @return 物理率配置。 */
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
