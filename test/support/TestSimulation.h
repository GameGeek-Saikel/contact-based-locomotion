// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestSimulation.h
 * @brief 测试用的单实体步进器（浮点 / 定点各一），按**恒定物理率**推进。
 *
 * 语义分工：
 *   - \c AdvancePhysicsStep 推进一个恒定物理步（步长来自 GetPhysicsDelta，与提交率无关）；
 *   - \c AdvanceTick 按闭式调度跑该 tick 应当跑的物理步数，然后推进 tick 序号。
 * 因此「同一总时长、不同提交率」会得到完全相同的物理步序列。
 */

#pragma once

#include <cbl/consistency/StateHash.h>
#include <cbl/impulse/FixedIntegrator.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <cstdint>

namespace Cbl::Kernel::Tests
{
    /**
     * @brief 真空介质：无重力、无阻尼。
     *
     * 默认的 MediumResponse 带 9.81 m/s² 重力，会把「没有授权发力时速率不变」与
     * 能量账本测试污染成外力做功；需要纯账本语义时必须显式用真空介质。
     */
    [[nodiscard]] inline Impulse::MediumResponse MakeVacuumMedium() noexcept
    {
        Impulse::MediumResponse medium{};
        medium.Gravity = 0.0;
        return medium;
    }

    /** @return 默认物理率（60 Hz）。 */
    [[nodiscard]] inline Time::PhysicsConfig MakeDefaultPhysics() noexcept
    {
        return Time::PhysicsConfig{Time::DefaultPhysicsStepsPerSecond};
    }

    /** 单实体步进器（浮点工位层）。 */
    class TStepper
    {
    public:
        TStepper(const State::CanonicalState& InInitial,
                 const Time::TickConfig& InTick,
                 const Time::PhysicsConfig& InPhysics = MakeDefaultPhysics()) noexcept
            : State(InInitial),
              Tick(InTick),
              Physics(InPhysics)
        {
        }

        /** 推进一个**恒定物理步**。 */
        void AdvancePhysicsStep(const Impulse::ImpulseVector& InImpulse,
                                const Impulse::MediumResponse& InMedium,
                                double InPowerBudget) noexcept
        {
            Impulse::StepInput input{};
            input.State = State;
            input.Working = Working;
            input.Delta = Time::GetPhysicsDelta(Physics);
            input.Impulse = InImpulse;
            input.Medium = InMedium;
            input.PowerBudgetWatts = InPowerBudget;
            input.StepIndex = PhysicsStep;

            const Impulse::StepResult result{Impulse::Step(input)};
            State = result.State;
            Working = result.Working;
            ++PhysicsStep;
        }

        /** 推进一个提交 tick：按闭式调度跑该 tick 的物理步，然后 tick 序号 +1。 */
        void AdvanceTick(const Impulse::ImpulseVector& InImpulse,
                         const Impulse::MediumResponse& InMedium,
                         double InPowerBudget) noexcept
        {
            const std::uint32_t steps{
                Time::GetPhysicsStepsForTick(Physics.StepsPerSecond, Tick.TicksPerSecond, TickIndex)};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                AdvancePhysicsStep(InImpulse, InMedium, InPowerBudget);
            }
            ++TickIndex;
        }

        /** 恢复到某个快照（回滚测试用）。 */
        void Restore(const State::CanonicalState& InState,
                     const Numeric::WorkingState& InWorking,
                     std::uint64_t InPhysicsStep) noexcept
        {
            State = InState;
            Working = InWorking;
            PhysicsStep = InPhysicsStep;
        }

        /** @return 当前规范化状态。 */
        [[nodiscard]] const State::CanonicalState& GetState() const noexcept { return State; }

        /** @return 当前工位层。 */
        [[nodiscard]] const Numeric::WorkingState& GetWorking() const noexcept { return Working; }

        /** @return 已推进的物理步数。 */
        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        /** @return 已推进的提交 tick 数。 */
        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        /** @return 当前状态哈希（以 0 为种子）。 */
        [[nodiscard]] std::uint64_t GetStateHash() const noexcept { return Consistency::HashState(State, 0U); }

    private:
        State::CanonicalState State{};
        Numeric::WorkingState Working{};
        Time::TickConfig Tick{};
        Time::PhysicsConfig Physics{};
        std::uint64_t TickIndex{0U};
        std::uint64_t PhysicsStep{0U};
    };

    /** 单实体步进器（定点工位层）。 */
    class TFixedStepper
    {
    public:
        TFixedStepper(const State::CanonicalState& InInitial,
                      const Time::TickConfig& InTick,
                      const Time::PhysicsConfig& InPhysics = MakeDefaultPhysics()) noexcept
            : State(InInitial),
              Tick(InTick),
              Physics(InPhysics)
        {
        }

        /**
         * @brief 推进一个恒定物理步。
         *
         * 定点路径按 §7.1 只吃已授权冲量，没有能量预算字段，因此本函数不接 budget 参数。
         */
        void AdvancePhysicsStep(const Impulse::ImpulseVector& InImpulse,
                                const Impulse::MediumResponse& InMedium) noexcept
        {
            Impulse::FixedStepInput input{};
            input.State = State;
            input.Working = Working;
            input.Delta = Time::GetPhysicsDelta(Physics);
            input.Impulse = InImpulse;
            input.Medium = InMedium;
            input.StepIndex = PhysicsStep;

            const Impulse::FixedStepResult result{Impulse::FixedStep(input)};
            State = result.State;
            Working = result.Working;
            ++PhysicsStep;
        }

        /** 推进一个提交 tick。 */
        void AdvanceTick(const Impulse::ImpulseVector& InImpulse, const Impulse::MediumResponse& InMedium) noexcept
        {
            const std::uint32_t steps{
                Time::GetPhysicsStepsForTick(Physics.StepsPerSecond, Tick.TicksPerSecond, TickIndex)};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                AdvancePhysicsStep(InImpulse, InMedium);
            }
            ++TickIndex;
        }

        /** @return 当前规范化状态。 */
        [[nodiscard]] const State::CanonicalState& GetState() const noexcept { return State; }

        /** @return 当前定点工位层。 */
        [[nodiscard]] const Numeric::FixedWorkingState& GetWorking() const noexcept { return Working; }

        /** @return 已推进的物理步数。 */
        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        /** @return 已推进的提交 tick 数。 */
        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        /** @return 当前状态哈希（以 0 为种子）。 */
        [[nodiscard]] std::uint64_t GetStateHash() const noexcept { return Consistency::HashState(State, 0U); }

    private:
        State::CanonicalState State{};
        Numeric::FixedWorkingState Working{};
        Time::TickConfig Tick{};
        Time::PhysicsConfig Physics{};
        std::uint64_t TickIndex{0U};
        std::uint64_t PhysicsStep{0U};
    };
}  // namespace Cbl::Kernel::Tests
