// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestSimulation.h
 * @brief 测试用的单实体步进器（浮点 / 定点各一）与脚本驱动，按恒定物理率推进。
 *
 * @c AdvanceTick 按闭式调度跑该 tick 应当跑的物理步数，物理步序列只由物理率与总时长决定，
 * 因此「同一总时长、不同提交率」得到完全相同的物理步序列。
 */

#pragma once

#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <cstdint>
#include <string>
#include <type_traits>

namespace Cbl::Tests
{
    inline constexpr double TestMassKilograms{80.0};

    inline constexpr double TestGravity{9.81};

    [[nodiscard]] inline Physics::MediumResponse MakeVacuumMedium() noexcept
    {
        Physics::MediumResponse medium{};
        medium.Gravity = 0.0;
        return medium;
    }

    [[nodiscard]] inline Physics::MediumResponse MakeGravityMedium(double InGravity = 9.81) noexcept
    {
        Physics::MediumResponse medium{};
        medium.Gravity = InGravity;
        medium.LinearDamping = 0.0;
        return medium;
    }

    [[nodiscard]] inline Time::PhysicsConfig MakeDefaultPhysics() noexcept
    {
        return Time::PhysicsConfig{Time::DefaultPhysicsStepsPerSecond};
    }

    /**
     * @return 静止在原点、质量为 @p InMassKilograms 的规范化状态。
     *
     * 不变式：位置、速度、偏航率与方向全为初始值——「静止」是可断言的强语义。需要非零
     * 初速时用 @ref MakeMovingState。
     */
    [[nodiscard]] inline Physics::CanonicalState MakeRestState(double InMassKilograms = TestMassKilograms) noexcept
    {
        Physics::CanonicalStateSpec spec{};
        spec.MassKilograms = InMassKilograms;
        return Physics::MakeCanonicalState(spec);
    }

    /**
     * @return 以 @p InSpeed 沿 +X 起步的规范化状态。
     *
     * 注意：@c Speed 是标量、方向是逐轴 Q0.15，因此重建出来的速度略小于 @p InSpeed
     * （单位方向模长最大 32767/32768）。断言初速时必须用 @ref Physics::GetVelocity 的重建值。
     */
    [[nodiscard]] inline Physics::CanonicalState MakeMovingState(double InSpeed,
                                                                 double InMassKilograms = TestMassKilograms) noexcept
    {
        Physics::CanonicalStateSpec spec{};
        spec.Velocity = Physics::VelocityVector{InSpeed, 0.0, 0.0};
        spec.MassKilograms = InMassKilograms;
        return Physics::MakeCanonicalState(spec);
    }

    /**
     * @brief 周期性脚本冲量：物理步编号能被 @p InPeriod 整除时给出 @c (InX, InZ)，其余步为零。
     *
     * 不变式：冲量只由物理步编号决定，与提交 tick / 提交率无关；把 tick 编号混进冲量会让
     * 「提交率不改变轨迹」的断言失效。@p InPeriod 取 0 时每一步都给冲量。
     */
    [[nodiscard]] inline Physics::ImpulseVector MakeScriptImpulse(std::uint64_t InPhysicsStep,
                                                                  std::uint64_t InPeriod,
                                                                  double InX,
                                                                  double InZ) noexcept
    {
        Physics::ImpulseVector impulse{};
        if ((InPeriod != 0U) && ((InPhysicsStep % InPeriod) == 0U))
        {
            impulse.X = InX;
            impulse.Z = InZ;
        }
        return impulse;
    }

    /** 单实体步进器（浮点工位层）。 */
    class StepperType
    {
    public:
        StepperType(const Physics::CanonicalState& InInitial,
                    const Time::TickConfig& InTick,
                    const Time::PhysicsConfig& InPhysics = MakeDefaultPhysics()) noexcept
            : State(InInitial),
              Tick(InTick),
              Physics(InPhysics)
        {
        }

        /** 推进一个恒定物理步。 */
        void AdvancePhysicsStep(const Physics::ImpulseVector& InImpulse,
                                const Physics::MediumResponse& InMedium,
                                double InPowerBudget) noexcept
        {
            Physics::StepInput input{};
            input.State = State;
            input.Working = Working;
            input.Delta = Time::GetPhysicsDelta(Physics);
            input.Impulse = InImpulse;
            input.Medium = InMedium;
            input.PowerBudgetWatts = InPowerBudget;
            input.StepIndex = PhysicsStep;

            const Physics::StepResult result{Physics::Step(input)};
            State = result.State;
            Working = result.Working;
            ++PhysicsStep;
        }

        /** 推进一个提交 tick：按闭式调度跑该 tick 的物理步。 */
        void AdvanceTick(const Physics::ImpulseVector& InImpulse,
                         const Physics::MediumResponse& InMedium,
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

        void Restore(const Physics::CanonicalState& InState,
                     const Physics::WorkingState& InWorking,
                     std::uint64_t InPhysicsStep) noexcept
        {
            State = InState;
            Working = InWorking;
            PhysicsStep = InPhysicsStep;
        }

        [[nodiscard]] const Physics::CanonicalState& GetState() const noexcept { return State; }

        [[nodiscard]] const Physics::WorkingState& GetWorking() const noexcept { return Working; }

        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        [[nodiscard]] const Time::TickConfig& GetTickConfig() const noexcept { return Tick; }

        [[nodiscard]] const Time::PhysicsConfig& GetPhysicsConfig() const noexcept { return Physics; }

        /** @return 当前状态哈希（种子 0）。 */
        [[nodiscard]] std::uint64_t GetStateHash() const noexcept { return Replay::HashState(State, 0U); }

    private:
        Physics::CanonicalState State{};
        Physics::WorkingState Working{};
        Time::TickConfig Tick{};
        Time::PhysicsConfig Physics{};
        std::uint64_t TickIndex{0U};
        std::uint64_t PhysicsStep{0U};
    };

    /** 单实体步进器（定点工位层）。 */
    class TFixedStepper
    {
    public:
        TFixedStepper(const Physics::CanonicalState& InInitial,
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
         * 定点路径只吃已授权冲量，没有能量预算字段，因此本函数不接 budget 参数。
         */
        void AdvancePhysicsStep(const Physics::ImpulseVector& InImpulse,
                                const Physics::MediumResponse& InMedium) noexcept
        {
            Physics::FixedStepInput input{};
            input.State = State;
            input.Working = Working;
            input.Delta = Time::GetPhysicsDelta(Physics);
            input.Impulse = InImpulse;
            input.Medium = InMedium;
            input.StepIndex = PhysicsStep;

            const Physics::FixedStepResult result{Physics::FixedStep(input)};
            State = result.State;
            Working = result.Working;
            ++PhysicsStep;
        }

        void AdvanceTick(const Physics::ImpulseVector& InImpulse, const Physics::MediumResponse& InMedium) noexcept
        {
            const std::uint32_t steps{
                Time::GetPhysicsStepsForTick(Physics.StepsPerSecond, Tick.TicksPerSecond, TickIndex)};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                AdvancePhysicsStep(InImpulse, InMedium);
            }
            ++TickIndex;
        }

        [[nodiscard]] const Physics::CanonicalState& GetState() const noexcept { return State; }

        [[nodiscard]] const Physics::FixedWorkingState& GetWorking() const noexcept { return Working; }

        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        [[nodiscard]] const Time::TickConfig& GetTickConfig() const noexcept { return Tick; }

        [[nodiscard]] const Time::PhysicsConfig& GetPhysicsConfig() const noexcept { return Physics; }

        /** @return 当前状态哈希（种子 0）。 */
        [[nodiscard]] std::uint64_t GetStateHash() const noexcept { return Replay::HashState(State, 0U); }

    private:
        Physics::CanonicalState State{};
        Physics::FixedWorkingState Working{};
        Time::TickConfig Tick{};
        Time::PhysicsConfig Physics{};
        std::uint64_t TickIndex{0U};
        std::uint64_t PhysicsStep{0U};
    };

    /**
     * @brief 推进一个物理步：浮点路径吃能量预算，定点路径没有该字段。
     *
     * 这是两条工位路径在测试侧唯一的调用差异；把差异收敛到这两个重载，用例才能写成同一个
     * 模板体（@c TYPED_TEST）。
     */
    inline void AdvanceStepper(StepperType& InOutStepper,
                               const Physics::ImpulseVector& InImpulse,
                               const Physics::MediumResponse& InMedium,
                               double InPowerBudgetWatts) noexcept
    {
        InOutStepper.AdvancePhysicsStep(InImpulse, InMedium, InPowerBudgetWatts);
    }

    /** @copydoc AdvanceStepper(StepperType&, const Physics::ImpulseVector&, const Physics::MediumResponse&, double) */
    inline void AdvanceStepper(TFixedStepper& InOutStepper,
                               const Physics::ImpulseVector& InImpulse,
                               const Physics::MediumResponse& InMedium,
                               double) noexcept
    {
        InOutStepper.AdvancePhysicsStep(InImpulse, InMedium);
    }

    /**
     * @brief 按闭式调度推进提交 tick，并在每个物理步之后折叠一次状态哈希。
     *
     * 不变式：每个 tick 只决定要跑几个物理步，物理步序列本身只由物理率与总时长决定；
     * 因此同一总时长下不同提交率必须折叠出同一哈希。
     */
    template<typename StepperType, typename ImpulseAtType>
    [[nodiscard]] inline std::uint64_t RunScheduledScript(StepperType& InOutStepper,
                                                          std::uint64_t InTickCount,
                                                          const Physics::MediumResponse& InMedium,
                                                          double InPowerBudgetWatts,
                                                          ImpulseAtType InImpulseAt) noexcept
    {
        std::uint64_t seed{0U};
        for (std::uint64_t tick = 0U; tick < InTickCount; ++tick)
        {
            const std::uint32_t steps{Time::GetPhysicsStepsForTick(
                InOutStepper.GetPhysicsConfig().StepsPerSecond, InOutStepper.GetTickConfig().TicksPerSecond, tick)};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                AdvanceStepper(InOutStepper, InImpulseAt(InOutStepper.GetPhysicsStep()), InMedium, InPowerBudgetWatts);
                seed = Replay::HashState(InOutStepper.GetState(), seed);
            }
        }
        return seed;
    }

    /** @brief @c TYPED_TEST 的类型名后缀：用例名里显示 FloatingPoint / FixedPoint。 */
    class TStepperTypeNames
    {
    public:
        template<typename StepperType> static std::string GetName(int InIndex)
        {
            (void)InIndex;
            return std::is_same_v<StepperType, TFixedStepper> ? "FixedPoint" : "FloatingPoint";
        }
    };
}  // namespace Cbl::Tests
