// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestSimulation.h
 * @brief 测试用的单实体步进器（浮点 / 定点各一）与脚本驱动，按**恒定物理率**推进。
 *
 * 语义分工：
 *   - \c AdvancePhysicsStep 推进一个恒定物理步（步长来自 GetPhysicsDelta，与提交率无关）；
 *   - \c AdvanceTick 按闭式调度跑该 tick 应当跑的物理步数，然后推进 tick 序号。
 * 因此「同一总时长、不同提交率」会得到完全相同的物理步序列；@ref RunScheduledScript
 * 把这个调度循环与「每物理步折叠一次状态哈希」固定成一条公共驱动，用例只提供冲量脚本。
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
    /** 测试默认质量，单位 kg。 */
    inline constexpr double TestMassKilograms{80.0};

    /** 测试默认重力，单位 m/s²。 */
    inline constexpr double TestGravity{9.81};

    /** @return 真空介质：无重力、无阻尼。 */
    [[nodiscard]] inline Physics::MediumResponse MakeVacuumMedium() noexcept
    {
        Physics::MediumResponse medium{};
        medium.Gravity = 0.0;
        return medium;
    }

    /** @return 只有重力的介质（默认 9.81 m/s²、无阻尼）。 */
    [[nodiscard]] inline Physics::MediumResponse MakeGravityMedium(double InGravity = 9.81) noexcept
    {
        Physics::MediumResponse medium{};
        medium.Gravity = InGravity;
        medium.LinearDamping = 0.0;
        return medium;
    }

    /** @return 默认物理率（60 Hz）。 */
    [[nodiscard]] inline Time::PhysicsConfig MakeDefaultPhysics() noexcept
    {
        return Time::PhysicsConfig{Time::DefaultPhysicsStepsPerSecond};
    }

    /**
     * @return 静止在原点、质量为 @p InMassKilograms 的规范化状态。
     *
     * 不变式：位置、速度、偏航率与方向全为初始值——「静止」在这里是可断言的强语义，
     * 不是「差不多没动」。需要非零初速时用 @ref MakeMovingState。
     */
    [[nodiscard]] inline Physics::CanonicalState MakeRestState(double InMassKilograms = TestMassKilograms) noexcept
    {
        Physics::CanonicalStateSpec spec{};
        spec.MassKilograms = InMassKilograms;
        return Physics::MakeCanonicalState(spec);
    }

    /**
     * @return 以 @p InSpeed 沿 +X 起步、质量为 @p InMassKilograms 的规范化状态。
     *
     * 注意：@c Speed 是标量、方向是逐轴 Q0.15，因此**重建**出来的速度略小于 @p InSpeed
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
     * 不变式：冲量**只**由物理步编号决定，与提交 tick、提交率无关——这正是
     * 「提交率不改变轨迹」的公共前提；任何把 tick 编号混进冲量的写法都会让该断言失效。
     *
     * @param InPhysicsStep 物理步编号（从 0 开始）。
     * @param InPeriod 冲量周期，单位物理步；取 0 时每一步都给冲量。
     * @param InX X 分量，单位 N·s。
     * @param InZ Z 分量，单位 N·s。
     * @return 该物理步的冲量。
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
    class TStepper
    {
    public:
        TStepper(const Physics::CanonicalState& InInitial,
                 const Time::TickConfig& InTick,
                 const Time::PhysicsConfig& InPhysics = MakeDefaultPhysics()) noexcept
            : State(InInitial),
              Tick(InTick),
              Physics(InPhysics)
        {
        }

        /** 推进一个**恒定物理步**。 */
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

        /** 推进一个提交 tick：按闭式调度跑该 tick 的物理步，然后 tick 序号 +1。 */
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

        /** 恢复到某个快照（回滚测试用）。 */
        void Restore(const Physics::CanonicalState& InState,
                     const Physics::WorkingState& InWorking,
                     std::uint64_t InPhysicsStep) noexcept
        {
            State = InState;
            Working = InWorking;
            PhysicsStep = InPhysicsStep;
        }

        /** @return 当前规范化状态。 */
        [[nodiscard]] const Physics::CanonicalState& GetState() const noexcept { return State; }

        /** @return 当前工位层。 */
        [[nodiscard]] const Physics::WorkingState& GetWorking() const noexcept { return Working; }

        /** @return 已推进的物理步数。 */
        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        /** @return 已推进的提交 tick 数。 */
        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        /** @return 构造时给定的提交率配置。 */
        [[nodiscard]] const Time::TickConfig& GetTickConfig() const noexcept { return Tick; }

        /** @return 构造时给定的物理率配置。 */
        [[nodiscard]] const Time::PhysicsConfig& GetPhysicsConfig() const noexcept { return Physics; }

        /** @return 当前状态哈希（以 0 为种子）。 */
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
         * 定点路径按 §7.1 只吃已授权冲量，没有能量预算字段，因此本函数不接 budget 参数。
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

        /** 推进一个提交 tick。 */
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

        /** @return 当前规范化状态。 */
        [[nodiscard]] const Physics::CanonicalState& GetState() const noexcept { return State; }

        /** @return 当前定点工位层。 */
        [[nodiscard]] const Physics::FixedWorkingState& GetWorking() const noexcept { return Working; }

        /** @return 已推进的物理步数。 */
        [[nodiscard]] std::uint64_t GetPhysicsStep() const noexcept { return PhysicsStep; }

        /** @return 已推进的提交 tick 数。 */
        [[nodiscard]] std::uint64_t GetTickIndex() const noexcept { return TickIndex; }

        /** @return 构造时给定的提交率配置。 */
        [[nodiscard]] const Time::TickConfig& GetTickConfig() const noexcept { return Tick; }

        /** @return 构造时给定的物理率配置。 */
        [[nodiscard]] const Time::PhysicsConfig& GetPhysicsConfig() const noexcept { return Physics; }

        /** @return 当前状态哈希（以 0 为种子）。 */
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
     * 这是两条工位路径在测试侧**唯一**的调用差异；把差异收敛到这两个重载，
     * 用例才能写成同一个模板体（@c TYPED_TEST）。
     */
    inline void AdvanceStepper(TStepper& InOutStepper,
                               const Physics::ImpulseVector& InImpulse,
                               const Physics::MediumResponse& InMedium,
                               double InPowerBudgetWatts) noexcept
    {
        InOutStepper.AdvancePhysicsStep(InImpulse, InMedium, InPowerBudgetWatts);
    }

    /** @copydoc AdvanceStepper(TStepper&, const Physics::ImpulseVector&, const Physics::MediumResponse&, double) */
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
     * 不变式：每个 tick 只决定「要跑几个物理步」（@ref Time::GetPhysicsStepsForTick），
     * 物理步序列本身只由物理率与总时长决定；因此同一总时长下不同提交率必须折叠出同一哈希。
     *
     * @tparam TStepper 步进器类型（@ref TStepper 或 @ref TFixedStepper）。
     * @tparam TImpulseAt 可调用对象：@c std::uint64_t 物理步编号 → @ref Physics::ImpulseVector。
     * @param InOutStepper 步进器，原地推进。
     * @param InTickCount 要推进的提交 tick 数。
     * @param InMedium 介质。
     * @param InPowerBudgetWatts 能量预算；定点路径忽略。
     * @param InImpulseAt 冲量脚本。
     * @return 逐物理步折叠的状态哈希（种子 0）。
     */
    template<typename TStepper, typename TImpulseAt>
    [[nodiscard]] inline std::uint64_t RunScheduledScript(TStepper& InOutStepper,
                                                          std::uint64_t InTickCount,
                                                          const Physics::MediumResponse& InMedium,
                                                          double InPowerBudgetWatts,
                                                          TImpulseAt InImpulseAt) noexcept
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
        /**
         * @tparam TStepper 步进器类型。
         * @param InIndex 类型在类型列表中的下标；本生成器不依赖它。
         * @return 该类型的短名。
         */
        template<typename TStepper> static std::string GetName(int InIndex)
        {
            (void)InIndex;
            return std::is_same_v<TStepper, TFixedStepper> ? "FixedPoint" : "FloatingPoint";
        }
    };
}  // namespace Cbl::Tests
