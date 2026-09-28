// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file IntegratorTermsTest.cpp
 * @brief 统一积分公式的逐项验收。
 *
 * v1 = v0 + J/m；v2 = (v1 + a·dt) / (1 + k·dt)；p1 = p0 + ½·(v1 + v2)·dt。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::FixedStep;
    using Physics::FixedStepInput;
    using Physics::FixedStepResult;
    using Physics::ImpulseVector;
    using Physics::MediumResponse;
    using Physics::Step;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;
    using Time::GetPhysicsDelta;
    using Time::MakeTickConfig60;
    using Time::PhysicsConfig;

    namespace
    {
        constexpr double Mass{TestMassKilograms};
        constexpr double Gravity{TestGravity};

        /** @return 只有线性阻尼的介质。 */
        [[nodiscard]] MediumResponse MakeDampingMedium(double InRate)
        {
            MediumResponse medium{};
            medium.Gravity = 0.0;
            medium.LinearDamping = InRate;
            return medium;
        }
    }  // namespace

    // ① 持续加速度：p = ½a·T²（解析解），且 40–240 Hz 给出同一结果。
    TEST(IntegratorTerms, SustainedAccelerationIsExactAndRateIndependent)
    {
        constexpr double horizon{10.0};

        for (const std::uint32_t hz : {40U, 60U, 90U, 120U, 240U})
        {
            const std::uint32_t steps{static_cast<std::uint32_t>(horizon * static_cast<double>(hz))};
            StepperType FloatStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            TFixedStepper FixedStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                FloatStepper.AdvancePhysicsStep(ImpulseVector{}, MakeGravityMedium(), 0.0);
                FixedStepper.AdvancePhysicsStep(ImpulseVector{}, MakeGravityMedium());
            }

            const double analytic{0.5 * Gravity * horizon * horizon};
            const double FloatActual{std::fabs(Math::DequantizePosition(FloatStepper.GetState().PositionZ))};
            const double FixedActual{std::fabs(Math::DequantizePosition(FixedStepper.GetState().PositionZ))};
            std::printf("TERM_SUSTAINED hz=%u float=%.9f fixed=%.9f analytic=%.9f m\n",
                        static_cast<unsigned>(hz),
                        FloatActual,
                        FixedActual,
                        analytic);
            EXPECT_NEAR(FloatActual, analytic, 2.0 * Math::PositionQuantum);
            EXPECT_NEAR(FixedActual, analytic, 2.0 * Math::PositionQuantum);
        }
    }

    // ② 步首冲量：位移 = (J/m)·dt（整步），明确排除"步前梯形"的 ½·Δv·dt。
    TEST(IntegratorTerms, BoundaryImpulseGetsFullStepDisplacement)
    {
        constexpr double DeltaVelocity{5.0};
        const double delta{1.0 / 60.0};
        const ImpulseVector impulse{DeltaVelocity * Mass, 0.0, 0.0};

        StepperType FloatStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        FloatStepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 1.0e9);
        const double FloatDx{Math::DequantizePosition(FloatStepper.GetState().PositionX)};
        std::printf("TERM_IMPULSE float=%.9f expected=%.9f half_bias=%.9f m\n",
                    FloatDx,
                    DeltaVelocity * delta,
                    0.5 * DeltaVelocity * delta);
        EXPECT_NEAR(FloatDx, DeltaVelocity * delta, 2.0 * Math::PositionQuantum);
        // 若误用"步前速度"作梯形起点，位移会是 ½·Δv·dt；这里必须显著不同于它。
        EXPECT_GT(std::fabs(FloatDx - (0.5 * DeltaVelocity * delta)), 100.0 * Math::PositionQuantum);

        TFixedStepper FixedStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        FixedStepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
        const double FixedDx{Math::DequantizePosition(FixedStepper.GetState().PositionX)};
        EXPECT_NEAR(FixedDx, DeltaVelocity * delta, 2.0 * Math::PositionQuantum);
    }

    // ③ 隐式阻尼：小 k·dt 时与解析指数衰减同为二阶；大 k·dt 时无条件稳定。
    TEST(IntegratorTerms, ImplicitDampingIsSecondOrderAndUnconditionallyStable)
    {
        constexpr double InitialSpeed{10.0};
        const double delta{1.0 / 60.0};

        const double SmallRate{1.0};
        StepperType SmallStepper{MakeMovingState(InitialSpeed), MakeTickConfig60(), PhysicsConfig{60U}};
        SmallStepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(SmallRate), 0.0);
        const double SmallDx{Math::DequantizePosition(SmallStepper.GetState().PositionX)};
        const double exact{InitialSpeed * (1.0 - std::exp(-SmallRate * delta)) / SmallRate};
        std::printf("TERM_DAMPING small k*dt=%.6f actual=%.9f exact=%.9f m\n", SmallRate * delta, SmallDx, exact);
        EXPECT_NEAR(SmallDx, exact, 5.0e-4);

        const double LargeRate{1000.0};
        // 速率量子是 1/65536、方向是 Q0.15，所以工位层重建出的速率略小于标量 10 m/s
        // （10 × 32767/32768）。期望值必须基于重建后的速率。
        StepperType probe{MakeMovingState(InitialSpeed), MakeTickConfig60(), PhysicsConfig{60U}};
        probe.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
        const double ReconstructedSpeed{Physics::GetSpeed(probe.GetWorking())};

        StepperType LargeStepper{MakeMovingState(InitialSpeed), MakeTickConfig60(), PhysicsConfig{60U}};
        LargeStepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(LargeRate), 0.0);
        const double ExpectedSpeed{ReconstructedSpeed / (1.0 + (LargeRate * delta))};
        std::printf("TERM_DAMPING large k*dt=%.3f speed=%.9f expected=%.9f m/s\n",
                    LargeRate * delta,
                    Physics::GetSpeed(LargeStepper.GetWorking()),
                    ExpectedSpeed);
        EXPECT_NEAR(Physics::GetSpeed(LargeStepper.GetWorking()), ExpectedSpeed, 1.0e-9);
        EXPECT_LE(std::fabs(Math::DequantizePosition(LargeStepper.GetState().PositionX)), InitialSpeed * delta);

        TFixedStepper FixedStepper{MakeMovingState(InitialSpeed), MakeTickConfig60(), PhysicsConfig{60U}};
        FixedStepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(LargeRate));
        EXPECT_LT(FixedStepper.GetWorking().VelocityX,
                  static_cast<std::int64_t>(InitialSpeed * static_cast<double>(1LL << 24)));
        EXPECT_GT(FixedStepper.GetWorking().VelocityX, 0);
    }

    // ④ 事件时刻：真实事件落在步内 τ ∈ [k·dt, (k+1)·dt)，因果约定（floor）把它放在 k·dt，
    //    因此误差上界是 |Δv|·dt（一整步），而不是 |Δv|·dt/2——就近取整会让事件早于发生
    //    时刻生效，破坏因果。这是整套格式里唯一仍与物理更新率有关的项。
    TEST(IntegratorTerms, EventTimingErrorIsBoundedByOneStep)
    {
        constexpr double DeltaVelocity{6.0};
        // 故意选一个不落在任何一档步边界的事件时刻，否则 0.5 s 在 40/60/90/120/240 Hz 下
        // 都恰好是整步倍数，误差恒为 0，等于没测到这个界。
        constexpr double EventTime{0.51375};
        constexpr double horizon{10.0};

        for (const std::uint32_t hz : {40U, 60U, 90U, 120U, 240U})
        {
            const double delta{1.0 / static_cast<double>(hz)};
            const std::uint32_t steps{static_cast<std::uint32_t>(horizon * static_cast<double>(hz))};
            const std::uint32_t EventStep{static_cast<std::uint32_t>(EventTime * static_cast<double>(hz))};

            StepperType FloatStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            TFixedStepper FixedStepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                const ImpulseVector impulse{(step == EventStep) ? (DeltaVelocity * Mass) : 0.0, 0.0, 0.0};
                FloatStepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 1.0e9);
                FixedStepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
            }

            const double analytic{DeltaVelocity * (horizon - EventTime)};
            const double bound{(DeltaVelocity * delta) + (2.0 * Math::PositionQuantum)};
            const double FloatActual{Math::DequantizePosition(FloatStepper.GetState().PositionX)};
            const double FixedActual{Math::DequantizePosition(FixedStepper.GetState().PositionX)};
            std::printf("TERM_EVENT hz=%u float_err=%.6f fixed_err=%.6f bound=%.6f m\n",
                        static_cast<unsigned>(hz),
                        std::fabs(FloatActual - analytic),
                        std::fabs(FixedActual - analytic),
                        bound);
            EXPECT_LE(std::fabs(FloatActual - analytic), bound);
            EXPECT_LE(std::fabs(FixedActual - analytic), bound);
        }
    }

    // ⑤ 有效速度与位置推进自洽，且两条路径一致（接触扫掠与投影必须共用它）。
    TEST(IntegratorTerms, EffectiveVelocityExplainsPositionAdvance)
    {
        const double delta{1.0 / 60.0};

        StepInput input{};
        input.State = MakeRestState();
        input.Delta = GetPhysicsDelta(PhysicsConfig{60U});
        input.Impulse = ImpulseVector{5.0 * Mass, 0.0, 0.0};
        input.Medium = MakeVacuumMedium();
        input.PowerBudgetWatts = 1.0e9;
        const StepResult result{Step(input)};
        const double DeltaPosition{Math::DequantizePosition(result.State.PositionX)};
        std::printf("TERM_EFFECTIVE float=%.9f position=%.9f m\n", result.EffectiveVelocity.X * delta, DeltaPosition);
        EXPECT_NEAR(result.EffectiveVelocity.X * delta, DeltaPosition, 2.0 * Math::PositionQuantum);

        FixedStepInput FixedInput{};
        FixedInput.State = MakeRestState();
        FixedInput.Delta = input.Delta;
        FixedInput.Impulse = input.Impulse;
        FixedInput.Medium = input.Medium;
        const FixedStepResult FixedResult{FixedStep(FixedInput)};
        const double FixedEffective{static_cast<double>(FixedResult.EffectiveVelocity.X) /
                                    static_cast<double>(1LL << 24)};
        EXPECT_NEAR(FixedEffective, result.EffectiveVelocity.X, 2.0 / static_cast<double>(1LL << 24));
    }
}  // namespace Cbl::Tests
