// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file IntegratorTermsTest.cpp
 * @brief 统一积分公式的逐项验收：三类力各按其精确离散原式进入同一个公式。
 *
 * 被验收的公式（也是内核里唯一的积分公式）：
 * @code
 *   v1 = v0 + J/m                     ① 瞬时冲量（步首）
 *   v2 = (v1 + a·dt) / (1 + k·dt)     ② 持续加速度 + ③ 隐式线性阻尼
 *   p1 = p0 + ½·(v1 + v2)·dt          ④ 梯形位移（= v1·dt + ½a·dt²，与 Verlet 形式恒等）
 * @endcode
 *
 * 五条判据：① 持续加速度解析精确且与更新率无关；② 步首冲量取整步位移（无 ½Δv·dt 残余）；
 * ③ 隐式阻尼二阶且无条件稳定；④ 事件时刻误差 ≤ ½·|Δv|·dt（唯一的更新率相关项，如实入档）；
 * ⑤ 有效速度与位置推进自洽（供接触扫掠与投影共用）。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/EnergyBudget.h>
#include <cbl/impulse/FixedIntegrator.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/impulse/MediumResponse.h>
#include <cbl/numeric/WorkingState.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

#include <support/TestSimulation.h>

namespace Cbl::Kernel::Tests
{
    using Impulse::FixedStep;
    using Impulse::FixedStepInput;
    using Impulse::FixedStepResult;
    using Impulse::ImpulseVector;
    using Impulse::MediumResponse;
    using Impulse::Step;
    using Impulse::StepInput;
    using Impulse::StepResult;
    using State::CanonicalState;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
    using Time::GetPhysicsDelta;
    using Time::MakeTickConfig60;
    using Time::PhysicsConfig;

    namespace
    {
        constexpr double Mass{80.0};
        constexpr double Gravity{9.81};

        /** @return 静止在原点、质量为 Mass 的状态。 */
        [[nodiscard]] CanonicalState MakeRestState()
        {
            CanonicalStateSpec spec{};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** @return 以给定速度沿 +X 起步的状态。 */
        [[nodiscard]] CanonicalState MakeMovingState(double InSpeed)
        {
            CanonicalStateSpec spec{};
            spec.Velocity = VelocityVector{InSpeed, 0.0, 0.0};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** @return 只有重力的介质。 */
        [[nodiscard]] MediumResponse MakeGravityMedium()
        {
            MediumResponse medium{};
            medium.Gravity = Gravity;
            return medium;
        }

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
            TStepper float_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            TFixedStepper fixed_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                float_stepper.AdvancePhysicsStep(ImpulseVector{}, MakeGravityMedium(), 0.0);
                fixed_stepper.AdvancePhysicsStep(ImpulseVector{}, MakeGravityMedium());
            }

            const double analytic{0.5 * Gravity * horizon * horizon};
            const double float_actual{std::fabs(Fixed::DequantizePosition(float_stepper.GetState().PositionZ))};
            const double fixed_actual{std::fabs(Fixed::DequantizePosition(fixed_stepper.GetState().PositionZ))};
            std::printf("TERM_SUSTAINED hz=%u float=%.9f fixed=%.9f analytic=%.9f m\n",
                        static_cast<unsigned>(hz),
                        float_actual,
                        fixed_actual,
                        analytic);
            EXPECT_NEAR(float_actual, analytic, 2.0 * Fixed::PositionQuantum);
            EXPECT_NEAR(fixed_actual, analytic, 2.0 * Fixed::PositionQuantum);
        }
    }

    // ② 步首冲量：位移 = (J/m)·dt（整步），明确排除"步前梯形"的 ½·Δv·dt。
    TEST(IntegratorTerms, BoundaryImpulseGetsFullStepDisplacement)
    {
        constexpr double delta_velocity{5.0};
        const double delta{1.0 / 60.0};
        const ImpulseVector impulse{delta_velocity * Mass, 0.0, 0.0};

        TStepper float_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        float_stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 1.0e9);
        const double float_dx{Fixed::DequantizePosition(float_stepper.GetState().PositionX)};
        std::printf("TERM_IMPULSE float=%.9f expected=%.9f half_bias=%.9f m\n",
                    float_dx,
                    delta_velocity * delta,
                    0.5 * delta_velocity * delta);
        EXPECT_NEAR(float_dx, delta_velocity * delta, 2.0 * Fixed::PositionQuantum);
        // 若误用"步前速度"作梯形起点，位移会是 ½·Δv·dt；这里必须显著不同于它。
        EXPECT_GT(std::fabs(float_dx - (0.5 * delta_velocity * delta)), 100.0 * Fixed::PositionQuantum);

        TFixedStepper fixed_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        fixed_stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
        const double fixed_dx{Fixed::DequantizePosition(fixed_stepper.GetState().PositionX)};
        EXPECT_NEAR(fixed_dx, delta_velocity * delta, 2.0 * Fixed::PositionQuantum);
    }

    // ③ 隐式阻尼：小 k·dt 时与解析指数衰减同为二阶；大 k·dt 时无条件稳定。
    TEST(IntegratorTerms, ImplicitDampingIsSecondOrderAndUnconditionallyStable)
    {
        constexpr double initial_speed{10.0};
        const double delta{1.0 / 60.0};

        const double small_rate{1.0};
        TStepper small_stepper{MakeMovingState(initial_speed), MakeTickConfig60(), PhysicsConfig{60U}};
        small_stepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(small_rate), 0.0);
        const double small_dx{Fixed::DequantizePosition(small_stepper.GetState().PositionX)};
        const double exact{initial_speed * (1.0 - std::exp(-small_rate * delta)) / small_rate};
        std::printf("TERM_DAMPING small k*dt=%.6f actual=%.9f exact=%.9f m\n", small_rate * delta, small_dx, exact);
        EXPECT_NEAR(small_dx, exact, 5.0e-4);

        const double large_rate{1000.0};
        // 速率量子是 1/65536、方向是 Q0.15，所以工位层重建出的速率略小于标量 10 m/s
        // （10 × 32767/32768）。期望值必须基于**重建后**的速率。
        TStepper probe{MakeMovingState(initial_speed), MakeTickConfig60(), PhysicsConfig{60U}};
        probe.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
        const double reconstructed_speed{Numeric::GetSpeed(probe.GetWorking())};

        TStepper large_stepper{MakeMovingState(initial_speed), MakeTickConfig60(), PhysicsConfig{60U}};
        large_stepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(large_rate), 0.0);
        const double expected_speed{reconstructed_speed / (1.0 + (large_rate * delta))};
        std::printf("TERM_DAMPING large k*dt=%.3f speed=%.9f expected=%.9f m/s\n",
                    large_rate * delta,
                    Numeric::GetSpeed(large_stepper.GetWorking()),
                    expected_speed);
        EXPECT_NEAR(Numeric::GetSpeed(large_stepper.GetWorking()), expected_speed, 1.0e-9);
        EXPECT_LE(std::fabs(Fixed::DequantizePosition(large_stepper.GetState().PositionX)), initial_speed * delta);

        TFixedStepper fixed_stepper{MakeMovingState(initial_speed), MakeTickConfig60(), PhysicsConfig{60U}};
        fixed_stepper.AdvancePhysicsStep(ImpulseVector{}, MakeDampingMedium(large_rate));
        EXPECT_LT(fixed_stepper.GetWorking().VelocityX,
                  static_cast<std::int64_t>(initial_speed * static_cast<double>(1LL << 24)));
        EXPECT_GT(fixed_stepper.GetWorking().VelocityX, 0);
    }

    // ④ 事件时刻：真实事件落在步内 τ ∈ [k·dt, (k+1)·dt)，因果约定（floor）把它放在 k·dt，
    //    因此误差上界是 **|Δv|·dt**（一整步），不是 |Δv|·dt/2——dt/2 只对"就近取整"成立，
    //    而就近取整会让事件早于发生时刻生效，破坏因果。这是整套格式里**唯一**仍与物理更新率
    //    有关的项，如实作为验收上界；要把它压到 ~0 需要步内事件切分（M0-B 的扫掠已对接触提供）。
    TEST(IntegratorTerms, EventTimingErrorIsBoundedByOneStep)
    {
        constexpr double delta_velocity{6.0};
        // 故意选一个**不落在任何一档步边界**的事件时刻，否则 0.5 s 在 40/60/90/120/240 Hz 下
        // 都恰好是整步倍数，误差恒为 0，等于没测到这个界。
        constexpr double event_time{0.51375};
        constexpr double horizon{10.0};

        for (const std::uint32_t hz : {40U, 60U, 90U, 120U, 240U})
        {
            const double delta{1.0 / static_cast<double>(hz)};
            const std::uint32_t steps{static_cast<std::uint32_t>(horizon * static_cast<double>(hz))};
            const std::uint32_t event_step{static_cast<std::uint32_t>(event_time * static_cast<double>(hz))};

            TStepper float_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            TFixedStepper fixed_stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                const ImpulseVector impulse{(step == event_step) ? (delta_velocity * Mass) : 0.0, 0.0, 0.0};
                float_stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 1.0e9);
                fixed_stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
            }

            const double analytic{delta_velocity * (horizon - event_time)};
            const double bound{(delta_velocity * delta) + (2.0 * Fixed::PositionQuantum)};
            const double float_actual{Fixed::DequantizePosition(float_stepper.GetState().PositionX)};
            const double fixed_actual{Fixed::DequantizePosition(fixed_stepper.GetState().PositionX)};
            std::printf("TERM_EVENT hz=%u float_err=%.6f fixed_err=%.6f bound=%.6f m\n",
                        static_cast<unsigned>(hz),
                        std::fabs(float_actual - analytic),
                        std::fabs(fixed_actual - analytic),
                        bound);
            EXPECT_LE(std::fabs(float_actual - analytic), bound);
            EXPECT_LE(std::fabs(fixed_actual - analytic), bound);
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
        const double delta_position{Fixed::DequantizePosition(result.State.PositionX)};
        std::printf("TERM_EFFECTIVE float=%.9f position=%.9f m\n", result.EffectiveVelocity.X * delta, delta_position);
        EXPECT_NEAR(result.EffectiveVelocity.X * delta, delta_position, 2.0 * Fixed::PositionQuantum);

        FixedStepInput fixed_input{};
        fixed_input.State = MakeRestState();
        fixed_input.Delta = input.Delta;
        fixed_input.Impulse = input.Impulse;
        fixed_input.Medium = input.Medium;
        const FixedStepResult fixed_result{FixedStep(fixed_input)};
        const double fixed_effective{static_cast<double>(fixed_result.EffectiveVelocity.X) /
                                     static_cast<double>(1LL << 24)};
        EXPECT_NEAR(fixed_effective, result.EffectiveVelocity.X, 2.0 / static_cast<double>(1LL << 24));
    }
}  // namespace Cbl::Kernel::Tests
