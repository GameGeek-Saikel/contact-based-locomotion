// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file IntegratorTest.cpp
 * @brief 单物理步求解的验收测试（浮点工位层）。
 *
 * 语义为**恒定物理率 + 梯形（velocity Verlet）位置积分**：
 *   - 物理步长恒为 1 / PhysicsStepsPerSecond，与提交率无关；
 *   - 恒定加速度下位置积分解析精确：10 秒自由落体 = ½·g·10² = 490.5 m；
 *   - 规范 §7.3 的 491.3175 m 是旧半隐式欧拉口径，已随本次改造作废；
 *   - 提交率只决定采样边界，不改变轨迹（专项测试断言）。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/numeric/WorkingState.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include <support/TestSimulation.h>

namespace Cbl::Kernel::Tests
{
    using Impulse::MediumResponse;
    using Impulse::Step;
    using Impulse::StepInput;
    using Impulse::StepResult;
    using State::CanonicalState;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
    using Time::GetPhysicsDelta;
    using Time::GetPhysicsStepsForTick;
    using Time::MakeTickConfig128;
    using Time::MakeTickConfig20;
    using Time::MakeTickConfig60;
    using Time::MakeTickConfig64;
    using Time::PhysicsConfig;
    using Time::TickConfig;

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

        /** @return 第 physicsStep 个物理步的脚本冲量（只与物理步有关，与提交率无关）。 */
        [[nodiscard]] Impulse::ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep)
        {
            Impulse::ImpulseVector impulse{};
            if ((InPhysicsStep % 45U) == 0U)
            {
                impulse.X = 18.0;
                impulse.Z = 6.0;
            }
            return impulse;
        }

        /** @return 按提交率跑 10 秒物理的折叠哈希（每个物理步折叠一次）。 */
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick, const PhysicsConfig& InPhysics)
        {
            MediumResponse medium{};
            medium.Gravity = Gravity;

            TStepper stepper{MakeRestState(), InTick, InPhysics};
            const std::uint64_t ticks{static_cast<std::uint64_t>(InTick.TicksPerSecond) * 10U};
            std::uint64_t seed{0U};
            for (std::uint64_t tick = 0U; tick < ticks; ++tick)
            {
                const std::uint32_t steps{
                    GetPhysicsStepsForTick(InPhysics.StepsPerSecond, InTick.TicksPerSecond, tick)};
                for (std::uint32_t index = 0U; index < steps; ++index)
                {
                    stepper.AdvancePhysicsStep(MakeImpulse(stepper.GetPhysicsStep()), medium, 1.0e9);
                    seed = Consistency::HashState(stepper.GetState(), seed);
                }
            }
            return seed;
        }
    }  // namespace

    // 恒定 60 Hz 物理率下，10 秒自由落体应为解析解 ½·g·10² = 490.5 m。
    TEST(Integrator, FreeFallMatchesAnalyticSolution)
    {
        constexpr std::uint32_t steps{600U};
        constexpr double seconds{10.0};
        constexpr double analytic{0.5 * Gravity * seconds * seconds};
        const double delta{1.0 / 60.0};

        TStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        MediumResponse medium{};
        medium.Gravity = Gravity;
        for (std::uint32_t index = 0U; index < steps; ++index)
        {
            stepper.AdvancePhysicsStep(Impulse::ImpulseVector{}, medium, 0.0);
        }

        const double elapsed{static_cast<double>(steps) * delta};
        const double actual{std::fabs(Fixed::DequantizePosition(stepper.GetState().PositionZ))};
        std::printf("PHYSICS_FREE_FALL hz=60 actual=%.6f analytic=%.6f m\n", actual, analytic);
        EXPECT_DOUBLE_EQ(elapsed, seconds);
        EXPECT_NEAR(actual, 490.5, Fixed::PositionQuantum);
        EXPECT_NEAR(actual, analytic, Fixed::PositionQuantum);
    }

    // 更新率不改变轨迹：同一个 10 秒自由落体脚本在 40/60/90/120/240 Hz 下最终位置差 ≤ 1 个位置量子。
    TEST(Integrator, PhysicsRateDoesNotChangeTrajectory)
    {
        const std::uint32_t rates[]{40U, 60U, 90U, 120U, 240U};
        double reference{0.0};
        double max_difference{0.0};
        bool first{true};

        for (const std::uint32_t hz : rates)
        {
            TStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            MediumResponse medium{};
            medium.Gravity = Gravity;
            const std::uint32_t steps{hz * 10U};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                stepper.AdvancePhysicsStep(Impulse::ImpulseVector{}, medium, 0.0);
            }

            const double position{std::fabs(Fixed::DequantizePosition(stepper.GetState().PositionZ))};
            std::printf("PHYSICS_RATE hz=%u position=%.9f m\n", hz, position);
            if (first)
            {
                reference = position;
                first = false;
            }
            else
            {
                max_difference = std::max(max_difference, std::fabs(position - reference));
            }
        }

        std::printf("PHYSICS_RATE max_difference=%.3e m (%.3f quanta)\n",
                    max_difference,
                    max_difference / Fixed::PositionQuantum);
        EXPECT_LE(max_difference, Fixed::PositionQuantum);

        // 说明（docs/NumericAndConsistency.md §7.1）：纯重力轨迹在梯形积分下解析精确，即使
        // 低于 40 Hz 也不产生更新率偏差；「低于 ~40 Hz 才明显偏离」指的是离散冲量与接触/门控
        // 开始主导误差的场合，因此建议物理率下限 40 Hz、默认 60 Hz。
    }

    // 核心断言：提交率不改变轨迹。四档提交率、相同物理率、相同总时长 → 相同折叠哈希。
    TEST(Integrator, SubmissionRateDoesNotChangeTrajectory)
    {
        const PhysicsConfig physics{60U};
        const TickConfig submission_rates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        const std::uint64_t reference{RunTenSeconds(submission_rates[0], physics)};
        for (const TickConfig& tick : submission_rates)
        {
            EXPECT_EQ(RunTenSeconds(tick, physics), reference);
        }
    }

    // Verlet：首步位移 p += (v_before + v_after)·dt/2 = −½·g·dt²（v_before = 0、v_after = −g·dt）。
    TEST(Integrator, PositionUsesUpdatedVelocity)
    {
        const double delta{1.0 / 60.0};

        StepInput input{};
        input.State = MakeRestState();
        input.Medium.Gravity = Gravity;
        input.Delta = GetPhysicsDelta(PhysicsConfig{60U});
        const StepResult result{Step(input)};

        const double expected{-0.5 * Gravity * delta * delta};
        const double actual{Fixed::DequantizePosition(result.State.PositionZ)};
        std::printf("PHYSICS_FIRST_STEP actual=%.9f expected=%.9f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, Fixed::PositionQuantum);
    }

    TEST(Integrator, ResidualsStayBoundedAndDoNotAccumulate)
    {
        MediumResponse medium{};
        medium.Gravity = Gravity;

        TStepper stepper{MakeMovingState(6.0), MakeTickConfig60(), PhysicsConfig{60U}};
        for (std::uint32_t index = 0U; index < 600U; ++index)
        {
            stepper.AdvancePhysicsStep(MakeImpulse(index), medium, 1.0e9);
        }

        const double residual{std::fabs(stepper.GetWorking().PositionResidualZ)};
        const double speed{Numeric::GetSpeed(stepper.GetWorking())};
        const double velocity_bound{Fixed::QuantizationErrorBound(Fixed::SpeedQuantum) +
                                    (speed * 1.7320508 * Fixed::QuantizationErrorBound(Fixed::DirectionQuantum) * 1.1)};
        std::printf("PHYSICS_RESIDUAL position=%.3e velocity=%.3e m/s\n",
                    residual,
                    std::fabs(stepper.GetWorking().VelocityResidualZ));
        EXPECT_LE(residual, Fixed::PositionQuantum);
        EXPECT_LE(std::fabs(stepper.GetWorking().VelocityResidualZ), velocity_bound);
    }

    TEST(Integrator, ResidualFeedbackRemovesQuantizationDeadZone)
    {
        constexpr std::uint32_t steps{120U};
        constexpr double tiny_speed{0.005};

        TStepper stepper{MakeMovingState(tiny_speed), MakeTickConfig60(), PhysicsConfig{60U}};
        for (std::uint32_t index = 0U; index < steps; ++index)
        {
            stepper.AdvancePhysicsStep(Impulse::ImpulseVector{}, MakeVacuumMedium(), 0.0);
        }

        const double expected{tiny_speed * static_cast<double>(steps) / 60.0};
        const double actual{Fixed::DequantizePosition(stepper.GetState().PositionX)};
        std::printf("PHYSICS_DEAD_ZONE actual=%.6f expected=%.6f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, 4.0 * Fixed::PositionQuantum);
    }

    TEST(Integrator, DirectionStaysUnitLengthOverTime)
    {
        MediumResponse medium{};
        medium.Gravity = Gravity;

        TStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        for (std::uint32_t index = 0U; index < 600U; ++index)
        {
            stepper.AdvancePhysicsStep(Impulse::ImpulseVector{}, medium, 0.0);
        }

        const double length{std::sqrt(static_cast<double>(State::GetDirectionLengthSquared(stepper.GetState()))) /
                            Fixed::DirectionScale};
        EXPECT_NEAR(length, 1.0, 2.0 / Fixed::DirectionScale);
    }

    TEST(Integrator, NonPositiveMassLeavesStateUnchanged)
    {
        StepInput input{};
        input.State = MakeRestState();
        input.State.MassGram = Numeric::MassScalar{};
        input.Medium.Gravity = Gravity;

        const StepResult result{Step(input)};
        EXPECT_EQ(cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionZ),
                  cnl::to_rep<Numeric::PositionScalar>{}(input.State.PositionZ));
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(result.State.Speed),
                  cnl::to_rep<Numeric::SpeedScalar>{}(input.State.Speed));
    }

    TEST(Integrator, ImplicitDampingCannotExceedInitialSpeed)
    {
        CanonicalStateSpec spec{};
        spec.Velocity = VelocityVector{10.0, 0.0, 0.0};
        spec.MassKilograms = Mass;

        StepInput input{};
        input.State = State::MakeCanonicalState(spec);
        input.Medium.Gravity = 0.0;
        input.Medium.LinearDamping = 5.0;
        input.Delta = GetPhysicsDelta(PhysicsConfig{60U});

        const StepResult result{Step(input)};
        const double speed{Numeric::GetSpeed(result.Working)};
        EXPECT_GT(speed, 0.0);
        EXPECT_LT(speed, 10.0);
        EXPECT_NEAR(speed, 10.0 / (1.0 + (5.0 / 60.0)), 1.0e-3);
    }
}  // namespace Cbl::Kernel::Tests
