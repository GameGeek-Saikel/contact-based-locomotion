// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file IntegratorTest.cpp
 * @brief 单物理步求解的验收测试：浮点与定点两条工位路径用同一个模板体覆盖。
 *
 * 语义为**恒定物理率 + 梯形（velocity Verlet）位置积分**：
 *   - 物理步长恒为 1 / PhysicsStepsPerSecond，与提交率无关；
 *   - 恒定加速度下位置积分解析精确：10 秒自由落体 = ½·g·10² = 490.5 m；
 *   - 规范 §7.3 的 491.3175 m 是旧半隐式欧拉口径，已随本次改造作废；
 *   - 提交率只决定采样边界，不改变轨迹（专项测试断言）。
 *
 * 两条路径的差异只有三点，都在用例里显式写出而不是分两份文件：
 *   1. 定点路径没有能量预算参数（@ref AdvanceStepper 收敛该差异）；
 *   2. 定点残差以工位整数计、浮点残差以米计（容差按路径取，不用弱容差一起盖住）；
 *   3. 定点路径每个物理步对速度增量做一次整数舍入，位置偏差可达两个量子。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <Cbl/Tests/KernelAliases.h>
#include <Cbl/Tests/TestSimulation.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <type_traits>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::MediumResponse;
    using Physics::Step;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;
    using Time::GetPhysicsDelta;
    using Time::GetTickCountForSeconds;
    using Time::MakeTickConfig128;
    using Time::MakeTickConfig20;
    using Time::MakeTickConfig60;
    using Time::MakeTickConfig64;
    using Time::PhysicsConfig;
    using Time::TickConfig;

    namespace
    {
        /** 脚本驱动用的总时长，单位 s。 */
        constexpr double ScriptSeconds{10.0};

        /** 脚本冲量的周期：每 45 个物理步给一次 (18, 0, 6) N·s。 */
        constexpr std::uint64_t ScriptPeriod{45U};

        /** 定点残差的工位量子（1/2^12 个位置工位单位）。 */
        constexpr std::int64_t FixedPositionQuantumWork{1LL << 12};

        /** @return 在某物理率下按闭式调度跑 10 秒的折叠哈希（真空 + 给定功率预算）。 */
        template<typename TStepper>
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick, const PhysicsConfig& InPhysics)
        {
            TStepper stepper{MakeRestState(), InTick, InPhysics};
            const std::uint64_t ticks{GetTickCountForSeconds(InTick.TicksPerSecond, ScriptSeconds)};
            return RunScheduledScript(stepper,
                                      ticks,
                                      MakeVacuumMedium(),
                                      1500.0,
                                      [](std::uint64_t InStep)
                                      { return MakeScriptImpulse(InStep, ScriptPeriod, 18.0, 6.0); });
        }
    }  // namespace

    /** 积分器套件的测试夹具：只承载类型参数（两条路径共用同一模板体）。 */
    template<typename TStepper> class Integrator : public ::testing::Test
    {
    };

    using TIntegratorTypes = ::testing::Types<TStepper, TFixedStepper>;
    TYPED_TEST_SUITE(Integrator, TIntegratorTypes, TStepperTypeNames);

    // 恒定加速度下梯形积分解析精确：40/60/90/120/240 Hz 的 10 秒自由落体都是 490.5 m，
    // 且各更新率之间的位置差不超过该路径自身的舍入上限。
    TYPED_TEST(Integrator, FreeFallMatchesAnalyticSolutionAtEveryPhysicsRate)
    {
        constexpr double seconds{10.0};
        constexpr double analytic{0.5 * TestGravity * seconds * seconds};
        const std::uint32_t rates[]{40U, 60U, 90U, 120U, 240U};

        const double tolerance{std::is_same_v<TypeParam, TFixedStepper> ? 2.0 * Math::PositionQuantum
                                                                        : Math::PositionQuantum};

        double reference{0.0};
        double max_difference{0.0};
        bool first{true};
        for (const std::uint32_t hz : rates)
        {
            TypeParam stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            const MediumResponse medium{MakeGravityMedium(TestGravity)};
            const std::uint32_t steps{hz * 10U};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                AdvanceStepper(stepper, Physics::ImpulseVector{}, medium, 0.0);
            }

            const double actual{std::fabs(Math::DequantizePosition(stepper.GetState().PositionZ))};
            std::printf("PHYSICS_FREE_FALL hz=%u actual=%.6f analytic=%.6f m\n", hz, actual, analytic);
            EXPECT_NEAR(actual, analytic, tolerance);
            if (first)
            {
                reference = actual;
                first = false;
            }
            else
            {
                max_difference = std::max(max_difference, std::fabs(actual - reference));
            }
        }

        std::printf("PHYSICS_FREE_FALL max_difference=%.3e m (%.3f quanta)\n",
                    max_difference,
                    max_difference / Math::PositionQuantum);
        EXPECT_LE(max_difference, tolerance);
    }

    // 残差有界且不累积：浮点按米判「小于一个位置量子」，定点按工位整数判「小于一个工位量子」。
    TYPED_TEST(Integrator, ResidualsStayBounded)
    {
        TypeParam stepper{MakeMovingState(6.0), MakeTickConfig60()};
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        if constexpr (std::is_same_v<TypeParam, TFixedStepper>)
        {
            std::int64_t max_position_residual{0};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                AdvanceStepper(stepper, MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0), medium, 0.0);
                max_position_residual =
                    std::max(max_position_residual, std::abs(stepper.GetWorking().PositionResidualZ));
            }
            std::printf("FIXED_RESIDUAL position=%lld (quantum=%lld)\n",
                        static_cast<long long>(max_position_residual),
                        static_cast<long long>(FixedPositionQuantumWork));
            EXPECT_LE(max_position_residual, FixedPositionQuantumWork);
        }
        else
        {
            double max_position_residual{0.0};
            double max_velocity_residual{0.0};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                AdvanceStepper(stepper, MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0), medium, 1.0e9);
                max_position_residual =
                    std::max(max_position_residual, std::fabs(stepper.GetWorking().PositionResidualZ));
                max_velocity_residual =
                    std::max(max_velocity_residual, std::fabs(stepper.GetWorking().VelocityResidualZ));
            }

            const double speed{Physics::GetSpeed(stepper.GetWorking())};
            const double velocity_bound{
                Math::QuantizationErrorBound(Math::SpeedQuantum) +
                (speed * 1.7320508 * Math::QuantizationErrorBound(Math::DirectionQuantum) * 1.1)};
            std::printf(
                "PHYSICS_RESIDUAL position=%.3e velocity=%.3e m/s\n", max_position_residual, max_velocity_residual);
            EXPECT_LE(max_position_residual, Math::PositionQuantum);
            EXPECT_LE(max_velocity_residual, velocity_bound);
        }
    }

    // 量子死区：0.5 cm/s 远低于物理 60 Hz 的 1.46 cm/s 阈值。残差路径必须能推进。
    TYPED_TEST(Integrator, RemovesQuantizationDeadZone)
    {
        constexpr std::uint32_t steps{120U};
        constexpr double tiny_speed{0.005};

        TypeParam stepper{MakeMovingState(tiny_speed), MakeTickConfig60()};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            AdvanceStepper(stepper, Physics::ImpulseVector{}, MakeVacuumMedium(), 0.0);
        }

        const double expected{tiny_speed * static_cast<double>(steps) / 60.0};
        const double actual{Math::DequantizePosition(stepper.GetState().PositionX)};
        std::printf("PHYSICS_DEAD_ZONE actual=%.6f expected=%.6f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, 4.0 * Math::PositionQuantum);
    }

    // 非正质量：两条路径都必须原样返回入口状态（未被授权的通道不得凭空产生运动）。
    TYPED_TEST(Integrator, NonPositiveMassLeavesStateUnchanged)
    {
        CanonicalState zero_mass{MakeRestState()};
        zero_mass.MassGram = Math::MassScalar{};

        if constexpr (std::is_same_v<TypeParam, TFixedStepper>)
        {
            Physics::FixedStepInput input{};
            input.State = zero_mass;
            input.Medium = MakeGravityMedium(TestGravity);
            const Physics::FixedStepResult result{Physics::FixedStep(input)};
            EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(result.State.PositionZ),
                      cnl::to_rep<Math::PositionScalar>{}(zero_mass.PositionZ));
            EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(result.State.Speed),
                      cnl::to_rep<Math::SpeedScalar>{}(zero_mass.Speed));
        }
        else
        {
            StepInput input{};
            input.State = zero_mass;
            input.Medium = MakeGravityMedium(TestGravity);
            const StepResult result{Step(input)};
            EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(result.State.PositionZ),
                      cnl::to_rep<Math::PositionScalar>{}(zero_mass.PositionZ));
            EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(result.State.Speed),
                      cnl::to_rep<Math::SpeedScalar>{}(zero_mass.Speed));
        }
    }

    // 核心断言：提交率不改变轨迹。四档提交率、相同物理率、相同总时长 → 相同折叠哈希。
    TYPED_TEST(Integrator, SubmissionRateDoesNotChangeTrajectory)
    {
        const PhysicsConfig physics{60U};
        const TickConfig submission_rates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        const std::uint64_t reference{RunTenSeconds<TypeParam>(submission_rates[0U], physics)};
        for (const TickConfig& tick : submission_rates)
        {
            EXPECT_EQ(RunTenSeconds<TypeParam>(tick, physics), reference);
        }
    }

    // 逐位可复现：同输入、同脚本的两次运行给出同一状态哈希。
    TYPED_TEST(Integrator, IsBitExactAcrossRuns)
    {
        const TickConfig config{MakeTickConfig60()};
        TypeParam first{MakeRestState(), config};
        TypeParam second{MakeRestState(), config};
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            const Physics::ImpulseVector impulse{MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0)};
            AdvanceStepper(first, impulse, medium, 1.0e9);
            AdvanceStepper(second, impulse, medium, 1.0e9);
        }
        EXPECT_EQ(first.GetStateHash(), second.GetStateHash());
    }

    // Verlet：首步位移 p += (v_before + v_after)·dt/2 = −½·g·dt²（v_before = 0、v_after = −g·dt）。
    TEST(Integrator, PositionUsesUpdatedVelocity)
    {
        const double delta{1.0 / 60.0};

        StepInput input{};
        input.State = MakeRestState();
        input.Medium.Gravity = TestGravity;
        input.Delta = GetPhysicsDelta(PhysicsConfig{60U});
        const StepResult result{Step(input)};

        const double expected{-0.5 * TestGravity * delta * delta};
        const double actual{Math::DequantizePosition(result.State.PositionZ)};
        std::printf("PHYSICS_FIRST_STEP actual=%.9f expected=%.9f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, Math::PositionQuantum);
    }

    TEST(Integrator, DirectionStaysUnitLengthOverTime)
    {
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        TStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
        for (std::uint32_t index = 0U; index < 600U; ++index)
        {
            stepper.AdvancePhysicsStep(Physics::ImpulseVector{}, medium, 0.0);
        }

        const double length{std::sqrt(static_cast<double>(Physics::GetDirectionLengthSquared(stepper.GetState()))) /
                            Math::DirectionScale};
        EXPECT_NEAR(length, 1.0, 2.0 / Math::DirectionScale);
    }

    TEST(Integrator, ImplicitDampingCannotExceedInitialSpeed)
    {
        CanonicalStateSpec spec{};
        spec.Velocity = VelocityVector{10.0, 0.0, 0.0};
        spec.MassKilograms = TestMassKilograms;

        StepInput input{};
        input.State = Physics::MakeCanonicalState(spec);
        input.Medium.Gravity = 0.0;
        input.Medium.LinearDamping = 5.0;
        input.Delta = GetPhysicsDelta(PhysicsConfig{60U});

        const StepResult result{Step(input)};
        const double speed{Physics::GetSpeed(result.Working)};
        EXPECT_GT(speed, 0.0);
        EXPECT_LT(speed, 10.0);
        EXPECT_NEAR(speed, 10.0 / (1.0 + (5.0 / 60.0)), 1.0e-3);
    }

    // 同物理冲量、同物理步数下，定点与浮点两条路径的规范化位置差别只来自工位精度与舍入方式。
    TEST(Integrator, DivergenceFromFloatPathStaysBounded)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::uint32_t steps{1200U};

        TFixedStepper fixed_stepper{MakeRestState(), config};
        TStepper float_stepper{MakeRestState(), config};
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        // 两条路径的单位口径已统一（冲量：Δv = J/m，不乘 dt），因此这里给**同一份输入**。
        // 浮点路径的 Step 内含能量预算投影，给足预算使投影原样放行，物理输入才真正一致。
        constexpr double unrestricted_budget{1.0e9};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            const Physics::ImpulseVector impulse{MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0)};
            fixed_stepper.AdvancePhysicsStep(impulse, medium);
            float_stepper.AdvancePhysicsStep(impulse, medium, unrestricted_budget);
        }

        const double fixed_x{Math::DequantizePosition(fixed_stepper.GetState().PositionX)};
        const double float_x{Math::DequantizePosition(float_stepper.GetState().PositionX)};
        const double fixed_y{Math::DequantizePosition(fixed_stepper.GetState().PositionY)};
        const double float_y{Math::DequantizePosition(float_stepper.GetState().PositionY)};
        const double fixed_z{Math::DequantizePosition(fixed_stepper.GetState().PositionZ)};
        const double float_z{Math::DequantizePosition(float_stepper.GetState().PositionZ)};
        const double max_divergence{std::max(std::fabs(fixed_x - float_x),
                                             std::max(std::fabs(fixed_y - float_y), std::fabs(fixed_z - float_z)))};

        std::printf(
            "FIXED_DIVERGENCE max=%.9f m (%.3f quanta)\n", max_divergence, max_divergence / Math::PositionQuantum);
        // 两条路径的差别只来自工位精度与舍入方式；实测 20 秒后仍小于四个位置量子。
        EXPECT_LE(max_divergence, 4.0 * Math::PositionQuantum);
    }
}  // namespace Cbl::Tests
