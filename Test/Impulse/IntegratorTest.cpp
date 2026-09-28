// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file IntegratorTest.cpp
 * @brief 单物理步求解的验收测试：浮点与定点两条工位路径共用同一模板体。
 *
 * 定点路径无能量预算参数，残差以工位整数计，且每个物理步对速度增量做一次整数舍入，
 * 位置偏差可达两个量子；浮点残差以米计。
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
        template<typename StepperType>
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick, const PhysicsConfig& InPhysics)
        {
            StepperType stepper{MakeRestState(), InTick, InPhysics};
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
    template<typename StepperType> class Integrator : public ::testing::Test
    {
    };

    using IntegratorTypes = ::testing::Types<StepperType, TFixedStepper>;
    TYPED_TEST_SUITE(Integrator, IntegratorTypes, TStepperTypeNames);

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
        double MaxDifference{0.0};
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
                MaxDifference = std::max(MaxDifference, std::fabs(actual - reference));
            }
        }

        std::printf("PHYSICS_FREE_FALL max_difference=%.3e m (%.3f quanta)\n",
                    MaxDifference,
                    MaxDifference / Math::PositionQuantum);
        EXPECT_LE(MaxDifference, tolerance);
    }

    // 残差有界且不累积：浮点按米判「小于一个位置量子」，定点按工位整数判「小于一个工位量子」。
    TYPED_TEST(Integrator, ResidualsStayBounded)
    {
        TypeParam stepper{MakeMovingState(6.0), MakeTickConfig60()};
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        if constexpr (std::is_same_v<TypeParam, TFixedStepper>)
        {
            std::int64_t MaxPositionResidual{0};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                AdvanceStepper(stepper, MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0), medium, 0.0);
                MaxPositionResidual = std::max(MaxPositionResidual, std::abs(stepper.GetWorking().PositionResidualZ));
            }
            std::printf("FIXED_RESIDUAL position=%lld (quantum=%lld)\n",
                        static_cast<long long>(MaxPositionResidual),
                        static_cast<long long>(FixedPositionQuantumWork));
            EXPECT_LE(MaxPositionResidual, FixedPositionQuantumWork);
        }
        else
        {
            double MaxPositionResidual{0.0};
            double MaxVelocityResidual{0.0};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                AdvanceStepper(stepper, MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0), medium, 1.0e9);
                MaxPositionResidual = std::max(MaxPositionResidual, std::fabs(stepper.GetWorking().PositionResidualZ));
                MaxVelocityResidual = std::max(MaxVelocityResidual, std::fabs(stepper.GetWorking().VelocityResidualZ));
            }

            const double speed{Physics::GetSpeed(stepper.GetWorking())};
            const double VelocityBound{
                Math::QuantizationErrorBound(Math::SpeedQuantum) +
                (speed * 1.7320508 * Math::QuantizationErrorBound(Math::DirectionQuantum) * 1.1)};
            std::printf("PHYSICS_RESIDUAL position=%.3e velocity=%.3e m/s\n", MaxPositionResidual, MaxVelocityResidual);
            EXPECT_LE(MaxPositionResidual, Math::PositionQuantum);
            EXPECT_LE(MaxVelocityResidual, VelocityBound);
        }
    }

    // 量子死区：0.5 cm/s 远低于物理 60 Hz 的 1.46 cm/s 阈值。残差路径必须能推进。
    TYPED_TEST(Integrator, RemovesQuantizationDeadZone)
    {
        constexpr std::uint32_t steps{120U};
        constexpr double TinySpeed{0.005};

        TypeParam stepper{MakeMovingState(TinySpeed), MakeTickConfig60()};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            AdvanceStepper(stepper, Physics::ImpulseVector{}, MakeVacuumMedium(), 0.0);
        }

        const double expected{TinySpeed * static_cast<double>(steps) / 60.0};
        const double actual{Math::DequantizePosition(stepper.GetState().PositionX)};
        std::printf("PHYSICS_DEAD_ZONE actual=%.6f expected=%.6f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, 4.0 * Math::PositionQuantum);
    }

    // 非正质量：两条路径都必须原样返回入口状态（未被授权的通道不得凭空产生运动）。
    TYPED_TEST(Integrator, NonPositiveMassLeavesStateUnchanged)
    {
        CanonicalState ZeroMass{MakeRestState()};
        ZeroMass.MassGram = Math::MassScalar{};

        if constexpr (std::is_same_v<TypeParam, TFixedStepper>)
        {
            Physics::FixedStepInput input{};
            input.State = ZeroMass;
            input.Medium = MakeGravityMedium(TestGravity);
            const Physics::FixedStepResult result{Physics::FixedStep(input)};
            EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(result.State.PositionZ),
                      cnl::to_rep<Math::PositionScalar>{}(ZeroMass.PositionZ));
            EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(result.State.Speed),
                      cnl::to_rep<Math::SpeedScalar>{}(ZeroMass.Speed));
        }
        else
        {
            StepInput input{};
            input.State = ZeroMass;
            input.Medium = MakeGravityMedium(TestGravity);
            const StepResult result{Step(input)};
            EXPECT_EQ(cnl::to_rep<Math::PositionScalar>{}(result.State.PositionZ),
                      cnl::to_rep<Math::PositionScalar>{}(ZeroMass.PositionZ));
            EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(result.State.Speed),
                      cnl::to_rep<Math::SpeedScalar>{}(ZeroMass.Speed));
        }
    }

    // 提交率不改变轨迹：四档提交率、相同物理率、相同总时长给出同一折叠哈希。
    TYPED_TEST(Integrator, SubmissionRateDoesNotChangeTrajectory)
    {
        const PhysicsConfig physics{60U};
        const TickConfig SubmissionRates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        const std::uint64_t reference{RunTenSeconds<TypeParam>(SubmissionRates[0U], physics)};
        for (const TickConfig& tick : SubmissionRates)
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

        StepperType stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{60U}};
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

        TFixedStepper FixedStepper{MakeRestState(), config};
        StepperType FloatStepper{MakeRestState(), config};
        const MediumResponse medium{MakeGravityMedium(TestGravity)};

        // 两条路径的单位口径已统一（冲量：Δv = J/m，不乘 dt），因此这里给同一份输入。
        // 浮点路径的 Step 内含能量预算投影，给足预算使投影原样放行，物理输入才真正一致。
        constexpr double UnrestrictedBudget{1.0e9};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            const Physics::ImpulseVector impulse{MakeScriptImpulse(step, ScriptPeriod, 18.0, 6.0)};
            FixedStepper.AdvancePhysicsStep(impulse, medium);
            FloatStepper.AdvancePhysicsStep(impulse, medium, UnrestrictedBudget);
        }

        const double FixedX{Math::DequantizePosition(FixedStepper.GetState().PositionX)};
        const double FloatX{Math::DequantizePosition(FloatStepper.GetState().PositionX)};
        const double FixedY{Math::DequantizePosition(FixedStepper.GetState().PositionY)};
        const double FloatY{Math::DequantizePosition(FloatStepper.GetState().PositionY)};
        const double FixedZ{Math::DequantizePosition(FixedStepper.GetState().PositionZ)};
        const double FloatZ{Math::DequantizePosition(FloatStepper.GetState().PositionZ)};
        const double MaxDivergence{
            std::max(std::fabs(FixedX - FloatX), std::max(std::fabs(FixedY - FloatY), std::fabs(FixedZ - FloatZ)))};

        std::printf(
            "FIXED_DIVERGENCE max=%.9f m (%.3f quanta)\n", MaxDivergence, MaxDivergence / Math::PositionQuantum);
        // 两条路径的差别只来自工位精度与舍入方式；实测 20 秒后仍小于四个位置量子。
        EXPECT_LE(MaxDivergence, 4.0 * Math::PositionQuantum);
    }
}  // namespace Cbl::Tests
