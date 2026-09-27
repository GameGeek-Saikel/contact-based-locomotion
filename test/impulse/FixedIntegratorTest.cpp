// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedIntegratorTest.cpp
 * @brief 定点工位层的验收测试：解析解、残差有界、死区消除、与浮点路径偏差有界、逐位可复现。
 *
 * 与浮点路径同语义：恒定物理率 + 梯形（velocity Verlet）位置积分，恒定加速度下解析精确。
 * 定点路径的状态演算全程整数，因此同平台逐位可复现、跨平台逐位一致由构造保证。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/FixedIntegrator.h>
#include <cbl/impulse/Integrator.h>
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
    using Impulse::FixedStep;
    using Impulse::FixedStepInput;
    using Impulse::FixedStepResult;
    using Impulse::ImpulseVector;
    using State::CanonicalState;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
    using Time::MakeTickConfig60;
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
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep)
        {
            ImpulseVector impulse{};
            if ((InPhysicsStep % 45U) == 0U)
            {
                impulse.X = 18.0;
                impulse.Z = 6.0;
            }
            return impulse;
        }
    }  // namespace

    // 恒定加速度下梯形积分解析精确：40/60/90/120/240 Hz 的 10 秒自由落体都是 490.5 m，
    // 且各更新率之间的位置差不超过一个位置量子。
    TEST(FixedIntegrator, FreeFallMatchesAnalyticSolutionAtEveryPhysicsRate)
    {
        constexpr double seconds{10.0};
        constexpr double analytic{0.5 * Gravity * seconds * seconds};
        const std::uint32_t rates[]{40U, 60U, 90U, 120U, 240U};

        double reference{0.0};
        double max_difference{0.0};
        bool first{true};
        for (const std::uint32_t hz : rates)
        {
            TFixedStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            Impulse::MediumResponse medium{};
            medium.Gravity = Gravity;
            const std::uint32_t steps{hz * 10U};
            for (std::uint32_t index = 0U; index < steps; ++index)
            {
                stepper.AdvancePhysicsStep(ImpulseVector{}, medium);
            }

            const double actual{std::fabs(Fixed::DequantizePosition(stepper.GetState().PositionZ))};
            std::printf("FIXED_FREE_FALL hz=%u actual=%.6f analytic=%.6f m\n", hz, actual, analytic);
            // 定点路径每个物理步都对速度增量做一次整数舍入；更新率越高步数越多，累积
            // 到位置上的偏差可达约一个位置量子，因此解析解口径给两个量子的余量。
            EXPECT_NEAR(actual, analytic, 2.0 * Fixed::PositionQuantum);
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

        std::printf("FIXED_FREE_FALL max_difference=%.3e m (%.3f quanta)\n",
                    max_difference,
                    max_difference / Fixed::PositionQuantum);
        // 更新率不改变轨迹：差别只来自逐步整数舍入，不超过两个位置量子。
        EXPECT_LE(max_difference, 2.0 * Fixed::PositionQuantum);
    }

    TEST(FixedIntegrator, ResidualsStayWithinOneQuantum)
    {
        constexpr std::int64_t position_quantum_work{1LL << 12};
        TFixedStepper stepper{MakeMovingState(6.0), MakeTickConfig60()};
        Impulse::MediumResponse medium{};
        medium.Gravity = Gravity;

        std::int64_t max_position_residual{0};
        std::int64_t max_velocity_residual{0};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            stepper.AdvancePhysicsStep(MakeImpulse(step), medium);
            max_position_residual = std::max(max_position_residual, std::abs(stepper.GetWorking().PositionResidualZ));
            max_velocity_residual = std::max(max_velocity_residual, std::abs(stepper.GetWorking().VelocityResidualZ));
        }

        std::printf("FIXED_RESIDUAL position=%lld (quantum=%lld) velocity=%lld\n",
                    static_cast<long long>(max_position_residual),
                    static_cast<long long>(position_quantum_work),
                    static_cast<long long>(max_velocity_residual));
        EXPECT_LE(max_position_residual, position_quantum_work);
    }

    TEST(FixedIntegrator, RemovesQuantizationDeadZone)
    {
        constexpr std::uint32_t ticks{120U};
        constexpr double tiny_speed{0.005};

        TFixedStepper stepper{MakeMovingState(tiny_speed), MakeTickConfig60()};
        for (std::uint32_t tick = 0U; tick < ticks; ++tick)
        {
            stepper.AdvanceTick(ImpulseVector{}, MakeVacuumMedium());
        }

        const double expected{tiny_speed * static_cast<double>(ticks) / 60.0};
        const double actual{Fixed::DequantizePosition(stepper.GetState().PositionX)};
        std::printf("FIXED_DEAD_ZONE actual=%.6f expected=%.6f m\n", actual, expected);
        EXPECT_NEAR(actual, expected, 4.0 * Fixed::PositionQuantum);
    }

    // 同物理冲量、同物理步数下，定点与浮点两条路径的规范化位置差别只来自工位精度与舍入方式。
    TEST(FixedIntegrator, DivergenceFromFloatPathStaysBounded)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::uint32_t steps{1200U};

        TFixedStepper fixed_stepper{MakeRestState(), config};
        TStepper float_stepper{MakeRestState(), config};
        Impulse::MediumResponse medium{};
        medium.Gravity = Gravity;

        // 两条路径的单位口径已统一（冲量：Δv = J/m，不乘 dt），因此这里给**同一份输入**。
        // 浮点路径的 Step 内含能量预算投影，给足预算使投影原样放行，物理输入才真正一致。
        constexpr double unrestricted_budget{1.0e9};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            const ImpulseVector impulse{MakeImpulse(step)};
            fixed_stepper.AdvancePhysicsStep(impulse, medium);
            float_stepper.AdvancePhysicsStep(impulse, medium, unrestricted_budget);
        }

        const double fixed_x{Fixed::DequantizePosition(fixed_stepper.GetState().PositionX)};
        const double float_x{Fixed::DequantizePosition(float_stepper.GetState().PositionX)};
        const double fixed_y{Fixed::DequantizePosition(fixed_stepper.GetState().PositionY)};
        const double float_y{Fixed::DequantizePosition(float_stepper.GetState().PositionY)};
        const double fixed_z{Fixed::DequantizePosition(fixed_stepper.GetState().PositionZ)};
        const double float_z{Fixed::DequantizePosition(float_stepper.GetState().PositionZ)};
        const double max_divergence{std::max(std::fabs(fixed_x - float_x),
                                             std::max(std::fabs(fixed_y - float_y), std::fabs(fixed_z - float_z)))};

        std::printf(
            "FIXED_DIVERGENCE max=%.9f m (%.3f quanta)\n", max_divergence, max_divergence / Fixed::PositionQuantum);
        // 两条路径的差别只来自工位精度与舍入方式；实测 20 秒后仍小于一个位置量子。
        EXPECT_LE(max_divergence, 4.0 * Fixed::PositionQuantum);
    }

    TEST(FixedIntegrator, IsBitExactAcrossRuns)
    {
        const TickConfig config{MakeTickConfig60()};
        TFixedStepper first{MakeRestState(), config};
        TFixedStepper second{MakeRestState(), config};
        Impulse::MediumResponse medium{};
        medium.Gravity = Gravity;

        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            const ImpulseVector impulse{MakeImpulse(step)};
            first.AdvancePhysicsStep(impulse, medium);
            second.AdvancePhysicsStep(impulse, medium);
        }
        EXPECT_EQ(first.GetStateHash(), second.GetStateHash());
        EXPECT_EQ(first.GetWorking().VelocityX, second.GetWorking().VelocityX);
        EXPECT_EQ(first.GetWorking().VelocityZ, second.GetWorking().VelocityZ);
    }

    TEST(FixedIntegrator, NonPositiveMassLeavesStateUnchanged)
    {
        FixedStepInput input{};
        input.State = MakeRestState();
        input.State.MassGram = Numeric::MassScalar{};
        input.Medium.Gravity = Gravity;

        const FixedStepResult result{FixedStep(input)};
        EXPECT_EQ(cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionZ), 0);
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(result.State.Speed), 0);
    }
}  // namespace Cbl::Kernel::Tests
