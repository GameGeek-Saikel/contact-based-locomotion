// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ErrorBudgetTest.cpp
 * @brief 误差预算实测：量化误差、残差回灌、量子死区、随机游走公式与方向重建损失。
 *
 * 这些断言把 docs/NumericAndConsistency.md 的误差表变成可执行的验收项：
 *   - 有残差时位置误差有界（≤ 数个位置量子），无残差时出现系统偏差（方向重建损失累积）；
 *   - 残差回灌消灭量子死区；
 *   - 自由落体的积分器偏差 ≈ 0，只剩量化（梯形积分下恒定加速度解析精确）；
 *   - 随机游走标准差的实测值与教科书公式 q·√(N/12) 一致；
 *   - 规范 §7.2 的随机游走列与教科书公式的 0.548 倍差异被显式量化。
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
    using Impulse::ImpulseVector;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
    using Time::MakeTickConfig60;
    using Time::PhysicsConfig;
    using Time::TickConfig;

    namespace
    {
        constexpr double Mass{80.0};
        constexpr double Gravity{9.81};
        constexpr std::uint32_t PhysicsStepsPerSecond{Time::DefaultPhysicsStepsPerSecond};
        constexpr double Delta{1.0 / static_cast<double>(PhysicsStepsPerSecond)};

        /** @return 静止在原点、质量为 Mass 的状态。 */
        [[nodiscard]] State::CanonicalState MakeRestState()
        {
            CanonicalStateSpec spec{};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** @return 以给定速度沿 +X 起步的状态。 */
        [[nodiscard]] State::CanonicalState MakeMovingState(double InSpeed)
        {
            CanonicalStateSpec spec{};
            spec.Velocity = VelocityVector{InSpeed, 0.0, 0.0};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** 清空残差，模拟「没有误差反馈」的朴素路径。 */
        void ClearResiduals(TStepper& InOutStepper) noexcept
        {
            Numeric::WorkingState working{InOutStepper.GetWorking()};
            working.PositionResidualX = 0.0;
            working.PositionResidualY = 0.0;
            working.PositionResidualZ = 0.0;
            working.VelocityResidualX = 0.0;
            working.VelocityResidualY = 0.0;
            working.VelocityResidualZ = 0.0;
            InOutStepper.Restore(InOutStepper.GetState(), working, InOutStepper.GetPhysicsStep());
        }

        /** @return 可复现的线性同余随机数（固定种子，跨运行一致）。 */
        [[nodiscard]] std::uint32_t NextRandom(std::uint32_t& InOutState) noexcept
        {
            InOutState = (1664525U * InOutState) + 1013904223U;
            return InOutState;
        }

        /** @return [0, 1) 的均匀随机数。 */
        [[nodiscard]] double NextUnit(std::uint32_t& InOutState) noexcept
        {
            return static_cast<double>(NextRandom(InOutState) >> 8U) / 16777216.0;
        }
    }  // namespace

    // 残差本身必须恒小于一个量子：这是「偏置不累积」的前提。
    TEST(ErrorBudget, ResidualsStayWithinOneQuantum)
    {
        TStepper stepper{MakeMovingState(6.0), MakeTickConfig60()};
        Impulse::MediumResponse medium{};
        medium.Gravity = Gravity;

        double max_position_residual{0.0};
        double max_velocity_residual{0.0};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            ImpulseVector impulse{};
            if ((step % 50U) == 0U)
            {
                impulse.X = 30.0;
                impulse.Z = 10.0;
            }
            stepper.AdvancePhysicsStep(impulse, medium, 2000.0);

            max_position_residual = std::max(max_position_residual, std::fabs(stepper.GetWorking().PositionResidualZ));
            max_velocity_residual = std::max(max_velocity_residual, std::fabs(stepper.GetWorking().VelocityResidualZ));
        }

        std::printf(
            "RESIDUAL max_position=%.6e m max_velocity=%.6e m/s\n", max_position_residual, max_velocity_residual);
        EXPECT_LE(max_position_residual, Fixed::PositionQuantum);

        const double speed{Numeric::GetSpeed(stepper.GetWorking())};
        const double velocity_bound{Fixed::QuantizationErrorBound(Fixed::SpeedQuantum) +
                                    (speed * 1.7320508 * Fixed::QuantizationErrorBound(Fixed::DirectionQuantum) * 1.1)};
        EXPECT_LE(max_velocity_residual, velocity_bound);
    }

    // 无重力、无冲量时：残差路径速度守恒；朴素路径因方向重建损失（|dir| = 32767/32768）
    // 每步掉一点速度，10 秒累计约 1.8%。
    TEST(ErrorBudget, ResidualFeedbackPreventsDirectionReconstructionLoss)
    {
        constexpr std::uint32_t steps{600U};
        constexpr double initial_speed{6.0};

        TStepper residual_path{MakeMovingState(initial_speed), MakeTickConfig60()};
        TStepper naive_path{MakeMovingState(initial_speed), MakeTickConfig60()};

        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            residual_path.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            naive_path.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            ClearResiduals(naive_path);
        }

        const double residual_speed{Numeric::GetSpeed(residual_path.GetWorking())};
        const double naive_speed{Numeric::GetSpeed(naive_path.GetWorking())};
        // 每次「由量化方向重建速度」都会掉 |dir| 那一份，朴素路径每物理步掉一次。
        const double expected_loss{initial_speed * (1.0 - std::pow(32767.0 / 32768.0, static_cast<double>(steps)))};

        const double residual_loss{initial_speed - residual_speed};
        const double naive_loss{initial_speed - naive_speed};
        std::printf("DIRECTION_LOSS initial=%.4f residual_loss=%.6f naive_loss=%.6f (model=%.6f) m/s\n",
                    initial_speed,
                    residual_loss,
                    naive_loss,
                    expected_loss);

        // 残差路径：只损失「一次重建」的量级（首次由速度标量重建方向时就发生），此后不再累积。
        EXPECT_LE(residual_loss, (initial_speed / 32768.0) * 1.01);
        // 朴素路径：损失与方向重建损失模型同量级（每物理步掉 |dir| 那一份）。
        EXPECT_GT(naive_loss, 0.5 * expected_loss);
        EXPECT_LT(naive_loss, 2.0 * expected_loss);
        EXPECT_GT(naive_loss, 50.0 * residual_loss);
    }

    // 量子死区：0.5 cm/s 远低于物理 60 Hz 的 1.46 cm/s 阈值。残差路径能推进，朴素路径完全不动。
    TEST(ErrorBudget, ResidualFeedbackRemovesDeadZone)
    {
        constexpr std::uint32_t ticks{120U};
        constexpr double tiny_speed{0.005};

        TStepper residual_path{MakeMovingState(tiny_speed), MakeTickConfig60()};
        TStepper naive_path{MakeMovingState(tiny_speed), MakeTickConfig60()};

        for (std::uint32_t tick = 0U; tick < ticks; ++tick)
        {
            residual_path.AdvanceTick(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            naive_path.AdvanceTick(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            ClearResiduals(naive_path);
        }

        const double residual_position{Fixed::DequantizePosition(residual_path.GetState().PositionX)};
        const double naive_position{Fixed::DequantizePosition(naive_path.GetState().PositionX)};
        const double expected{tiny_speed * static_cast<double>(ticks) * Delta};
        const double dead_zone{Fixed::DeadZoneSpeed(Fixed::PositionQuantum, PhysicsStepsPerSecond)};

        std::printf("DEAD_ZONE threshold=%.6f residual=%.6f naive=%.6f expected=%.6f m\n",
                    dead_zone,
                    residual_position,
                    naive_position,
                    expected);

        EXPECT_GT(dead_zone, tiny_speed);
        EXPECT_NEAR(residual_position, expected, 3.0 * Fixed::PositionQuantum);
        EXPECT_DOUBLE_EQ(naive_position, 0.0);
    }

    // 自由落体：梯形积分下恒定加速度解析精确，残余偏差只剩位置量化（≤ 半个位置量子）。
    // 旧口径的「偏差 = g·T·dt/2」属于半隐式欧拉，已随本次改造作废。
    TEST(ErrorBudget, FreeFallBiasIsOnlyQuantization)
    {
        constexpr double seconds{10.0};
        constexpr double analytic{0.5 * Gravity * seconds * seconds};
        const std::uint32_t rates[]{40U, 60U, 90U, 120U, 240U};

        for (const std::uint32_t hz : rates)
        {
            TStepper stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            Impulse::MediumResponse medium{};
            medium.Gravity = Gravity;
            const std::uint32_t steps{hz * 10U};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                stepper.AdvancePhysicsStep(ImpulseVector{}, medium, 0.0);
            }

            const double actual_bias{std::fabs(Fixed::DequantizePosition(stepper.GetState().PositionZ)) - analytic};
            std::printf(
                "FREE_FALL hz=%u bias=%.6e m (%.3f quanta)\n", hz, actual_bias, actual_bias / Fixed::PositionQuantum);
            EXPECT_LE(std::fabs(actual_bias), Fixed::QuantizationErrorBound(Fixed::PositionQuantum));
        }
    }

    // 蒙特卡洛：N 个独立均匀舍入误差的累积标准差应等于 q·√(N/12)。
    // 规范 §7.2 的「无偏随机游走」列约为该式的 0.548 倍，差异在此显式量化。
    TEST(ErrorBudget, MonteCarloRandomWalkMatchesFormula)
    {
        constexpr std::uint32_t ticks{600U};
        constexpr std::uint32_t trials{20000U};
        constexpr double quantum{Fixed::SpeedQuantum};

        std::uint32_t random_state{0x2468ACE0U};
        double sum{0.0};
        double sum_squares{0.0};
        for (std::uint32_t trial = 0U; trial < trials; ++trial)
        {
            double accumulated{0.0};
            for (std::uint32_t tick = 0U; tick < ticks; ++tick)
            {
                accumulated += (NextUnit(random_state) - 0.5) * quantum;
            }
            sum += accumulated;
            sum_squares += accumulated * accumulated;
        }

        const double mean{sum / static_cast<double>(trials)};
        const double variance{(sum_squares / static_cast<double>(trials)) - (mean * mean)};
        const double measured_sigma{std::sqrt(variance)};
        const double formula_sigma{Fixed::RandomWalkSigma(quantum, ticks)};
        const double spec_ratio{5.91e-5 / formula_sigma};

        std::printf("RANDOM_WALK measured=%.6e formula=%.6e spectrum_spec_ratio=%.4f\n",
                    measured_sigma,
                    formula_sigma,
                    spec_ratio);

        EXPECT_NEAR(measured_sigma, formula_sigma, formula_sigma * 0.02);
        // 规范 §7.2 的列与教科书公式的比例关系：约 0.548。
        EXPECT_NEAR(spec_ratio, 0.548, 0.01);
    }

    // 文档中的误差表：把关键数字固化为断言，防止数值路径悄悄漂移。
    TEST(ErrorBudget, DocumentedBoundsAreReproducible)
    {
        constexpr std::uint32_t ticks{600U};
        const double speed_bias{Fixed::WorstCaseFullBias(Fixed::SpeedQuantum, ticks) * Delta};
        const double direction_bias{6.0 * 1.7320508 * Fixed::QuantizationErrorBound(Fixed::DirectionQuantum) * 10.0};
        const double dead_zone{Fixed::DeadZoneSpeed(Fixed::PositionQuantum, PhysicsStepsPerSecond)};

        std::printf(
            "BOUNDS speed_bias=%.6f direction_bias=%.6f dead_zone=%.6f\n", speed_bias, direction_bias, dead_zone);

        EXPECT_NEAR(speed_bias, 1.526e-4, 1.0e-6);
        EXPECT_NEAR(direction_bias, 1.585e-3, 1.0e-5);
        EXPECT_NEAR(dead_zone, 0.0146484375, 1.0e-12);
        EXPECT_NEAR(Fixed::QuantizationErrorBound(Fixed::PositionQuantum), 1.2207e-4, 1.0e-8);
    }
}  // namespace Cbl::Kernel::Tests
