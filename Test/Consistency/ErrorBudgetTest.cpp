// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ErrorBudgetTest.cpp
 * @brief 误差预算实测：量化误差、残差回灌、量子死区、随机游走公式与方向重建损失。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include <Cbl/Tests/DeterministicRng.h>
#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::VelocityVector;
    using Time::MakeTickConfig60;
    using Time::PhysicsConfig;
    using Time::TickConfig;

    namespace
    {
        constexpr double Gravity{TestGravity};
        constexpr std::uint32_t PhysicsStepsPerSecond{Time::DefaultPhysicsStepsPerSecond};
        constexpr double Delta{1.0 / static_cast<double>(PhysicsStepsPerSecond)};

        /** 清空残差，模拟「没有误差反馈」的朴素路径。 */
        void ClearResiduals(StepperType& InOutStepper) noexcept
        {
            Physics::WorkingState working{InOutStepper.GetWorking()};
            working.PositionResidualX = 0.0;
            working.PositionResidualY = 0.0;
            working.PositionResidualZ = 0.0;
            working.VelocityResidualX = 0.0;
            working.VelocityResidualY = 0.0;
            working.VelocityResidualZ = 0.0;
            InOutStepper.Restore(InOutStepper.GetState(), working, InOutStepper.GetPhysicsStep());
        }

    }  // namespace

    // 残差本身必须恒小于一个量子：这是「偏置不累积」的前提。
    TEST(ErrorBudget, ResidualsStayWithinOneQuantum)
    {
        StepperType stepper{MakeMovingState(6.0), MakeTickConfig60()};
        Physics::MediumResponse medium{};
        medium.Gravity = Gravity;

        double MaxPositionResidual{0.0};
        double MaxVelocityResidual{0.0};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            ImpulseVector impulse{};
            if ((step % 50U) == 0U)
            {
                impulse.X = 30.0;
                impulse.Z = 10.0;
            }
            stepper.AdvancePhysicsStep(impulse, medium, 2000.0);

            MaxPositionResidual = std::max(MaxPositionResidual, std::fabs(stepper.GetWorking().PositionResidualZ));
            MaxVelocityResidual = std::max(MaxVelocityResidual, std::fabs(stepper.GetWorking().VelocityResidualZ));
        }

        std::printf("RESIDUAL max_position=%.6e m max_velocity=%.6e m/s\n", MaxPositionResidual, MaxVelocityResidual);
        EXPECT_LE(MaxPositionResidual, Math::PositionQuantum);

        const double speed{Physics::GetSpeed(stepper.GetWorking())};
        const double VelocityBound{Math::QuantizationErrorBound(Math::SpeedQuantum) +
                                   (speed * 1.7320508 * Math::QuantizationErrorBound(Math::DirectionQuantum) * 1.1)};
        EXPECT_LE(MaxVelocityResidual, VelocityBound);
    }

    // 无重力、无冲量时：残差路径速度守恒；朴素路径因方向重建损失（|dir| = 32767/32768）
    // 每步掉一点速度，10 秒累计约 1.8%。
    TEST(ErrorBudget, ResidualFeedbackPreventsDirectionReconstructionLoss)
    {
        constexpr std::uint32_t steps{600U};
        constexpr double InitialSpeed{6.0};

        StepperType ResidualPath{MakeMovingState(InitialSpeed), MakeTickConfig60()};
        StepperType NaivePath{MakeMovingState(InitialSpeed), MakeTickConfig60()};

        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            ResidualPath.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            NaivePath.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            ClearResiduals(NaivePath);
        }

        const double ResidualSpeed{Physics::GetSpeed(ResidualPath.GetWorking())};
        const double NaiveSpeed{Physics::GetSpeed(NaivePath.GetWorking())};
        // 每次「由量化方向重建速度」都会掉 |dir| 那一份，朴素路径每物理步掉一次。
        const double ExpectedLoss{InitialSpeed * (1.0 - std::pow(32767.0 / 32768.0, static_cast<double>(steps)))};

        const double ResidualLoss{InitialSpeed - ResidualSpeed};
        const double NaiveLoss{InitialSpeed - NaiveSpeed};
        std::printf("DIRECTION_LOSS initial=%.4f residual_loss=%.6f naive_loss=%.6f (model=%.6f) m/s\n",
                    InitialSpeed,
                    ResidualLoss,
                    NaiveLoss,
                    ExpectedLoss);

        // 残差路径：只损失「一次重建」的量级（首次由速度标量重建方向时就发生），此后不再累积。
        EXPECT_LE(ResidualLoss, (InitialSpeed / 32768.0) * 1.01);
        // 朴素路径：损失与方向重建损失模型同量级（每物理步掉 |dir| 那一份）。
        EXPECT_GT(NaiveLoss, 0.5 * ExpectedLoss);
        EXPECT_LT(NaiveLoss, 2.0 * ExpectedLoss);
        EXPECT_GT(NaiveLoss, 50.0 * ResidualLoss);
    }

    // 量子死区：0.5 cm/s 远低于物理 60 Hz 的 1.46 cm/s 阈值。残差路径能推进，朴素路径完全不动。
    TEST(ErrorBudget, ResidualFeedbackRemovesDeadZone)
    {
        constexpr std::uint32_t ticks{120U};
        constexpr double TinySpeed{0.005};

        StepperType ResidualPath{MakeMovingState(TinySpeed), MakeTickConfig60()};
        StepperType NaivePath{MakeMovingState(TinySpeed), MakeTickConfig60()};

        for (std::uint32_t tick = 0U; tick < ticks; ++tick)
        {
            ResidualPath.AdvanceTick(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            NaivePath.AdvanceTick(ImpulseVector{}, MakeVacuumMedium(), 0.0);
            ClearResiduals(NaivePath);
        }

        const double ResidualPosition{Math::DequantizePosition(ResidualPath.GetState().PositionX)};
        const double NaivePosition{Math::DequantizePosition(NaivePath.GetState().PositionX)};
        const double expected{TinySpeed * static_cast<double>(ticks) * Delta};
        const double DeadZone{Math::DeadZoneSpeed(Math::PositionQuantum, PhysicsStepsPerSecond)};

        std::printf("DEAD_ZONE threshold=%.6f residual=%.6f naive=%.6f expected=%.6f m\n",
                    DeadZone,
                    ResidualPosition,
                    NaivePosition,
                    expected);

        EXPECT_GT(DeadZone, TinySpeed);
        EXPECT_NEAR(ResidualPosition, expected, 3.0 * Math::PositionQuantum);
        EXPECT_DOUBLE_EQ(NaivePosition, 0.0);
    }

    // 自由落体：梯形积分下恒定加速度解析精确，残余偏差只剩位置量化（≤ 半个位置量子）。
    TEST(ErrorBudget, FreeFallBiasIsOnlyQuantization)
    {
        constexpr double seconds{10.0};
        constexpr double analytic{0.5 * Gravity * seconds * seconds};
        const std::uint32_t rates[]{40U, 60U, 90U, 120U, 240U};

        for (const std::uint32_t hz : rates)
        {
            StepperType stepper{MakeRestState(), MakeTickConfig60(), PhysicsConfig{hz}};
            Physics::MediumResponse medium{};
            medium.Gravity = Gravity;
            const std::uint32_t steps{hz * 10U};
            for (std::uint32_t step = 0U; step < steps; ++step)
            {
                stepper.AdvancePhysicsStep(ImpulseVector{}, medium, 0.0);
            }

            const double ActualBias{std::fabs(Math::DequantizePosition(stepper.GetState().PositionZ)) - analytic};
            std::printf(
                "FREE_FALL hz=%u bias=%.6e m (%.3f quanta)\n", hz, ActualBias, ActualBias / Math::PositionQuantum);
            EXPECT_LE(std::fabs(ActualBias), Math::QuantizationErrorBound(Math::PositionQuantum));
        }
    }

    // 数值模型给出的 5.91e-5 约为该式的 0.548 倍，差异在此显式量化。
    TEST(ErrorBudget, MonteCarloRandomWalkMatchesFormula)
    {
        constexpr std::uint32_t ticks{600U};
        constexpr std::uint32_t trials{20000U};
        constexpr double quantum{Math::SpeedQuantum};

        TDeterministicRng rng{0x2468ACE0U};
        double sum{0.0};
        double SumSquares{0.0};
        for (std::uint32_t trial = 0U; trial < trials; ++trial)
        {
            double accumulated{0.0};
            for (std::uint32_t tick = 0U; tick < ticks; ++tick)
            {
                accumulated += (rng.NextUnit() - 0.5) * quantum;
            }
            sum += accumulated;
            SumSquares += accumulated * accumulated;
        }

        const double mean{sum / static_cast<double>(trials)};
        const double variance{(SumSquares / static_cast<double>(trials)) - (mean * mean)};
        const double MeasuredSigma{std::sqrt(variance)};
        const double FormulaSigma{Math::RandomWalkSigma(quantum, ticks)};
        const double SpecRatio{5.91e-5 / FormulaSigma};

        std::printf("RANDOM_WALK measured=%.6e formula=%.6e spectrum_spec_ratio=%.4f\n",
                    MeasuredSigma,
                    FormulaSigma,
                    SpecRatio);

        EXPECT_NEAR(MeasuredSigma, FormulaSigma, FormulaSigma * 0.02);
        EXPECT_NEAR(SpecRatio, 0.548, 0.01);
    }

    // 文档中的误差表：把关键数字固化为断言，防止数值路径悄悄漂移。
    TEST(ErrorBudget, DocumentedBoundsAreReproducible)
    {
        constexpr std::uint32_t ticks{600U};
        const double SpeedBias{Math::WorstCaseFullBias(Math::SpeedQuantum, ticks) * Delta};
        const double DirectionBias{6.0 * 1.7320508 * Math::QuantizationErrorBound(Math::DirectionQuantum) * 10.0};
        const double DeadZone{Math::DeadZoneSpeed(Math::PositionQuantum, PhysicsStepsPerSecond)};

        std::printf("BOUNDS SpeedBias=%.6f DirectionBias=%.6f DeadZone=%.6f\n", SpeedBias, DirectionBias, DeadZone);

        EXPECT_NEAR(SpeedBias, 1.526e-4, 1.0e-6);
        EXPECT_NEAR(DirectionBias, 1.585e-3, 1.0e-5);
        EXPECT_NEAR(DeadZone, 0.0146484375, 1.0e-12);
        EXPECT_NEAR(Math::QuantizationErrorBound(Math::PositionQuantum), 1.2207e-4, 1.0e-8);
    }
}  // namespace Cbl::Tests
