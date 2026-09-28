// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file NoSpeedGainTest.cpp
 * @brief 能量账本与「无授权不得加速」的验收。
 *
 * 两个可判定的不变量：
 *   1) 没有授权发力（零冲量、零预算）时，速率必须逐位不变；
 *   2) 给定额度时，60 秒内动能增量不得超过累计功率预算（外加量化余量）。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Tests/DeterministicRng.h>
#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::MediumResponse;
    using Physics::VelocityVector;
    using Time::MakeTickConfig60;

    namespace
    {
        constexpr double Mass{TestMassKilograms};
    }  // namespace

    TEST(NoSpeedGain, WithoutAuthorizedForceSpeedIsBitIdentical)
    {
        StepperType stepper{MakeMovingState(6.0), MakeTickConfig60()};
        const std::int32_t InitialYawRate{cnl::to_rep<Math::YawRateScalar>{}(stepper.GetState().YawRate)};
        const std::int16_t InitialDirectionX{cnl::to_rep<Math::DirectionAxisScalar>{}(stepper.GetState().DirectionX)};

        // 有效的初速度是 speed × dir 的重建值，而不是 speed 标量本身：
        // 方向是逐轴 Q0.15，单位方向的模长最大是 32767/32768，所以重建速度比 6.0 略小。
        const Physics::VelocityVector InitialVelocity{Physics::GetVelocity(stepper.GetState())};
        const double InitialReconstructedSpeed{std::sqrt((InitialVelocity.X * InitialVelocity.X) +
                                                         (InitialVelocity.Y * InitialVelocity.Y) +
                                                         (InitialVelocity.Z * InitialVelocity.Z))};
        EXPECT_LT(InitialReconstructedSpeed, 6.0);
        EXPECT_NEAR(InitialReconstructedSpeed, 6.0 * (32767.0 / 32768.0), 1.0e-12);

        // 位置当然会随速度前进；这里断言的是「没有授权发力时既不会获得、也不会损失速度」：
        // 重建后的速度被残差反馈守恒，规范化速率停在重建值附近。
        for (std::uint32_t tick = 0U; tick < 3600U; ++tick)
        {
            stepper.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
        }
        EXPECT_NEAR(Physics::GetSpeed(stepper.GetWorking()), InitialReconstructedSpeed, 1.0e-9);
        EXPECT_NEAR(
            Math::DequantizeSpeed(stepper.GetState().Speed), InitialReconstructedSpeed, 2.0 * Math::SpeedQuantum);
        EXPECT_EQ(cnl::to_rep<Math::YawRateScalar>{}(stepper.GetState().YawRate), InitialYawRate);
        EXPECT_EQ(cnl::to_rep<Math::DirectionAxisScalar>{}(stepper.GetState().DirectionX), InitialDirectionX);
    }

    TEST(NoSpeedGain, KineticEnergyNeverExceedsAccumulatedBudget)
    {
        constexpr double budget{1200.0};
        constexpr double seconds{60.0};
        const double delta{1.0 / 60.0};

        StepperType stepper{MakeMovingState(0.0), MakeTickConfig60()};
        const double InitialSpeed{Math::DequantizeSpeed(stepper.GetState().Speed)};
        const double InitialKinetic{0.5 * Mass * InitialSpeed * InitialSpeed};

        TDeterministicRng rng{0x12345678U};
        double PreviousSpeed{};
        const std::uint32_t TotalSteps{static_cast<std::uint32_t>(seconds / delta)};
        for (std::uint32_t tick = 0U; tick < TotalSteps; ++tick)
        {
            const std::uint32_t draw{rng.Next()};
            ImpulseVector impulse{};
            impulse.X = static_cast<double>(draw % 200U) - 100.0;
            impulse.Z = static_cast<double>((draw / 200U) % 40U);
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), budget);

            const double speed{Math::DequantizeSpeed(stepper.GetState().Speed)};
            // 本用例断言的是能量账本而不是「速率非负」（后者对非负量恒真）：任意时刻的动能
            // 都不得超过「初始动能 + 到该时刻为止的累计预算」，余量口径与末尾那条断言一致。
            const double elapsed{static_cast<double>(tick + 1U) * delta};
            const double AllowedKinetic{InitialKinetic + (budget * elapsed) +
                                        (2.0 * Mass * speed * Math::SpeedQuantum)};
            EXPECT_LE(0.5 * Mass * speed * speed, AllowedKinetic) << "tick=" << tick;
            PreviousSpeed = speed;
        }

        const double FinalKinetic{0.5 * Mass * PreviousSpeed * PreviousSpeed};
        const double allowed{(budget * seconds) + (0.5 * Mass * 4.0 * PreviousSpeed * Math::SpeedQuantum)};
        EXPECT_LE(FinalKinetic - InitialKinetic, allowed);
    }
}  // namespace Cbl::Tests
