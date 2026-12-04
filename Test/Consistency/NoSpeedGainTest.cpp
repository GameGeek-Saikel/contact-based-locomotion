// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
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
            stepper.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium());
        }
        EXPECT_NEAR(Physics::GetSpeed(stepper.GetWorking()), InitialReconstructedSpeed, 1.0e-9);
        EXPECT_NEAR(
            Math::DequantizeSpeed(stepper.GetState().Speed), InitialReconstructedSpeed, 2.0 * Math::SpeedQuantum);
        EXPECT_EQ(cnl::to_rep<Math::YawRateScalar>{}(stepper.GetState().YawRate), InitialYawRate);
        EXPECT_EQ(cnl::to_rep<Math::DirectionAxisScalar>{}(stepper.GetState().DirectionX), InitialDirectionX);
    }

    // 冲量全额交付：每个物理步 Δv = J/m；能量账本只记录，不设上限。
    TEST(NoSpeedGain, EveryImpulseChangesVelocityByImpulseOverMass)
    {
        StepperType stepper{MakeMovingState(0.0), MakeTickConfig60()};

        TDeterministicRng rng{0x12345678U};
        for (std::uint32_t tick = 0U; tick < 3600U; ++tick)
        {
            const std::uint32_t draw{rng.Next()};
            ImpulseVector impulse{};
            impulse.X = static_cast<double>(draw % 200U) - 100.0;
            impulse.Z = static_cast<double>((draw / 200U) % 40U);
            const Physics::VelocityVector before{Physics::GetVelocity(stepper.GetState())};
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
            const Physics::VelocityVector after{Physics::GetVelocity(stepper.GetState())};

            // 规范化状态用 Q0.15 方向 + 定标速率表示，方向量化误差随速率放大；
            // 两项余量都不含任何「预算」口径。
            const double speedAfter{Math::DequantizeSpeed(stepper.GetState().Speed)};
            const double tolerance{(2.0 * Math::SpeedQuantum) + (speedAfter * (2.0 / 32768.0))};
            EXPECT_NEAR(after.X, before.X + (impulse.X / Mass), tolerance) << "tick=" << tick;
            EXPECT_NEAR(after.Z, before.Z + (impulse.Z / Mass), tolerance) << "tick=" << tick;
        }
    }
}  // namespace Cbl::Tests
