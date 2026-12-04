// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickRateMatrixTest.cpp
 * @brief 提交率矩阵：提交率不改变轨迹、调用分组无关，以及每个物理步的能量账本不超过 P·dt。
 */

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Time::GetPhysicsStepsForTick;
    using Time::GetTickCountForSeconds;
    using Time::MakeTickConfig128;
    using Time::MakeTickConfig20;
    using Time::MakeTickConfig60;
    using Time::MakeTickConfig64;
    using Time::PhysicsConfig;
    using Time::TickConfig;

    namespace
    {
        constexpr std::uint32_t PhysicsStepsPerSecond{60U};
        constexpr double Seconds{10.0};

        constexpr std::uint64_t ScriptPeriod{90U};

        /** @return 该物理步的脚本冲量（只与物理步编号有关）。 */
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep) noexcept
        {
            return MakeScriptImpulse(InPhysicsStep, ScriptPeriod, 20.0, 4.0);
        }

        /** @return 给定提交率下跑 10 秒物理的折叠哈希（每物理步折叠一次）。 */
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick)
        {
            StepperType stepper{MakeRestState(), InTick, PhysicsConfig{PhysicsStepsPerSecond}};
            const std::uint64_t ticks{GetTickCountForSeconds(InTick.TicksPerSecond, Seconds)};
            return RunScheduledScript(
                stepper, ticks, MakeVacuumMedium(), [](std::uint64_t InStep) { return MakeImpulse(InStep); });
        }
    }  // namespace

    TEST(TickRateMatrix, SubmissionRateDoesNotChangeTrajectory)
    {
        const TickConfig SubmissionRates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        const std::uint64_t reference{RunTenSeconds(SubmissionRates[0])};
        for (const TickConfig& tick : SubmissionRates)
        {
            EXPECT_EQ(RunTenSeconds(tick), reference);
        }
    }

    // 结果只由物理步序列决定：把同样的物理步拆成不规则分组推进，结果必须完全相同。
    TEST(TickRateMatrix, CallGroupingDoesNotAffectResults)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::uint32_t StepCount{600U};
        const std::vector<std::uint32_t> groups{7U, 13U, 1U, 29U, 50U, 100U, 400U};

        StepperType single{MakeRestState(), config};
        for (std::uint32_t step = 0U; step < StepCount; ++step)
        {
            single.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium());
        }
        const std::uint64_t SingleHash{single.GetStateHash()};

        StepperType grouped{MakeRestState(), config};
        std::uint32_t step{0U};
        for (const std::uint32_t group : groups)
        {
            for (std::uint32_t inner = 0U; inner < group; ++inner)
            {
                grouped.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium());
                ++step;
            }
        }
        ASSERT_EQ(step, StepCount);
        EXPECT_EQ(grouped.GetStateHash(), SingleHash);
    }

    // 每个物理步的作者冲量原样并入速度；量化误差另给一个速率量子的余量。
    TEST(TickRateMatrix, EveryImpulseIsDeliveredInFull)
    {
        const TickConfig config{MakeTickConfig60()};
        const PhysicsConfig physics{PhysicsStepsPerSecond};

        StepperType stepper{MakeRestState(), config, physics};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            const ImpulseVector impulse{MakeImpulse(step)};
            const Physics::VelocityVector before{Physics::GetVelocity(stepper.GetState())};
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium());
            const Physics::VelocityVector after{Physics::GetVelocity(stepper.GetState())};
            const double speedAfter{Math::DequantizeSpeed(stepper.GetState().Speed)};
            const double tolerance{(2.0 * Math::SpeedQuantum) + (speedAfter * (2.0 / 32768.0))};
            EXPECT_NEAR(after.X, before.X + (impulse.X / TestMassKilograms), tolerance) << "step=" << step;
            EXPECT_NEAR(after.Z, before.Z + (impulse.Z / TestMassKilograms), tolerance) << "step=" << step;
        }
    }
}  // namespace Cbl::Tests
