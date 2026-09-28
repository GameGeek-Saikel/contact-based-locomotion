// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickRateMatrixTest.cpp
 * @brief 提交率矩阵：提交率不改变轨迹、调用分组无关（规范 §5.2 D3）、
 *        以及每个物理步的能量账本不超过 P·dt。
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

        /** 本套件的脚本冲量：每 90 个物理步给一次 (20, 0, 4) N·s。 */
        constexpr std::uint64_t ScriptPeriod{90U};

        /** @return 该物理步的脚本冲量（只与物理步编号有关，与提交率无关）。 */
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep) noexcept
        {
            return MakeScriptImpulse(InPhysicsStep, ScriptPeriod, 20.0, 4.0);
        }

        /** @return 给定提交率下跑 10 秒物理的折叠哈希（每个物理步折叠一次）。 */
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick)
        {
            TStepper stepper{MakeRestState(), InTick, PhysicsConfig{PhysicsStepsPerSecond}};
            const std::uint64_t ticks{GetTickCountForSeconds(InTick.TicksPerSecond, Seconds)};
            return RunScheduledScript(
                stepper, ticks, MakeVacuumMedium(), 2000.0, [](std::uint64_t InStep) { return MakeImpulse(InStep); });
        }
    }  // namespace

    // 核心断言：同一总时长下，20/60/64/128 tps 得到相同的物理步序列与相同的折叠哈希。
    TEST(TickRateMatrix, SubmissionRateDoesNotChangeTrajectory)
    {
        const TickConfig submission_rates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        const std::uint64_t reference{RunTenSeconds(submission_rates[0])};
        for (const TickConfig& tick : submission_rates)
        {
            EXPECT_EQ(RunTenSeconds(tick), reference);
        }
    }

    // 规范 §5.2 D3：结果只由物理步序列决定。把同样的物理步拆成不规则「帧」推进，
    // 结果必须完全相同。
    TEST(TickRateMatrix, CallGroupingDoesNotAffectResults)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::uint32_t step_count{600U};
        const std::vector<std::uint32_t> groups{7U, 13U, 1U, 29U, 50U, 100U, 400U};

        TStepper single{MakeRestState(), config};
        for (std::uint32_t step = 0U; step < step_count; ++step)
        {
            single.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium(), 2000.0);
        }
        const std::uint64_t single_hash{single.GetStateHash()};

        TStepper grouped{MakeRestState(), config};
        std::uint32_t step{0U};
        for (const std::uint32_t group : groups)
        {
            for (std::uint32_t inner = 0U; inner < group; ++inner)
            {
                grouped.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium(), 2000.0);
                ++step;
            }
        }
        ASSERT_EQ(step, step_count);
        EXPECT_EQ(grouped.GetStateHash(), single_hash);
    }

    // 投影只允许消耗本物理步的功率预算；量化误差另给一个速率量子的余量。
    TEST(TickRateMatrix, EnergyLedgerNeverExceedsPerStepBudget)
    {
        constexpr double budget{1500.0};
        const TickConfig config{MakeTickConfig60()};
        const PhysicsConfig physics{PhysicsStepsPerSecond};
        const double delta{1.0 / static_cast<double>(PhysicsStepsPerSecond)};

        TStepper stepper{MakeRestState(), config, physics};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            const double speed_before{Math::DequantizeSpeed(stepper.GetState().Speed)};
            const double kinetic_before{0.5 * TestMassKilograms * speed_before * speed_before};
            stepper.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium(), budget);
            const double speed_after{Math::DequantizeSpeed(stepper.GetState().Speed)};
            const double kinetic_after{0.5 * TestMassKilograms * speed_after * speed_after};

            const double allowed{(budget * delta) + (TestMassKilograms * speed_after * Math::SpeedQuantum * 4.0)};
            EXPECT_LE(kinetic_after - kinetic_before, allowed);
        }
    }
}  // namespace Cbl::Tests
