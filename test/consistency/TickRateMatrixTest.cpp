// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickRateMatrixTest.cpp
 * @brief 提交率矩阵：提交率不改变轨迹、调用分组无关（规范 §5.2 D3）、
 *        以及每个物理步的能量账本不超过 P·dt。
 */

#include <cbl/consistency/StateHash.h>
#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <support/TestSimulation.h>

namespace Cbl::Kernel::Tests
{
    using Impulse::ImpulseVector;
    using State::CanonicalStateSpec;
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
        constexpr double Mass{80.0};
        constexpr double Gravity{9.81};
        constexpr std::uint32_t PhysicsStepsPerSecond{60U};
        constexpr double Seconds{10.0};

        /** @return 与分组顺序无关的脚本冲量（只与物理步有关）。 */
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep)
        {
            ImpulseVector impulse{};
            if ((InPhysicsStep % 90U) == 0U)
            {
                impulse.X = 20.0;
                impulse.Z = 4.0;
            }
            return impulse;
        }

        /** @return 静止起步的状态。 */
        [[nodiscard]] State::CanonicalState MakeRestState()
        {
            CanonicalStateSpec spec{};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** @return 给定提交率下跑 10 秒物理的折叠哈希（每个物理步折叠一次）。 */
        [[nodiscard]] std::uint64_t RunTenSeconds(const TickConfig& InTick)
        {
            const PhysicsConfig physics{PhysicsStepsPerSecond};
            TStepper stepper{MakeRestState(), InTick, physics};
            const std::uint64_t ticks{GetTickCountForSeconds(InTick.TicksPerSecond, Seconds)};
            std::uint64_t seed{0U};
            for (std::uint64_t tick = 0U; tick < ticks; ++tick)
            {
                const std::uint32_t steps{GetPhysicsStepsForTick(PhysicsStepsPerSecond, InTick.TicksPerSecond, tick)};
                for (std::uint32_t index = 0U; index < steps; ++index)
                {
                    stepper.AdvancePhysicsStep(MakeImpulse(stepper.GetPhysicsStep()), MakeVacuumMedium(), 2000.0);
                    seed = Consistency::HashState(stepper.GetState(), seed);
                }
            }
            return seed;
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
            const double speed_before{Fixed::DequantizeSpeed(stepper.GetState().Speed)};
            const double kinetic_before{0.5 * Mass * speed_before * speed_before};
            stepper.AdvancePhysicsStep(MakeImpulse(step), MakeVacuumMedium(), budget);
            const double speed_after{Fixed::DequantizeSpeed(stepper.GetState().Speed)};
            const double kinetic_after{0.5 * Mass * speed_after * speed_after};

            const double allowed{(budget * delta) + (Mass * speed_after * Fixed::SpeedQuantum * 4.0)};
            EXPECT_LE(kinetic_after - kinetic_before, allowed);
        }
    }
}  // namespace Cbl::Kernel::Tests
