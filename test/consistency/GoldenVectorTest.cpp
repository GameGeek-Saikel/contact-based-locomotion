// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GoldenVectorTest.cpp
 * @brief 浮点路径黄金向量：物理步驱动剧本的折叠哈希回归锁。
 *
 * 剧本按**恒定物理率**推进：每个提交 tick 只决定要跑多少个物理步（闭式调度），
 * 哈希在每个物理步之后折叠一次。因此同一总时长下 20/60/64/128 tps 折叠出的哈希
 * **完全相同**——提交率不改变物理，这是本套件的核心断言。
 *
 * 这些常量是「同二进制、同平台可复现」的回归门禁：任何影响数值路径的改动都会让它
 * 失败，从而强制改动者确认是一次有意的数值变更。跨平台逐位一致性还需要定点工位层
 * 与 CI 三系统比对（见 docs/NumericAndConsistency.md 的现状说明）。
 */

#include <cbl/consistency/StateHash.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>

#include <support/TestSimulation.h>

namespace Cbl::Kernel::Tests
{
    using Impulse::ImpulseVector;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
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
        constexpr double GoldenSeconds{10.0};
        constexpr std::uint32_t GoldenPhysicsStepsPerSecond{60U};

        /** @return 固定剧本在第 physicsStep 个物理步的冲量（与提交率无关）。 */
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint64_t InPhysicsStep) noexcept
        {
            ImpulseVector impulse{};
            if ((InPhysicsStep % 45U) == 0U)
            {
                impulse.X = 18.0;
                impulse.Z = 6.0;
            }
            return impulse;
        }

        /** @return 固定剧本在给定提交率下的折叠哈希（按物理步折叠，故与提交率无关）。 */
        [[nodiscard]] std::uint64_t RunGoldenScript(const TickConfig& InConfig)
        {
            CanonicalStateSpec spec{};
            spec.PositionX = 12.5;
            spec.PositionY = -4.25;
            spec.PositionZ = 1.0;
            spec.Velocity = VelocityVector{2.0, 0.75, 0.0};
            spec.MassKilograms = 80.0;
            spec.YawRate = 0.5;

            TStepper stepper{State::MakeCanonicalState(spec), InConfig, PhysicsConfig{GoldenPhysicsStepsPerSecond}};
            const std::uint64_t ticks{GetTickCountForSeconds(InConfig.TicksPerSecond, GoldenSeconds)};
            std::uint64_t seed{0U};
            for (std::uint64_t tick = 0U; tick < ticks; ++tick)
            {
                const std::uint32_t steps{
                    GetPhysicsStepsForTick(GoldenPhysicsStepsPerSecond, InConfig.TicksPerSecond, tick)};
                for (std::uint32_t index = 0U; index < steps; ++index)
                {
                    stepper.AdvancePhysicsStep(MakeImpulse(stepper.GetPhysicsStep()), MakeVacuumMedium(), 1500.0);
                    seed = Consistency::HashState(stepper.GetState(), seed);
                }
            }
            return seed;
        }
    }  // namespace

    TEST(GoldenVector, ScriptedHashesAreStable)
    {
        struct Expectation
        {
            const char* Name;
            TickConfig Config;
            std::uint64_t Expected;
        };

        // 哈希按物理步折叠、冲量按物理步编号，因此四档提交率必须给出同一常量。
        const Expectation expectations[]{
            {"20tps", MakeTickConfig20(), 0x62BE2DC2B4AA4CA5ULL},
            {"60tps", MakeTickConfig60(), 0x62BE2DC2B4AA4CA5ULL},
            {"64tps", MakeTickConfig64(), 0x62BE2DC2B4AA4CA5ULL},
            {"128tps", MakeTickConfig128(), 0x62BE2DC2B4AA4CA5ULL},
        };

        std::uint64_t reference{0U};
        bool first{true};
        for (const Expectation& expectation : expectations)
        {
            const std::uint64_t actual{RunGoldenScript(expectation.Config)};
            RecordProperty(expectation.Name, static_cast<std::int64_t>(actual));
            std::printf("GOLDEN %s = 0x%016llX\n", expectation.Name, static_cast<unsigned long long>(actual));
            EXPECT_NE(actual, 0U);
            EXPECT_EQ(actual, expectation.Expected);
            if (first)
            {
                reference = actual;
                first = false;
            }
            else
            {
                // 提交率不改变轨迹：同总时长下四档提交率必须折叠出同一哈希。
                EXPECT_EQ(actual, reference);
            }
        }
    }
}  // namespace Cbl::Kernel::Tests
