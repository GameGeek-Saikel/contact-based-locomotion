// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TickClockTest.cpp
 * @brief 提交率配置与时钟测试：提交率不影响物理步数，物理步长恒定。
 */

#include <Cbl/Math/Quanta.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickClock.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Time::GetPhysicsDelta;
    using Time::GetTickDelta;
    using Time::IsValidPhysicsConfig;
    using Time::MakeTickConfig;
    using Time::MakeTickConfig128;
    using Time::MakeTickConfig20;
    using Time::MakeTickConfig60;
    using Time::MakeTickConfig64;
    using Time::PhysicsConfig;
    using Time::TickClock;
    using Time::TickConfig;
    using Time::TickDelta;

    TEST(TickConfig, PresetsMatchRequestedSubmissionRates)
    {
        EXPECT_EQ(MakeTickConfig20().TicksPerSecond, 20U);
        EXPECT_EQ(MakeTickConfig60().TicksPerSecond, 60U);
        EXPECT_EQ(MakeTickConfig64().TicksPerSecond, 64U);
        EXPECT_EQ(MakeTickConfig128().TicksPerSecond, 128U);
        EXPECT_TRUE(Time::IsValidTickConfig(MakeTickConfig20()));
        EXPECT_FALSE(Time::IsValidTickConfig(TickConfig{0U}));
    }

    TEST(TickConfig, PhysicsConfigValidation)
    {
        EXPECT_TRUE(IsValidPhysicsConfig(PhysicsConfig{60U}));
        EXPECT_TRUE(IsValidPhysicsConfig(PhysicsConfig{90U}));
        EXPECT_FALSE(IsValidPhysicsConfig(PhysicsConfig{0U}));
    }

    TEST(TickConfig, DeltasAreExactRationals)
    {
        const TickDelta submission{GetTickDelta(MakeTickConfig64())};
        EXPECT_EQ(submission.Numerator, 1U);
        EXPECT_EQ(submission.Denominator, 64U);

        const TickDelta physics_60{GetPhysicsDelta(PhysicsConfig{60U})};
        EXPECT_EQ(physics_60.Numerator, 1U);
        EXPECT_EQ(physics_60.Denominator, 60U);

        // 物理步长与提交率无关：90 Hz 的物理率永远是 1/90。
        const TickDelta physics_90{GetPhysicsDelta(PhysicsConfig{90U})};
        EXPECT_EQ(physics_90.Numerator, 1U);
        EXPECT_EQ(physics_90.Denominator, 90U);
    }

    // 核心断言：相同总时长下，无论提交率是多少，物理步数完全相同。
    TEST(TickClock, SubmissionRateDoesNotChangePhysicsStepCount)
    {
        const TickConfig submission_rates[]{
            MakeTickConfig20(), MakeTickConfig60(), MakeTickConfig64(), MakeTickConfig128()};

        for (const TickConfig& tick : submission_rates)
        {
            TickClock clock{tick, PhysicsConfig{60U}};
            const std::uint64_t ticks{static_cast<std::uint64_t>(tick.TicksPerSecond) * 10U};
            std::uint64_t advanced_steps{0U};
            for (std::uint64_t index = 0U; index < ticks; ++index)
            {
                advanced_steps += clock.Advance();
            }
            EXPECT_EQ(advanced_steps, 600U);
            EXPECT_EQ(clock.GetPhysicsStepCount(), 600U);
            EXPECT_EQ(clock.GetTickIndex(), ticks);
        }
    }

    TEST(TickClock, NinetyHertzPhysicsGivesNineHundredStepsPerTenSeconds)
    {
        TickClock clock{MakeTickConfig64(), PhysicsConfig{90U}};
        std::uint64_t advanced_steps{0U};
        for (std::uint64_t index = 0U; index < 640U; ++index)
        {
            advanced_steps += clock.Advance();
        }
        EXPECT_EQ(advanced_steps, 900U);
        EXPECT_EQ(clock.GetPhysicsStepCount(), 900U);
        EXPECT_EQ(clock.GetPhysicsDelta().Denominator, 90U);
    }

    TEST(TickClock, PhysicsDeltaIsConstantAcrossTicks)
    {
        TickClock clock{MakeTickConfig20(), PhysicsConfig{60U}};
        const TickDelta delta{clock.GetPhysicsDelta()};
        std::uint64_t advanced_steps{0U};
        for (std::uint64_t index = 0U; index < 200U; ++index)
        {
            EXPECT_EQ(clock.GetPhysicsStepsThisTick(), 3U);
            advanced_steps += clock.Advance();
        }
        EXPECT_EQ(advanced_steps, 600U);
        EXPECT_EQ(delta.Numerator, 1U);
        EXPECT_EQ(delta.Denominator, 60U);
    }

    // 重锁边界就是「物理步数是 RelockPeriodTicks 的整数倍」。用 20 tps × 60 Hz（每 tick 恒 3 步）
    // 把计数直接推到边界两侧，逐条断言；不用嵌套 while + 取模去搜索边界（那种写法既绕又只能用
    // 恒真的无符号比较收尾）。
    TEST(TickClock, RelockBoundaryFollowsPhysicsSteps)
    {
        constexpr std::uint32_t StepsPerTick{3U};
        static_assert((Math::RelockPeriodTicks % StepsPerTick) == 0U, "边界必须落在整 tick 上");

        TickClock clock{MakeTickConfig20(), PhysicsConfig{60U}};
        // 0 步是边界（0 是任意周期的整数倍）。
        EXPECT_TRUE(clock.IsRelockBoundary());

        const std::uint32_t boundary_ticks{Math::RelockPeriodTicks / StepsPerTick};
        // 边界前一个 tick：计数是 N − 3，不是 N 的整数倍。
        for (std::uint32_t tick = 0U; tick < (boundary_ticks - 1U); ++tick)
        {
            EXPECT_EQ(clock.Advance(), StepsPerTick);
        }
        EXPECT_EQ(clock.GetPhysicsStepCount(), Math::RelockPeriodTicks - StepsPerTick);
        EXPECT_FALSE(clock.IsRelockBoundary());

        // 再推一个 tick 正好落在边界上。
        EXPECT_EQ(clock.Advance(), StepsPerTick);
        EXPECT_EQ(clock.GetPhysicsStepCount(), Math::RelockPeriodTicks);
        EXPECT_TRUE(clock.IsRelockBoundary());

        // 越过边界：64 tps 对 60 Hz 时第 N 个 tick 的步数是 floor((N+1)·60/64) − floor(N·60/64)，
        // 因而是 0 / 1 交替。第 64 个 tick 累计正好 60 步（落在边界），第 65 个是 0 步（仍在边界），
        // 第 66 个才 +1 并离开边界。
        TickClock crossing{MakeTickConfig64(), PhysicsConfig{60U}};
        for (std::uint32_t tick = 0U; tick < 64U; ++tick)
        {
            (void)crossing.Advance();
        }
        EXPECT_EQ(crossing.GetPhysicsStepCount(), Math::RelockPeriodTicks);
        EXPECT_TRUE(crossing.IsRelockBoundary());
        EXPECT_EQ(crossing.Advance(), 0U);
        EXPECT_EQ(crossing.GetPhysicsStepCount(), Math::RelockPeriodTicks);
        EXPECT_TRUE(crossing.IsRelockBoundary());
        EXPECT_EQ(crossing.Advance(), 1U);
        EXPECT_EQ(crossing.GetPhysicsStepCount(), Math::RelockPeriodTicks + 1U);
        EXPECT_FALSE(crossing.IsRelockBoundary());
    }

    TEST(TickClock, ResetRestoresCounters)
    {
        TickClock clock{MakeTickConfig20(), PhysicsConfig{60U}};
        const std::uint32_t first_steps{clock.Advance()};
        const std::uint32_t second_steps{clock.Advance()};
        EXPECT_EQ(first_steps + second_steps, 6U);
        EXPECT_EQ(clock.GetTickIndex(), 2U);
        EXPECT_EQ(clock.GetPhysicsStepCount(), 6U);

        clock.Reset();
        EXPECT_EQ(clock.GetTickIndex(), 0U);
        EXPECT_EQ(clock.GetPhysicsStepCount(), 0U);

        clock.Reset(MakeTickConfig128(), PhysicsConfig{90U});
        EXPECT_EQ(clock.GetTickConfig().TicksPerSecond, 128U);
        EXPECT_EQ(clock.GetPhysicsConfig().StepsPerSecond, 90U);
    }

    TEST(TickConfig, CustomRateUsesSingleValue)
    {
        const TickConfig config{MakeTickConfig(30U)};
        EXPECT_EQ(config.TicksPerSecond, 30U);
        EXPECT_EQ(GetTickDelta(config).Denominator, 30U);
    }
}  // namespace Cbl::Tests
