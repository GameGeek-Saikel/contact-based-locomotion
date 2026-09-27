// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StepScheduleTest.cpp
 * @brief 恒定物理率的闭式调度验收：不漂移、不依赖调用时机、不受提交率影响。
 */

#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>

namespace Cbl::Kernel::Tests
{
    using Time::GetPhysicsStepsForTick;
    using Time::GetTickCountForSeconds;
    using Time::GetTotalPhysicsSteps;

    namespace
    {
        constexpr std::uint32_t Physics60{60U};
        constexpr std::uint32_t Physics90{90U};
        constexpr std::uint32_t Physics240{240U};
    }  // namespace

    // steps(k) = floor((k+1)·P/T) − floor(k·P/T)：逐 tick 累加必须等于闭式总数。
    TEST(StepSchedule, PerTickStepsSumToClosedFormTotal)
    {
        const std::uint32_t physics_rates[]{Physics60, Physics90, Physics240};
        const std::uint32_t tick_rates[]{20U, 60U, 64U, 128U};

        for (const std::uint32_t physics : physics_rates)
        {
            for (const std::uint32_t tick : tick_rates)
            {
                std::uint64_t accumulated{0U};
                for (std::uint64_t index = 0U; index < 2000U; ++index)
                {
                    accumulated += GetPhysicsStepsForTick(physics, tick, index);
                }
                EXPECT_EQ(accumulated, GetTotalPhysicsSteps(physics, tick, 2000U));
            }
        }
    }

    // 同一总时长，四档提交率得到相同的物理步数——这是「技巧可迁移」的根。
    TEST(StepSchedule, SubmissionRateDoesNotChangeStepCount)
    {
        for (const std::uint32_t tick : {20U, 60U, 64U, 128U})
        {
            const std::uint64_t ticks{static_cast<std::uint64_t>(tick) * 10U};
            EXPECT_EQ(GetTotalPhysicsSteps(Physics60, tick, ticks), 600U);
            EXPECT_EQ(GetTotalPhysicsSteps(Physics90, tick, ticks), 900U);
        }
    }

    // 长程不漂移：10^6 个 tick 后的总数必须精确等于 floor(N·P/T)。
    TEST(StepSchedule, NoDriftOverLongRun)
    {
        constexpr std::uint64_t ticks{1000000U};
        const std::uint64_t total{GetTotalPhysicsSteps(Physics60, 64U, ticks)};
        EXPECT_EQ(total, (ticks * static_cast<std::uint64_t>(Physics60)) / 64U);

        std::uint64_t accumulated{0U};
        for (std::uint64_t index = 0U; index < 100000U; ++index)
        {
            accumulated += GetPhysicsStepsForTick(Physics60, 64U, index);
        }
        EXPECT_EQ(accumulated, (100000ULL * static_cast<std::uint64_t>(Physics60)) / 64U);
    }

    // 物理率低于提交率时，某些 tick 应当是 0 步：这正是"提交率不等于物理率"的体现。
    TEST(StepSchedule, AllowsZeroStepTicksWhenSubmissionIsFaster)
    {
        EXPECT_EQ(GetPhysicsStepsForTick(Physics60, 128U, 0U), 0U);
        EXPECT_EQ(GetPhysicsStepsForTick(Physics60, 128U, 1U), 0U);
        EXPECT_EQ(GetPhysicsStepsForTick(Physics60, 128U, 2U), 1U);
        EXPECT_LE(GetTotalPhysicsSteps(Physics60, 128U, 1280U), 600U);
        EXPECT_EQ(GetTotalPhysicsSteps(Physics60, 128U, 1280U), 600U);
    }

    TEST(StepSchedule, FasterSubmissionRateIsFinerSamplingNotFasterPhysics)
    {
        // 20 tps：每 tick 恒定 3 步；64 tps：0/1 交替，但 10 秒总量相同。
        EXPECT_EQ(GetPhysicsStepsForTick(Physics60, 20U, 7U), 3U);
        EXPECT_EQ(GetTotalPhysicsSteps(Physics60, 20U, 200U), 600U);
        EXPECT_EQ(GetTotalPhysicsSteps(Physics60, 64U, 640U), 600U);
    }

    TEST(StepSchedule, InvalidRatesReturnZero)
    {
        EXPECT_EQ(GetPhysicsStepsForTick(0U, 60U, 5U), 0U);
        EXPECT_EQ(GetPhysicsStepsForTick(60U, 0U, 5U), 0U);
        EXPECT_EQ(GetTotalPhysicsSteps(0U, 60U, 100U), 0U);
        EXPECT_EQ(GetTotalPhysicsSteps(60U, 0U, 100U), 0U);
    }

    TEST(StepSchedule, TickCountForSecondsFollowsSubmissionRate)
    {
        EXPECT_EQ(GetTickCountForSeconds(20U, 10.0), 200U);
        EXPECT_EQ(GetTickCountForSeconds(60U, 10.0), 600U);
        EXPECT_EQ(GetTickCountForSeconds(64U, 10.0), 640U);
        EXPECT_EQ(GetTickCountForSeconds(128U, 10.0), 1280U);
        EXPECT_EQ(GetTickCountForSeconds(60U, 0.0), 0U);
        EXPECT_EQ(GetTickCountForSeconds(60U, -1.0), 0U);
    }
}  // namespace Cbl::Kernel::Tests
