// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CouplingBridgeTest.cpp
 * @brief Anim::MotionReport → AnimGaitState 的桥接量化与闩锁测试。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Bridge/MotionCoupling.h>

#include <Cbl/Core/Coupling/Coupling.h>

#include <gtest/gtest.h>

namespace
{
    using namespace Cbl;
    using namespace Cbl::Anim;
    using namespace Cbl::Tests;
}  // namespace

TEST(AnimationBridge, QuantizesFootChannelsAndLatch)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    RuntimeConfig config{};
    config.SearchRateHz = 30.0F;
    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));

    MotionQuery query{MakeFlatQuery(1U, 1.5F)};
    query.Position = Vec3{0.0F, FixtureGroundHeight, 0.0F};
    for (int tick{0}; tick < 30; ++tick)
    {
        runtime.Tick(query, 1.0F / 60.0F);
    }
    const MotionReport& report{runtime.GetReport()};
    Kernel::Coupling::AnimGaitState state{};
    Bridge::BuildAnimGaitState(report, query, state);
    EXPECT_LE(state.ChannelCount, Kernel::Coupling::MaxCouplingChannels);
    EXPECT_EQ(state.ChannelCount, std::min(report.FootCount, Kernel::Coupling::MaxCouplingChannels));
    EXPECT_TRUE(Kernel::Coupling::IsValidAnimGaitState(state));

    Kernel::Coupling::CouplingLatch latch{};
    const Kernel::Coupling::AnimGaitState& first{Kernel::Coupling::CouplingTick(state, latch)};
    EXPECT_EQ(first.ChannelCount, 0U);
    const Kernel::Coupling::AnimGaitState& second{Kernel::Coupling::CouplingTick(state, latch)};
    EXPECT_EQ(second.ChannelCount, state.ChannelCount);
}
