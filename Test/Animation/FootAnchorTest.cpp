// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootAnchorTest.cpp
 * @brief 单脚世界锚定原语的验收测试：渐入/渐出、换脚与释放。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Animation/FootAnchor.h>

#include <gtest/gtest.h>

namespace
{
    using namespace Cbl;
    using namespace Cbl::Anim;
    using namespace Cbl::Tests;

    constexpr float TickSeconds{1.0F / 60.0F};

    void TickOnce(FootAnchorLock& InOutLock,
                  Pose& InOutPose,
                  const Skeleton& InSkeleton,
                  std::int32_t InFoot,
                  const FootAnchorConfig& InConfig)
    {
        InOutLock.Tick(InOutPose,
                       InSkeleton,
                       InFoot,
                       Vec3{0.1F, 0.05F, 0.0F},
                       Vec3{0.0F, 0.0F, 0.0F},
                       0.0F,
                       TickSeconds,
                       InConfig);
    }
}  // namespace

TEST(FootAnchor, FadesInAtConfiguredRate)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    Pose pose{};
    pose.Resize(skeleton.Joints.size());
    pose.Reset(skeleton);
    pose.ComputeGlobals(skeleton);

    FootAnchorConfig config{};
    config.FadeInSeconds = 0.05F;
    config.FadeOutSeconds = 0.20F;
    config.MaxWeight = 0.85F;

    FootAnchorLock lock{};
    TickOnce(lock, pose, skeleton, 0, config);
    EXPECT_TRUE(lock.IsActive());
    EXPECT_EQ(lock.Foot(), 0);
    EXPECT_NEAR(lock.Weight(), TickSeconds / config.FadeInSeconds, 1.0e-4F);

    for (int tick{0}; tick < 30; ++tick)
    {
        TickOnce(lock, pose, skeleton, 0, config);
    }
    EXPECT_NEAR(lock.Weight(), config.MaxWeight, 1.0e-4F);
}

TEST(FootAnchor, FootChangeAndReleaseFadeOut)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    Pose pose{};
    pose.Resize(skeleton.Joints.size());
    pose.Reset(skeleton);
    pose.ComputeGlobals(skeleton);

    FootAnchorConfig config{};
    config.MaxWeight = 1.0F;
    FootAnchorLock lock{};
    for (int tick{0}; tick < 30; ++tick)
    {
        TickOnce(lock, pose, skeleton, 0, config);
    }
    EXPECT_EQ(lock.Foot(), 0);

    // 换脚：新脚接管锚点，旧脚进入渐出槽。
    TickOnce(lock, pose, skeleton, 1, config);
    EXPECT_EQ(lock.Foot(), 1);
    EXPECT_TRUE(lock.IsActive());

    // 释放：权重按 0.20 s 衰减到 0 后整个锚点失效。
    for (int tick{0}; tick < 20; ++tick)
    {
        TickOnce(lock, pose, skeleton, -1, config);
    }
    EXPECT_EQ(lock.Foot(), -1);
    EXPECT_FALSE(lock.IsActive());
    EXPECT_FLOAT_EQ(lock.Weight(), 0.0F);
}
