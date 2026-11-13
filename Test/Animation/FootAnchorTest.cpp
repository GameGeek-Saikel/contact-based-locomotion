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
    // 本用例只验渐入/渐出：锚点按固定世界点给出，与测试骨架的脚位不重合，
    // 因此关掉断裂判据（断裂有自己的用例）。
    config.BreakDistance = 0.0F;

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
    config.BreakDistance = 0.0F;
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

/**
 * @brief 锚点被身体拉远时必须在腿被拉直之前释放，而不是继续把脚拽向旧锚点。
 *
 * 这是“脚粘在地板上、释放时整条腿弹回”的直接回归：断裂后渐出槽贴到当前脚位，
 * 权重衰减期间 IK 目标已经和动画脚重合，不会再把腿往远处拉。
 */
TEST(FootAnchor, BreaksWhenAnchorStretches)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    Pose pose{};
    pose.Resize(skeleton.Joints.size());
    pose.Reset(skeleton);
    pose.ComputeGlobals(skeleton);

    FootAnchorConfig config{};
    config.MaxWeight = 0.75F;
    config.BreakDistance = 0.05F;
    FootAnchorLock lock{};
    FootAnchorDebug debug{};
    // 锚点取当前左脚鞋底：正常锚定不会一上来就断裂。
    const Vec3 leftSole{FootSolePoint(pose, skeleton.Feet[0U])};
    for (int tick{0}; tick < 10; ++tick)
    {
        lock.Tick(pose, skeleton, 0, leftSole, Vec3{0.0F, 0.0F, 0.0F}, 0.0F, TickSeconds, config, &debug);
    }
    EXPECT_TRUE(lock.IsActive());
    EXPECT_FALSE(debug.Broke);

    // 身体横移 0.30 m：锚点与动画脚的距离超过 0.05 m 的断裂阈值。
    bool broke{false};
    for (int tick{0}; tick < 6; ++tick)
    {
        lock.Tick(pose, skeleton, 0, leftSole, Vec3{0.30F, 0.0F, 0.0F}, 0.0F, TickSeconds, config, &debug);
        broke = broke || debug.Broke;
    }
    EXPECT_TRUE(broke);
    // 断裂后渐出最多 0.20 s；这里只要求它不会继续把脚钉在旧锚点上。
    EXPECT_LT(debug.StretchMeters, 0.05F);
}
