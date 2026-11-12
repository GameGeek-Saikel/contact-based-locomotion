// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootGroundingTest.cpp
 * @brief 动画层接地的验收测试：宿主探针、先埋后抬、禁用与探针缺失。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Animation/FootGrounding.h>
#include <Animation/Pose.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace
{
    using namespace Cbl;
    using namespace Cbl::Anim;
    using namespace Cbl::Tests;

    /** 水平地面：所有探针返回同一高度。 */
    struct FlatGround
    {
        float Height{0.0F};
    };

    [[nodiscard]] GroundProbeSample FlatProbe(const Vec3& InOrigin, float InDistance, const void* InUserData) noexcept
    {
        static_cast<void>(InOrigin);
        static_cast<void>(InDistance);
        const auto* ground{static_cast<const FlatGround*>(InUserData)};
        GroundProbeSample sample{};
        if (ground == nullptr)
        {
            return sample;
        }
        sample.HasHit = true;
        sample.Point = Vec3{0.0F, ground->Height, 0.0F};
        sample.Normal = Vec3{0.0F, 1.0F, 0.0F};
        return sample;
    }

    [[nodiscard]] float LowestSole(const Pose& InPose, const Skeleton& InSkeleton) noexcept
    {
        float lowest{1.0e9F};
        for (const FootDefinition& foot : InSkeleton.Feet)
        {
            if (InSkeleton.IsFootValid(foot))
            {
                lowest = std::min(lowest, FootSolePoint(InPose, foot).Y);
            }
        }
        return lowest;
    }

    [[nodiscard]] GroundingInput MakeInput(const MotionReport& InReport,
                                           const FlatGround& InGround,
                                           float InDeltaSeconds) noexcept
    {
        GroundingInput input{};
        input.Probe = FlatProbe;
        input.ProbeUserData = &InGround;
        input.Report = &InReport;
        input.Position = Vec3{0.0F, 0.0F, 0.0F};
        input.Yaw = 0.0F;
        input.Velocity = Vec3{};
        input.HasMoveInput = false;
        input.DeltaSeconds = InDeltaSeconds;
        return input;
    }
}  // namespace

TEST(FootGrounding, LiftsPenetratingFeetToTheSurface)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Skeleton& skeleton{database.SkeletonData};
    Pose pose{PoseFromFrame(database, 0U)};
    ASSERT_TRUE(pose.IsValid(skeleton.Joints.size()));

    MotionReport report{};
    report.FootCount = 2U;
    report.Feet[0].Phase = FootPhase::Support;
    report.Feet[1].Phase = FootPhase::Support;

    // 地面比 authored 鞋底低 5 cm：支撑脚必须被抬到地面 + skin。
    FlatGround ground{};
    ground.Height = LowestSole(pose, skeleton) - 0.05F;
    const GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};

    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};
    for (int tick{0}; tick < 120; ++tick)
    {
        UpdateGrounding(state, config, input, skeleton, pose, debug);
    }

    EXPECT_EQ(debug.FootCount, 2U);
    for (std::uint32_t foot{0U}; foot < debug.FootCount; ++foot)
    {
        EXPECT_TRUE(HasFlag(debug.Flags[foot], GroundingFlag::HasSurface)) << "foot " << foot;
        // 残差净空 = 实际抬脚 + 根偏移 − 需要的静止位移；收敛后应贴近 0。
        EXPECT_NEAR(debug.Clearance[foot], 0.0F, 0.02F) << "foot " << foot;
        EXPECT_LE(debug.SoleWorld[foot].Y, ground.Height + config.Skin + 0.03F) << "foot " << foot;
    }
    // 双脚都在地面下方，根不应被抬离 0。
    EXPECT_LE(debug.RootOffset, 0.005F);
}

TEST(FootGrounding, DisabledConfigLeavesPoseUntouched)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Skeleton& skeleton{database.SkeletonData};
    Pose pose{PoseFromFrame(database, 0U)};
    ASSERT_TRUE(pose.IsValid(skeleton.Joints.size()));
    const Pose before{pose};

    MotionReport report{};
    report.FootCount = 2U;
    FlatGround ground{};
    ground.Height = LowestSole(pose, skeleton) - 0.05F;
    const GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};

    GroundingConfig config{};
    config.Enabled = false;
    GroundingState state{};
    GroundingDebug debug{};
    UpdateGrounding(state, config, input, skeleton, pose, debug);

    for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
    {
        EXPECT_NEAR(pose.Global[joint].Translation.Y, before.Global[joint].Translation.Y, 1.0e-6F);
    }
}

TEST(FootGrounding, MissingProbeDoesNothing)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Skeleton& skeleton{database.SkeletonData};
    Pose pose{PoseFromFrame(database, 0U)};
    ASSERT_TRUE(pose.IsValid(skeleton.Joints.size()));
    const Pose before{pose};

    MotionReport report{};
    report.FootCount = 2U;
    FlatGround ground{};
    GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};
    input.Probe = nullptr;

    GroundingState state{};
    GroundingDebug debug{};
    UpdateGrounding(state, GroundingConfig{}, input, skeleton, pose, debug);
    EXPECT_EQ(debug.FootCount, 2U);
    for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
    {
        EXPECT_NEAR(pose.Global[joint].Translation.Y, before.Global[joint].Translation.Y, 1.0e-6F);
    }
}

TEST(FootGrounding, FootSolePointFollowsDefinitionFallbacks)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Skeleton& skeleton{database.SkeletonData};
    const Pose pose{PoseFromFrame(database, 0U)};
    const FootDefinition& foot{skeleton.Feet[0]};

    const Vec3 full{FootSolePoint(pose, foot)};
    const Vec3 expected{((pose.JointPosition(foot.Toe) + pose.JointPosition(foot.Heel)) * 0.5F) + foot.SoleOffset};
    EXPECT_NEAR(full.Y, expected.Y, 1.0e-5F);

    FootDefinition toeOnly{foot};
    toeOnly.Heel = InvalidJoint;
    EXPECT_NEAR(FootSolePoint(pose, toeOnly).Y, (pose.JointPosition(foot.Toe) + foot.SoleOffset).Y, 1.0e-5F);

    FootDefinition ankleOnly{foot};
    ankleOnly.Toe = InvalidJoint;
    ankleOnly.Heel = InvalidJoint;
    EXPECT_NEAR(FootSolePoint(pose, ankleOnly).Y, (pose.JointPosition(foot.Ankle) + foot.SoleOffset).Y, 1.0e-5F);
}
