// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationTests.cpp
 * @brief 动画运行时核心：数据库、搜索、过渡、脚锁、重基、根账本与调度。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Animation/Animation.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace
{
    using namespace Cbl::Anim;
    using namespace Cbl::Tests;

    [[nodiscard]] bool AllFinite(const std::array<float, MotionFeatureCount>& InFeatures) noexcept
    {
        for (const float value : InFeatures)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] Vec3 FootReferenceForTest(const Pose& InPose, const FootDefinition& InFoot) noexcept
    {
        return (InPose.JointPosition(InFoot.Toe) + InPose.JointPosition(InFoot.Heel)) * 0.5F;
    }

    [[nodiscard]] std::uint32_t FindSupportFrame(const MotionDatabase& InDatabase, std::uint32_t InFoot) noexcept
    {
        for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
        {
            const MotionFrame& motion{InDatabase.Frames[frame]};
            if ((InFoot < motion.FootCount) && (motion.Feet[InFoot].Phase == FootPhase::Support))
            {
                return frame;
            }
        }
        return 0U;
    }
}  // namespace

TEST(AnimationPose, RootBoneYawOffsetIsRelativeToBindPose)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    Pose pose{};
    pose.Resize(skeleton.Joints.size());
    pose.Reset(skeleton);
    pose.ComputeGlobals(skeleton);
    // 绑定姿势：偏移为 0，而不是恒定的 π（UAL 的绑定根骨朝 -Z）。
    EXPECT_NEAR(RootBoneYawOffset(pose, skeleton), 0.0F, 1.0e-5F);

    pose.Local[0].Rotation = FromAxisAngle(UpAxis, 0.3F);
    pose.ComputeGlobals(skeleton);
    EXPECT_NEAR(RootBoneYawOffset(pose, skeleton), 0.3F, 1.0e-4F);

    pose.Local[0].Rotation = FromAxisAngle(UpAxis, -0.2F);
    pose.ComputeGlobals(skeleton);
    EXPECT_NEAR(RootBoneYawOffset(pose, skeleton), -0.2F, 1.0e-4F);
}
TEST(AnimationDatabase, BuildsFeaturesAndCoverage)
{
    MotionDatabase database{};
    const DatabaseBuildResult result = BuildAnimationDatabase(database);
    ASSERT_TRUE(result.Success) << result.Error;
    EXPECT_TRUE(database.IsValid());
    EXPECT_GT(database.FrameCount(), 100U);
    EXPECT_EQ(database.Clips.size(), 3U);
    EXPECT_EQ(database.Coverage.size(), 3U);
    EXPECT_FALSE(database.Boxes16.empty());
    EXPECT_FALSE(database.Boxes64.empty());
    for (const MotionFrame& frame : database.Frames)
    {
        EXPECT_TRUE(AllFinite(frame.Features));
        EXPECT_EQ(frame.Local.size(), database.SkeletonData.Joints.size());
    }
}

TEST(AnimationDatabase, PreprocessedContactImpulsesAreFiniteAndIndexed)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    ASSERT_FALSE(database.Contacts.empty());
    ASSERT_FALSE(database.ContactFrames.empty());

    for (const ContactEvent& event : database.Contacts)
    {
        EXPECT_LT(event.ClipIndex, database.Clips.size());
        EXPECT_LT(event.Foot, MaxFeet);
        EXPECT_GT(event.DurationSeconds, 0.0F);
        EXPECT_GT(event.FrameCount, 0U);
        EXPECT_TRUE(std::isfinite(event.SpeedMps));
        EXPECT_TRUE(std::isfinite(event.ImpulsePerKilogram));
        EXPECT_TRUE(std::isfinite(event.BodyVelocityLocal.X));
        EXPECT_TRUE(std::isfinite(event.BodyVelocityLocal.Z));
        EXPECT_LE(event.FirstFrame + event.FrameCount, database.Clips[event.ClipIndex].FrameCount);
    }
    for (const ContactFrame& sample : database.ContactFrames)
    {
        EXPECT_LT(sample.ClipIndex, database.Clips.size());
        EXPECT_GE(sample.WindupScale, 0.0F);
        EXPECT_LE(sample.WindupScale, 1.0F);
        EXPECT_GT(sample.ContactSeconds, 0.0F);
        EXPECT_TRUE(std::isfinite(sample.BodyVelocityLocal.X));
        EXPECT_TRUE(std::isfinite(sample.BodyVelocityLocal.Z));
        const ContactFrame* found{database.FindContactFrame(sample.ClipIndex, sample.Foot, sample.Frame)};
        ASSERT_NE(found, nullptr);
        EXPECT_FLOAT_EQ(found->WindupScale, sample.WindupScale);
        const ContactEvent* event{database.FindContactEvent(sample.ClipIndex, sample.Foot, sample.Frame)};
        ASSERT_NE(event, nullptr);
        EXPECT_GE(sample.Frame, event->FirstFrame);
        EXPECT_LT(sample.Frame, event->FirstFrame + event->FrameCount);
    }
}

TEST(AnimationDatabase, SaveLoadRoundTrip)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    std::filesystem::create_directories("Build/animcheck");
    const char* path{"Build/animcheck/anim_test.cblmm"};
    ASSERT_TRUE(database.Save(path));

    MotionDatabase loaded{};
    ASSERT_TRUE(loaded.Load(path));
    EXPECT_EQ(loaded.FrameCount(), database.FrameCount());
    EXPECT_EQ(loaded.Clips.size(), database.Clips.size());
    EXPECT_EQ(loaded.Coverage.size(), database.Coverage.size());
    ASSERT_EQ(loaded.Contacts.size(), database.Contacts.size());
    ASSERT_EQ(loaded.ContactFrames.size(), database.ContactFrames.size());
    for (std::size_t index{0U}; index < database.Contacts.size(); ++index)
    {
        EXPECT_FLOAT_EQ(loaded.Contacts[index].SpeedMps, database.Contacts[index].SpeedMps);
        EXPECT_FLOAT_EQ(loaded.Contacts[index].ImpulsePerKilogram, database.Contacts[index].ImpulsePerKilogram);
        EXPECT_FLOAT_EQ(loaded.Contacts[index].BodyVelocityLocal.X, database.Contacts[index].BodyVelocityLocal.X);
    }
    for (std::size_t index{0U}; index < database.ContactFrames.size(); ++index)
    {
        EXPECT_FLOAT_EQ(loaded.ContactFrames[index].WindupScale, database.ContactFrames[index].WindupScale);
        EXPECT_FLOAT_EQ(loaded.ContactFrames[index].ContactSeconds, database.ContactFrames[index].ContactSeconds);
    }
    EXPECT_FALSE(loaded.Boxes16.empty());
    for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
    {
        EXPECT_FLOAT_EQ(loaded.TrajectoryTimes[sample], database.TrajectoryTimes[sample]);
    }
    for (std::uint32_t frame{0U}; frame < database.FrameCount(); ++frame)
    {
        for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
        {
            EXPECT_FLOAT_EQ(loaded.Frames[frame].Features[feature], database.Frames[frame].Features[feature]);
        }
    }

    const char* badPath{"Build/animcheck/anim_bad.cblmm"};
    std::FILE* bad{std::fopen(badPath, "wb")};
    ASSERT_NE(bad, nullptr);
    (void)std::fwrite("bad", 1U, 3U, bad);
    (void)std::fclose(bad);
    MotionDatabase rejected{};
    EXPECT_FALSE(rejected.Load(badPath));
}

TEST(AnimationDatabase, RejectsNonIncreasingTrajectoryTimes)
{
    const Cbl::Anim::Skeleton skeleton{MakeAnimationSkeleton()};
    Cbl::Anim::DatabaseBuildOptions options{};
    // 第二段与第三段同刻：采样时刻不再严格递增，构建必须失败而不是生成退化轨迹。
    options.TrajectoryTimes[2U] = options.TrajectoryTimes[1U];
    Cbl::Anim::MotionDatabase database{};
    const Cbl::Anim::DatabaseBuildResult result{
        Cbl::Anim::DatabaseBuilder::Build(skeleton, MakeAnimationClips(skeleton), options, database)};
    EXPECT_FALSE(result.Success);
    EXPECT_FALSE(result.Error.empty());
    EXPECT_FALSE(database.IsValid());
}

TEST(AnimationDatabase, InPlaceFacingSeparatesRootDirection)
{
    const Cbl::Anim::Skeleton skeleton{MakeAnimationSkeleton()};
    Cbl::Anim::ClipData strafe{
        MakeAnimationClip(skeleton,
                          "StrafeRight",
                          1.0F,
                          0.10F,
                          0.10F,
                          ToMask(ClipTag::Walk) | ToMask(ClipTag::Loop) | ToMask(ClipTag::StrafeRight),
                          false)};
    strafe.InPlaceSpeedMps = 1.0F;
    strafe.InPlaceDirection = Vec3{1.0F, 0.0F, 0.0F};
    strafe.InPlaceFacing = Vec3{0.0F, 0.0F, 1.0F};

    Cbl::Anim::MotionDatabase database{};
    ASSERT_TRUE(
        Cbl::Anim::DatabaseBuilder::Build(skeleton, {strafe}, Cbl::Anim::DatabaseBuildOptions{}, database).Success);
    ASSERT_GT(database.FrameCount(), 0U);
    const MotionFrame& frame{database.Frames[10U]};
    EXPECT_GT(frame.Features[4], 0.10F);
    EXPECT_NEAR(frame.Features[5], 0.0F, 0.05F);
    // 轨迹方向特征必须是“角色朝向”，不能是位移方向；否则侧移片段在查询侧
    // 永远匹配不上朝向特征，八向 Walk 会退化成三个前向片段。
    EXPECT_NEAR(frame.Features[Cbl::Anim::TrajectoryDirectionFeatureOffset + 0U], 0.0F, 1.0e-3F);
    EXPECT_NEAR(frame.Features[Cbl::Anim::TrajectoryDirectionFeatureOffset + 1U], 1.0F, 1.0e-3F);
    EXPECT_GT(frame.RootDelta.X, 0.0F);
    EXPECT_NEAR(YawFromDirection(Rotate(frame.RootRotation, Vec3{0.0F, 0.0F, 1.0F})), 0.0F, 1.0e-3F);
}

TEST(AnimationDatabase, InPlaceFootFeaturesStayInModelSpace)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    for (const MotionFrame& frame : database.Frames)
    {
        const Pose pose{PoseFromFrame(database, frame.FrameIndex + database.Clips[frame.ClipIndex].FirstFrame)};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            const Vec3 reference{FootReferenceForTest(pose, database.SkeletonData.Feet[foot])};
            const std::uint32_t base{Cbl::Anim::FootFeatureOffset + (foot * 6U)};
            EXPECT_NEAR(frame.Features[base + 0U], reference.X, 1.0e-3F);
            EXPECT_NEAR(frame.Features[base + 1U], reference.Y, 1.0e-3F);
            EXPECT_NEAR(frame.Features[base + 2U], reference.Z, 1.0e-3F);
        }
    }
}

TEST(AnimationRuntime, HostTagOverrideSelectsSprintAndClampsOneShot)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    std::vector<ClipData> clips{MakeAnimationClips(skeleton)};
    ClipData sprint{MakeAnimationClip(
        skeleton, "Sprint", 0.7F, 0.16F, 0.16F, ToMask(ClipTag::Sprint) | ToMask(ClipTag::Loop), false)};
    sprint.InPlaceSpeedMps = 3.7F;
    sprint.InPlaceDirection = Vec3{0.0F, 0.0F, 1.0F};
    ClipData enter{MakeAnimationClip(
        skeleton, "SprintEnter", 0.5F, 0.16F, 0.16F, ToMask(ClipTag::Sprint) | ToMask(ClipTag::SprintEnter), false)};
    enter.Looping = false;
    enter.InPlaceSpeedMps = 0.0F;
    enter.InPlaceDirection = Vec3{0.0F, 0.0F, 0.0F};
    clips.push_back(sprint);
    clips.push_back(enter);

    MotionDatabase database{};
    const DatabaseBuildResult build{DatabaseBuilder::Build(skeleton, clips, DatabaseBuildOptions{}, database)};
    ASSERT_TRUE(build.Success) << build.Error;

    RuntimeConfig config{};
    config.SearchRateHz = 60.0F;
    config.Search.CooldownTicks = 0U;
    config.EnableEnvironment = false;
    config.EnableFootLock = false;
    config.EnableGroundRebase = false;
    config.EnableRootLedger = false;
    config.UseInertialization = false;
    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));
    const MotionDatabase& runtimeDatabase{runtime.GetDatabase()};

    MotionQuery query{MakeFlatQuery(1U, 3.7F)};
    query.Flags |= MotionQueryFlagLockSelection;
    query.RequiredClipTags = ToMask(ClipTag::Sprint) | ToMask(ClipTag::Loop);
    query.MaxCandidateFrameOffset = 0U;
    runtime.Tick(query, 1.0F / 60.0F);
    const MotionReport& sprintReport{runtime.GetReport()};
    ASSERT_LT(sprintReport.SelectedClip, runtimeDatabase.Clips.size());
    EXPECT_TRUE(HasTag(runtimeDatabase.Clips[sprintReport.SelectedClip].Tags, ClipTag::Sprint));
    EXPECT_EQ(runtimeDatabase.Frames[sprintReport.SelectedFrame].FrameIndex, 0U);

    // 选择锁生效后，即使 10/60 Hz 的搜索周期到达也不再触发新搜索。
    std::uint32_t searchTicks{0U};
    for (std::uint32_t tick{2U}; tick < 90U; ++tick)
    {
        MotionQuery heldQuery{MakeFlatQuery(tick, 3.7F)};
        heldQuery.Flags |= MotionQueryFlagLockSelection;
        heldQuery.RequiredClipTags = ToMask(ClipTag::Sprint) | ToMask(ClipTag::Loop);
        heldQuery.MaxCandidateFrameOffset = 0U;
        runtime.Tick(heldQuery, 1.0F / 60.0F);
        if (runtime.GetReport().SearchMicroseconds > 0.0F)
        {
            ++searchTicks;
        }
    }
    EXPECT_LE(searchTicks, 2U);

    // 切换 one-shot：只允许片段前 2 帧，且必须选到 SprintEnter。
    runtime.CancelTransition();
    MotionQuery enterQuery{MakeFlatQuery(100U, 3.7F)};
    enterQuery.Flags |= MotionQueryFlagLockSelection;
    enterQuery.RequiredClipTags = ToMask(ClipTag::Sprint) | ToMask(ClipTag::SprintEnter);
    enterQuery.MaxCandidateFrameOffset = 1U;
    runtime.Tick(enterQuery, 1.0F / 60.0F);
    const MotionReport& enterReport{runtime.GetReport()};
    ASSERT_LT(enterReport.SelectedClip, runtimeDatabase.Clips.size());
    EXPECT_EQ(runtimeDatabase.Clips[enterReport.SelectedClip].Name, "SprintEnter");
    EXPECT_LE(runtimeDatabase.Frames[enterReport.SelectedFrame].FrameIndex, 1U);
}

TEST(AnimationRuntime, PlaybackRateOverrideIsIndependentOfBodySpeed)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);

    RuntimeConfig config{};
    config.SearchRateHz = 60.0F;
    config.Search.CooldownTicks = 0U;
    config.EnableEnvironment = false;
    config.EnableFootLock = false;
    config.EnableGroundRebase = false;
    config.EnableRootLedger = false;
    config.UseInertialization = false;
    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));

    constexpr float DeltaSeconds{1.0F / 60.0F};
    MotionQuery slowQuery{MakeFlatQuery(1U, 0.2F)};
    slowQuery.Flags |= MotionQueryFlagLockSelection;
    // 片段切换当帧不会推进播放率（switched 分支固定 1），先让选择稳定。
    for (std::uint32_t tick{0U}; tick < 12U; ++tick)
    {
        slowQuery.Tick = tick + 1U;
        runtime.Tick(slowQuery, DeltaSeconds);
    }
    const float authored{runtime.GetDatabase().Clips[runtime.GetReport().SelectedClip].AuthoredSpeedMps};
    ASSERT_GT(authored, 0.05F);
    EXPECT_NEAR(runtime.GetReport().PlaybackScale, std::clamp(0.2F / authored, 0.2F, 1.5F), 0.05F);

    // 固定 1× 覆盖必须跳过 body/authored，即使身体速度变化也保持同样的动作节拍。
    MotionQuery fixedSlow{MakeFlatQuery(20U, 0.2F)};
    fixedSlow.Flags |= MotionQueryFlagLockSelection;
    fixedSlow.PlaybackRateOverride = 1.0F;
    runtime.Tick(fixedSlow, DeltaSeconds);
    EXPECT_NEAR(runtime.GetReport().PlaybackScale, 1.0F, 1.0e-4F);

    MotionQuery fixedFast{MakeFlatQuery(21U, 3.0F)};
    fixedFast.Flags |= MotionQueryFlagLockSelection;
    fixedFast.PlaybackRateOverride = 1.0F;
    runtime.Tick(fixedFast, DeltaSeconds);
    EXPECT_NEAR(runtime.GetReport().PlaybackScale, 1.0F, 1.0e-4F);
}

TEST(AnimationRuntime, MaySearchThisTickMatchesActualSearch)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);

    RuntimeConfig config{};
    config.SearchRateHz = 10.0F;
    config.Search.CooldownTicks = 0U;
    config.EnableEnvironment = false;
    config.EnableFootLock = false;
    config.EnableGroundRebase = false;
    config.EnableRootLedger = false;
    config.UseInertialization = false;
    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));

    constexpr float DeltaSeconds{1.0F / 60.0F};
    for (std::uint32_t tick{1U}; tick <= 90U; ++tick)
    {
        const MotionQuery query{MakeFlatQuery(tick, 1.2F)};
        const bool maySearch{runtime.MaySearchThisTick(query, DeltaSeconds)};
        runtime.Tick(query, DeltaSeconds);
        const bool searched{runtime.GetReport().SearchMicroseconds > 0.0F};
        EXPECT_EQ(maySearch, searched) << "tick=" << tick;
    }
}

TEST(AnimationSearch, AabbMatchesBruteForce)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    MotionSearch search{};
    const MotionQuery query{MakeFlatQuery(1U, 1.5F)};
    Pose pose{PoseFromFrame(database, 0U)};
    PoseHistory history{};
    history.Initialize(8U, database.SkeletonData.Joints.size());
    history.Push(pose);
    const QueryFeatures features{search.ExtractQueryFeatures(database, query, pose, history, 1.0F / 60.0F)};
    ASSERT_TRUE(features.Valid);

    SearchConfig brute{};
    brute.Mode = SearchMode::BruteForce;
    SearchConfig aabb{};
    aabb.Mode = SearchMode::Aabb;
    const SearchResult bruteResult{search.Search(database, query, features, 0U, brute)};
    const SearchResult aabbResult{search.Search(database, query, features, 0U, aabb)};
    EXPECT_EQ(bruteResult.BestFrame, aabbResult.BestFrame);
    EXPECT_NEAR(bruteResult.BestCost, aabbResult.BestCost, 1.0e-3F);
}

TEST(AnimationSearch, EnvironmentPenaltyChangesCost)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    MotionSearch search{};
    MotionQuery query{MakeFlatQuery(1U, 1.5F)};
    Pose pose{PoseFromFrame(database, 0U)};
    PoseHistory history{};
    history.Initialize(8U, database.SkeletonData.Joints.size());
    history.Push(pose);
    const QueryFeatures features{search.ExtractQueryFeatures(database, query, pose, history, 1.0F / 60.0F)};
    ASSERT_TRUE(features.Valid);
    SearchConfig config{};
    config.Mode = SearchMode::BruteForce;
    const float baseCost{search.ComputeCost(database, query, features, 0U, config)};
    SearchConfig longConfig{config};
    longConfig.LongHorizon = true;
    longConfig.LongHorizonDepth = 3U;
    const float longCost{search.ComputeCost(database, query, features, 0U, longConfig)};
    EXPECT_TRUE(std::isfinite(longCost));
    EXPECT_GE(longCost, baseCost);

    query.Environment[0].Center = Vec3{0.0F, 0.9F, 0.45F};
    query.Environment[0].Radii = Vec2{0.35F, 0.35F};
    query.Environment[0].HeightMin = 0.0F;
    query.Environment[0].HeightMax = 1.8F;
    query.Environment[0].Confidence = 1.0F;
    query.EnvironmentCount = 1U;
    const float blockedCost{search.ComputeCost(database, query, features, 0U, config)};
    EXPECT_GT(blockedCost, baseCost);

    query.Environment[0].HeightMin = 1.2F;
    query.Environment[0].HeightMax = 1.4F;
    const float ceilingCost{search.ComputeCost(database, query, features, 0U, config)};
    EXPECT_GT(ceilingCost, baseCost);
}

TEST(AnimationSearch, LongHorizonBeamProducesFiniteSelection)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    MotionSearch search{};
    MotionQuery query{MakeFlatQuery(1U, 1.5F)};
    Pose pose{PoseFromFrame(database, 0U)};
    PoseHistory history{};
    history.Initialize(8U, database.SkeletonData.Joints.size());
    history.Push(pose);
    const QueryFeatures features{search.ExtractQueryFeatures(database, query, pose, history, 1.0F / 60.0F)};
    ASSERT_TRUE(features.Valid);

    SearchConfig config{};
    config.Mode = SearchMode::BruteForce;
    config.LongHorizon = true;
    config.LongHorizonDepth = 2U;
    config.LongHorizonBeam = 4U;
    config.IgnoreSurroundingFrames = 0U;
    const SearchResult result{search.Search(database, query, features, 0U, config)};
    EXPECT_TRUE(std::isfinite(result.BestCost));
    EXPECT_LT(result.BestFrame, database.FrameCount());
    EXPECT_GT(result.EvaluatedFrames, 0U);
}

TEST(AnimationTrajectory, PredictsFullHorizonAndFacing)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    EXPECT_FLOAT_EQ(result.Samples[TrajectorySampleCount - 1U].Time, DefaultTrajectoryTimes.back());
    // 1.2 m/s 匀速走满 1.2 s：局部 +Z 方向约 1.44 m。
    EXPECT_NEAR(result.Samples[TrajectorySampleCount - 1U].Position.Y, 1.44F, 0.02F);
    EXPECT_NEAR(result.Samples[0U].Direction.Y, 1.0F, 1.0e-3F);
    EXPECT_LT(result.FirstContactTimeSeconds, 0.0F);
    EXPECT_FALSE(result.HeadOnBlocked);

    // 朝向特征向 ControlYaw 收敛：转 90° 后局部方向应为 +X。
    TrajectoryPredictionInput turned{input};
    turned.ControlYaw = Pi * 0.5F;
    TrajectoryPredictionResult turnedResult{};
    PredictTrajectory(turned, std::span<const TrajectoryObstacle>{}, turnedResult);
    EXPECT_NEAR(turnedResult.Samples[TrajectorySampleCount - 1U].Direction.X, 1.0F, 0.02F);
    EXPECT_NEAR(turnedResult.Samples[TrajectorySampleCount - 1U].Direction.Y, 0.0F, 0.02F);
}

TEST(AnimationTrajectory, StopsAtWall)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    std::array<TrajectoryObstacle, 1U> wall{TrajectoryObstacle{Vec3{-1.0F, 0.0F, 1.0F}, Vec3{1.0F, 3.0F, 2.0F}}};
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>(wall), result);
    EXPECT_GE(result.FirstContactTimeSeconds, 0.0F);
    EXPECT_LE(result.FirstContactTimeSeconds, 0.65F);
    // 角色半径 0.30 m：圆心最多推进到 z = 1.0 - 0.30。
    EXPECT_LE(result.Samples[TrajectorySampleCount - 1U].Position.Y, 0.71F);
    EXPECT_TRUE(result.HeadOnBlocked);
    EXPECT_LT(result.ExitSpeedMps, 0.30F);
    EXPECT_GT(result.FreeDistanceMeters - result.PredictedDistanceMeters, 0.50F);
}

TEST(AnimationTrajectory, SlidesAlongWall)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.8485F, 0.0F, 0.8485F};
    input.DesiredVelocity = Vec3{0.8485F, 0.0F, 0.8485F};
    // 身体朝 +Z、世界位移沿 45°：局部坐标与世界轴对齐，断言直接读得懂。
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    std::array<TrajectoryObstacle, 1U> wall{TrajectoryObstacle{Vec3{-1.0F, 0.0F, 1.0F}, Vec3{1.0F, 3.0F, 2.0F}}};
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>(wall), result);
    EXPECT_GE(result.FirstContactTimeSeconds, 0.0F);
    // 法向被消掉后仍沿 +X 滑行：末段 x 明显超过“撞墙点”的 x，z 停在墙面 − 半径。
    EXPECT_GT(result.Samples[TrajectorySampleCount - 1U].Position.X, 0.80F);
    EXPECT_LE(result.Samples[TrajectorySampleCount - 1U].Position.Y, 0.71F);
    EXPECT_FALSE(result.HeadOnBlocked);
    EXPECT_GT(result.ExitSpeedMps, 0.50F);
    EXPECT_TRUE(HasFlag(result.Flags[TrajectorySampleCount - 1U], TrajectorySampleFlag::Contact));
}

TEST(AnimationTrajectory, IgnoresWalkableAndOverheadBoxes)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    std::array<TrajectoryObstacle, 2U> obstacles{
        TrajectoryObstacle{Vec3{-1.0F, 0.0F, 0.8F}, Vec3{1.0F, 0.25F, 1.2F}},    // 0.25 m 台阶：可上
        TrajectoryObstacle{Vec3{-1.0F, 2.00F, 0.8F}, Vec3{1.0F, 3.00F, 1.2F}}};  // 头顶盒体：不挡
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>(obstacles), result);
    EXPECT_LT(result.FirstContactTimeSeconds, 0.0F);
    EXPECT_NEAR(result.Samples[TrajectorySampleCount - 1U].Position.Y, 1.44F, 0.02F);
}

/** 测试用地形：z <= StartZ 为平地，之后是一段恒定坡。 */
struct SlopeProbe
{
    float StartZ{1.0F};
    float TanAngle{0.0F};
    float NormalY{1.0F};
};

[[nodiscard]] TrajectoryGroundSample TestSlopeGround(const Vec3& InPosition, const void* InUserData) noexcept
{
    const auto* slope{static_cast<const SlopeProbe*>(InUserData)};
    TrajectoryGroundSample sample{};
    sample.HasHit = true;
    if (InPosition.Z > slope->StartZ)
    {
        sample.Height = (InPosition.Z - slope->StartZ) * slope->TanAngle;
        const float inverse{1.0F / std::sqrt(1.0F + (slope->TanAngle * slope->TanAngle))};
        // 向 +Z 上升的坡：法线朝上并朝 -Z（下坡方向）。
        sample.Normal = Vec3{0.0F, inverse, -slope->TanAngle * inverse};
        sample.Kind = TrajectoryGroundKind::Triangle;
    }
    else
    {
        sample.Normal = Vec3{0.0F, 1.0F, 0.0F};
        sample.Kind = TrajectoryGroundKind::Ground;
    }
    return sample;
}

/** 测试用坡体侧面：x > StartX 是一块高于台阶高的三角面顶面，法线仍朝上。 */
struct LedgeProbe
{
    float StartX{1.0F};
    float Height{0.60F};
};

[[nodiscard]] TrajectoryGroundSample TestLedgeGround(const Vec3& InPosition, const void* InUserData) noexcept
{
    const auto* ledge{static_cast<const LedgeProbe*>(InUserData)};
    TrajectoryGroundSample sample{};
    sample.HasHit = true;
    sample.Kind = TrajectoryGroundKind::Triangle;
    if (InPosition.X > ledge->StartX)
    {
        sample.Height = ledge->Height;
    }
    sample.Normal = Vec3{0.0F, 1.0F, 0.0F};
    return sample;
}

TEST(AnimationTrajectory, CurvesTowardWishDirection)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{1.2F, 0.0F, 0.0F};
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    // 90° 转向必须弯：末段同时有 +X 与 +Z 位移，而不是继续沿 +Z 直线。
    EXPECT_GT(last.Position.X, 0.50F);
    EXPECT_GT(last.Position.Y, 0.30F);
    EXPECT_LT(last.Position.Y, 1.10F);
    EXPECT_LT(result.FirstContactTimeSeconds, 0.0F);
}

TEST(AnimationTrajectory, WasdChangeGoesStraightToWish)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{1.2F, 0.0F, 0.0F};
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    input.MaxCurveAngleRadians = 0.0F;
    input.DesiredYawRateRadPerSec = 0.0F;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    // 键盘直接换向：目标方向固定，预测从第一段起就是新方向的直线，没有拐弯的
    // 前置位移（这里局部位移 X = 横向、Y = 原前向）。
    for (const TrajectorySample& sample : result.Samples)
    {
        EXPECT_NEAR(sample.Position.Y, 0.0F, 0.02F);
        EXPECT_GT(sample.Position.X, 0.0F);
    }
    EXPECT_GT(result.Samples[TrajectorySampleCount - 1U].Position.X, 1.0F);
}

TEST(AnimationTrajectory, ViewTurnPredictionIsAnArc)
{
    // 按住方向 + 转视角：wish 以 4 rad/s 在世界里旋转，预测必须是圆弧而不是直线。
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    input.MaxCurveAngleRadians = 0.0F;
    input.DesiredYawRateRadPerSec = 4.0F;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& first{result.Samples[0U]};
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    // 圆弧的横向分量随采样时刻增大；首段已经偏出原前进轴。
    EXPECT_GT(first.Position.X, 0.02F);
    EXPECT_GT(last.Position.X, first.Position.X);
    EXPECT_LT(last.Position.Y, first.Position.Y);
}

TEST(AnimationTrajectory, KeepsBackpedalStraight)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, -1.2F};
    input.Yaw = 0.0F;
    input.ControlYaw = 0.0F;
    input.TurnRateRadPerSec = 1.0e6F;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    // 180° 后撤不弯成半圆：横向位移接近 0，沿 -Z 直退。
    EXPECT_NEAR(last.Position.X, 0.0F, 0.02F);
    EXPECT_NEAR(last.Position.Y, -1.44F, 0.03F);
}

TEST(AnimationTrajectory, SteepSlopeStopsPrediction)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    input.GroundProbe = TestSlopeGround;
    SlopeProbe steep{1.0F, std::tan(50.0F * Pi / 180.0F), std::cos(50.0F * Pi / 180.0F)};
    input.GroundUserData = &steep;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    EXPECT_LE(last.Position.Y, 1.02F);
    EXPECT_GE(last.Position.Y, 0.90F);
    EXPECT_TRUE(result.HeadOnBlocked);
    EXPECT_GE(result.FirstContactTimeSeconds, 0.0F);
    EXPECT_TRUE(HasFlag(result.Flags[TrajectorySampleCount - 1U], TrajectorySampleFlag::Contact));
}

TEST(AnimationTrajectory, SlopeStandoffKeepsCapsuleOut)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    input.GroundProbe = TestSlopeGround;
    input.SlopeStandoffMeters = 0.30F;
    SlopeProbe steep{1.0F, std::tan(50.0F * Pi / 180.0F), std::cos(50.0F * Pi / 180.0F)};
    input.GroundUserData = &steep;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    // 中心停在“坡脚 − 半径”附近，胶囊前半不再插进坡面。
    EXPECT_LE(last.Position.Y, 0.73F);
    EXPECT_GE(last.Position.Y, 0.55F);
    EXPECT_TRUE(result.HeadOnBlocked);
}

TEST(AnimationTrajectory, TriangleSideBlocksBeforeCenter)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{1.2F, 0.0F, 0.0F};
    input.DesiredVelocity = Vec3{1.2F, 0.0F, 0.0F};
    input.GroundProbe = TestLedgeGround;
    input.SlopeStandoffMeters = 0.30F;
    LedgeProbe ledge{1.0F, 0.60F};
    input.GroundUserData = &ledge;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    const TrajectorySample& last{result.Samples[TrajectorySampleCount - 1U]};
    // 前缘在 x=1.0 之前就遇到 0.60 m 的坡体顶面：中心停在半径外，而不是先穿进去。
    EXPECT_LE(last.Position.X, 0.73F);
    EXPECT_GE(last.Position.X, 0.55F);
    EXPECT_TRUE(result.HeadOnBlocked);
    EXPECT_TRUE(HasFlag(result.Flags[TrajectorySampleCount - 1U], TrajectorySampleFlag::Contact));
}

TEST(AnimationTrajectory, WalkableSlopeLiftsSamples)
{
    TrajectoryPredictionInput input{};
    input.Position = Vec3{0.0F, 0.0F, 0.0F};
    input.Velocity = Vec3{0.0F, 0.0F, 1.2F};
    input.DesiredVelocity = Vec3{0.0F, 0.0F, 1.2F};
    input.GroundProbe = TestSlopeGround;
    SlopeProbe gentle{0.40F, std::tan(22.0F * Pi / 180.0F), std::cos(22.0F * Pi / 180.0F)};
    input.GroundUserData = &gentle;
    TrajectoryPredictionResult result{};
    PredictTrajectory(input, std::span<const TrajectoryObstacle>{}, result);
    EXPECT_LT(result.FirstContactTimeSeconds, 0.0F);
    EXPECT_FALSE(result.HeadOnBlocked);
    // 末端仍沿 +Z 前进，同时采样高度跟上了 22° 坡。
    EXPECT_GT(result.Samples[TrajectorySampleCount - 1U].Position.Y, 1.30F);
    EXPECT_GT(result.SampleHeights[TrajectorySampleCount - 1U], 0.30F);
}

TEST(AnimationSearch, RequiredTagsForceTaggedSelection)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    ASSERT_GT(database.FrameCount(), 30U);
    database.Frames[30].Tags |= ToMask(ClipTag::TurnRight);

    MotionSearch search{};
    MotionQuery query{MakeFlatQuery(1U, 0.0F)};
    Pose pose{PoseFromFrame(database, 0U)};
    PoseHistory history{};
    history.Initialize(8U, database.SkeletonData.Joints.size());
    history.Push(pose);
    const QueryFeatures features{search.ExtractQueryFeatures(database, query, pose, history, 1.0F / 60.0F)};
    ASSERT_TRUE(features.Valid);

    SearchConfig config{};
    config.Mode = SearchMode::BruteForce;
    config.RequiredTags = ToMask(ClipTag::TurnRight);
    const SearchResult result{search.Search(database, query, features, 0U, config)};
    EXPECT_EQ(result.BestFrame, 30U);
    EXPECT_TRUE(result.Switched);
}

TEST(AnimationTransition, InertializationIsContinuousThenDecays)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    Pose oldPose{PoseFromFrame(database, 0U)};
    Pose newPose{PoseFromFrame(database, database.FrameCount() / 2U)};
    Inertialization transition{};
    transition.Initialize(database.SkeletonData.Joints.size());
    InertializationConfig config{};
    transition.Begin(oldPose, nullptr, newPose, nullptr, 1.0F / 60.0F, config);
    ASSERT_TRUE(transition.IsActive());

    Pose applied{newPose};
    transition.Apply(applied);
    for (std::size_t joint{0U}; joint < applied.Local.size(); ++joint)
    {
        EXPECT_NEAR(applied.Local[joint].Translation.X, oldPose.Local[joint].Translation.X, 1.0e-4F);
        EXPECT_NEAR(applied.Local[joint].Translation.Y, oldPose.Local[joint].Translation.Y, 1.0e-4F);
        EXPECT_NEAR(applied.Local[joint].Translation.Z, oldPose.Local[joint].Translation.Z, 1.0e-4F);
    }

    Pose before{newPose};
    transition.Apply(before);
    transition.Advance(1.0F / 60.0F, config);
    Pose after{newPose};
    transition.Apply(after);
    float beforeDistance{0.0F};
    float afterDistance{0.0F};
    for (std::size_t joint{0U}; joint < before.Local.size(); ++joint)
    {
        beforeDistance =
            std::max(beforeDistance, Length(before.Local[joint].Translation - newPose.Local[joint].Translation));
        afterDistance =
            std::max(afterDistance, Length(after.Local[joint].Translation - newPose.Local[joint].Translation));
    }
    EXPECT_LT(afterDistance, beforeDistance + 1.0e-4F);
    for (int tick{0}; (tick < 600) && transition.IsActive(); ++tick)
    {
        transition.Advance(1.0F / 60.0F, config);
    }
    EXPECT_FALSE(transition.IsActive());
}

TEST(AnimationTransition, SetBlendMatchesSourceAndTarget)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Pose source{PoseFromFrame(database, 0U)};
    const Pose target{PoseFromFrame(database, database.FrameCount() / 2U)};
    Inertialization transition{};
    transition.Initialize(database.SkeletonData.Joints.size());

    transition.SetBlend(source, target, 0.0F);
    Pose atSource{target};
    transition.Apply(atSource);
    for (std::size_t joint{0U}; joint < atSource.Local.size(); ++joint)
    {
        EXPECT_NEAR(atSource.Local[joint].Translation.X, source.Local[joint].Translation.X, 1.0e-4F);
        EXPECT_NEAR(atSource.Local[joint].Translation.Y, source.Local[joint].Translation.Y, 1.0e-4F);
        EXPECT_NEAR(atSource.Local[joint].Translation.Z, source.Local[joint].Translation.Z, 1.0e-4F);
    }

    transition.SetBlend(source, target, 1.0F);
    Pose atTarget{target};
    transition.Apply(atTarget);
    for (std::size_t joint{0U}; joint < atTarget.Local.size(); ++joint)
    {
        EXPECT_NEAR(atTarget.Local[joint].Translation.X, target.Local[joint].Translation.X, 1.0e-4F);
        EXPECT_NEAR(atTarget.Local[joint].Translation.Y, target.Local[joint].Translation.Y, 1.0e-4F);
        EXPECT_NEAR(atTarget.Local[joint].Translation.Z, target.Local[joint].Translation.Z, 1.0e-4F);
    }
}

TEST(AnimationTransition, DoesNotDropVisibleOffsetAtMaxDuration)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Pose oldPose{PoseFromFrame(database, 0U)};
    const Pose newPose{PoseFromFrame(database, database.FrameCount() / 2U)};
    Inertialization transition{};
    transition.Initialize(database.SkeletonData.Joints.size());
    InertializationConfig config{};
    config.HalfLifeSeconds = 0.18F;
    config.MaxDurationSeconds = 0.10F;
    config.IgnoreDeficit = true;
    transition.Begin(oldPose, nullptr, newPose, nullptr, 1.0F / 60.0F, config);
    ASSERT_TRUE(transition.IsActive());
    for (int tick{0}; tick < 18; ++tick)
    {
        transition.Advance(1.0F / 60.0F, config);
    }
    // 0.30 s 已超过 MaxDurationSeconds；只要偏移还可见，就不能硬 Reset。
    EXPECT_TRUE(transition.IsActive());
}

TEST(AnimationFootLock, DisabledPlantKeepsFootReports)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    Pose pose{PoseFromFrame(database, 0U)};
    const MotionFrame& frame{database.Frames[0U]};
    FootLockSolver solver{};
    solver.Initialize(2U);
    std::array<FootReport, MaxFeet> reports{};
    std::uint32_t footCount{0U};
    solver.Tick(pose,
                database.SkeletonData,
                frame,
                MakeFlatQuery(1U, 0.0F),
                1.0F / 60.0F,
                true,
                true,
                FootLockConfig{},
                reports,
                footCount,
                false);
    EXPECT_EQ(footCount, 2U);
    EXPECT_EQ(reports[0].LockPhase, FootLockPhase::Swing);
    EXPECT_EQ(reports[1].LockPhase, FootLockPhase::Swing);
    EXPECT_FALSE(solver.GetState(0U).HasAnchor);
}

TEST(AnimationFootLock, ClampsFarIkTarget)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    Pose pose{PoseFromFrame(database, 0U)};
    const FootDefinition& foot{database.SkeletonData.Feet[0]};
    const Vec3 hip{pose.JointPosition(foot.Hip)};
    bool clamped{false};
    EXPECT_TRUE(
        SolveTwoBoneIk(pose, database.SkeletonData, foot, hip + Vec3{2.0F, 0.0F, 0.0F}, FootLockConfig{}, &clamped));
    EXPECT_TRUE(clamped);
}

TEST(AnimationFootLock, KneeStaysContinuousNearFullExtension)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const std::uint32_t frameIndex{FindSupportFrame(database, 0U)};
    const FootDefinition& foot{database.SkeletonData.Feet[0]};
    Pose probe{PoseFromFrame(database, frameIndex)};
    const Vec3 reference{((probe.JointPosition(foot.Toe) + probe.JointPosition(foot.Heel)) * 0.5F) + foot.SoleOffset};
    FootLockConfig config{};
    config.MaxReachScale = 0.995F;
    // 围绕当前脚位上下各 6 mm 平移 IK 目标：接地层的每 tick 修正就是这个量级。
    // 旧实现按膝偏移长度在 10% 大腿长处硬切到“角色前向”，噪声跨过阈值时膝盖
    // 会翻面（实测显示姿态 430 m/s²）；平滑接管后单步位移必须保持在毫米级。
    Vec3 previousKnee{};
    for (int step{0}; step <= 12; ++step)
    {
        Pose pose{PoseFromFrame(database, frameIndex)};
        const Vec3 target{reference + Vec3{0.0F, static_cast<float>(step) * 0.001F, 0.0F}};
        bool clamped{false};
        ASSERT_TRUE(SolveTwoBoneIk(pose, database.SkeletonData, foot, target, config, &clamped));
        const Vec3 knee{pose.JointPosition(foot.Knee)};
        if (step > 0)
        {
            EXPECT_LT(Length(knee - previousKnee), 0.02F);
        }
        previousKnee = knee;
    }
}

TEST(AnimationFootLock, PlantsAndReleases)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const std::uint32_t frameIndex{FindSupportFrame(database, 0U)};
    const MotionFrame& frame{database.Frames[frameIndex]};
    ASSERT_EQ(frame.Feet[0].Phase, FootPhase::Support);
    Pose pose{PoseFromFrame(database, frameIndex)};
    FootLockSolver solver{};
    solver.Initialize(2U);
    FootLockConfig config{};
    config.MaxReachScale = 0.999F;
    MotionQuery query{MakeFlatQuery(1U, 1.0F)};
    std::array<FootReport, MaxFeet> reports{};
    std::uint32_t footCount{0U};
    solver.Tick(pose, database.SkeletonData, frame, query, 1.0F / 60.0F, true, true, config, reports, footCount);
    EXPECT_EQ(footCount, 2U);
    EXPECT_EQ(reports[0].LockPhase, FootLockPhase::Planted);
    EXPECT_EQ(solver.GetState(0U).Phase, FootLockPhase::Planted);

    query.Grounded = 0U;
    solver.Tick(pose, database.SkeletonData, frame, query, 1.0F / 60.0F, false, false, config, reports, footCount);
    EXPECT_EQ(reports[0].LockPhase, FootLockPhase::Release);
    EXPECT_EQ(reports[0].Release, ReleaseReason::SupportLost);
}

TEST(AnimationFootLock, WorldAnchorStaysFixedWhenCharacterMoves)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const std::uint32_t frameIndex{FindSupportFrame(database, 0U)};
    const MotionFrame& frame{database.Frames[frameIndex]};
    Pose pose{PoseFromFrame(database, frameIndex)};
    FootLockSolver solver{};
    solver.Initialize(2U);
    MotionQuery query{MakeFlatQuery(1U, 1.0F)};
    std::array<FootReport, MaxFeet> reports{};
    std::uint32_t footCount{0U};
    solver.Tick(
        pose, database.SkeletonData, frame, query, 1.0F / 60.0F, true, false, FootLockConfig{}, reports, footCount);
    ASSERT_TRUE(solver.GetState(0U).HasAnchor);
    const Vec3 firstAnchor{solver.GetState(0U).AnchorWorld};
    const Vec3 firstModelAnchor{solver.GetState(0U).Anchor};

    query.Position.X += 0.10F;
    query.Tick = 2U;
    solver.Tick(
        pose, database.SkeletonData, frame, query, 1.0F / 60.0F, false, false, FootLockConfig{}, reports, footCount);
    ASSERT_TRUE(solver.GetState(0U).HasAnchor);
    const Vec3 secondAnchor{solver.GetState(0U).AnchorWorld};
    EXPECT_NEAR(secondAnchor.X, firstAnchor.X, 1.0e-4F);
    EXPECT_NEAR(secondAnchor.Y, firstAnchor.Y, 1.0e-4F);
    EXPECT_NEAR(secondAnchor.Z, firstAnchor.Z, 1.0e-4F);
    EXPECT_NEAR(solver.GetState(0U).Anchor.X, firstModelAnchor.X - 0.10F, 0.02F);
}

TEST(AnimationGroundRebase, FlatAndSlopeStayOutOfGround)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const std::uint32_t frameIndex{FindSupportFrame(database, 0U)};
    const MotionFrame& frame{database.Frames[frameIndex]};
    Pose pose{PoseFromFrame(database, frameIndex)};
    GroundRebaseSolver rebase{};
    GroundRebaseConfig config{};
    MotionQuery query{MakeFlatQuery(1U, 1.0F)};
    GroundRebaseResult result{};
    rebase.Apply(pose, database.SkeletonData, frame, query, false, config, result);
    EXPECT_LT(std::fabs(result.RootOffset), 0.01F);
    for (const FootDefinition& foot : database.SkeletonData.Feet)
    {
        const Vec3 reference{FootReferenceForTest(pose, foot)};
        EXPECT_GE(reference.Y, FixtureGroundHeight - config.Skin - 0.001F);
    }

    MotionQuery slope{MakeFlatQuery(2U, 1.0F)};
    for (std::uint32_t index{0U}; index < slope.SupportCount; ++index)
    {
        slope.Supports[index].Normal = Normalize(Vec3{0.0F, 1.0F, 0.35F});
    }
    Pose slopePose{PoseFromFrame(database, frameIndex)};
    GroundRebaseResult slopeResult{};
    rebase.Apply(slopePose, database.SkeletonData, frame, slope, false, config, slopeResult);
    EXPECT_TRUE(std::isfinite(slopeResult.RootOffset));
    EXPECT_TRUE(std::isfinite(slopePose.JointPosition(database.SkeletonData.RootJoint).Y));
}

TEST(AnimationRuntime, StopsAtIdleAndIsDeterministic)
{
    MotionDatabase first{};
    ASSERT_TRUE(BuildAnimationDatabase(first).Success);
    MotionDatabase second{first};

    RuntimeConfig config{};
    config.SearchRateHz = 30.0F;
    MotionRuntime runtimeA{};
    MotionRuntime runtimeB{};
    ASSERT_TRUE(runtimeA.Initialize(std::move(first), config));
    ASSERT_TRUE(runtimeB.Initialize(std::move(second), config));

    bool sawTransition{false};
    for (int tick{0}; tick < 420; ++tick)
    {
        const float speed{(tick < 240) ? 1.5F : 0.0F};
        MotionQuery query{MakeFlatQuery(static_cast<std::uint64_t>(tick), speed)};
        runtimeA.Tick(query, 1.0F / 60.0F);
        runtimeB.Tick(query, 1.0F / 60.0F);
        sawTransition =
            sawTransition || (runtimeA.GetReport().TransitionActive && (runtimeA.GetReport().TransitionWeight > 0.0F));
        const MotionReport& reportA{runtimeA.GetReport()};
        const MotionReport& reportB{runtimeB.GetReport()};
        ASSERT_EQ(reportA.SelectedFrame, reportB.SelectedFrame) << tick;
        ASSERT_EQ(reportA.SelectedClip, reportB.SelectedClip) << tick;
        ASSERT_FLOAT_EQ(reportA.FrameTime, reportB.FrameTime) << tick;
        ASSERT_FLOAT_EQ(reportA.Cost, reportB.Cost) << tick;
        ASSERT_TRUE(std::isfinite(reportA.Cost));
        ASSERT_TRUE(std::isfinite(reportA.FrameTime));
    }
    EXPECT_EQ(runtimeA.GetReport().SelectedClip, 0U);
    EXPECT_TRUE(sawTransition);
    EXPECT_TRUE(HasQualityFlag(runtimeA.GetReport().QualityFlags, QualityFlag::NoDatabase) == false);
}

TEST(AnimationRuntime, ContinuousDirectionBlendIsC1AtAnchors)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    const std::array<const char*, 8> names{"Walk_Fwd_Loop",
                                           "Walk_Fwd_L_Loop",
                                           "Walk_L_Loop",
                                           "Walk_Bwd_L_Loop",
                                           "Walk_Bwd_Loop",
                                           "Walk_Bwd_R_Loop",
                                           "Walk_R_Loop",
                                           "Walk_Fwd_R_Loop"};
    // 非均匀标记值：线性/端点斜率为 0 的权重在 45° 锚点会给出不同左右导数；
    // 周期性 Catmull-Rom 的两侧切线都由 (next - previous) / 2 给出，导数应连续。
    const std::array<float, 8> markerValues{0.0F, 0.10F, 0.11F, 0.12F, 0.13F, 0.14F, 0.15F, 0.16F};
    const std::array<float, 8> rotationValues{0.0F, 0.10F, 0.11F, 0.12F, 0.13F, 0.14F, 0.15F, 0.16F};
    std::vector<ClipData> clips{};
    for (std::size_t index{0U}; index < names.size(); ++index)
    {
        ClipData clip{MakeAnimationClip(
            skeleton, names[index], 1.0F, 0.10F, 0.10F, ToMask(ClipTag::Walk) | ToMask(ClipTag::Loop), false)};
        for (ClipFrame& frame : clip.Frames)
        {
            frame.Local[1].Translation.X = markerValues[index];
            frame.Local[1].Rotation = FromAxisAngle(Vec3{0.0F, 0.0F, 1.0F}, rotationValues[index]);
        }
        clips.push_back(std::move(clip));
    }

    MotionDatabase database{};
    ASSERT_TRUE(DatabaseBuilder::Build(skeleton, clips, DatabaseBuildOptions{}, database).Success);

    RuntimeConfig config{};
    config.SearchRateHz = 60.0F;
    config.EnableFootLock = false;
    config.EnableGroundRebase = false;
    config.EnableRootLedger = false;
    config.EnableEnvironment = false;
    config.UseInertialization = false;
    config.LocomotionBlend.Enabled = true;
    config.LocomotionBlend.MinSpeedMps = 0.0F;
    config.LocomotionBlend.UseVelocity = true;
    config.LocomotionBlend.MaxDirectionRateRadPerSec = 1.0e6F;
    config.LocomotionBlend.DirectionRateGain = 0.0F;
    config.LocomotionBlend.MaxDirectionRateLimitRadPerSec = 1.0e6F;
    for (std::size_t index{0U}; index < names.size(); ++index)
    {
        config.LocomotionBlend.ClipIndices[index] = static_cast<std::uint32_t>(index);
        config.LocomotionBlend.DirectionsRadians[index] = static_cast<float>(index) * (Pi / 4.0F);
    }

    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));
    struct MarkerSample
    {
        float TranslationX{0.0F};
        float RotationZ{0.0F};
    };
    std::uint64_t tick{1U};
    const auto sampleMarker = [&runtime, &tick](float InDirectionRadians)
    {
        MotionQuery query{MakeFlatQuery(tick++, 1.0F)};
        query.Velocity = Vec3{std::sin(InDirectionRadians), 0.0F, std::cos(InDirectionRadians)};
        query.Flags |= MotionQueryFlagLocomotion;
        runtime.Tick(query, 1.0F / 60.0F);
        const Transform& marker{runtime.GetFinalPose().Local[1]};
        return MarkerSample{marker.Translation.X, marker.Rotation.Z};
    };
    for (int warmup{0}; warmup < 10; ++warmup)
    {
        (void)sampleMarker(0.0F);
    }

    const float anchor{Pi * 0.25F};
    const float epsilon{Pi / 1800.0F};  // 0.1°
    const MarkerSample below{sampleMarker(anchor - epsilon)};
    const MarkerSample at{sampleMarker(anchor)};
    const MarkerSample above{sampleMarker(anchor + epsilon)};
    const auto checkDerivative = [epsilon](float InAt, float InAbove, float InBelow, float InExpected)
    {
        const float leftSlope{(InAt - InBelow) / epsilon};
        const float rightSlope{(InAbove - InAt) / epsilon};
        const float magnitude{std::max(std::fabs(leftSlope), std::fabs(rightSlope))};
        EXPECT_NEAR(InAt, InExpected, 1.0e-4F);
        // 端点斜率为 0 的曲线在这里会得到接近 0 的左右导数（停顿）。
        EXPECT_GT(magnitude, 1.0e-4F);
        // 线性/两段曲线的左右导数分别由相邻两段决定；C1 样条两侧共用同一端点切线。
        EXPECT_LT(std::fabs(leftSlope - rightSlope), (0.15F * magnitude) + 1.0e-5F);
    };
    checkDerivative(at.TranslationX, above.TranslationX, below.TranslationX, markerValues[1]);
    checkDerivative(at.RotationZ, above.RotationZ, below.RotationZ, std::sin(rotationValues[1] * 0.5F));
}

TEST(AnimationRuntime, FootLockDoesNotChangeSearchSelection)
{
    MotionDatabase first{};
    ASSERT_TRUE(BuildAnimationDatabase(first).Success);
    MotionDatabase second{first};

    RuntimeConfig lockedConfig{};
    lockedConfig.SearchRateHz = 30.0F;
    lockedConfig.EnableFootLock = true;
    lockedConfig.EnableGroundRebase = false;
    lockedConfig.EnableRootLedger = false;
    RuntimeConfig unlockedConfig{lockedConfig};
    unlockedConfig.EnableFootLock = false;

    MotionRuntime locked{};
    MotionRuntime unlocked{};
    ASSERT_TRUE(locked.Initialize(std::move(first), lockedConfig));
    ASSERT_TRUE(unlocked.Initialize(std::move(second), unlockedConfig));
    for (int tick{0}; tick < 300; ++tick)
    {
        const float speed{((tick / 90) % 2 == 0) ? 1.5F : 0.0F};
        MotionQuery query{MakeFlatQuery(static_cast<std::uint64_t>(tick), speed)};
        locked.Tick(query, 1.0F / 60.0F);
        unlocked.Tick(query, 1.0F / 60.0F);
        ASSERT_EQ(locked.GetReport().SelectedFrame, unlocked.GetReport().SelectedFrame) << tick;
        ASSERT_EQ(locked.GetReport().SelectedClip, unlocked.GetReport().SelectedClip) << tick;
    }
}

TEST(AnimationRuntime, CheckpointReplayMatches)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    RuntimeConfig config{};
    config.SearchRateHz = 30.0F;
    MotionRuntime runtime{};
    ASSERT_TRUE(runtime.Initialize(std::move(database), config));

    for (int tick{0}; tick < 180; ++tick)
    {
        MotionQuery query{MakeFlatQuery(static_cast<std::uint64_t>(tick), 1.5F)};
        runtime.Tick(query, 1.0F / 60.0F);
    }
    std::vector<std::uint8_t> checkpoint{};
    ASSERT_TRUE(runtime.SaveState(checkpoint));

    std::vector<std::uint32_t> expectedFrames{};
    std::vector<float> expectedCosts{};
    std::vector<std::vector<Transform>> expectedPoses{};
    for (int tick{180}; tick < 240; ++tick)
    {
        MotionQuery query{MakeFlatQuery(static_cast<std::uint64_t>(tick), 0.0F)};
        runtime.Tick(query, 1.0F / 60.0F);
        expectedFrames.push_back(runtime.GetReport().SelectedFrame);
        expectedCosts.push_back(runtime.GetReport().Cost);
        expectedPoses.push_back(runtime.GetFinalPose().Local);
    }

    ASSERT_TRUE(runtime.LoadState(checkpoint.data(), checkpoint.size()));
    for (std::size_t index{0U}; index < expectedFrames.size(); ++index)
    {
        const int tick{180 + static_cast<int>(index)};
        MotionQuery query{MakeFlatQuery(static_cast<std::uint64_t>(tick), 0.0F)};
        runtime.Tick(query, 1.0F / 60.0F);
        EXPECT_EQ(runtime.GetReport().SelectedFrame, expectedFrames[index]);
        EXPECT_FLOAT_EQ(runtime.GetReport().Cost, expectedCosts[index]);
        ASSERT_EQ(runtime.GetFinalPose().Local.size(), expectedPoses[index].size());
        for (std::size_t joint{0U}; joint < expectedPoses[index].size(); ++joint)
        {
            EXPECT_FLOAT_EQ(runtime.GetFinalPose().Local[joint].Translation.X,
                            expectedPoses[index][joint].Translation.X);
            EXPECT_FLOAT_EQ(runtime.GetFinalPose().Local[joint].Translation.Y,
                            expectedPoses[index][joint].Translation.Y);
            EXPECT_FLOAT_EQ(runtime.GetFinalPose().Local[joint].Translation.Z,
                            expectedPoses[index][joint].Translation.Z);
        }
    }

    std::vector<std::uint8_t> corrupt{checkpoint};
    corrupt[0] = 0U;
    EXPECT_FALSE(runtime.LoadState(corrupt.data(), corrupt.size()));
}

TEST(AnimationRootMotion, LedgerClampsAndCoupledStoresRequest)
{
    RootMotionLedger ledger{};
    ledger.Reset();
    MotionLedgerConfig config{};
    config.MaxResidual = 0.10F;
    config.ResidualHalfLife = 0.2F;
    ledger.SetRequestedMode(AuthorityMode::Blended, config);
    ledger.Tick(Vec3{0.0F, 0.0F, 0.0F}, Vec3{1.0F, 0.0F, 0.0F}, 0.0F, 0.0F, 0.0F, 1.0F / 60.0F, config);
    EXPECT_TRUE(ledger.WasClamped());
    EXPECT_LE(Length(ledger.GetState().PoseOffset), 0.10F + 1.0e-4F);

    ledger.SetRequestedMode(AuthorityMode::Coupled, config);
    for (int tick{0}; tick < 16; ++tick)
    {
        ledger.Tick(Vec3{}, Vec3{1.0F, 0.0F, 0.0F}, 0.0F, 0.0F, 0.0F, 1.0F / 60.0F, config);
    }
    EXPECT_EQ(ledger.GetState().Mode, AuthorityMode::Coupled);
    EXPECT_NEAR(Length(ledger.GetState().PoseOffset), 0.0F, 1.0e-4F);
    EXPECT_NEAR(RootMotionLedger::ComputePlaybackScale(1.5F, 3.0F, DistanceMatchingConfig{}), 0.5F, 1.0e-4F);
}

TEST(AnimationRootMotion, BlendedOffsetDoesNotAccumulateResidual)
{
    RootMotionLedger ledger{};
    ledger.Reset();
    MotionLedgerConfig config{};
    config.MaxResidual = 0.25F;
    config.ResidualHalfLife = 0.20F;
    ledger.SetRequestedMode(AuthorityMode::Blended, config);
    for (int tick{0}; tick < 180; ++tick)
    {
        ledger.Tick(Vec3{0.02F, 0.0F, 0.0F}, Vec3{}, 0.0F, 0.0F, 0.0F, 1.0F / 60.0F, config);
    }
    // 低通应收敛到单帧残差 2 cm，而不是积分到 MaxResidual 并每帧 clamp。
    EXPECT_FALSE(ledger.WasClamped());
    EXPECT_NEAR(Length(ledger.GetState().PoseOffset), 0.02F, 0.005F);
}

// 空片段被构建器跳过时，帧的 ClipIndex 必须记**输出**下标：记输入下标会让其后所有帧指向
// 不存在的片段，IsValid 直接把整库判为失败——一条 warning 级的行为变成致命错误。
TEST(AnimationDatabase, SkippedEmptyClipKeepsRemainingClipsAddressable)
{
    const Skeleton skeleton{MakeAnimationSkeleton()};
    std::vector<ClipData> clips{MakeAnimationClips(skeleton)};
    ClipData empty{};
    empty.Name = "Empty";
    empty.Duration = 0.0F;
    clips.insert(clips.begin(), std::move(empty));

    MotionDatabase database{};
    const DatabaseBuildResult result{DatabaseBuilder::Build(skeleton, clips, DatabaseBuildOptions{}, database)};
    ASSERT_TRUE(result.Success) << result.Error;
    EXPECT_EQ(result.Warnings.size(), 1U);
    EXPECT_EQ(database.Clips.size(), 3U);
    ASSERT_TRUE(database.IsValid());
    for (const MotionFrame& frame : database.Frames)
    {
        EXPECT_LT(frame.ClipIndex, database.Clips.size());
    }
}
