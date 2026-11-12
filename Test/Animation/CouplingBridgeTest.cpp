// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CouplingBridgeTest.cpp
 * @brief Anim::MotionReport → AnimGaitState 的桥接量化与闩锁测试。
 */

#include <Cbl/Tests/AnimationFixtures.h>

#include <Bridge/MotionCoupling.h>

#include <Cbl/Core/Coupling/Contract.h>
#include <Cbl/Core/Coupling/Coupling.h>
#include <Cbl/Math/Quantization.h>

#include <gtest/gtest.h>

#include <cmath>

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

    // 方向量必须写到 Q0.15 的**原始值**：直接 static_cast<int16_t>(scaled_integer) 是数值转换，
    // 会把单位向量截成 0（旧实现的病），支撑法线因此退化成零向量。
    for (std::uint32_t channel{0U}; channel < state.ChannelCount; ++channel)
    {
        const std::int64_t nx{state.GroundNormalX[channel]};
        const std::int64_t ny{state.GroundNormalY[channel]};
        const std::int64_t nz{state.GroundNormalZ[channel]};
        const std::int64_t squared{(nx * nx) + (ny * ny) + (nz * nz)};
        EXPECT_GT(squared, static_cast<std::int64_t>(1) << 29) << "channel " << channel;
        // 平地法线（模型 +Y）在内核系是 +Z。
        EXPECT_GT(nz, 30000) << "channel " << channel;
    }
}

TEST(AnimationBridge, KernelQueryConvertsToModelSpace)
{
    Kernel::Coupling::MotionQuery query{};
    query.Tick = 7U;
    query.DeltaMicroseconds = 16667U;
    // 内核 (X, Y, Z) = 模型 (X, Z, Y)。
    query.PositionX = Kernel::Math::QuantizePosition(1.0);
    query.PositionY = Kernel::Math::QuantizePosition(2.0);
    query.PositionZ = Kernel::Math::QuantizePosition(0.5);
    query.FacingY = static_cast<std::int16_t>(Kernel::Coupling::UnitFraction);
    query.Flags = static_cast<std::uint32_t>(Kernel::Coupling::QueryFlag::Grounded);

    query.Trajectory[0].Y = Kernel::Math::QuantizePosition(1.0);
    query.Trajectory[0].DirectionY = static_cast<std::int16_t>(Kernel::Coupling::UnitFraction);
    query.Trajectory[0].TimeMilliseconds = 200U;

    Kernel::Coupling::SupportPlane& support{query.Supports[0]};
    support.PointX = Kernel::Math::QuantizePosition(1.0);
    support.PointY = Kernel::Math::QuantizePosition(2.0);
    support.PointZ = Kernel::Math::QuantizePosition(0.5);
    support.NormalZ = static_cast<std::int16_t>(Kernel::Coupling::UnitFraction);
    support.Friction = Kernel::Coupling::UnitFraction;
    support.Flags = static_cast<std::uint32_t>(Kernel::Coupling::SupportPlaneFlag::Confirmed);
    support.Channel = 1U;
    query.SupportCount = 1U;

    Anim::MotionQuery converted{};
    Bridge::BuildAnimationQuery(query, converted);

    EXPECT_EQ(converted.Tick, 7U);
    EXPECT_NEAR(converted.DeltaSeconds, 0.016667F, 1.0e-6F);
    EXPECT_NEAR(converted.Position.X, 1.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Position.Y, 0.5F, 1.0e-4F);
    EXPECT_NEAR(converted.Position.Z, 2.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Yaw, 0.0F, 1.0e-4F);
    EXPECT_EQ(converted.Grounded, 1U);

    // 支撑点与角色位置重合 ⇒ 模型局部零；法线是模型 +Y。
    ASSERT_EQ(converted.SupportCount, 1U);
    EXPECT_NEAR(converted.Supports[0].Point.X, 0.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Supports[0].Point.Y, 0.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Supports[0].Point.Z, 0.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Supports[0].Normal.Y, 1.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Supports[0].Friction, 1.0F, 1.0e-3F);
    EXPECT_EQ(converted.Supports[0].FootIndex, 1U);
    EXPECT_TRUE(Anim::HasSupportFlag(converted.Supports[0].Flags, Anim::SupportPlaneFlag::Confirmed));

    // 轨迹：内核世界 +Y 1 m ⇒ 模型 +Z 1 m ⇒ 局部前向 1 m。
    EXPECT_NEAR(converted.Trajectory[0].Position.Y, 1.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Trajectory[0].Direction.Y, 1.0F, 1.0e-4F);
    EXPECT_NEAR(converted.Trajectory[0].Time, 0.2F, 1.0e-6F);
}

TEST(AnimationBridge, KernelQueryRotatesSupportsIntoModelLocalSpace)
{
    Kernel::Coupling::MotionQuery query{};
    // 朝向：模型 +X（偏航 +90°）⇒ 内核朝向 (1, 0)。
    query.FacingX = static_cast<std::int16_t>(Kernel::Coupling::UnitFraction);
    query.FacingY = 0;
    // 角色正前方 2 m 处的一点：内核 (2, 0, 0) ⇒ 模型 (2, 0, 0)。
    query.Supports[0].PointX = Kernel::Math::QuantizePosition(2.0);
    query.Supports[0].NormalZ = static_cast<std::int16_t>(Kernel::Coupling::UnitFraction);
    query.SupportCount = 1U;

    Anim::MotionQuery converted{};
    Bridge::BuildAnimationQuery(query, converted);

    EXPECT_NEAR(converted.Yaw, 1.5707964F, 1.0e-3F);
    EXPECT_NEAR(converted.Supports[0].Point.X, 0.0F, 1.0e-3F);
    EXPECT_NEAR(converted.Supports[0].Point.Z, 2.0F, 1.0e-3F);
}

TEST(AnimationBridge, ReportConvertsToKernelAxes)
{
    Anim::MotionQuery query{MakeFlatQuery(11U, 1.0F)};
    query.Position = Anim::Vec3{1.0F, 0.5F, 2.0F};
    query.Yaw = 0.0F;

    Anim::MotionReport report{};
    report.Tick = 11U;
    report.FootCount = 1U;
    report.Feet[0].Anchor = Anim::Vec3{0.0F, 0.0F, 1.0F};
    report.Feet[0].PlantedPoint = Anim::Vec3{0.0F, 0.0F, 1.0F};
    report.Feet[0].GroundNormal = Anim::Vec3{0.0F, 1.0F, 0.0F};
    report.Feet[0].Phase = Anim::FootPhase::Support;
    report.Feet[0].SlipRatio = 0.5F;
    report.RootDelta = Anim::Vec3{0.0F, 0.1F, 1.0F};
    report.RootDeltaYaw = 0.25F;
    report.RootBoneYawOffset = 0.5F;
    report.BalanceProjection = Anim::Vec3{1.0F, 0.5F, 2.0F};
    report.MinFootHeight = 0.05F;
    report.FootSlipRatio = 0.5F;

    Kernel::Coupling::MotionReport converted{};
    Bridge::BuildKernelMotionReport(report, query, converted);

    EXPECT_EQ(converted.Tick, 11U);
    EXPECT_EQ(converted.ChannelCount, 1U);
    EXPECT_EQ(converted.Channels[0].Phase, static_cast<std::uint8_t>(Kernel::Coupling::FootPhase::Support));
    // 锚点世界 (1, 0.5, 3) ⇒ 内核 (1, 3, 0.5)。
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.Channels[0].AnchorX), 1.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.Channels[0].AnchorY), 3.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.Channels[0].AnchorZ), 0.5F, 1.0e-3F);
    EXPECT_NEAR(converted.Channels[0].NormalZ, Kernel::Coupling::UnitFraction, 2);
    // 平面偏移 d = n·P = 0.5。
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.Channels[0].GroundOffset), 0.5F, 1.0e-3F);
    EXPECT_NEAR(converted.Channels[0].SlipRatio, Kernel::Coupling::UnitFraction / 2, 2);
    EXPECT_NEAR(converted.FootSlipRatio, Kernel::Coupling::UnitFraction / 2, 2);

    // 根位移：模型局部 (0, 0.1, 1) ⇒ 内核局部 (0, 1, 0.1)。
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.RootDeltaY), 1.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.RootDeltaZ), 0.1F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizeAngle(converted.RootDeltaYaw), -0.25F, 1.0e-4F);
    EXPECT_NEAR(Kernel::Math::DequantizeAngle(converted.RootBoneYawOffset), -0.5F, 1.0e-4F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.BalanceProjectionY), 2.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.MinFootHeight), 0.05F, 1.0e-3F);
}

TEST(AnimationBridge, KernelQueryKeepsBodyPositionSeparateFromModelOrigin)
{
    // 动画查询的 Position 是模型原点（脚底）；协同契约的 Position 是胶囊中心。
    const Anim::MotionQuery animationQuery{MakeFlatQuery(9U, 1.0F)};
    const Anim::Vec3 bodyPosition{
        animationQuery.Position.X, animationQuery.Position.Y + 0.85F, animationQuery.Position.Z};
    Kernel::Coupling::MotionQuery query{};
    Bridge::BuildKernelMotionQuery(animationQuery, bodyPosition, query);

    EXPECT_EQ(query.Tick, 9U);
    // 内核 (X, Y, Z) = 模型 (X, Z, Y)。
    EXPECT_NEAR(Kernel::Math::DequantizePosition(query.PositionX), bodyPosition.X, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(query.PositionY), bodyPosition.Z, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(query.PositionZ), bodyPosition.Y, 1.0e-3F);
    EXPECT_TRUE(Kernel::Coupling::HasQueryFlag(query.Flags, Kernel::Coupling::QueryFlag::Grounded));

    // 支撑点仍以模型原点为基准：局部 (±0.10, 0.05, 0) + 原点 (0, 0.05, 0) 的世界高度是 0.10。
    ASSERT_EQ(query.SupportCount, animationQuery.SupportCount);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(query.Supports[0].PointY), 0.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(query.Supports[0].PointZ), 0.10F, 1.0e-3F);
    EXPECT_NEAR(query.Supports[0].NormalZ, Kernel::Coupling::UnitFraction, 2);
    EXPECT_TRUE(
        Kernel::Coupling::HasSupportPlaneFlag(query.Supports[0].Flags, Kernel::Coupling::SupportPlaneFlag::Confirmed));
    EXPECT_NEAR(static_cast<float>(query.Supports[0].Friction) / static_cast<float>(Kernel::Coupling::UnitFraction),
                0.9F,
                2.0e-3F);
}

TEST(AnimationBridge, KernelQueryRoundTripsThroughAnimationQuery)
{
    Anim::MotionQuery source{MakeFlatQuery(4U, 1.3F)};
    source.Yaw = 0.6F;
    source.YawRate = -0.2F;
    const Anim::Vec3 bodyPosition{source.Position.X, source.Position.Y + 0.85F, source.Position.Z};

    Kernel::Coupling::MotionQuery kernelQuery{};
    Bridge::BuildKernelMotionQuery(source, bodyPosition, kernelQuery);
    Anim::MotionQuery restored{};
    Bridge::BuildAnimationQuery(kernelQuery, restored);

    EXPECT_NEAR(restored.Yaw, source.Yaw, 2.0e-3F);
    EXPECT_NEAR(restored.YawRate, source.YawRate, 2.0e-3F);
    EXPECT_EQ(restored.SupportCount, source.SupportCount);
    for (std::uint32_t index{0U}; index < source.SupportCount; ++index)
    {
        EXPECT_NEAR(restored.Supports[index].Point.X, source.Supports[index].Point.X, 2.0e-3F);
        EXPECT_NEAR(restored.Supports[index].Point.Z, source.Supports[index].Point.Z, 2.0e-3F);
        EXPECT_NEAR(restored.Supports[index].Normal.Y, source.Supports[index].Normal.Y, 2.0e-3F);
    }
    // 轨迹在往返后保持角色局部量（世界偏移 → 局部）。
    for (std::uint32_t index{0U}; index < Anim::TrajectorySampleCount; ++index)
    {
        EXPECT_NEAR(restored.Trajectory[index].Position.Y, source.Trajectory[index].Position.Y, 5.0e-3F);
    }
}

TEST(AnimationBridge, ReportCarriesDistanceDeltaAndSource)
{
    Anim::MotionQuery query{MakeFlatQuery(3U, 1.0F)};
    Anim::MotionReport report{};
    report.Tick = 3U;
    report.FootCount = 0U;
    report.DistanceDelta = 0.017F;

    Kernel::Coupling::MotionReport converted{};
    Bridge::BuildKernelMotionReport(report, query, converted);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(converted.DistanceDelta), 0.017F, 1.0e-3F);
    // 未提取根运动：原地片段按距离曲线对账。
    EXPECT_EQ(converted.DeltaSource, static_cast<std::uint8_t>(Kernel::Coupling::MotionDeltaSource::DistanceCurve));

    report.QualityFlags |= static_cast<std::uint32_t>(Anim::QualityFlag::RootMotionExtracted);
    Bridge::BuildKernelMotionReport(report, query, converted);
    EXPECT_EQ(converted.DeltaSource, static_cast<std::uint8_t>(Kernel::Coupling::MotionDeltaSource::RootMotion));
}

TEST(AnimationBridge, GaitStateProjectsFromMotionReport)
{
    Anim::MotionQuery query{MakeFlatQuery(5U, 1.0F)};
    Anim::MotionReport report{};
    report.Tick = 5U;
    report.FootCount = 2U;
    report.Feet[0].Phase = Anim::FootPhase::Support;
    report.Feet[0].Anchor = Anim::Vec3{0.0F, 0.0F, 1.0F};
    report.Feet[0].PlantedPoint = Anim::Vec3{0.0F, 0.0F, 1.0F};
    report.Feet[0].GroundNormal = Anim::Vec3{0.0F, 1.0F, 0.0F};
    report.Feet[1].Phase = Anim::FootPhase::Swing;
    report.Feet[1].Anchor = Anim::Vec3{0.2F, 0.0F, 0.0F};
    report.BalanceProjection = query.Position;

    Kernel::Coupling::MotionReport kernelReport{};
    Bridge::BuildKernelMotionReport(report, query, kernelReport);
    Kernel::Coupling::AnimGaitState state{};
    Bridge::ProjectGaitState(kernelReport, state);

    EXPECT_EQ(state.ChannelCount, 2U);
    EXPECT_EQ(state.Phases[0U], Kernel::Coupling::FootPhase::Support);
    EXPECT_EQ(state.Phases[1U], Kernel::Coupling::FootPhase::Swing);
    EXPECT_TRUE(Kernel::Coupling::HasCouplingFlag(state.Flags, Kernel::Coupling::CouplingFlag::HasPropelAnchor));
    // 支撑相着力点取世界坐标：模型 (0, 0.05, 1) -> 内核 (0, 1, 0.05)。
    EXPECT_NEAR(Kernel::Math::DequantizePosition(state.PlantedPointY), 1.0F, 1.0e-3F);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(state.PlantedPointZ), 0.05F, 1.0e-3F);
    // 根骨夹角 0 -> 内核 +Y 方向的 Q0.15 单位向量。
    EXPECT_NEAR(state.RootBoneDeltaX, 0, 2);
    EXPECT_GT(state.RootBoneDeltaY, 30000);
    EXPECT_NEAR(Kernel::Math::DequantizePosition(state.BalanceProjectionY), 0.0F, 1.0e-3F);
}

TEST(AnimationBridge, TranslationAdjustmentMatchesFullRecompute)
{
    Anim::MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Anim::Skeleton& skeleton{database.SkeletonData};
    const Anim::Pose base{PoseFromFrame(database, 0U)};

    Kernel::Coupling::PoseAdjustment adjustment{};
    adjustment.Translation = Kernel::Coupling::PoseOffset{0.1, 0.0, 0.2};
    adjustment.Yaw = 0.0F;
    Anim::Pose fastPath{base};
    Bridge::ApplyPoseAdjustment(adjustment, fastPath, skeleton);

    // 参考：同样的根平移后完整重算全局变换。
    Anim::Pose reference{base};
    const std::int32_t rootJoint{skeleton.RootJoint};
    ASSERT_GE(rootJoint, 0);
    reference.Local[static_cast<std::size_t>(rootJoint)].Translation += Anim::Vec3{0.1F, 0.2F, 0.0F};
    reference.ComputeGlobals(skeleton);

    ASSERT_EQ(fastPath.Global.size(), reference.Global.size());
    for (std::size_t joint{0U}; joint < fastPath.Global.size(); ++joint)
    {
        EXPECT_NEAR(fastPath.Global[joint].Translation.X, reference.Global[joint].Translation.X, 1.0e-5F)
            << "joint " << joint;
        EXPECT_NEAR(fastPath.Global[joint].Translation.Y, reference.Global[joint].Translation.Y, 1.0e-5F)
            << "joint " << joint;
        EXPECT_NEAR(fastPath.Global[joint].Translation.Z, reference.Global[joint].Translation.Z, 1.0e-5F)
            << "joint " << joint;
    }
}

TEST(AnimationBridge, PoseAdjustmentWritesRootTranslationAndYaw)
{
    Anim::MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    Anim::Pose pose{PoseFromFrame(database, 0U)};
    ASSERT_TRUE(pose.IsValid(database.SkeletonData.Joints.size()));

    const std::int32_t rootJoint{database.SkeletonData.RootJoint};
    ASSERT_GE(rootJoint, 0);
    const Anim::Transform before{pose.Local[static_cast<std::size_t>(rootJoint)]};

    Kernel::Coupling::PoseAdjustment adjustment{};
    adjustment.Translation = Kernel::Coupling::PoseOffset{0.1, 0.0, 0.2};
    adjustment.Yaw = 0.25F;
    Bridge::ApplyPoseAdjustment(adjustment, pose, database.SkeletonData);

    const Anim::Transform& after{pose.Local[static_cast<std::size_t>(rootJoint)]};
    // 内核 (X, Y, Z) -> 模型 (X, Z, Y)：平移 (0.1, 0, 0.2) 在模型里是 (0.1, 0.2, 0)。
    EXPECT_NEAR(after.Translation.X - before.Translation.X, 0.1F, 1.0e-5F);
    EXPECT_NEAR(after.Translation.Y - before.Translation.Y, 0.2F, 1.0e-5F);
    EXPECT_NEAR(after.Translation.Z - before.Translation.Z, 0.0F, 1.0e-5F);
    // 旋转差是绕模型 +Y 的 -0.25 rad。
    const Anim::Quat delta{Anim::Normalize(after.Rotation * Anim::Conjugate(before.Rotation))};
    const Anim::Vec3 axis{Anim::Rotate(delta, Anim::Vec3{0.0F, 0.0F, 1.0F})};
    EXPECT_NEAR(axis.X, -std::sin(0.25F), 1.0e-4F);
}
