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

    /** 屋脊形地面：@c RidgeX 左侧上坡、右侧下坡，坡度由 @c Tangent 给出（tanθ）。 */
    struct RidgeGround
    {
        float RidgeX{0.0F};
        float PeakHeight{0.0F};
        float Tangent{0.0F};
    };

    [[nodiscard]] float RidgeSurface(const RidgeGround& InGround, float InX) noexcept
    {
        return InGround.PeakHeight - (std::fabs(InX - InGround.RidgeX) * InGround.Tangent);
    }

    /**
     * @brief 屋脊地面的竖直探针：单值高度场，命中的是原点正下方那一点。
     *
     * 支撑面在原点**上方**时不命中——真实射线只能打到下方的东西，这一条让"脚已经沉到
     * 坡面以下"的帧不会命中自己那层坡面，正是现实中探针会打穿的情形。
     */
    [[nodiscard]] GroundProbeSample RidgeProbe(const Vec3& InOrigin, float InDistance, const void* InUserData) noexcept
    {
        const auto* ground{static_cast<const RidgeGround*>(InUserData)};
        GroundProbeSample sample{};
        if (ground == nullptr)
        {
            return sample;
        }
        const float surface{RidgeSurface(*ground, InOrigin.X)};
        if ((surface > (InOrigin.Y + 1.0e-4F)) || ((InOrigin.Y - surface) > InDistance))
        {
            return sample;
        }
        sample.HasHit = true;
        sample.Point = Vec3{InOrigin.X, surface, InOrigin.Z};
        const float slopeSign{(InOrigin.X < ground->RidgeX) ? 1.0F : -1.0F};
        sample.Normal = Normalize(Vec3{slopeSign * ground->Tangent, 1.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F});
        return sample;
    }

    /**
     * @brief 单侧斜坡：高度 = x·tanθ，法线朝 +X 上方倾斜。@c Blind 用来模拟"探针整帧打空"。
     *
     * 真实探针在坡上有两类打空：脚被作者弧线压到坡面以下（起点在面里），以及屋脊上中线
     * 压在两个三角形的接缝里。两者都表现为"这一 tick 没有任何命中"，而不是"测得 0"。
     */
    struct RampGround
    {
        float Tangent{0.0F};
        bool Blind{false};
    };

    [[nodiscard]] GroundProbeSample RampProbe(const Vec3& InOrigin, float InDistance, const void* InUserData) noexcept
    {
        const auto* ground{static_cast<const RampGround*>(InUserData)};
        GroundProbeSample sample{};
        if ((ground == nullptr) || ground->Blind)
        {
            return sample;
        }
        const float surface{InOrigin.X * ground->Tangent};
        if ((surface > (InOrigin.Y + 1.0e-4F)) || ((InOrigin.Y - surface) > InDistance))
        {
            return sample;
        }
        sample.HasHit = true;
        sample.Point = Vec3{InOrigin.X, surface, InOrigin.Z};
        sample.Normal = Normalize(Vec3{-ground->Tangent, 1.0F, 0.0F}, UpAxis);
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
        input.Velocity = Vec3{1.0F, 0.0F, 0.0F};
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

/**
 * @brief 显示根只吸收**离散**竖向跳变：沿支撑面走多少就抬多少，不算跳变。
 *
 * 判据是几何的（`jump = Δbody_y − (−n_xz·Δp_xz / n_y)`），不是固定阈值。旧口径
 * `|Δbody_y| > 0.05` 在冲刺上 32° 坡时每 tick 都成立（坡升 5.7 cm），根被一路吸到下限再弹回。
 */
TEST(FootGrounding, SlopeRiseIsNotTreatedAsAJump)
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
    FlatGround ground{};
    ground.Height = LowestSole(pose, skeleton) - 0.05F;

    constexpr float SlopeRadians{32.0F * 3.14159265F / 180.0F};
    GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};
    input.SupportNormal = Vec3{-std::sin(SlopeRadians), std::cos(SlopeRadians), 0.0F};
    input.HasSupportNormal = true;
    input.HasMoveInput = true;
    constexpr float HorizontalStep{5.5F / 60.0F};
    const float riseStep{HorizontalStep * std::tan(SlopeRadians)};

    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};
    // 融合档的口径：身体高度由位移层给出，显示根只吸收离散跳变、不追脚。
    config.RootFollowFeet = false;

    // 先站定：脚落到自己的支撑面，根进稳态。
    for (int tick{0}; tick < 30; ++tick)
    {
        input.Position = Vec3{input.Position.X, ground.Height, 0.0F};
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
    }
    const float settledRoot{debug.RootOffset};

    // 冲刺上 32° 坡（水平 9.2 cm / 坡升 5.7 cm 每 tick）：根必须**不动**。
    for (int tick{0}; tick < 60; ++tick)
    {
        input.Position = Vec3{input.Position.X + HorizontalStep, 0.0F, 0.0F};
        ground.Height += riseStep;
        input.Position = Vec3{input.Position.X, ground.Height, 0.0F};
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
        EXPECT_LT(std::fabs(debug.RootOffset - settledRoot), 0.01F) << "tick " << tick;
    }
}

/**
 * @brief 一级台阶（身体 +0.18 m、地面同时 +0.18 m）整段吸进显示根，随后按限速释放。
 *
 * 这是"身体贴地、姿态连续"的分工：身体是地形的一个精确分段函数，可见高度靠显示根摊开。
 * 也锁住向下跨级（@c MaxRootRise）与逐脚 IK 的配合：脚不许悬空。
 */
TEST(FootGrounding, StepIsAbsorbedByTheDisplayRoot)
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
    FlatGround ground{};
    ground.Height = LowestSole(pose, skeleton) - 0.05F;

    GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};
    input.SupportNormal = Vec3{0.0F, 1.0F, 0.0F};
    input.HasSupportNormal = true;
    input.HasMoveInput = true;

    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};
    config.RootFollowFeet = false;
    config.MaxRootLower = 0.30F;
    config.MaxRootRise = 0.30F;
    config.MaxFootLift = 0.36F;
    config.MaxFootLower = 0.36F;

    // 平地走 30 tick，建立"上一帧状态"与根的稳态。
    for (int tick{0}; tick < 30; ++tick)
    {
        input.Position = Vec3{input.Position.X + (1.0F / 60.0F), ground.Height, 0.0F};
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
    }
    const float settledRoot{debug.RootOffset};

    // 跨上一级 0.18 m：身体与地面一起跳。
    ground.Height += 0.18F;
    input.Position = Vec3{input.Position.X + (1.0F / 60.0F), ground.Height, 0.0F};
    pose = PoseFromFrame(database, 0U);
    UpdateGrounding(state, config, input, skeleton, pose, debug);
    // 同帧吸收：根 ≈ −0.18（相对跳变前），可见高度不跳。
    EXPECT_NEAR(debug.RootOffset - settledRoot, -0.18F, 0.03F) << "跨级那一帧必须同帧吸收";

    // 之后的释放是连续的：单帧变化远小于一级。
    float previous{debug.RootOffset};
    float maxReleaseStep{0.0F};
    for (int tick{0}; tick < 90; ++tick)
    {
        input.Position = Vec3{input.Position.X + (1.0F / 60.0F), ground.Height, 0.0F};
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
        maxReleaseStep = std::max(maxReleaseStep, std::fabs(debug.RootOffset - previous));
        previous = debug.RootOffset;
    }
    // 释放速率的上界是 RootRiseRateMps（1.6 m/s ⇒ 0.027 m/tick）加余量。
    EXPECT_LT(maxReleaseStep, 0.05F) << "释放必须连续";
    EXPECT_NEAR(debug.RootOffset, settledRoot, 0.02F) << "释放完必须回到稳态";
    // 脚踩在自己的支撑面上（显示根吸收之后由逐脚 IK 兜住）。
    for (std::uint32_t foot{0U}; foot < debug.FootCount; ++foot)
    {
        EXPECT_LT(std::fabs(debug.Clearance[foot]), 0.05F) << "foot " << foot;
    }
}

/**
 * @brief 软吸附：摆动脚落地前按曲线**持续下探**，不是接触窗口边上的一脚硬拽。
 *
 * 旧口径只在鞋底进入接触窗口（4 cm）之后才把脚下放，且那一下还挂在 40 ms 低通上：玩家
 * 看到的是"脚先悬着、接触那一帧被拽下去"。软吸附把落位目标提前到离地 @c SoftAttachMeters，
 * 权重按 smoothstep 从 0 涨到 1，因此**每一帧的位移都是有界的**，总位移仍然到位。
 */
TEST(FootGrounding, SwingFootDescendsGraduallyBeforeContact)
{
    MotionDatabase database{};
    ASSERT_TRUE(BuildAnimationDatabase(database).Success);
    const Skeleton& skeleton{database.SkeletonData};
    Pose pose{PoseFromFrame(database, 0U)};
    ASSERT_TRUE(pose.IsValid(skeleton.Joints.size()));

    MotionReport report{};
    report.FootCount = 2U;
    report.Feet[0].Phase = FootPhase::Swing;
    report.Feet[1].Phase = FootPhase::Swing;
    FlatGround ground{};
    // 鞋底下方 0.15 m：够不着但不远，正好落在软吸附窗口里。
    ground.Height = LowestSole(pose, skeleton) - 0.15F;

    GroundingInput input{MakeInput(report, ground, 1.0F / 60.0F)};
    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};
    config.RootFollowFootDemand = false;
    config.RootFollowFeet = false;
    // 只测**脚**的软吸附：关掉整具姿态的兜底（两脚都悬空时它会拿根去够地，掩盖单脚修正）。
    config.EnableHoverFallback = false;
    config.SoftAttachMeters = 0.30F;
    config.SoftAttachDelaySeconds = 0.02F;
    config.MaxFootLower = 0.30F;

    // 落位权重按**下落进度**给（0 = 刚到最高点，1 = 落地）：先跑一帧让状态记下当前鞋底高度，
    // 再把峰值抬到当前位置之上 10 cm，等价于"这次摆动已经下探了 10 cm、离地还有 15 cm"。
    {
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
    }
    state.Feet[0].SwingPeakSoleY += 0.10F;

    float previous{debug.Lift[0]};
    float maxStep{0.0F};
    for (int tick{0}; tick < 60; ++tick)
    {
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
        maxStep = std::max(maxStep, std::fabs(debug.Lift[0] - previous));
        previous = debug.Lift[0];
    }
    // 软吸附权重确实长起来了，脚也确实开始往下探。
    EXPECT_GT(debug.SoftAttach[0], 0.30F) << "落地前的权重必须长起来";
    EXPECT_LT(debug.Lift[0], -0.005F) << "摆动脚必须往下探";
    // 每一帧的位移都是有界的：软吸附是"逐帧下探"，硬吸附会是一帧到位（0.15 m）。
    // 剩下的量由身体需求（见下一条用例）先付掉——腿长夹紧时脚本来也够不着。
    EXPECT_LT(maxStep, 0.06F) << "单帧下探量必须有界（硬吸附会是一帧到位）";
}

/**
 * @brief 屋脊（12° 上坡紧接 12° 下坡）横穿：脚不许被"落位"到坡面以下，也不许单帧跳。
 *
 * 用户的复现输入是"侧对斜坡按住 A/D 走上去，斜坡度数从 +12° 翻到 −12°"：脚掌跨在屋脊上、
 * 支撑面在同一帧里翻面。两个真实缺陷都在这条路径上出现：
 *
 *   1. **单点落位探针从 @c FootSolePoint 出发**（趾/跟骨中点 + 世界竖直偏移）：脚掌一俯仰就
 *      和可见鞋底差 6 cm，向上的探针窗口被吃光，探针穿过自己的坡面打到下面的世界地面，
 *      `need` 变成"再往下落 7 cm"——脚被埋进坡面，而三点残差按可见鞋底量报 0 mm 穿透。
 *   2. **摆动脚下降由三条门限通道各写一次**：屋脊上先按权重只下 1.7 cm，下一 tick 跨进
 *      6 cm 门限就一步给到 5.8 cm——单帧 4.8 cm 的"脚被猛吸到地上"。
 *
 * 这条用例把两件事一起锁住：残差不出 ±3 cm（不埋不悬空），世界脚位单帧不超过 2 cm。
 */
TEST(FootGrounding, RidgeCrossingKeepsFeetOnTheSurface)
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

    // 32° 是回归能证明的档：旧口径在这条路径上把脚埋进坡面 6.8 cm（12° 只是同一形状的轻档）。
    constexpr float SlopeRadians{32.0F * 3.14159265F / 180.0F};
    RidgeGround ground{};
    ground.RidgeX = 0.0F;
    ground.Tangent = std::tan(SlopeRadians);
    ground.PeakHeight = LowestSole(pose, skeleton) + 0.40F;

    GroundingInput input{MakeInput(report, FlatGround{}, 1.0F / 60.0F)};
    input.Probe = RidgeProbe;
    input.ProbeUserData = &ground;
    input.HasMoveInput = true;

    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};
    // 融合档的口径：可见鞋底、坡面追最低脚、身体按脚部需求跟随。
    config.UseMeshSole = true;
    config.RootFollowFeetOnSlopesOnly = true;
    config.RootReferenceLowestFoot = true;
    config.RootFollowFootDemand = true;
    config.MaxRootLower = 0.30F;
    config.MaxRootRise = 0.30F;
    config.MaxFootLift = 0.36F;
    config.MaxFootLower = 0.36F;
    config.ContactSlipMps = 0.30F;

    constexpr float HorizontalStep{0.54F / 60.0F};
    constexpr std::uint32_t SettleTicks{30U};
    float previousSole[Anim::MaxFeet]{};
    bool hasPreviousSole[Anim::MaxFeet]{};
    float maxSoleStep{0.0F};
    float maxStanceClearance{0.0F};
    float maxBurial{0.0F};
    float maxVisibleStep{0.0F};
    float previousVisible{0.0F};
    bool hasVisible{false};
    float x{-0.6F};
    for (std::uint32_t tick{0U}; tick < 420U; ++tick)
    {
        x += HorizontalStep;
        const float bodyY{RidgeSurface(ground, x)};
        input.Position = Vec3{x, bodyY, 0.0F};
        input.SupportNormal =
            Normalize(Vec3{((x < ground.RidgeX) ? 1.0F : -1.0F) * ground.Tangent, 1.0F, 0.0F}, Vec3{0.0F, 1.0F, 0.0F});
        input.HasSupportNormal = true;
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
        const float visible{bodyY + debug.RootOffset};
        if ((tick >= SettleTicks) && hasVisible)
        {
            maxVisibleStep = std::max(maxVisibleStep, std::fabs(visible - previousVisible));
        }
        previousVisible = visible;
        hasVisible = true;
        for (std::uint32_t foot{0U}; foot < debug.FootCount; ++foot)
        {
            if (tick < SettleTicks)
            {
                previousSole[foot] = debug.SoleWorld[foot].Y;
                hasPreviousSole[foot] = true;
                continue;
            }
            if (hasPreviousSole[foot])
            {
                maxSoleStep = std::max(maxSoleStep, std::fabs(debug.SoleWorld[foot].Y - previousSole[foot]));
            }
            previousSole[foot] = debug.SoleWorld[foot].Y;
            hasPreviousSole[foot] = true;
            // 支撑相必须贴在自己的支撑面上；摆动脚允许在空中（那条路径的约束是"落点连续"，
            // 静止姿势横移不产生摆动弧，拿它去卡悬空量只会测到"摆动还没结束"）。
            if (debug.Phase[foot] == GroundingPhase::Stance)
            {
                maxStanceClearance = std::max(maxStanceClearance, std::fabs(debug.Clearance[foot]));
            }
            // **任何**相位都不许埋进坡面：单点落位打穿时脚会沉到地面以下 6–7 cm。
            maxBurial = std::max(maxBurial, -debug.Clearance[foot]);
        }
    }
    // 支撑脚必须贴在自己的支撑面上（旧实现屋脊上实测 7.5 cm 埋入 / 4.8 cm 单帧砸下）。
    EXPECT_LT(maxStanceClearance, 0.030F) << "屋脊两侧的支撑脚必须贴在自己的支撑面上";
    EXPECT_LT(maxBurial, 0.030F) << "任何相位的脚都不许埋进坡面";
    // 世界脚位单帧不得跳：单点落位打穿时的"再往下落 7 cm"与门限接管的 4.8 cm 都在这里现形。
    // 2.5 cm 的上界：理想坡升是 0.9 cm/tick（0.54 m/s × tan32°），脚掌在屋脊上翻过棱线时
    // 鞋底中点还要跟着转，留到 2.5 cm 仍比回退值（4.8–7 cm 的单帧砸下/埋入）紧一倍。
    EXPECT_LT(maxSoleStep, 0.025F) << "脚在世界里的单帧位移必须有界";
    // 可见高度（身体 + 显示根）只允许坡度级的连续变化。
    EXPECT_LT(maxVisibleStep, 0.025F) << "可见高度的单帧变化必须有界";
}

TEST(FootGrounding, SupportMemoryHoldsTargetWhenTheProbeDropsOut)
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

    // 32° 上坡：身体比支撑面低 8 cm，脚因此被压进坡面（抬脚量 8 cm 量级）。用 8 cm 而不是
    // 2 cm：接触窗口（4 cm）之外的脚不会被闩成支撑相，抬脚量就完全由落位通道给出——正是
    // 失效帧里会塌掉的那条路径。
    constexpr float Tangent{0.6249F};
    constexpr float BodyBelow{0.08F};
    constexpr float Step{1.0F / 60.0F};
    constexpr float Speed{1.07F};

    // 身体高度按**绑定姿势的最低鞋底**换算：只按模型原点摆位时，Idle 的鞋底本来就在
    // 原点上方几厘米，2 cm 的"压进坡面"会被这个常量吃掉。
    const float soleOffset{LowestSole(pose, skeleton)};

    RampGround ground{};
    ground.Tangent = Tangent;
    GroundingInput input{};
    input.Probe = RampProbe;
    input.ProbeUserData = &ground;
    input.Report = &report;
    input.Yaw = 0.0F;
    input.Velocity = Vec3{Speed, 0.0F, 0.0F};
    input.HasMoveInput = true;
    input.DeltaSeconds = Step;
    input.HasSupportNormal = true;
    input.SupportNormal = Normalize(Vec3{-Tangent, 1.0F, 0.0F}, UpAxis);

    GroundingState state{};
    GroundingDebug debug{};
    GroundingConfig config{};

    float x{0.0F};
    const auto stepSimulation = [&](bool InBlind)
    {
        ground.Blind = InBlind;
        x += Speed * Step;
        input.Position = Vec3{x, (x * Tangent) - soleOffset - BodyBelow, 0.0F};
        pose = PoseFromFrame(database, 0U);
        UpdateGrounding(state, config, input, skeleton, pose, debug);
    };

    // 收敛：脚掌转到坡面、抬脚量稳定。
    for (std::uint32_t tick{0U}; tick < 180U; ++tick)
    {
        stepSimulation(false);
    }
    ASSERT_GT(debug.FootCount, 0U);
    const float settledLift{debug.Lift[0U]};
    const float settledPitch{debug.PitchWeight[0U]};
    EXPECT_GT(settledLift, 0.02F) << "脚被压进坡面时抬脚量必须为正";
    EXPECT_GT(settledPitch, 0.80F) << "32° 坡上的支撑脚必须转到坡面朝向";

    // 探针整帧打空 8 个 tick（0.13 s，落在 0.20 s 的记忆窗口内）：目标必须**保持**，
    // 而不是塌到 0。旧口径的抬脚量按 40 ms 半衰期衰减，8 个 tick 后只剩 7%。
    float previousLift{settledLift};
    float previousPitch{settledPitch};
    for (std::uint32_t tick{0U}; tick < 8U; ++tick)
    {
        stepSimulation(true);
        EXPECT_TRUE(debug.UsedSupportMemory[0U]) << "打空帧必须标记为走支撑记忆";
        EXPECT_LT(std::fabs(debug.Lift[0U] - previousLift), 0.020F) << "打空帧的抬脚量必须连续";
        EXPECT_LT(std::fabs(debug.PitchWeight[0U] - previousPitch), 0.15F) << "打空帧的脚掌朝向必须连续";
        previousLift = debug.Lift[0U];
        previousPitch = debug.PitchWeight[0U];
    }
    EXPECT_GT(debug.Lift[0U], settledLift - 0.020F) << "探针失效时抬脚量不许塌掉";
    EXPECT_GT(debug.PitchWeight[0U], settledPitch - 0.15F) << "探针失效时脚掌不许放平再抬起";

    // 探针恢复：目标回到测量值，全程仍然连续（没有"失而复得"的硬吸附）。
    float maxRecoveryStep{0.0F};
    previousLift = debug.Lift[0U];
    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        stepSimulation(false);
        maxRecoveryStep = std::max(maxRecoveryStep, std::fabs(debug.Lift[0U] - previousLift));
        previousLift = debug.Lift[0U];
    }
    EXPECT_FALSE(debug.UsedSupportMemory[0U]) << "探针恢复后不再使用支撑记忆";
    EXPECT_LT(maxRecoveryStep, 0.030F) << "探针恢复时抬脚量必须连续";
}
