// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Runtime.cpp
 * @brief 动画运行时调度与单帧姿态管线。
 */

#include <Animation/Runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace
{
    using namespace Cbl::Anim;

    [[nodiscard]] std::uint32_t FindIdleFrame(const MotionDatabase& InDatabase) noexcept
    {
        for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
        {
            if (HasTag(InDatabase.Frames[frame].Tags, ClipTag::Idle))
            {
                return frame;
            }
        }
        return 0U;
    }

    [[nodiscard]] Vec3 FootReference(const Pose& InPose, const FootDefinition& InFoot) noexcept
    {
        if ((InFoot.Toe >= 0) && (InFoot.Heel >= 0))
        {
            return ((InPose.JointPosition(InFoot.Toe) + InPose.JointPosition(InFoot.Heel)) * 0.5F) + InFoot.SoleOffset;
        }
        if (InFoot.Toe >= 0)
        {
            return InPose.JointPosition(InFoot.Toe) + InFoot.SoleOffset;
        }
        if (InFoot.Heel >= 0)
        {
            return InPose.JointPosition(InFoot.Heel) + InFoot.SoleOffset;
        }
        return InPose.JointPosition(InFoot.Ankle) + InFoot.SoleOffset;
    }

    /** 8 个等角方向采样上的周期性 Catmull-Rom 权重；端点导数非零，跨 45° 锚点 C1。 */
    struct CatmullRomWeights
    {
        float Previous{0.0F};
        float Lower{0.0F};
        float Upper{0.0F};
        float Next{0.0F};
    };

    [[nodiscard]] CatmullRomWeights MakeCatmullRomWeights(float InT) noexcept
    {
        const float t{Clamp(InT, 0.0F, 1.0F)};
        const float t2{t * t};
        const float t3{t2 * t};
        CatmullRomWeights weights{};
        weights.Previous = (-0.5F * t) + t2 - (0.5F * t3);
        weights.Lower = 1.0F - (2.5F * t2) + (1.5F * t3);
        weights.Upper = (0.5F * t) + (2.0F * t2) - (1.5F * t3);
        weights.Next = (-0.5F * t2) + (0.5F * t3);
        return weights;
    }

    /** 把四元数翻到参考四元数的同一半球，避免加权和走远路。 */
    [[nodiscard]] Quat AlignQuaternion(const Quat& InReference, const Quat& InValue) noexcept
    {
        return (Dot(InReference, InValue) < 0.0F) ? -InValue : InValue;
    }

    [[nodiscard]] bool QueryIsFinite(const MotionQuery& InQuery) noexcept
    {
        return IsFinite(InQuery.Position) && IsFinite(InQuery.Velocity) && std::isfinite(InQuery.Yaw) &&
               std::isfinite(InQuery.YawRate) && std::isfinite(InQuery.DeltaSeconds) &&
               std::isfinite(InQuery.TimeScale);
    }

    inline constexpr std::uint32_t RuntimeStateMagic{0x524D4243U};  // "CBMR"

    /** 固定状态标签：@ref MotionRuntime::SaveState / @ref MotionRuntime::LoadState 只接受这一种布局。 */
    inline constexpr std::uint32_t RuntimeStateTag{6U};

    void WriteLocalPose(const Pose& InPose, ByteWriter& InOutWriter)
    {
        InOutWriter.U32(static_cast<std::uint32_t>(InPose.Local.size()));
        for (const Transform& transform : InPose.Local)
        {
            InOutWriter.F32(transform.Translation.X);
            InOutWriter.F32(transform.Translation.Y);
            InOutWriter.F32(transform.Translation.Z);
            InOutWriter.F32(transform.Rotation.X);
            InOutWriter.F32(transform.Rotation.Y);
            InOutWriter.F32(transform.Rotation.Z);
            InOutWriter.F32(transform.Rotation.W);
            InOutWriter.F32(transform.Scale.X);
            InOutWriter.F32(transform.Scale.Y);
            InOutWriter.F32(transform.Scale.Z);
        }
    }

    [[nodiscard]] bool ReadLocalPose(ByteReader& InOutReader, const Skeleton& InSkeleton, Pose& OutPose)
    {
        std::uint32_t jointCount{0U};
        if (!InOutReader.U32(jointCount) || (jointCount != InSkeleton.Joints.size()))
        {
            return false;
        }
        OutPose.Local.resize(jointCount);
        for (Transform& transform : OutPose.Local)
        {
            if (!InOutReader.F32(transform.Translation.X) || !InOutReader.F32(transform.Translation.Y) ||
                !InOutReader.F32(transform.Translation.Z) || !InOutReader.F32(transform.Rotation.X) ||
                !InOutReader.F32(transform.Rotation.Y) || !InOutReader.F32(transform.Rotation.Z) ||
                !InOutReader.F32(transform.Rotation.W) || !InOutReader.F32(transform.Scale.X) ||
                !InOutReader.F32(transform.Scale.Y) || !InOutReader.F32(transform.Scale.Z))
            {
                return false;
            }
        }
        OutPose.ComputeGlobals(InSkeleton);
        return true;
    }
}  // namespace

namespace Cbl::Anim
{
    bool MotionRuntime::Initialize(MotionDatabase&& InDatabase, const RuntimeConfig& InConfig) noexcept
    {
        Reset();
        Database = std::move(InDatabase);
        Config = InConfig;
        if (!Database.IsValid())
        {
            DatabaseValid = false;
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::NoDatabase);
            return false;
        }
        DatabaseValid = true;
        if (Config.SearchRateHz <= 1.0F)
        {
            Config.SearchRateHz = 1.0F;
        }
        Config.Search.LongHorizon = Config.EnableLongHorizon;

        const std::size_t jointCount{Database.SkeletonData.Joints.size()};
        WorkingPose.Resize(jointCount);
        FinalPose.Resize(jointCount);
        QueryPose.Resize(jointCount);
        History.Initialize(8U, jointCount);
        QueryHistory.Initialize(8U, jointCount);
        Transition.Initialize(jointCount);
        TransitionOldPose = Pose{};
        BeginTransition = false;
        BlendActive = false;
        SnapTransitionActive = false;
        LocomotionDirectionSnapped = false;
        FootLocks.Initialize(static_cast<std::uint32_t>(Database.SkeletonData.Feet.size()));
        Rebase.Reset();
        Ledger.Reset();
        CurrentFrameIndex = FindIdleFrame(Database);
        FrameAlpha = 0.0F;
        SearchAccumulator = 0.0F;
        SearchCooldown = 0U;
        Initialized = true;
        WasGrounded = false;
        TransitionStartedThisTick = false;
        LastSearch = SearchResult{};

        if (!SampleFrame(CurrentFrameIndex, 0.0F, FinalPose))
        {
            Initialized = false;
            return false;
        }
        History.Push(FinalPose);
        QueryPose = FinalPose;
        QueryHistory.Push(QueryPose);
        Report = MotionReport{};
        Report.SelectedClip = FinalPose.IsValid(jointCount) ? Database.Frames[CurrentFrameIndex].ClipIndex : 0U;
        Report.SelectedFrame = CurrentFrameIndex;
        Report.PreviousFrame = CurrentFrameIndex;
        return true;
    }

    void MotionRuntime::Reset() noexcept
    {
        Initialized = false;
        DatabaseValid = false;
        WorkingPose = Pose{};
        FinalPose = Pose{};
        QueryPose = Pose{};
        History.Clear();
        QueryHistory.Clear();
        Transition.Reset();
        TransitionOldPose = Pose{};
        BeginTransition = false;
        BlendActive = false;
        SnapTransitionActive = false;
        LocomotionDirectionSnapped = false;
        BlendElapsedSeconds = 0.0F;
        FootLocks.Reset();
        Rebase.Reset();
        Ledger.Reset();
        Report = MotionReport{};
        LastSearch = SearchResult{};
        CurrentFrameIndex = 0U;
        PreviousFrameIndex = 0U;
        FrameAlpha = 0.0F;
        SearchAccumulator = 0.0F;
        SearchCooldown = 0U;
        WasGrounded = false;
        TransitionStartedThisTick = false;
        ForceSwitch = false;
        PreviousAnchorWorld.fill(Vec3{});
        PreviousAnchorValid.fill(false);
        // 连续方向层的平滑角同样属于「一次运行的状态」：不清掉的话，Restart/换库后的首帧
        // 会沿用上次的角，按 3–6.5 rad/s 转过去而不是立即对齐。
        LocomotionBlendAngle = 0.0F;
        LocomotionBlendAngleValid = false;
        BlendFootSupport.fill(0.0F);
        BlendFootSupportValid = false;
        WasContinuousBlend = false;
    }

    bool MotionRuntime::Restart(const RuntimeConfig& InConfig) noexcept
    {
        MotionDatabase database{std::move(Database)};
        return Initialize(std::move(database), InConfig);
    }

    void MotionRuntime::SetLod(std::uint32_t InLodLevel) noexcept
    {
        Config.LodLevel = std::min(InLodLevel, 3U);
    }

    void MotionRuntime::SetLocomotionBlend(const LocomotionBlendConfig& InConfig) noexcept
    {
        Config.LocomotionBlend = InConfig;
        LocomotionBlendAngle = 0.0F;
        LocomotionBlendAngleValid = false;
    }

    void MotionRuntime::SetRunLocomotionBlend(const LocomotionBlendConfig& InConfig) noexcept
    {
        Config.RunLocomotionBlend = InConfig;
        LocomotionBlendAngle = 0.0F;
        LocomotionBlendAngleValid = false;
    }

    const LocomotionBlendConfig* MotionRuntime::ActiveLocomotionBlend() const noexcept
    {
        const MotionFrame* frame{CurrentFrame()};
        if (frame == nullptr)
        {
            return nullptr;
        }
        if (HasTag(frame->Tags, ClipTag::Walk))
        {
            return &Config.LocomotionBlend;
        }
        if (HasTag(frame->Tags, ClipTag::Jog) || HasTag(frame->Tags, ClipTag::Run))
        {
            return &Config.RunLocomotionBlend;
        }
        return nullptr;
    }

    bool MotionRuntime::IsContinuousLocomotionActive(const MotionQuery& InQuery) const noexcept
    {
        const LocomotionBlendConfig* active{ActiveLocomotionBlend()};
        if (active == nullptr)
        {
            return false;
        }
        if ((active == &Config.RunLocomotionBlend) && ((InQuery.Flags & MotionQueryFlagRun) == 0U))
        {
            return false;
        }
        const LocomotionBlendConfig& blend{*active};
        if (!blend.Enabled || Database.Clips.empty())
        {
            return false;
        }
        const MotionFrame* frame{CurrentFrame()};
        if ((frame == nullptr) || (InQuery.Flags & MotionQueryFlagLocomotion) == 0U)
        {
            return false;
        }
        // 宿主标签覆盖只在当前片段满足标签时允许：Run 的 Jog|Loop 可以继续走
        // 8 向层；one-shot 的 Sprint/RunEnter 标签则不能用循环姿态覆盖。
        if ((InQuery.RequiredClipTags & frame->Tags) != InQuery.RequiredClipTags)
        {
            return false;
        }
        if ((InQuery.ExcludedClipTags & frame->Tags) != 0U)
        {
            return false;
        }
        constexpr std::uint32_t turnFlags{MotionQueryFlagTurnLeft | MotionQueryFlagTurnRight | MotionQueryFlagTurn90 |
                                          MotionQueryFlagTurn180};
        if ((InQuery.Flags & turnFlags) != 0U)
        {
            return false;
        }
        const float speed{Length(Vec3{InQuery.Velocity.X, 0.0F, InQuery.Velocity.Z})};
        if (speed < blend.MinSpeedMps)
        {
            return false;
        }
        for (const std::uint32_t clipIndex : blend.ClipIndices)
        {
            if ((clipIndex >= Database.Clips.size()) || (Database.Clips[clipIndex].FrameCount == 0U))
            {
                return false;
            }
        }
        return true;
    }

    bool MotionRuntime::MaySearchThisTick(const MotionQuery& InQuery, float InDeltaSeconds) const noexcept
    {
        if (!Initialized || !DatabaseValid)
        {
            return false;
        }
        const float delta{Clamp(InDeltaSeconds, 0.0F, 0.1F)};
        if (!(delta > 0.0F) || !QueryIsFinite(InQuery))
        {
            return false;
        }
        // Teleport/Reset 在 Tick 开头清冷却与过渡；保守地让宿主重建一次完整查询。
        if ((InQuery.Flags & (MotionQueryFlagTeleport | MotionQueryFlagReset)) != 0U)
        {
            return true;
        }
        if (BlendActive || (Config.LodLevel >= 2U) || IsContinuousLocomotionActive(InQuery))
        {
            return false;
        }
        // Tick 在判定前先自减冷却，再把 delta 加进累加器；这里模拟同一步。
        const std::uint32_t cooldown{(SearchCooldown > 0U) ? (SearchCooldown - 1U) : 0U};
        if (cooldown != 0U)
        {
            return false;
        }
        const float searchPeriod{1.0F / std::max(Config.SearchRateHz, 1.0F)};
        return (SearchAccumulator + delta) >= searchPeriod;
    }

    const MotionFrame* MotionRuntime::CurrentFrame() const noexcept
    {
        return Database.GetFrame(CurrentFrameIndex);
    }

    bool MotionRuntime::SampleFrame(std::uint32_t InFrame,
                                    float InAlpha,
                                    Pose& OutPose,
                                    bool InComputeGlobals) const noexcept
    {
        const MotionFrame* frame{Database.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return false;
        }
        const ClipInfo& clip{Database.Clips[frame->ClipIndex]};
        std::uint32_t nextIndex{InFrame + 1U};
        if (nextIndex >= (clip.FirstFrame + clip.FrameCount))
        {
            if (clip.Looping)
            {
                nextIndex = clip.FirstFrame;
            }
            else
            {
                nextIndex = InFrame;
            }
        }
        const MotionFrame* next{Database.GetFrame(nextIndex)};
        SamplePose(frame->Local, (next != nullptr) ? &next->Local : nullptr, InAlpha, OutPose);
        if (Config.EnableRootMotionExtraction && (clip.RootPolicy == RootMotionPolicy::Extract))
        {
            // 与 O3DE 的 CompensateForMotionExtraction 同义：姿势只保留原地姿态，
            // 水平根位移交给宿主消费 MotionReport::RootDelta；垂直方向留给地面吸附。
            // 注意必须在**插值前**逐帧剥离：先采样再减当前帧 RootPosition，会在循环末帧
            // 因为根平移插值到下一循环起点而产生反向大跳。
            const std::int32_t rootJoint{Database.SkeletonData.RootJoint};
            if ((rootJoint >= 0) && (static_cast<std::size_t>(rootJoint) < OutPose.Local.size()) &&
                (static_cast<std::size_t>(rootJoint) < frame->Local.size()))
            {
                const auto strippedRoot = [](const MotionFrame& InFrame, const std::size_t InRoot)
                {
                    Vec3 translation{InFrame.Local[InRoot].Translation};
                    translation.X -= InFrame.RootPosition.X;
                    translation.Z -= InFrame.RootPosition.Z;
                    return translation;
                };
                const Vec3 from{strippedRoot(*frame, static_cast<std::size_t>(rootJoint))};
                const Vec3 to{((next != nullptr) && (static_cast<std::size_t>(rootJoint) < next->Local.size()))
                                  ? strippedRoot(*next, static_cast<std::size_t>(rootJoint))
                                  : from};
                const float alpha{Clamp(InAlpha, 0.0F, 1.0F)};
                Transform& root{OutPose.Local[static_cast<std::size_t>(rootJoint)]};
                root.Translation.X = Lerp(from.X, to.X, alpha);
                root.Translation.Z = Lerp(from.Z, to.Z, alpha);
            }
        }
        if (InComputeGlobals)
        {
            OutPose.ComputeGlobals(Database.SkeletonData);
            return OutPose.IsValid(Database.SkeletonData.Joints.size());
        }
        return OutPose.Local.size() == Database.SkeletonData.Joints.size();
    }

    void MotionRuntime::AdvanceFrameAt(std::uint32_t& InOutFrame,
                                       float& InOutAlpha,
                                       float InDeltaSeconds,
                                       float InPlaybackScale) noexcept
    {
        const MotionFrame* frame{Database.GetFrame(InOutFrame)};
        if ((frame == nullptr) || !(InDeltaSeconds > 0.0F))
        {
            return;
        }
        const ClipInfo& clip{Database.Clips[frame->ClipIndex]};
        const float advance{InDeltaSeconds * Database.FrameRate * std::max(0.0F, InPlaybackScale)};
        if (!(advance > 0.0F))
        {
            return;
        }
        InOutAlpha += advance;
        std::uint32_t guard{0U};
        while ((InOutAlpha >= 1.0F) && (guard < 4096U))
        {
            InOutAlpha -= 1.0F;
            ++guard;
            std::uint32_t next{InOutFrame + 1U};
            if (next >= (clip.FirstFrame + clip.FrameCount))
            {
                if (clip.Looping)
                {
                    next = clip.FirstFrame;
                }
                else
                {
                    InOutAlpha = 0.0F;
                    InOutFrame = clip.FirstFrame + clip.FrameCount - 1U;
                    // one-shot 到达末帧后不要等下一次搜索，否则会冻结 1–2 帧。
                    SearchCooldown = 0U;
                    SearchAccumulator = 1.0F;
                    break;
                }
            }
            InOutFrame = next;
        }
    }

    void MotionRuntime::AdvanceFrame(float InDeltaSeconds, float InPlaybackScale) noexcept
    {
        AdvanceFrameAt(CurrentFrameIndex, FrameAlpha, Paused ? 0.0F : InDeltaSeconds, InPlaybackScale);
    }

    /**
     * @brief 用当前 Walk 片段的归一化相位采样 8 个方向循环，按局部速度方向插值。
     *
     * 只替换动画姿态；当前 frame 仍作为状态/脚相/根 delta 的主参考。方向段用
     * 周期性 Catmull-Rom，45° 锚点位置与速度都连续，360° 换向没有接缝。
     */
    bool MotionRuntime::BuildContinuousLocomotionPose(const MotionQuery& InQuery, Pose& OutPose) noexcept
    {
        const MotionFrame* frame{CurrentFrame()};
        if (frame == nullptr)
        {
            return false;
        }
        const LocomotionBlendConfig* activeBlend{ActiveLocomotionBlend()};
        if (activeBlend == nullptr)
        {
            return false;
        }
        const LocomotionBlendConfig& blend{*activeBlend};
        const ClipInfo& primaryClip{Database.Clips[frame->ClipIndex]};
        const float primaryTime{frame->Time + (FrameAlpha / std::max(Database.FrameRate, 1.0F))};
        const float phase{primaryClip.Duration > 1.0e-5F ? (primaryTime / primaryClip.Duration) : 0.0F};
        const float wrappedPhase{phase - std::floor(phase)};

        Vec3 direction{InQuery.Velocity};
        const Vec3 steering{InQuery.SteeringDirection.X, 0.0F, InQuery.SteeringDirection.Z};
        if (LengthSquared(steering) >= 1.0e-6F)
        {
            // 宿主给了意图方向：姿态立即跟输入，不受身体动量拖累。
            direction = steering;
        }
        else if (!blend.UseVelocity)
        {
            const TrajectorySample& sample{InQuery.Trajectory[0]};
            direction = Vec3{sample.Direction.X, 0.0F, sample.Direction.Y};
        }
        constexpr float TwoPi{6.283185307179586F};
        if (LengthSquared(direction) >= 1.0e-6F)
        {
            const float yaw{InQuery.Yaw};
            const Vec3 forward{std::sin(yaw), 0.0F, std::cos(yaw)};
            const Vec3 right{-std::cos(yaw), 0.0F, std::sin(yaw)};
            const float forwardDot{Dot(direction, forward)};
            const float leftDot{-Dot(direction, right)};
            float targetAngle{std::atan2(leftDot, forwardDot)};
            if (targetAngle < 0.0F)
            {
                targetAngle += TwoPi;
            }
            if (!LocomotionBlendAngleValid)
            {
                LocomotionBlendAngle = targetAngle;
                LocomotionBlendAngleValid = true;
            }
            else
            {
                const float targetDelta{std::remainder(targetAngle - LocomotionBlendAngle, TwoPi)};
                if (Config.UseInertialization && (blend.SnapAngleRadians > 0.0F) &&
                    (std::fabs(targetDelta) >= blend.SnapAngleRadians))
                {
                    // 大角度键位换向（A→D / W→S / WD→A）：直接切到目标方向，随后由
                    // inertialization 接管姿态。按速率扫会依次经过 W/S 等中间方向，
                    // 玩家看到的是“完整走了一圈八向动画”；这里只做一次换向过渡。
                    LocomotionBlendAngle = targetAngle;
                    LocomotionDirectionSnapped = true;
                }
                else
                {
                    // 小角度用小速率保持姿态平稳；45° 键位跳变仍按额外角度加速，
                    // 让 8 段权重真正扫过相邻的原生方向，而不是整体 pose crossfade。
                    constexpr float SmallAngle{0.2617993878F};  // 15°
                    const float extraAngle{std::max(0.0F, std::fabs(targetDelta) - SmallAngle)};
                    // 宿主给了“方向速率上限”（a_turn / v）时以它为准：步幅方向必须
                    // 跟得上身体速度，否则转向时脚会在世界里横拖。
                    const float rate{(InQuery.DirectionRateOverrideRadPerSec > 1.0e-4F)
                                         ? InQuery.DirectionRateOverrideRadPerSec
                                         : std::min(Config.LocomotionBlend.MaxDirectionRateRadPerSec +
                                                        (Config.LocomotionBlend.DirectionRateGain * extraAngle),
                                                    Config.LocomotionBlend.MaxDirectionRateLimitRadPerSec)};
                    const float maxStep{rate * std::max(InQuery.DeltaSeconds, 0.0F)};
                    LocomotionBlendAngle += (maxStep > 0.0F) ? std::clamp(targetDelta, -maxStep, maxStep) : targetDelta;
                    LocomotionBlendAngle = std::remainder(LocomotionBlendAngle, TwoPi);
                    if (LocomotionBlendAngle < 0.0F)
                    {
                        LocomotionBlendAngle += TwoPi;
                    }
                }
            }
        }
        else if (!LocomotionBlendAngleValid)
        {
            // 速度为 0 且还没建立过方向（刚起步第一帧）：先回到单片段目标。
            return false;
        }
        // 速度为 0 时保留上一方向，继续用同一组 8 段权重；不要在 W/S、A/D 反向过零时
        // 重置方向或让搜索接管，否则会出现 Idle/Bwd/Turn 乱跳。
        const float angle{LocomotionBlendAngle};
        std::uint32_t lower{0U};
        for (std::uint32_t index{1U}; index < blend.DirectionsRadians.size(); ++index)
        {
            if (blend.DirectionsRadians[index] <= angle)
            {
                lower = index;
            }
        }
        const std::uint32_t upper{static_cast<std::uint32_t>((lower + 1U) % blend.DirectionsRadians.size())};
        float lowerAngle{blend.DirectionsRadians[lower]};
        float upperAngle{blend.DirectionsRadians[upper]};
        if (upperAngle <= lowerAngle)
        {
            upperAngle += TwoPi;
        }
        float adjustedAngle{angle};
        if (adjustedAngle < lowerAngle)
        {
            adjustedAngle += TwoPi;
        }
        const float t{Clamp((adjustedAngle - lowerAngle) / std::max(upperAngle - lowerAngle, 1.0e-5F), 0.0F, 1.0F)};
        // 8 个等角方向采样上的周期性 Catmull-Rom：段内用前后邻居给出端点切线。
        // 两段线性/smoothstep 混合在 45° 锚点只能保证位置连续，姿态速度会换向；
        // 键盘 WA→W→WD 连过两个锚点时就是可见的折角/停顿。Catmull-Rom 让锚点
        // 两侧的切线由同一个 (next - previous) / 2 给出，360° 连续转向没有接缝。
        const CatmullRomWeights weights{MakeCatmullRomWeights(t)};
        const std::uint32_t previous{static_cast<std::uint32_t>((lower + 7U) % blend.DirectionsRadians.size())};
        const std::uint32_t next{static_cast<std::uint32_t>((lower + 2U) % blend.DirectionsRadians.size())};

        const auto frameOfClip = [this, wrappedPhase](std::uint32_t InClipIndex) noexcept -> const MotionFrame*
        {
            const ClipInfo& clip{Database.Clips[InClipIndex]};
            if (clip.FrameCount == 0U)
            {
                return nullptr;
            }
            const float position{wrappedPhase * static_cast<float>(clip.FrameCount)};
            const std::uint32_t local{static_cast<std::uint32_t>(std::floor(position)) % clip.FrameCount};
            return Database.GetFrame(clip.FirstFrame + local);
        };
        const auto sampleClip = [this, wrappedPhase](std::uint32_t InClipIndex, Pose& OutSampled) noexcept
        {
            const ClipInfo& clip{Database.Clips[InClipIndex]};
            if (clip.FrameCount == 0U)
            {
                return false;
            }
            const float position{wrappedPhase * static_cast<float>(clip.FrameCount)};
            const float alpha{position - std::floor(position)};
            const std::uint32_t local{static_cast<std::uint32_t>(std::floor(position)) % clip.FrameCount};
            return SampleFrame(clip.FirstFrame + local, alpha, OutSampled, false);
        };
        Pose& previousPose{BlendPrevPose};
        Pose& lowerPose{BlendLowerPose};
        Pose& upperPose{BlendUpperPose};
        Pose& nextPose{BlendNextPose};
        if (!sampleClip(blend.ClipIndices[previous], previousPose) ||
            !sampleClip(blend.ClipIndices[lower], lowerPose) || !sampleClip(blend.ClipIndices[upper], upperPose) ||
            !sampleClip(blend.ClipIndices[next], nextPose))
        {
            return false;
        }
        OutPose.Local.resize(Database.SkeletonData.Joints.size());
        const std::size_t joints{std::min({previousPose.Local.size(),
                                           lowerPose.Local.size(),
                                           upperPose.Local.size(),
                                           nextPose.Local.size(),
                                           Database.SkeletonData.Joints.size()})};
        for (std::size_t joint{0U}; joint < Database.SkeletonData.Joints.size(); ++joint)
        {
            if (joint < joints)
            {
                const Transform& a{previousPose.Local[joint]};
                const Transform& b{lowerPose.Local[joint]};
                const Transform& c{upperPose.Local[joint]};
                const Transform& d{nextPose.Local[joint]};
                OutPose.Local[joint].Translation = (a.Translation * weights.Previous) +
                                                   (b.Translation * weights.Lower) + (c.Translation * weights.Upper) +
                                                   (d.Translation * weights.Next);
                OutPose.Local[joint].Scale = (a.Scale * weights.Previous) + (b.Scale * weights.Lower) +
                                             (c.Scale * weights.Upper) + (d.Scale * weights.Next);

                // 四元数加权和先对齐到 b 的半球，再归一化。权重和恒为 1，端点
                // t=0/1 分别精确回到 b/c；归一化退化时回退到两段 slerp。
                const Quat reference{b.Rotation};
                const Quat qa{AlignQuaternion(reference, a.Rotation)};
                const Quat qc{AlignQuaternion(reference, c.Rotation)};
                const Quat qd{AlignQuaternion(reference, d.Rotation)};
                const Quat blended{qa * weights.Previous + reference * weights.Lower + qc * weights.Upper +
                                   qd * weights.Next};
                OutPose.Local[joint].Rotation = Normalize(blended, Slerp(reference, qc, t));
            }
            else
            {
                OutPose.Local[joint] = Transform{};
            }
        }
        // 逐脚支撑权重取同一组权重的加权和：纯方向锚点（t=0/1）精确回到该片段自己的
        // 相位；中间角度是“显示姿态里这几条片段各贡献多少支撑”，报告不再沿用主帧。
        BlendFootSupport.fill(0.0F);
        const MotionFrame* supportFrames[4]{
            frameOfClip(blend.ClipIndices[previous]),
            frameOfClip(blend.ClipIndices[lower]),
            frameOfClip(blend.ClipIndices[upper]),
            frameOfClip(blend.ClipIndices[next]),
        };
        const float supportWeights[4]{weights.Previous, weights.Lower, weights.Upper, weights.Next};
        for (std::uint32_t foot{0U}; foot < MaxFeet; ++foot)
        {
            float support{0.0F};
            for (std::size_t index{0U}; index < 4U; ++index)
            {
                const MotionFrame* supportFrame{supportFrames[index]};
                if ((supportFrame != nullptr) && (foot < supportFrame->FootCount) &&
                    (supportFrame->Feet[foot].Phase == FootPhase::Support))
                {
                    support += supportWeights[index];
                }
            }
            BlendFootSupport[foot] = Clamp(support, 0.0F, 1.0F);
        }
        BlendFootSupportValid = true;

        // Turn-in-Place：把 Lean 循环按**同一归一化相位**混进 8 向姿态。只对 Run
        // 的混合生效（Lean 片段正是 Jog 的同周期变体）；权重由 Tick 平滑。
        if ((TurnInPlaceBlend > 1.0e-3F) && (TurnInPlaceDirection != 0))
        {
            const std::size_t side{TurnInPlaceDirection > 0 ? 0U : 1U};
            const std::uint32_t leanClipIndex{blend.LeanClipIndices[side]};
            if ((leanClipIndex < Database.Clips.size()) && (activeBlend == &Config.RunLocomotionBlend))
            {
                const ClipInfo& leanClip{Database.Clips[leanClipIndex]};
                if (leanClip.FrameCount > 1U)
                {
                    // 用主片段的归一化相位映射到 Lean 片段的时长：两者周期接近但不
                    // 保证逐帧相等，按时间比例采样才能保持蹬地相位对齐。
                    const float leanPhase{
                        leanClip.Duration > 1.0e-5F ? (wrappedPhase * primaryClip.Duration / leanClip.Duration) : 0.0F};
                    const float wrappedLeanPhase{leanPhase - std::floor(leanPhase)};
                    const float position{wrappedLeanPhase * static_cast<float>(leanClip.FrameCount)};
                    const std::uint32_t local{static_cast<std::uint32_t>(std::floor(position)) % leanClip.FrameCount};
                    const float alpha{position - std::floor(position)};
                    if (SampleFrame(leanClip.FirstFrame + local, alpha, LeanPose, false) &&
                        (LeanPose.Local.size() == OutPose.Local.size()))
                    {
                        const float weight{Clamp(TurnInPlaceBlend, 0.0F, 1.0F)};
                        for (std::size_t joint{0U}; joint < OutPose.Local.size(); ++joint)
                        {
                            Transform& target{OutPose.Local[joint]};
                            const Transform& lean{LeanPose.Local[joint]};
                            target.Translation = Lerp(target.Translation, lean.Translation, weight);
                            target.Rotation = Slerp(target.Rotation, lean.Rotation, weight);
                            target.Scale = Lerp(target.Scale, lean.Scale, weight);
                        }
                    }
                }
            }
        }

        OutPose.ComputeGlobals(Database.SkeletonData);
        return OutPose.IsValid(Database.SkeletonData.Joints.size());
    }

    void MotionRuntime::SetPaused(bool InPaused) noexcept
    {
        Paused = InPaused;
    }

    void MotionRuntime::SetCurrentFrame(std::uint32_t InFrame) noexcept
    {
        if (!Initialized || !DatabaseValid || (InFrame >= Database.Frames.size()))
        {
            return;
        }
        // 与搜索切换一致：保留上一帧姿态作为 inertialization 的起点，
        // 让 Idle→Enter 这类宿主强制切换也走平滑过渡，而不是瞬间换姿势。
        const Pose* latest{History.Latest()};
        TransitionOldPose = (latest != nullptr) ? *latest : FinalPose;
        BeginTransition = Config.UseInertialization;
        // inertialization 的启动块在 if (BlendActive) 内：保留源帧并置 BlendActive，
        // 否则 BeginTransition 永远不会被消费，切换仍是瞬切。
        BlendSourceFrameIndex = CurrentFrameIndex;
        BlendSourceAlpha = FrameAlpha;
        BlendActive = true;
        BlendElapsedSeconds = 0.0F;
        CurrentFrameIndex = InFrame;
        PreviousFrameIndex = InFrame;
        FrameAlpha = 0.0F;
        SnapTransitionActive = false;
        const auto& frame{Database.Frames[InFrame]};
        Report.SelectedClip = frame.ClipIndex;
        Report.SelectedFrame = InFrame;
        Report.PreviousFrame = InFrame;
        Report.FrameTime = frame.Time;
    }

    void MotionRuntime::RequestSearch() noexcept
    {
        SearchCooldown = 0U;
        SearchAccumulator = 1.0F;
        ForceSwitch = true;
    }

    void MotionRuntime::SetForcedClip(std::uint32_t InClip) noexcept
    {
        if (Config.Search.ForcedClip == InClip)
        {
            return;
        }
        Config.Search.ForcedClip = InClip;
        CancelTransition();
    }

    void MotionRuntime::CancelTransition() noexcept
    {
        BlendActive = false;
        BlendElapsedSeconds = 0.0F;
        Transition.Reset();
        BeginTransition = false;
        SnapTransitionActive = false;
        LocomotionDirectionSnapped = false;
        RequestSearch();
    }

    void MotionRuntime::Tick(const MotionQuery& InQuery, float InDeltaSeconds) noexcept
    {
        if (!Initialized || !DatabaseValid)
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::NoDatabase);
            return;
        }
        const float delta{Clamp(InDeltaSeconds, 0.0F, 0.1F)};
        if (!(delta > 0.0F) || !QueryIsFinite(InQuery))
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::NonFiniteInput);
            return;
        }

        Report = MotionReport{};
        // 大角度直切只在本 tick 的连续方向层判定；上 tick 的值绝不能留到下一 tick。
        LocomotionDirectionSnapped = false;
        const bool teleport{(InQuery.Flags & MotionQueryFlagTeleport) != 0U};
        const bool resetRequested{(InQuery.Flags & MotionQueryFlagReset) != 0U};
        if (teleport || resetRequested)
        {
            Transition.Reset();
            BeginTransition = false;
            BlendActive = false;
            SnapTransitionActive = false;
            BlendElapsedSeconds = 0.0F;
            WasContinuousBlend = false;
            FootLocks.Reset();
            Ledger.Reset();
            SearchCooldown = 0U;
            WasGrounded = false;
            TransitionStartedThisTick = false;
            ForceSwitch = false;
        }

        SearchCooldown = (SearchCooldown > 0U) ? (SearchCooldown - 1U) : 0U;
        PreviousFrameIndex = CurrentFrameIndex;

        // Turn-in-Place 权重：宿主只给“想要多少”，运行时负责平滑与换向。
        {
            const float targetWeight{Clamp(InQuery.TurnInPlaceWeight, 0.0F, 1.0F)};
            const std::int32_t targetDirection{(InQuery.TurnInPlaceDirection > 0)   ? 1
                                               : (InQuery.TurnInPlaceDirection < 0) ? -1
                                                                                    : 0};
            const bool directionFlip{(targetDirection != 0) && (TurnInPlaceDirection != 0) &&
                                     (targetDirection != TurnInPlaceDirection)};
            if (directionFlip)
            {
                // 左右换向先把权重压回 0，再换片段：直接换会在同一相位交叉淡化出
                // 一个两侧同时倾斜的中间姿态。
                TurnInPlaceBlend = std::max(0.0F, TurnInPlaceBlend - (delta * 12.0F));
                if (TurnInPlaceBlend <= 0.0F)
                {
                    TurnInPlaceDirection = targetDirection;
                }
            }
            else
            {
                if (targetDirection != 0)
                {
                    TurnInPlaceDirection = targetDirection;
                }
                const float target{(targetDirection == 0) ? 0.0F : targetWeight};
                const float response{1.0F - std::exp2(-delta / 0.08F)};
                TurnInPlaceBlend += (target - TurnInPlaceBlend) * response;
                if (TurnInPlaceBlend < 1.0e-3F)
                {
                    TurnInPlaceBlend = 0.0F;
                }
            }
        }

        const bool turnLeftRequested{(InQuery.Flags & MotionQueryFlagTurnLeft) != 0U};
        const bool turnRightRequested{(InQuery.Flags & MotionQueryFlagTurnRight) != 0U};
        const bool turn180Requested{(InQuery.Flags & MotionQueryFlagTurn180) != 0U};
        const bool turn90Requested{(InQuery.Flags & MotionQueryFlagTurn90) != 0U};
        const MotionFrame* currentTurnFrame{CurrentFrame()};
        const bool currentTurnDirection{(currentTurnFrame != nullptr) &&
                                        ((turnLeftRequested && HasTag(currentTurnFrame->Tags, ClipTag::TurnLeft)) ||
                                         (turnRightRequested && HasTag(currentTurnFrame->Tags, ClipTag::TurnRight)))};
        const bool currentTurnAngle{
            (currentTurnFrame == nullptr) || (turn180Requested && HasTag(currentTurnFrame->Tags, ClipTag::Turn180)) ||
            (turn90Requested && !turn180Requested && HasTag(currentTurnFrame->Tags, ClipTag::Turn90)) ||
            (!turn180Requested && !turn90Requested)};
        const bool currentTurnMatches{currentTurnDirection && currentTurnAngle};
        // ForceSwitch（重定向/分段接手）必须能越过“当前已经是 Turn 片段”的跳过逻辑，
        // 否则 120°/140°/160° 在第一段 Turn90 结束后无法立刻接上下一段。
        const bool skipSearchForTurn{(turnLeftRequested || turnRightRequested) && currentTurnMatches && !ForceSwitch};

        // 宿主自管候选：RequiredClipTags / ExcludedClipTags 非零时，运行时不再套用
        // Walk 步态规则。宿主在阶段变化时用 RequestSearch/CancelTransition 设置
        // ForceSwitch，绕过下面的选择锁定。
        const bool hasTagOverride{(InQuery.RequiredClipTags != 0U) || (InQuery.ExcludedClipTags != 0U)};
        const bool lockSelection{(InQuery.Flags & MotionQueryFlagLockSelection) != 0U};
        constexpr std::uint32_t explicitActionFlags{MotionQueryFlagIdle | MotionQueryFlagTurnLeft |
                                                    MotionQueryFlagTurnRight | MotionQueryFlagTurn90 |
                                                    MotionQueryFlagTurn180};
        const bool hasExplicitAction{(InQuery.Flags & explicitActionFlags) != 0U};
        const bool currentMatchesOverride{
            hasTagOverride && (currentTurnFrame != nullptr) &&
            ((currentTurnFrame->Tags & InQuery.RequiredClipTags) == InQuery.RequiredClipTags) &&
            ((currentTurnFrame->Tags & InQuery.ExcludedClipTags) == 0U)};
        const bool skipSearchForSelection{lockSelection && currentMatchesOverride && !hasExplicitAction &&
                                          !ForceSwitch};

        SearchAccumulator += delta;
        bool switched{false};
        bool clipChanged{false};
        // 连续 walk 时方向由 8 段混合覆盖，不需要在 Walk 片段之间反复搜索/重开过渡。
        // 停步/转向查询会清掉 locomotion 标志，仍走正常搜索。
        const bool continuousLocomotion{IsContinuousLocomotionActive(InQuery)};
        const float searchPeriod{1.0F / std::max(Config.SearchRateHz, 1.0F)};
        if (!continuousLocomotion && !BlendActive && !skipSearchForTurn && !skipSearchForSelection &&
            (Config.LodLevel < 2U) && (SearchCooldown == 0U) && (SearchAccumulator >= searchPeriod))
        {
            SearchAccumulator = 0.0F;
            // 查询特征只服务搜索：搜索按 SearchRateHz 节流，姿态按物理 tick 求值。
            // 放在节流分支外会让 60 Hz 的每一 tick 都白算一次（含一遍全关节 BodyHeight）。
            const QueryFeatures queryFeatures{
                Search.ExtractQueryFeatures(Database, InQuery, QueryPose, QueryHistory, delta)};
            SearchConfig searchConfig{Config.Search};
            searchConfig.ForceSwitch = ForceSwitch;
            searchConfig.EnableEnvironment = Config.EnableEnvironment;
            ForceSwitch = false;
            const std::uint32_t turnAngleTag{
                turn180Requested ? static_cast<std::uint32_t>(ClipTag::Turn180)
                                 : (turn90Requested ? static_cast<std::uint32_t>(ClipTag::Turn90) : 0U)};
            if ((InQuery.Flags & MotionQueryFlagIdle) != 0U)
            {
                // 站立 Turn 结束后只允许 Idle。否则 Turn 末帧的脚/朝向特征可能
                // 让普通搜索选到 Walk_Bwd，出现“停步后倒迈一步”的轻微踉跄。
                searchConfig.RequiredTags = static_cast<std::uint32_t>(ClipTag::Idle);
                // 保留基础排除项（Crouch / Jump / Land 等）：Crouch_Idle_Loop 也带 Idle
                // 标签，清空 ExcludedTags 会让停步搜索选到蹲姿待机。
                searchConfig.MaxFrameOffset = std::numeric_limits<std::uint32_t>::max();
            }
            else if ((InQuery.Flags & MotionQueryFlagTurnLeft) != 0U)
            {
                searchConfig.RequiredTags = static_cast<std::uint32_t>(ClipTag::TurnLeft) | turnAngleTag;
            }
            else if ((InQuery.Flags & MotionQueryFlagTurnRight) != 0U)
            {
                searchConfig.RequiredTags = static_cast<std::uint32_t>(ClipTag::TurnRight) | turnAngleTag;
            }
            bool locomotionTags{false};
            if ((searchConfig.RequiredTags == 0U) && hasTagOverride)
            {
                // 宿主显式给出候选标签：运行时只做 all-of / none-of 过滤，并把
                // one-shot 起点窗口一并传下去。这里不追加 Walk 规则，否则冲刺会被
                // Walk 的 RequiredTags 覆盖。
                searchConfig.RequiredTags = InQuery.RequiredClipTags;
                searchConfig.ExcludedTags |= InQuery.ExcludedClipTags;
                searchConfig.MaxFrameOffset = InQuery.MaxCandidateFrameOffset;
                searchConfig.ForceSwitchWhenTagsMissing = true;
                locomotionTags = true;
            }
            else if ((searchConfig.RequiredTags == 0U) && ((InQuery.Flags & MotionQueryFlagLocomotion) != 0U))
            {
                // 移动中只允许 locomotion 片段：4 cardinal 数据库下 Idle 的零位移特征
                // 有时比最近的 Walk 更便宜，搜索会卡在 Idle 造成脚滑。当前片段本来
                // 不是目标档位时强制切换；已经是目标档位时仍走改进阈值。
                // RequiredTags 是 all-of 语义，Walk|Jog 会要求同一片段同时带两个标签
                // （没有这种片段）；Lab 的移动片段统一是 Walk，因此只要求 Walk。
                searchConfig.RequiredTags = static_cast<std::uint32_t>(ClipTag::Walk);
                searchConfig.MaxFrameOffset = std::numeric_limits<std::uint32_t>::max();
                searchConfig.ExcludedTags |=
                    static_cast<std::uint32_t>(ClipTag::Sprint) | static_cast<std::uint32_t>(ClipTag::SprintEnter) |
                    static_cast<std::uint32_t>(ClipTag::SprintExit) | static_cast<std::uint32_t>(ClipTag::SprintShield);
                searchConfig.ForceSwitchWhenTagsMissing = true;
                searchConfig.ExcludedTags |=
                    static_cast<std::uint32_t>(ClipTag::TurnLeft) | static_cast<std::uint32_t>(ClipTag::TurnRight);
                if (!Config.EnableDiagonalClips)
                {
                    searchConfig.ExcludedTags |= static_cast<std::uint32_t>(ClipTag::Diagonal);
                }
                locomotionTags = true;
            }
            if ((searchConfig.RequiredTags != 0U) && !locomotionTags)
            {
                // 转向/待机是 one-shot：必须从片段起点播放。保留基础排除项，
                // 否则 Crouch_Idle（带 Idle 标签）等变体会重新混进候选。
                searchConfig.MaxFrameOffset = 2U;
            }
            else if (!locomotionTags)
            {
                // 正常移动时不要把 turn / sprint one-shot 当普通姿态候选。
                // 这些片段没有 locomotion 根方向，混进搜索会造成突然的抬腿/转身。
                searchConfig.ExcludedTags |= static_cast<std::uint32_t>(ClipTag::TurnLeft) |
                                             static_cast<std::uint32_t>(ClipTag::TurnRight) |
                                             static_cast<std::uint32_t>(ClipTag::Sprint);
                if (!Config.EnableDiagonalClips)
                {
                    searchConfig.ExcludedTags |= static_cast<std::uint32_t>(ClipTag::Diagonal);
                }
            }
            // steady_clock 而不是 std::clock：后者在 MSVC 上只有 1 ms 分辨率，
            // 搜索预算（0.2–0.8 ms）落在分辨率之下时遥测只会读到 0 或 1000 µs。
            const std::chrono::steady_clock::time_point start{std::chrono::steady_clock::now()};
            LastSearch = Search.Search(Database, InQuery, queryFeatures, CurrentFrameIndex, searchConfig);
            const std::chrono::steady_clock::time_point end{std::chrono::steady_clock::now()};
            LastSearch.BestCost = std::isfinite(LastSearch.BestCost) ? LastSearch.BestCost : 0.0F;
            Report.SearchMicroseconds =
                static_cast<float>(std::chrono::duration<double, std::micro>(end - start).count());
            Report.Cost = LastSearch.BestCost;
            Report.RunnerUpCost = LastSearch.RunnerUpCost;
            if (LastSearch.Switched)
            {
                const std::uint32_t previousClip{Database.Frames[CurrentFrameIndex].ClipIndex};
                const std::uint32_t nextClip{Database.Frames[LastSearch.BestFrame].ClipIndex};
                // Backward 循环内的帧修正不是换片段。每次 21 tick 冷却后重开会把
                // 腿从当前相位 inertialize 到另一个相位，W→S 看起来就是第二次瞬移。
                // 只对 Backward 循环抑制，Walk_Fwd→Idle、起步/停步仍照常过渡。
                const bool sameBackwardLoop{(nextClip == previousClip) &&
                                            HasTag(Database.Clips[nextClip].Tags, ClipTag::Backward) &&
                                            HasTag(Database.Clips[nextClip].Tags, ClipTag::Loop)};
                if (!sameBackwardLoop)
                {
                    // source cursor 继续推进，只用于 root delta / root yaw 的权重混合；
                    // pose 过渡走 inertialization 时不再采样 source 姿态，而是把切换瞬间
                    // 的显示姿态（含上一段偏移）作为 old pose，避免连续切换时丢掉残余偏移。
                    BlendSourceFrameIndex = CurrentFrameIndex;
                    BlendSourceAlpha = FrameAlpha;
                    BlendElapsedSeconds = 0.0F;
                    BlendActive = true;
                    // 搜索切换是普通换片段过渡，不继承上一个大角度直切的短时长。
                    SnapTransitionActive = false;
                    clipChanged = previousClip != nextClip;
                    if (const Pose* latest{History.Latest()}; latest != nullptr)
                    {
                        TransitionOldPose = *latest;
                    }
                    else
                    {
                        TransitionOldPose = FinalPose;
                    }
                    BeginTransition = Config.UseInertialization;
                    CurrentFrameIndex = LastSearch.BestFrame;
                    FrameAlpha = 0.0F;
                    TransitionStartedThisTick = true;
                    switched = true;
                }
                SearchCooldown = Config.Search.CooldownTicks;
            }
            if (LastSearch.NoCandidate)
            {
                Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::NoCandidates);
            }
        }
        else if (skipSearchForTurn || skipSearchForSelection)
        {
            SearchAccumulator = 0.0F;
        }

        const MotionFrame* frame{CurrentFrame()};
        if (frame == nullptr)
        {
            return;
        }
        float playbackScale{1.0F};
        if (!switched)
        {
            // 播放率用宿主的步幅参考（意图包络），没有时退回身体速度。接触驱动的身体
            // 速度逐 tick 有纹波，直接拿它算播放率会让腿的步频跟着接触抖。
            const float bodySpeed{(InQuery.PlaybackSpeedMps > 0.0F)
                                      ? InQuery.PlaybackSpeedMps
                                      : Length(Vec3{InQuery.Velocity.X, 0.0F, InQuery.Velocity.Z})};
            const float queryTimeScale{Clamp(InQuery.TimeScale, 0.1F, 10.0F)};
            DistanceMatchingConfig distanceConfig{};
            if (InQuery.DistanceMatchingMinScale >= 0.0F)
            {
                distanceConfig.MinScale = InQuery.DistanceMatchingMinScale;
            }
            if (InQuery.DistanceMatchingMaxScale >= 0.0F)
            {
                distanceConfig.MaxScale = InQuery.DistanceMatchingMaxScale;
            }
            // 距离匹配的钳位必须作用在**最终**播放率上。先在 body/authored 上钳位再乘
            // TimeScale 会在“主片段与当前方向不一致”时截断：侧移/斜向的主片段可能
            // 仍是 Walk_Fwd（1.07），body 0.58 时 body/authored 只有 0.54，但反向的
            // 情况（主片段 0.58、斜向 body 1.07）会撞到 1.5 上限，TimeScale 再乘也
            // 补不回来，脚在斜向/后退步态里永远慢一截（实测 §13.6 比值 1.14–1.40）。
            const float fixedRate{InQuery.PlaybackRateOverride};
            const auto playbackFor =
                [bodySpeed, queryTimeScale, &distanceConfig, fixedRate](const MotionFrame& InFrame) noexcept
            {
                // 固定播放率是绝对速率，不再乘 TimeScale / 距离匹配：Run/Jog 的
                // 动作节拍由 authored 片段决定，身体速度只影响位移。
                if (fixedRate > 0.0F)
                {
                    return Clamp(fixedRate, 0.1F, 10.0F);
                }
                const float distanceScale{(InFrame.AuthoredSpeedMps > 1.0e-3F) ? (bodySpeed / InFrame.AuthoredSpeedMps)
                                                                               : 1.0F};
                return Clamp(distanceScale * queryTimeScale, distanceConfig.MinScale, distanceConfig.MaxScale);
            };
            playbackScale = playbackFor(*frame);
            AdvanceFrame(delta, playbackScale);
            frame = CurrentFrame();

            if (BlendActive)
            {
                const MotionFrame* sourceFrame{Database.GetFrame(BlendSourceFrameIndex)};
                if (sourceFrame != nullptr)
                {
                    AdvanceFrameAt(BlendSourceFrameIndex, BlendSourceAlpha, delta, playbackFor(*sourceFrame));
                }
            }
        }

        // 连续方向层：当前 frame 只提供相位/状态，显示姿态由 8 个方向循环按局部
        // 速度方向插值。入口 Idle→Walk 的切换帧同样会把目标 pose 换成混合姿态，
        // 因此 inertialization 的 old/target 连续。
        const bool continuousBlend{IsContinuousLocomotionActive(InQuery)};
        // 连续层开/关会整体换掉姿态；没有片段切换时也要从上一帧最终姿态起一次过渡，
        // 否则 8 向混合 ↔ 主片段会在一帧内硬切。
        const bool continuousToggled{continuousBlend != WasContinuousBlend};
        WasContinuousBlend = continuousBlend;
        // 运行时第一 tick 没有历史姿态：此时没有“上一帧”要保持，直接按连续层
        // 首帧生效（否则会从空姿态/主片段起步，白跑一段过渡）。
        const Pose* previousFinal{History.Latest()};
        // 只有 inertialization 才做“层开关”过渡：crossfade 路径的 source 是主片段
        // 本身，起过渡会把 8 向混合拉回主片段，破坏连续层的 C1 性质。
        if (continuousToggled && !switched && (previousFinal != nullptr) && Config.UseInertialization)
        {
            TransitionOldPose = *previousFinal;
            BlendSourceFrameIndex = CurrentFrameIndex;
            BlendSourceAlpha = FrameAlpha;
            BlendActive = true;
            BeginTransition = true;
            SnapTransitionActive = false;
        }
        // 连续分支会整体覆盖主帧的局部姿态并重新求全局变换：先算一遍主帧全局
        // 等于每 tick 多一次全骨架求值。
        if (!SampleFrame(CurrentFrameIndex, FrameAlpha, WorkingPose, !continuousBlend))
        {
            return;
        }
        BlendFootSupportValid = false;
        if (continuousBlend)
        {
            (void)BuildContinuousLocomotionPose(InQuery, WorkingPose);
        }
        else
        {
            LocomotionBlendAngleValid = false;
        }

        if (LocomotionDirectionSnapped)
        {
            // 方向已直切：用上一帧最终显示姿态作为 old pose 起一次短过渡，输出在切换
            // 瞬间保持连续，但姿态不再经过中间的 8 向片段。
            const Pose* latest{History.Latest()};
            TransitionOldPose = (latest != nullptr) ? *latest : FinalPose;
            BlendSourceFrameIndex = CurrentFrameIndex;
            BlendSourceAlpha = FrameAlpha;
            BlendActive = true;
            BeginTransition = true;
            SnapTransitionActive = true;
        }

        // 查询姿态取“目标片段当前帧”的原始动画姿态，而不是 blending/foot lock 后的输出。
        // 否则脚锁会把脚速度改成 0，搜索又据此选帧，形成“锁脚→换帧→再锁脚”的反馈。
        QueryPose = WorkingPose;
        QueryHistory.Push(QueryPose);

        float blendWeight{1.0F};
        float transitionWeight{0.0F};
        const MotionFrame* sourceFrame{nullptr};
        if (BlendActive)
        {
            sourceFrame = Database.GetFrame(BlendSourceFrameIndex);
            const std::uint32_t turnMask{ToMask(ClipTag::TurnLeft) | ToMask(ClipTag::TurnRight)};
            const bool turnInvolved{((sourceFrame != nullptr) && ((sourceFrame->Tags & turnMask) != 0U)) ||
                                    ((frame->Tags & turnMask) != 0U)};
            // 起步不只 Idle→Walk：Idle→Jog_Enter / Idle→Jog 循环也是起步。用长过渡
            // （0.35 s）会让身体已经蹬地而腿还留在 Idle 站姿，看起来像前移。
            const bool startTarget{HasTag(frame->Tags, ClipTag::Walk) || HasTag(frame->Tags, ClipTag::Jog) ||
                                   HasTag(frame->Tags, ClipTag::Run) || HasTag(frame->Tags, ClipTag::RunEnter)};
            const bool startInvolved{(sourceFrame != nullptr) && HasTag(sourceFrame->Tags, ClipTag::Idle) &&
                                     startTarget};
            InertializationConfig transitionConfig{Config.Inertialization};
            if (SnapTransitionActive)
            {
                // 大角度换向用更短的过渡：0.35 s 的走路过渡会让 A→D 看起来像转了一圈。
                transitionConfig.BlendDurationSeconds = Config.Inertialization.SnapBlendDurationSeconds;
                transitionConfig.HalfLifeSeconds =
                    std::min(transitionConfig.HalfLifeSeconds,
                             std::max(0.02F, Config.Inertialization.SnapBlendDurationSeconds * 0.5F));
            }
            else if (turnInvolved)
            {
                // Turn 的 root yaw 与片段时长绑定，过渡过长会让慢速转身在片段结束前
                // 还没把身体送到目标角；普通移动才用更长的 0.3 s 衰减。
                transitionConfig.BlendDurationSeconds = Config.Inertialization.TurnBlendDurationSeconds;
            }
            else if (startInvolved)
            {
                // 起步时身体已经开始加速，Idle 偏移衰减太慢会让脚下不沾地、出现前移。
                transitionConfig.BlendDurationSeconds = Config.Inertialization.StartBlendDurationSeconds;
            }
            const float duration{std::max(transitionConfig.BlendDurationSeconds, 0.02F)};
            if (Config.UseInertialization)
            {
                if (BeginTransition)
                {
                    BeginTransition = false;
                    // target 从切换瞬间起全速播放；old pose 取上一 tick 的最终显示姿态
                    // （含未结束的偏移），切换瞬间输出与上一帧连续。偏移按 fixed-duration
                    // smoothstep 衰减，不再把 target 速度按权重从 0 拉到 1。
                    Transition.Begin(TransitionOldPose,
                                     History.AtAge(1U),
                                     WorkingPose,
                                     nullptr,
                                     std::max(delta, 1.0e-5F),
                                     transitionConfig);
                    BlendActive = Transition.IsActive();
                    BlendElapsedSeconds = 0.0F;
                    if (BlendActive)
                    {
                        Transition.Apply(WorkingPose);
                        transitionWeight = 1.0F;
                    }
                    else
                    {
                        SnapTransitionActive = false;
                    }
                }
                else
                {
                    Transition.Advance(delta, transitionConfig);
                    if (!Transition.IsActive())
                    {
                        BlendActive = false;
                        SnapTransitionActive = false;
                        BlendElapsedSeconds = 0.0F;
                    }
                    else
                    {
                        const float normalized{Clamp(Transition.Elapsed() / duration, 0.0F, 1.0F)};
                        transitionWeight = 1.0F - (normalized * normalized * (3.0F - (2.0F * normalized)));
                        BlendElapsedSeconds = Transition.Elapsed();
                        Transition.Apply(WorkingPose);
                    }
                }
                blendWeight = BlendActive ? (1.0F - transitionWeight) : 1.0F;
            }
            else
            {
                Pose& sourcePose{BlendSourcePose};
                if ((sourceFrame != nullptr) && SampleFrame(BlendSourceFrameIndex, BlendSourceAlpha, sourcePose))
                {
                    // O3DE 式 source/target 双实例：两者都继续播放，直接混合 pose。
                    const float nextElapsed{BlendElapsedSeconds + delta};
                    const float normalized{Clamp(nextElapsed / duration, 0.0F, 1.0F)};
                    const float targetWeight{
                        TransitionStartedThisTick ? 0.0F : (normalized * normalized * (3.0F - (2.0F * normalized)))};
                    blendWeight = targetWeight;
                    transitionWeight = 1.0F - targetWeight;
                    const std::size_t joints{std::min(
                        {sourcePose.Local.size(), WorkingPose.Local.size(), Database.SkeletonData.Joints.size()})};
                    for (std::size_t joint{0U}; joint < joints; ++joint)
                    {
                        const Transform& source{sourcePose.Local[joint]};
                        Transform& target{WorkingPose.Local[joint]};
                        target.Translation = Lerp(source.Translation, target.Translation, targetWeight);
                        target.Rotation = Slerp(source.Rotation, target.Rotation, targetWeight);
                        target.Scale = Lerp(source.Scale, target.Scale, targetWeight);
                    }
                    BlendElapsedSeconds = nextElapsed;
                    if (BlendElapsedSeconds >= duration)
                    {
                        BlendActive = false;
                    }
                }
                else
                {
                    BlendActive = false;
                    blendWeight = 1.0F;
                    transitionWeight = 0.0F;
                }
            }
        }
        if (!BlendActive)
        {
            sourceFrame = nullptr;
            SnapTransitionActive = false;
            blendWeight = 1.0F;
            transitionWeight = 0.0F;
        }
        WorkingPose.ComputeGlobals(Database.SkeletonData);

        // 脚相位必须跟姿态一起过渡：crossfade 期间 WorkingPose 是 source/target
        // 混合，但脚锁/重基如果只看 target frame 的 FootPhase，会在错误相位上 plant。
        // inertialization 下姿态是 target + 衰减偏移，脚相位直接用 target。
        // 只有 crossfade 分支需要改写脚相位：其它路径直接读当前帧，避免每 tick
        // 复制一份 MotionFrame（其 Local 是 vector，等价于每帧一次堆分配）。
        const MotionFrame* effectiveFrame{frame};
        if (BlendActive && (sourceFrame != nullptr) && !Config.UseInertialization)
        {
            FootPhaseFrame.FootCount = frame->FootCount;
            FootPhaseFrame.RootDelta = frame->RootDelta;
            FootPhaseFrame.Feet = frame->Feet;
            const std::uint32_t effectiveFeet{
                std::min<std::uint32_t>({FootPhaseFrame.FootCount, sourceFrame->FootCount, MaxFeet})};
            for (std::uint32_t foot{0U}; foot < effectiveFeet; ++foot)
            {
                FootPhaseFrame.Feet[foot].Phase =
                    (blendWeight < 0.5F) ? sourceFrame->Feet[foot].Phase : frame->Feet[foot].Phase;
            }
            effectiveFrame = &FootPhaseFrame;
        }

        const bool extracted{(Database.Clips[frame->ClipIndex].RootPolicy == RootMotionPolicy::Extract)};
        Vec3 targetDeltaWorld{};
        float targetYawDelta{0.0F};
        if (extracted)
        {
            targetDeltaWorld = Rotate(FromAxisAngle(UpAxis, InQuery.Yaw), frame->RootDelta);
            targetYawDelta = frame->RootYawDelta;
        }
        Vec3 sourceDeltaWorld{};
        float sourceYawDelta{0.0F};
        if ((sourceFrame != nullptr) &&
            (Database.Clips[sourceFrame->ClipIndex].RootPolicy == RootMotionPolicy::Extract))
        {
            sourceDeltaWorld = Rotate(FromAxisAngle(UpAxis, InQuery.Yaw), sourceFrame->RootDelta);
            sourceYawDelta = sourceFrame->RootYawDelta;
        }
        const Vec3 animationDeltaWorld{Lerp(sourceDeltaWorld, targetDeltaWorld, blendWeight)};
        const float animationYawDelta{Lerp(sourceYawDelta, targetYawDelta, blendWeight)};
        const Vec3 bodyDeltaWorld{InQuery.Velocity * delta};
        if (Config.EnableRootLedger)
        {
            Ledger.SetRequestedMode(InQuery.Mode, Config.Ledger);
            Ledger.Tick(bodyDeltaWorld,
                        animationDeltaWorld,
                        InQuery.YawRate * delta,
                        animationYawDelta,
                        InQuery.Yaw,
                        delta,
                        Config.Ledger);
            Ledger.ApplyToPose(WorkingPose, Database.SkeletonData);
            if (Ledger.WasClamped())
            {
                FootLocks.Reset();
                Ledger.ClearClamped();
            }
        }

        const bool airborne{(InQuery.Grounded == 0U) || !WasGrounded};
        GroundRebaseResult rebase{};
        if (Config.EnableGroundRebase && (Config.LodLevel < 3U))
        {
            Rebase.Apply(WorkingPose,
                         Database.SkeletonData,
                         *effectiveFrame,
                         InQuery,
                         airborne,
                         Config.Rebase,
                         rebase,
                         Config.FootLock);
        }

        std::array<FootReport, MaxFeet> footReports{};
        std::uint32_t footCount{0U};
        const bool proceduralTurn{HasTag(frame->Tags, ClipTag::TurnLeft) || HasTag(frame->Tags, ClipTag::TurnRight) ||
                                  ((sourceFrame != nullptr) && (HasTag(sourceFrame->Tags, ClipTag::TurnLeft) ||
                                                                HasTag(sourceFrame->Tags, ClipTag::TurnRight)))};
        const bool fastYaw{std::fabs(InQuery.YawRate) > 1.0F};
        if (Config.EnableFootLock && !continuousBlend && !proceduralTurn && (Config.LodLevel < 3U))
        {
            FootLocks.Tick(WorkingPose,
                           Database.SkeletonData,
                           *effectiveFrame,
                           InQuery,
                           delta,
                           clipChanged || teleport || resetRequested,
                           teleport || resetRequested,
                           Config.FootLock,
                           footReports,
                           footCount,
                           !fastYaw);
        }
        else
        {
            footCount = std::min<std::uint32_t>(
                {static_cast<std::uint32_t>(Database.SkeletonData.Feet.size()), frame->FootCount, MaxFeet});
            for (std::uint32_t foot{0U}; foot < footCount; ++foot)
            {
                footReports[foot].Phase = frame->Feet[foot].Phase;
                footReports[foot].Anchor = frame->Feet[foot].PositionLocal;
                footReports[foot].PlantedPoint = frame->Feet[foot].PositionLocal;
                if (BlendFootSupportValid && (foot < MaxFeet) && (foot < Database.SkeletonData.Feet.size()))
                {
                    // 连续方向层：相位与落点都取**显示的混合步态**，而不是主帧。
                    footReports[foot].Phase = (BlendFootSupport[foot] >= 0.5F) ? FootPhase::Support : FootPhase::Swing;
                    const Vec3 reference{FootReference(WorkingPose, Database.SkeletonData.Feet[foot])};
                    footReports[foot].Anchor = reference;
                    footReports[foot].PlantedPoint = reference;
                }
                footReports[foot].LockPhase = FootLockPhase::Swing;
            }
        }

        FinalPose = WorkingPose;
        Report.Feet = footReports;
        Report.FootCount = footCount;
        History.Push(FinalPose);
        BuildReport(InQuery, rebase, playbackScale, delta);
        Report.PreviousFrame = PreviousFrameIndex;
        Report.SelectedFrame = CurrentFrameIndex;
        Report.SelectedClip = frame->ClipIndex;
        Report.FrameTime = frame->Time + (FrameAlpha / std::max(Database.FrameRate, 1.0F));
        Report.Tick = InQuery.Tick;
        Report.RootDelta = animationDeltaWorld;
        Report.RootDeltaYaw = animationYawDelta;
        Report.TurnInPlaceWeight = TurnInPlaceBlend;
        Report.TurnInPlaceDirection = TurnInPlaceDirection;
        Report.DistanceDelta =
            extracted ? Length(animationDeltaWorld) : (frame->AuthoredSpeedMps * delta * playbackScale);
        if (extracted)
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::RootMotionExtracted);
        }
        Report.PoseOffset = Ledger.GetState().PoseOffset;
        Report.Height = HeightRequest{
            -rebase.RootOffset, static_cast<std::uint32_t>(std::max(0.0F, Config.Rebase.HeightPriority)), rebase.Flags};
        Report.QualityFlags |= rebase.Flags;
        Report.QualityFlags |= Ledger.GetState().Flags;
        if (Config.LodLevel > 0U)
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::LodActive);
        }
        if (Transition.WasTruncated())
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::TransitionTruncated);
        }
        Transition.ClearTruncated();
        Report.TransitionStarted = TransitionStartedThisTick;
        Report.TransitionActive = BlendActive;
        Report.TransitionWeight = BlendActive ? transitionWeight : 0.0F;
        WasGrounded = InQuery.Grounded != 0U;
        TransitionStartedThisTick = false;
    }

    void MotionRuntime::BuildReport(const MotionQuery& InQuery,
                                    const GroundRebaseResult& InRebase,
                                    float InPlaybackScale,
                                    float InDeltaSeconds) noexcept
    {
        (void)InQuery;
        (void)InRebase;
        (void)InDeltaSeconds;
        Report.PlaybackScale = std::max(0.0F, InPlaybackScale);
        const MotionFrame* frame{CurrentFrame()};
        if (frame == nullptr)
        {
            return;
        }
        float minimumFootHeight{std::numeric_limits<float>::max()};
        // FootCount 来自资产，只有 IsValid 的「≤ MaxFeet」上界；这里再按骨架实际足数收一次，
        // 否则一个 FootCount 偏大的 .cblmm 会让下面的 Feet[foot] 越界读。
        const std::uint32_t reportFootCount{
            std::min(frame->FootCount, static_cast<std::uint32_t>(Database.SkeletonData.Feet.size()))};
        for (std::uint32_t foot{0U}; foot < reportFootCount; ++foot)
        {
            const Vec3 reference{FootReference(FinalPose, Database.SkeletonData.Feet[foot])};
            minimumFootHeight = std::min(minimumFootHeight, reference.Y);
        }
        Report.MinFootHeight = std::isfinite(minimumFootHeight) ? minimumFootHeight : 0.0F;
        // §13.3 的 RootBoneDelta：根骨前向相对**绑定姿势**根骨前向的偏航。
        // 代理前向不是硬编码的模型 +Z：资产绑定根骨可能朝别的轴（UAL 为 -Z）。
        Report.RootBoneYawOffset = RootBoneYawOffset(FinalPose, Database.SkeletonData);
        Report.BalanceProjection = InQuery.Position;
        // 脚滑：支撑脚世界锚点在本 tick 的位移速度 / 身体水平速度。
        // 分母不能取 bodySpeed / (authoredSpeed * playbackScale)：playbackScale 正是
        // bodySpeed / authoredSpeed 的钳位结果，未钳位时恒等于 1，永远报“无脚滑”。
        const float bodySpeed{Length(Vec3{InQuery.Velocity.X, 0.0F, InQuery.Velocity.Z})};
        const float slipDenominator{std::max(0.2F, bodySpeed)};
        const float delta{std::max(InDeltaSeconds, 1.0e-5F)};
        float maximumSlip{0.0F};
        bool anyAnchored{false};
        for (std::uint32_t foot{0U}; foot < Report.FootCount; ++foot)
        {
            FootReport& footReport{Report.Feet[foot]};
            const bool anchored{((footReport.LockPhase == FootLockPhase::Planted) ||
                                 (footReport.LockPhase == FootLockPhase::Release)) &&
                                ((footReport.Flags & 1U) != 0U)};
            const Vec3 anchorWorld{InQuery.Position + Rotate(FromAxisAngle(UpAxis, InQuery.Yaw), footReport.Anchor)};
            if (anchored)
            {
                const float slipSpeed{
                    (PreviousAnchorValid[foot]) ? (Length(anchorWorld - PreviousAnchorWorld[foot]) / delta) : 0.0F};
                footReport.SlipRatio = slipSpeed / slipDenominator;
                maximumSlip = std::max(maximumSlip, footReport.SlipRatio);
                anyAnchored = true;
            }
            else
            {
                footReport.SlipRatio = 0.0F;
            }
            PreviousAnchorWorld[foot] = anchorWorld;
            PreviousAnchorValid[foot] = anchored;
        }
        Report.FootSlipRatio = anyAnchored ? maximumSlip : 0.0F;
        Report.Cost = LastSearch.BestCost;
        Report.CurrentCost = LastSearch.CurrentCost;
        Report.RunnerUpCost = LastSearch.RunnerUpCost;
        Report.EvaluatedFrames = LastSearch.EvaluatedFrames;
        Report.PrunedBlocks = LastSearch.PrunedBlocks;
        if (Database.Coverage.empty())
        {
            Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::NoCoverage);
        }
        for (std::uint32_t foot{0U}; foot < Report.FootCount; ++foot)
        {
            if (Report.Feet[foot].Release == ReleaseReason::Unreachable)
            {
                Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::FootUnreachable);
            }
            if ((Report.Feet[foot].Flags & 4U) != 0U)
            {
                Report.QualityFlags |= static_cast<std::uint32_t>(QualityFlag::FootLockClamped);
            }
        }
    }

    const Pose& MotionRuntime::GetFinalPose() const noexcept
    {
        return FinalPose;
    }

    float MotionRuntime::GetLocomotionBlendAngle() const noexcept
    {
        return LocomotionBlendAngle;
    }

    const MotionReport& MotionRuntime::GetReport() const noexcept
    {
        return Report;
    }

    const MotionLedgerState& MotionRuntime::GetLedgerState() const noexcept
    {
        return Ledger.GetState();
    }

    const MotionDatabase& MotionRuntime::GetDatabase() const noexcept
    {
        return Database;
    }

    const FootLockState& MotionRuntime::GetFootLockState(std::uint32_t InFoot) const noexcept
    {
        return FootLocks.GetState(InFoot);
    }

    bool MotionRuntime::IsInitialized() const noexcept
    {
        return Initialized;
    }

    std::uint32_t MotionRuntime::GetCurrentFrame() const noexcept
    {
        return CurrentFrameIndex;
    }

    bool MotionRuntime::SaveState(std::vector<std::uint8_t>& OutState) const
    {
        if (!Initialized || !Database.IsValid())
        {
            return false;
        }
        OutState.clear();
        ByteWriter writer{OutState};
        writer.U32(RuntimeStateMagic);
        writer.U32(RuntimeStateTag);
        writer.U32(static_cast<std::uint32_t>(Database.SkeletonData.Joints.size()));
        writer.U32(static_cast<std::uint32_t>(Database.SkeletonData.Feet.size()));
        writer.U32(CurrentFrameIndex);
        writer.U32(PreviousFrameIndex);
        writer.F32(FrameAlpha);
        writer.F32(SearchAccumulator);
        writer.U32(SearchCooldown);
        writer.Bool(WasGrounded);
        writer.Bool(TransitionStartedThisTick);
        writer.U32(BlendSourceFrameIndex);
        writer.F32(BlendSourceAlpha);
        writer.F32(BlendElapsedSeconds);
        writer.Bool(BlendActive);
        writer.Bool(SnapTransitionActive);
        writer.U32(LastSearch.BestFrame);
        writer.U32(LastSearch.PreviousFrame);
        writer.F32(LastSearch.BestCost);
        writer.F32(LastSearch.CurrentCost);
        writer.F32(LastSearch.RunnerUpCost);
        writer.U32(LastSearch.EvaluatedFrames);
        writer.U32(LastSearch.PrunedBlocks);
        writer.Bool(LastSearch.Switched);
        writer.Bool(LastSearch.NoCandidate);
        writer.F32(LocomotionBlendAngle);
        writer.Bool(LocomotionBlendAngleValid);
        writer.Bool(ForceSwitch);
        WriteLocalPose(FinalPose, writer);
        WriteLocalPose(QueryPose, writer);
        History.WriteState(writer);
        QueryHistory.WriteState(writer);
        Transition.WriteState(writer);
        FootLocks.WriteState(writer);
        Ledger.WriteState(writer);
        return true;
    }

    bool MotionRuntime::LoadState(const std::uint8_t* InData, std::size_t InSize)
    {
        if ((InData == nullptr) || (InSize == 0U) || !Database.IsValid())
        {
            return false;
        }
        ByteReader reader{InData, InSize};
        std::uint32_t magic{0U};
        std::uint32_t tag{0U};
        std::uint32_t jointCount{0U};
        std::uint32_t footCount{0U};
        std::uint32_t currentFrame{0U};
        std::uint32_t previousFrame{0U};
        float frameAlpha{0.0F};
        float searchAccumulator{0.0F};
        std::uint32_t searchCooldown{0U};
        bool wasGrounded{false};
        bool transitionStarted{false};
        std::uint32_t blendSourceFrame{0U};
        float blendSourceAlpha{0.0F};
        float blendElapsed{0.0F};
        bool blendActive{false};
        bool snapTransitionActive{false};
        float locomotionBlendAngle{0.0F};
        bool locomotionBlendAngleValid{false};
        bool forceSwitch{false};
        SearchResult restoredSearch{};
        if (!reader.U32(magic) || !reader.U32(tag) || !reader.U32(jointCount) || !reader.U32(footCount) ||
            (magic != RuntimeStateMagic) || (tag != RuntimeStateTag) ||
            (jointCount != Database.SkeletonData.Joints.size()) || (footCount != Database.SkeletonData.Feet.size()) ||
            !reader.U32(currentFrame) || !reader.U32(previousFrame) || !reader.F32(frameAlpha) ||
            !reader.F32(searchAccumulator) || !reader.U32(searchCooldown) || !reader.Bool(wasGrounded) ||
            !reader.Bool(transitionStarted) || !reader.U32(blendSourceFrame) || !reader.F32(blendSourceAlpha) ||
            !reader.F32(blendElapsed) || !reader.Bool(blendActive) || !reader.Bool(snapTransitionActive) ||
            !reader.U32(restoredSearch.BestFrame) || !reader.U32(restoredSearch.PreviousFrame) ||
            !reader.F32(restoredSearch.BestCost) || !reader.F32(restoredSearch.CurrentCost) ||
            !reader.F32(restoredSearch.RunnerUpCost) || !reader.U32(restoredSearch.EvaluatedFrames) ||
            !reader.U32(restoredSearch.PrunedBlocks) || !reader.Bool(restoredSearch.Switched) ||
            !reader.Bool(restoredSearch.NoCandidate) || !reader.F32(locomotionBlendAngle) ||
            !reader.Bool(locomotionBlendAngleValid) || !reader.Bool(forceSwitch) ||
            (currentFrame >= Database.FrameCount()))
        {
            return false;
        }

        Pose finalPose{};
        Pose queryPose{};
        if (!ReadLocalPose(reader, Database.SkeletonData, finalPose) ||
            !ReadLocalPose(reader, Database.SkeletonData, queryPose) ||
            !History.ReadState(reader, Database.SkeletonData) ||
            !QueryHistory.ReadState(reader, Database.SkeletonData) || !Transition.ReadState(reader) ||
            !FootLocks.ReadState(reader) || !Ledger.ReadState(reader) || !reader.Ok())
        {
            return false;
        }

        CurrentFrameIndex = currentFrame;
        PreviousFrameIndex = previousFrame;
        FrameAlpha = frameAlpha;
        SearchAccumulator = searchAccumulator;
        SearchCooldown = searchCooldown;
        WasGrounded = wasGrounded;
        TransitionStartedThisTick = transitionStarted;
        BlendSourceFrameIndex = blendSourceFrame;
        BlendSourceAlpha = blendSourceAlpha;
        BlendElapsedSeconds = blendElapsed;
        BlendActive = blendActive && (blendSourceFrame < Database.FrameCount());
        SnapTransitionActive = snapTransitionActive && BlendActive;
        LocomotionBlendAngle = locomotionBlendAngle;
        LocomotionBlendAngleValid = locomotionBlendAngleValid;
        ForceSwitch = forceSwitch;
        FinalPose = std::move(finalPose);
        QueryPose = std::move(queryPose);
        WorkingPose = FinalPose;
        Initialized = true;
        LastSearch = restoredSearch;
        const MotionFrame* frame{CurrentFrame()};
        Report = MotionReport{};
        if (frame != nullptr)
        {
            Report.SelectedClip = frame->ClipIndex;
            Report.SelectedFrame = CurrentFrameIndex;
            Report.PreviousFrame = PreviousFrameIndex;
            Report.FrameTime = frame->Time + (FrameAlpha / std::max(Database.FrameRate, 1.0F));
        }
        return true;
    }
}  // namespace Cbl::Anim
