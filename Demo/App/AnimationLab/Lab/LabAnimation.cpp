// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabAnimation.cpp
 * @brief 动画 Lab 的姿态层：片段选择、硬切换状态机、面向控制与 pivot 软锁。
 *
 * 这里保存 --no-mm 的回退路径，以及 Motion Matching 共用的面向/上身先导逻辑。
 * 片段选择只读 LabApp 的资产与移动状态，不推进 MotionRuntime。
 */

#include <AnimationLab/Lab/LabInternal.h>
#include <AnimationLab/Lab/LabMetrics.h>

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace Cbl::Demo::AnimationLab
{
    /** @return 第一个存在的关节名；UAL 资产用 `Head`，部分导出工具用 `head`/`head_01`。 */
    [[nodiscard]] std::int32_t FindJointAny(const Anim::Skeleton& InSkeleton,
                                            std::initializer_list<const char*> InNames) noexcept
    {
        for (const char* name : InNames)
        {
            const std::int32_t joint{InSkeleton.FindJoint(name)};
            if (joint >= 0)
            {
                return joint;
            }
        }
        return Anim::InvalidJoint;
    }

    /** 与 FootLock 相同的脚参考点：趾/跟平均 + 鞋底偏移。 */

    [[nodiscard]] const char* CurrentClipName(const LabApp& InApp) noexcept
    {
        const int32_t clip{InApp.Player.GetClipIndex()};
        if ((clip < 0) || (static_cast<std::size_t>(clip) >= InApp.Asset.Animations.size()))
        {
            return "?";
        }
        return InApp.Asset.Animations[static_cast<std::size_t>(clip)].Name.c_str();
    }

    [[nodiscard]] LabAnimationSet BuildAnimationSet(const Asset::GltfAsset& InAsset) noexcept
    {
        constexpr const char* WalkNames[8]{"Walk_Fwd_Loop",
                                           "Walk_Fwd_L_Loop",
                                           "Walk_L_Loop",
                                           "Walk_Bwd_L_Loop",
                                           "Walk_Bwd_Loop",
                                           "Walk_Bwd_R_Loop",
                                           "Walk_R_Loop",
                                           "Walk_Fwd_R_Loop"};

        LabAnimationSet set{};
        set.Idle = InAsset.FindAnimation("Idle_Loop");
        if (set.Idle < 0)
        {
            set.Idle = InAsset.FindAnimation("Idle");
        }
        const auto findFirst = [&InAsset](std::initializer_list<const char*> InNames) noexcept -> int32_t
        {
            for (const char* name : InNames)
            {
                const int32_t clip{InAsset.FindAnimation(name)};
                if (clip >= 0)
                {
                    return clip;
                }
            }
            return -1;
        };
        // 资产可能把 Run / Jog / Sprint 分开；Run 优先，Jog 是 UAL 的奔跑循环回退。
        set.RunLoop = findFirst({"Run_Loop", "Run_Fwd_Loop"});
        set.RunEnter = findFirst({"Run_Start", "Run_Enter", "Run_Entry"});
        set.RunExit = findFirst({"Run_Stop", "Run_End", "Run_Exit"});
        set.JogLoop = findFirst({"Jog_Fwd_Loop", "Jog_Loop"});
        set.JogEnter = findFirst({"Jog_Start", "Jog_Enter", "Jog_Entry"});
        set.JogExit = findFirst({"Jog_Stop", "Jog_End", "Jog_Exit"});
        set.Sprint = InAsset.FindAnimation("Sprint_Loop");
        set.SprintEnter = InAsset.FindAnimation("Sprint_Enter");
        set.SprintExit = InAsset.FindAnimation("Sprint_Exit");
        set.SprintShield = InAsset.FindAnimation("Sprint_Shield_Loop");

        int32_t walkFallback{InAsset.FindAnimation("Walk_Loop")};
        if (walkFallback < 0)
        {
            walkFallback = InAsset.FindAnimation("Walk_Formal_Loop");
        }
        bool missingWalk{false};
        for (std::size_t index{0U}; index < set.Walk.size(); ++index)
        {
            int32_t clip{InAsset.FindAnimation(WalkNames[index])};
            if (clip < 0)
            {
                clip = walkFallback;
                missingWalk = true;
            }
            set.Walk[index] = clip;
        }
        if (missingWalk)
        {
            std::fprintf(stderr, "animation lab: 缺少部分八向 Walk 片段，回退到 Walk_Loop\n");
        }

        set.Turn90Left = InAsset.FindAnimation("Turn90_L");
        set.Turn90Right = InAsset.FindAnimation("Turn90_R");
        set.Turn180Left = InAsset.FindAnimation("Turn180_L");
        set.Turn180Right = InAsset.FindAnimation("Turn180_R");
        return set;
    }

    [[nodiscard]] int32_t SelectWalkClip(const LabAnimationSet& InSet,
                                         const Math::Vec3& InVelocity,
                                         float InYaw) noexcept
    {
        if (glm::dot(InVelocity, InVelocity) < 0.0225F)
        {
            return InSet.Idle;
        }

        const Math::Vec3 forward{std::sin(InYaw), 0.0F, std::cos(InYaw)};
        const Math::Vec3 right{-std::cos(InYaw), 0.0F, std::sin(InYaw)};
        const float angle{std::atan2(glm::dot(InVelocity, right), glm::dot(InVelocity, forward)) * 57.2957795F};

        LabWalkDirection direction{LabWalkDirection::Forward};
        if ((angle >= 157.5F) || (angle < -157.5F))
        {
            direction = LabWalkDirection::Back;
        }
        else if (angle >= 112.5F)
        {
            direction = LabWalkDirection::BackRight;
        }
        else if (angle >= 67.5F)
        {
            direction = LabWalkDirection::Right;
        }
        else if (angle >= 22.5F)
        {
            direction = LabWalkDirection::ForwardRight;
        }
        else if (angle >= -22.5F)
        {
            direction = LabWalkDirection::Forward;
        }
        else if (angle >= -67.5F)
        {
            direction = LabWalkDirection::ForwardLeft;
        }
        else if (angle >= -112.5F)
        {
            direction = LabWalkDirection::Left;
        }
        else
        {
            direction = LabWalkDirection::BackLeft;
        }
        return InSet.Walk[static_cast<std::size_t>(direction)];
    }

    void SetClipHard(LabApp& InOutApp, int32_t InClip) noexcept
    {
        if ((InClip < 0) || (InOutApp.Player.GetClipIndex() == InClip))
        {
            return;
        }
        InOutApp.Player.SetClip(InClip);
        InOutApp.Player.SetTime(0.0F);
    }

    // 按原始速度播放转向片段；不加速，避免把原地碎步压成快速小碎步。
    constexpr float TurnPlaybackRate{1.0F};

    [[nodiscard]] bool StartTurn(LabApp& InOutApp, int32_t InClip, float InDeltaYaw) noexcept
    {
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InOutApp.Asset.Animations.size()))
        {
            return false;
        }
        const float duration{InOutApp.Asset.Animations[static_cast<std::size_t>(InClip)].Duration};
        if (!(duration > 0.0F))
        {
            return false;
        }

        const float authoredAngle{ClipMetaAt(InOutApp, InClip).Turn180 ? 3.141592653589793F : 1.570796326794897F};
        const float partial{std::clamp(std::fabs(InDeltaYaw) / authoredAngle, 0.25F, 1.0F)};

        InOutApp.Turn.Active = true;
        InOutApp.Turn.Clip = InClip;
        InOutApp.Turn.Elapsed = 0.0F;
        // 只播放目标角对应的片段比例：110° 用 Turn180 时播前 61%，避免脚转 180 而身体只转 110。
        InOutApp.Turn.Duration = (duration * partial) / TurnPlaybackRate;
        InOutApp.Turn.StartYaw = InOutApp.Movement.Yaw;
        InOutApp.Turn.TargetYaw = InOutApp.Movement.Yaw + InDeltaYaw;
        InOutApp.Player.SetClip(InClip);
        InOutApp.Player.SetTime(0.0F);
        return true;
    }

    /**
     * @brief 硬切换状态机：Idle / 八向 Walk / Turn90 / Turn180。
     *
     * 转向按 3A 常见阈值处理：<45° 平滑转，45°–100° 播 Turn90，≥100° 播 Turn180。
     * 与用户选择一致：转身期间位移继续，动画直接硬切到转向片段并只播到目标角。
     */
    void StepAnimationState(LabApp& InOutApp,
                            const Scene::Camera& InCamera,
                            float InDeltaSeconds,
                            const LabMoveConfig& InConfig) noexcept
    {
        constexpr float Pi{3.141592653589793F};
        constexpr float TwoPi{6.283185307179586F};
        // 45° 以下平滑转；45°–100° 用 Turn90；大于等于 100° 用 Turn180。
        // 之前 112.5°–157.5° 没有 Turn 片段，会以 10 rad/s 纯控制器转身（无动画）。
        constexpr float Threshold90{Pi * 0.25F};
        constexpr float Threshold180{Pi * 0.5555556F};
        constexpr float SmoothTurnRateRadPerSec{6.0F};

        LabSprintState& sprint{InOutApp.Movement.Sprint};
        const bool sprintActive{sprint.Active()};
        if (InOutApp.Turn.Active)
        {
            if (InOutApp.Movement.HasMoveInput)
            {
                // 移动输入优先：走路/冲刺不能被一个尚未播完的站立 Turn 挡住。
                InOutApp.Turn.Active = false;
            }
            else
            {
                InOutApp.Turn.Elapsed += InDeltaSeconds;
                const float duration{InOutApp.Turn.Duration > 0.0F ? InOutApp.Turn.Duration : 1.0F};
                const float alpha{std::clamp(InOutApp.Turn.Elapsed / duration, 0.0F, 1.0F)};
                InOutApp.Movement.Yaw =
                    InOutApp.Turn.StartYaw + ((InOutApp.Turn.TargetYaw - InOutApp.Turn.StartYaw) * alpha);
                const float clipDuration{
                    InOutApp.Asset.Animations[static_cast<std::size_t>(InOutApp.Turn.Clip)].Duration};
                InOutApp.Player.SetTime(std::min(InOutApp.Turn.Elapsed * TurnPlaybackRate, clipDuration - 1.0e-4F));
                if (InOutApp.Turn.Elapsed >= duration)
                {
                    InOutApp.Turn.Active = false;
                    InOutApp.Movement.Yaw = InOutApp.Turn.TargetYaw;
                }
                return;
            }
        }

        const float viewYaw{ViewYawOf(InCamera)};
        const float desiredYaw{ResolveDesiredYaw(InOutApp.Movement, viewYaw)};
        const float delta{std::remainder(desiredYaw - InOutApp.Movement.Yaw, TwoPi)};
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        const bool stationary{!InOutApp.Movement.HasMoveInput && (speed < 0.20F)};
        // Turn-in-place 只用于站立。移动/滑行时即使身体与目标方向角差很大，也走
        // 限速面向 + 方向 Walk；旧实现会在松 Shift 的滑行段插 Turn90 原地片段。
        // 冲刺只锁前向姿态，大角差由控制器平滑转，也不能插 Turn90/180。
        if (!sprintActive && stationary && (std::fabs(delta) >= Threshold180))
        {
            const int32_t clip{delta > 0.0F ? InOutApp.Animations.Turn180Left : InOutApp.Animations.Turn180Right};
            if (StartTurn(InOutApp, clip, delta))
            {
                return;
            }
        }
        else if (!sprintActive && stationary && (std::fabs(delta) >= Threshold90))
        {
            const int32_t clip{delta > 0.0F ? InOutApp.Animations.Turn90Left : InOutApp.Animations.Turn90Right};
            if (StartTurn(InOutApp, clip, delta))
            {
                return;
            }
        }

        const float turnRate{sprintActive ? std::min(SmoothTurnRateRadPerSec, InConfig.SprintTurnRateRadPerSec)
                                          : SmoothTurnRateRadPerSec};
        const float previousYaw{InOutApp.Movement.Yaw};
        InOutApp.Movement.Yaw = ApproachAngle(InOutApp.Movement.Yaw, desiredYaw, turnRate * InDeltaSeconds);
        InOutApp.Movement.YawRate =
            (InDeltaSeconds > 1.0e-5F) ? ((InOutApp.Movement.Yaw - previousYaw) / InDeltaSeconds) : 0.0F;

        // 冲刺阶段使用解析后的片段；缺失时回退到八向 Walk。
        int32_t selectedClip{SelectWalkClip(InOutApp.Animations, InOutApp.Movement.Velocity, InOutApp.Movement.Yaw)};
        if (sprintActive)
        {
            const int32_t sprintClip{SprintClipForPhase(InConfig.Sprint, sprint.Phase)};
            if (sprintClip >= 0)
            {
                selectedClip = sprintClip;
            }
        }
        if (selectedClip < 0)
        {
            selectedClip = SelectWalkClip(InOutApp.Animations, InOutApp.Movement.Velocity, InOutApp.Movement.Yaw);
        }
        SetClipHard(InOutApp, selectedClip);
        InOutApp.Player.Advance(InDeltaSeconds);
        AdvanceSprintPhaseFromAnimation(InOutApp, InDeltaSeconds);
    }

    [[nodiscard]] Math::Mat4 MakeModelTransform(const LabMoveState& InState) noexcept
    {
        return glm::translate(Math::Mat4{1.0F}, InState.Position) *
               glm::rotate(Math::Mat4{1.0F}, InState.Yaw, Math::Vec3{0.0F, 1.0F, 0.0F});
    }

    [[nodiscard]] Math::Vec3 RotateY(const Math::Vec3& InValue, float InYaw) noexcept
    {
        const float cosine{std::cos(InYaw)};
        const float sine{std::sin(InYaw)};
        return Math::Vec3{
            (InValue.x * cosine) + (InValue.z * sine), InValue.y, (-InValue.x * sine) + (InValue.z * cosine)};
    }

    /**
     * @brief 只扭上半身：spine_01/02/03 + neck + head，骨盆和腿不动。
     *
     * 小角度站立转向在 AAA 里通常先由头/颈/脊柱完成；超过约 45° 才让身体转。
     */
    void ApplyUpperBodyTwist(Anim::Pose& InOutPose,
                             const std::array<std::int32_t, 5>& InJoints,
                             float InYawRadians) noexcept
    {
        if (std::fabs(InYawRadians) < 1.0e-5F)
        {
            return;
        }
        constexpr std::array<float, 5> Weights{0.15F, 0.25F, 0.30F, 0.15F, 0.15F};
        float totalWeight{0.0F};
        for (std::size_t index{0U}; index < InJoints.size(); ++index)
        {
            const std::int32_t joint{InJoints[index]};
            if ((joint >= 0) && (static_cast<std::size_t>(joint) < InOutPose.Local.size()))
            {
                totalWeight += Weights[index];
            }
        }
        if (!(totalWeight > 1.0e-5F))
        {
            return;
        }
        for (std::size_t index{0U}; index < InJoints.size(); ++index)
        {
            const std::int32_t joint{InJoints[index]};
            if ((joint < 0) || (static_cast<std::size_t>(joint) >= InOutPose.Local.size()))
            {
                continue;
            }
            const float weight{Weights[index] / totalWeight};
            const Anim::Quat twist{Anim::FromAxisAngle(Anim::UpAxis, InYawRadians * weight)};
            InOutPose.Local[static_cast<std::size_t>(joint)].Rotation =
                Anim::Normalize(twist * InOutPose.Local[static_cast<std::size_t>(joint)].Rotation);
        }
    }

    /** 选一只处于 Support 相、脚底最低的脚作为 pivot 支撑脚。 */
    [[nodiscard]] std::int32_t SelectPivotFoot(const LabApp& InApp, const Anim::Pose& InPose) noexcept
    {
        const Anim::MotionReport& report{InApp.MotionReport};
        const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
        std::int32_t best{-1};
        float lowestY{std::numeric_limits<float>::max()};
        for (std::uint32_t foot{0U}; (foot < report.FootCount) && (foot < skeleton.Feet.size()); ++foot)
        {
            if (report.Feet[foot].Phase != Anim::FootPhase::Support)
            {
                continue;
            }
            const Anim::Vec3 point{FootContactPoint(InPose, skeleton.Feet[foot])};
            if (point.Y < lowestY)
            {
                lowestY = point.Y;
                best = static_cast<std::int32_t>(foot);
            }
        }
        return best;
    }

    /**
     * @brief 站立 Turn 的单脚 pivot 支撑锁。
     *
     * 用软权重把脚接触点从 authored 轨迹拉向世界锚点：权重 0 时完全跟随动画，权重 1 时
     * 保持锚点。Turn 开始时 0.15 s 渐入，Turn 结束/取消时 0.35 s 渐出，避免硬切锚点造成
     * 单帧脚/腿跳变。只修改最终渲染姿态，不写运行时搜索状态。
     */
    void UpdatePivotLock(LabApp& InOutApp, Anim::Pose& InOutPose, bool InSelectedTurn, float InDeltaSeconds) noexcept
    {
        if (!InOutApp.PivotLockEnabled)
        {
            if (InOutApp.PivotActive || InOutApp.PivotPreviousActive || (InOutApp.PivotWeight > 0.0F) ||
                (InOutApp.PivotPreviousWeight > 0.0F))
            {
                ResetPivot(InOutApp);
            }
            return;
        }

        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        const bool wantPivot{InOutApp.Movement.TurnActive &&
                             (InSelectedTurn || InOutApp.PivotActive || InOutApp.PivotPreviousActive)};

        const auto toWorld = [&](const Anim::Vec3& InModel) noexcept
        {
            const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
            return Anim::Vec3{
                       InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z} +
                   Anim::Rotate(yaw, InModel);
        };
        const auto moveActiveToPrevious = [&]() noexcept
        {
            if (!InOutApp.PivotActive)
            {
                return;
            }
            InOutApp.PivotPreviousActive = true;
            InOutApp.PivotPreviousFoot = InOutApp.PivotFoot;
            InOutApp.PivotPreviousAnchorWorld = InOutApp.PivotAnchorWorld;
            InOutApp.PivotPreviousWeight = std::max(InOutApp.PivotPreviousWeight, InOutApp.PivotWeight);
            InOutApp.PivotActive = false;
            InOutApp.PivotWeight = 0.0F;
            InOutApp.PivotPlantedSeconds = 0.0F;
        };

        if (wantPivot)
        {
            std::int32_t support{-1};
            if (InOutApp.PivotActive && (InOutApp.PivotFoot >= 0) &&
                (static_cast<std::size_t>(InOutApp.PivotFoot) < InOutApp.MotionReport.FootCount) &&
                (InOutApp.MotionReport.Feet[InOutApp.PivotFoot].Phase == Anim::FootPhase::Support))
            {
                support = InOutApp.PivotFoot;
            }
            else
            {
                support = SelectPivotFoot(InOutApp, InOutPose);
            }

            if ((support >= 0) && (static_cast<std::size_t>(support) < skeleton.Feet.size()))
            {
                const Anim::FootDefinition& foot{skeleton.Feet[static_cast<std::size_t>(support)]};
                const Anim::Vec3 world{toWorld(FootContactPoint(InOutPose, foot))};
                if (InOutApp.PivotActive && (support != InOutApp.PivotFoot))
                {
                    // 支撑脚切换：旧脚进入 previous 槽位，用衰减权重继续释放；
                    // 新脚从当前脚位重新建立锚点，两套 IK 同时存在，避免直接换脚拽腿。
                    moveActiveToPrevious();
                }
                if (!InOutApp.PivotActive)
                {
                    InOutApp.PivotFoot = support;
                    InOutApp.PivotAnchorWorld = world;
                    InOutApp.PivotPlantedSeconds = 0.0F;
                    InOutApp.PivotActive = true;
                }
                else
                {
                    InOutApp.PivotPlantedSeconds += InDeltaSeconds;
                    if (InOutApp.PivotPlantedSeconds > 0.40F)
                    {
                        InOutApp.PivotAnchorWorld = world;
                        InOutApp.PivotPlantedSeconds = 0.0F;
                    }
                }
                InOutApp.PivotWeight = std::min(1.0F, InOutApp.PivotWeight + (InDeltaSeconds / 0.05F));
            }
            else
            {
                moveActiveToPrevious();
            }
        }
        else
        {
            moveActiveToPrevious();
        }

        if (InOutApp.PivotPreviousActive)
        {
            InOutApp.PivotPreviousWeight = std::max(0.0F, InOutApp.PivotPreviousWeight - (InDeltaSeconds / 0.20F));
            if (InOutApp.PivotPreviousWeight <= 0.0F)
            {
                InOutApp.PivotPreviousActive = false;
                InOutApp.PivotPreviousFoot = -1;
            }
        }

        const auto applySlot = [&](std::int32_t InFoot, const Anim::Vec3& InAnchorWorld, float InWeight) noexcept
        {
            if ((InWeight <= 0.0F) || (InFoot < 0) || (static_cast<std::size_t>(InFoot) >= skeleton.Feet.size()))
            {
                return false;
            }
            const Anim::FootDefinition& foot{skeleton.Feet[static_cast<std::size_t>(InFoot)]};
            const Anim::Vec3 reference{FootContactPoint(InOutPose, foot)};
            const Anim::Quat inverseYaw{Anim::FromAxisAngle(Anim::UpAxis, -InOutApp.Movement.Yaw)};
            const Anim::Vec3 anchorLocal{Anim::Rotate(inverseYaw,
                                                      InAnchorWorld - Anim::Vec3{InOutApp.Movement.Position.x,
                                                                                 InOutApp.Movement.Position.y,
                                                                                 InOutApp.Movement.Position.z})};
            Anim::Vec3 target{Anim::Lerp(reference, anchorLocal, InWeight)};
            target.Y = reference.Y;
            Anim::FootLockConfig config{};
            config.MaxReachScale = 0.985F;
            bool clamped{false};
            return Anim::SolveTwoBoneIk(InOutPose, skeleton, foot, target, config, &clamped);
        };

        bool anyIk{false};
        if (InOutApp.PivotPreviousActive && (InOutApp.PivotPreviousFoot != InOutApp.PivotFoot))
        {
            anyIk = applySlot(
                        InOutApp.PivotPreviousFoot, InOutApp.PivotPreviousAnchorWorld, InOutApp.PivotPreviousWeight) ||
                    anyIk;
        }
        if (InOutApp.PivotActive)
        {
            anyIk = applySlot(InOutApp.PivotFoot, InOutApp.PivotAnchorWorld, InOutApp.PivotWeight) || anyIk;
        }
        if (anyIk)
        {
            InOutPose.ComputeGlobals(skeleton);
        }
        if (!InOutApp.PivotActive && !InOutApp.PivotPreviousActive)
        {
            ResetPivot(InOutApp);
        }
    }

    void StepFacing(LabMoveState& InOutState,
                    const Scene::Camera& InCamera,
                    float InDeltaSeconds,
                    float InTurnRateRadPerSec,
                    bool InTurnClip,
                    bool InRootMotionTurn,
                    float InMovingLeadRad) noexcept
    {
        const bool inTurn{InTurnClip || InRootMotionTurn};
        constexpr float UpperBodyLimit{0.7853982F};     // 45°：再大就让身体/骨盆参与
        constexpr float TurnClipThreshold{0.7853982F};  // >45° 就让 RM Turn 片段按目标角部分播放
        constexpr float HalfTurnLimit{1.5707963F};
        constexpr float FullTurnThreshold{3.0F};
        // 100°–170° 用 Turn90 分段完成，只有接近 180° 才用 Turn180。
        // UAL 的 Turn180 中段膝横向偏移约 0.159 m，直接播 120°/140°/160° 会明显拐腿。
        const auto capTurnTarget = [](float InTarget, float InPeak) noexcept
        {
            if ((std::fabs(InPeak) < FullTurnThreshold) && (std::fabs(InTarget) > HalfTurnLimit))
            {
                return std::copysign(HalfTurnLimit, InTarget);
            }
            return InTarget;
        };
        const float viewYaw{ViewYawOf(InCamera)};
        const float speed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};
        const bool sprintActive{InOutState.Sprint.Active()};
        // 移动中跟控制帧；冲刺时跟实际速度方向（正向 Sprint_Loop 要覆盖任意 WASD
        // 方向）；站立/原地转身才跟原始视角。
        const float desiredYaw{ResolveDesiredYaw(InOutState, viewYaw)};
        const float desiredDelta{std::remainder(desiredYaw - InOutState.Yaw, 6.2831853F)};
        const bool stationary{!InOutState.HasMoveInput && (speed < 0.20F)};
        InOutState.TurnCooldown = std::max(0.0F, InOutState.TurnCooldown - InDeltaSeconds);
        // 45° 附近加迟滞，避免相机在阈值上轻微移动时上半身/全身来回切。
        if (!stationary || InTurnClip)
        {
            InOutState.UpperBodyTurnActive = false;
        }
        else if (std::fabs(desiredDelta) > 0.80F)
        {
            InOutState.UpperBodyTurnActive = false;
        }
        else if (std::fabs(desiredDelta) < 0.65F)
        {
            InOutState.UpperBodyTurnActive = true;
        }
        const bool smallTurn{stationary && !inTurn && InOutState.UpperBodyTurnActive &&
                             (std::fabs(desiredDelta) <= UpperBodyLimit) && (InOutState.TurnRequestTimer <= 0.0F)};

        const float turnProgress{std::remainder(InOutState.Yaw - InOutState.TurnStartYaw, 6.2831853F)};
        if (inTurn && InOutState.TurnActive)
        {
            // 片段播放期间目标角仍然跟随相机，而不是锁死在起手时的最大角。
            // TurnRequestYaw 始终是“相对 TurnStartYaw 的目标角”，所以要把当前
            // 剩余角差 desiredDelta 加上已经转过的 progress。
            float targetDelta{std::remainder(desiredDelta + turnProgress, 6.2831853F)};
            // ±180° 在 remainder 里会落到同一角，符号可能和已转方向相反；把半圈目标
            // 归一到当前 progress 的方向，避免把正常的 180° 转身误判成相机反向而取消。
            if ((std::fabs(std::fabs(targetDelta) - 3.141592653589793F) < 0.01F) && (std::fabs(turnProgress) > 1.0e-4F))
            {
                targetDelta = std::copysign(3.141592653589793F, turnProgress);
            }
            targetDelta = capTurnTarget(targetDelta, InOutState.TurnRequestPeakYaw);
            const bool opposite{(turnProgress * targetDelta) < 0.0F};
            const bool passed{(std::fabs(targetDelta) + 0.10F < std::fabs(turnProgress))};
            if ((std::fabs(turnProgress) > 0.10F) && (opposite || passed))
            {
                // 相机已经回到身体已转过的位置：停止 RootYawDelta，不再追旧目标。
                InOutState.TurnActive = false;
                InOutState.TurnRequestTimer = 0.0F;
                InOutState.TurnRequestYaw = 0.0F;
                InOutState.TurnRequestPeakYaw = 0.0F;
                InOutState.TurnCooldown = 0.20F;
            }
            else if ((std::fabs(targetDelta) < 0.02F) && (std::fabs(turnProgress) < 0.10F))
            {
                // 相机在身体尚未转起来时回到原位：这次转身不再需要。
                InOutState.TurnActive = false;
                InOutState.TurnRequestTimer = 0.0F;
                InOutState.TurnRequestYaw = 0.0F;
                InOutState.TurnRequestPeakYaw = 0.0F;
                InOutState.TurnCooldown = 0.20F;
            }
            else
            {
                if ((targetDelta * InOutState.TurnRequestPeakYaw) < 0.0F)
                {
                    // 身体还没转起来，相机已经换到反方向：以当前身体为新的起点。
                    InOutState.TurnStartYaw = InOutState.Yaw;
                    InOutState.TurnRequestYaw = desiredDelta;
                    InOutState.TurnRequestPeakYaw = desiredDelta;
                }
                else
                {
                    InOutState.TurnRequestYaw = targetDelta;
                    if (std::fabs(targetDelta) > std::fabs(InOutState.TurnRequestPeakYaw))
                    {
                        InOutState.TurnRequestPeakYaw = targetDelta;
                    }
                }
                InOutState.TurnRequestTimer = std::max(InOutState.TurnRequestTimer, 0.25F);
            }
        }
        if (!inTurn && !sprintActive && !InOutState.HasMoveInput && (InOutState.TurnCooldown <= 0.0F) &&
            (std::fabs(desiredDelta) > TurnClipThreshold))
        {
            const float requested{capTurnTarget(desiredDelta, desiredDelta)};
            const bool sameDirection{(InOutState.TurnRequestPeakYaw * requested) > 0.0F};
            if (!InOutState.TurnActive)
            {
                InOutState.TurnActive = true;
                InOutState.TurnStartYaw = InOutState.Yaw;
                InOutState.TurnRequestYaw = requested;
                InOutState.TurnRequestPeakYaw = requested;
            }
            else if (!sameDirection)
            {
                InOutState.TurnStartYaw = InOutState.Yaw;
                InOutState.TurnRequestYaw = requested;
                InOutState.TurnRequestPeakYaw = requested;
            }
            else
            {
                InOutState.TurnRequestYaw = requested;
                if (std::fabs(requested) > std::fabs(InOutState.TurnRequestPeakYaw))
                {
                    InOutState.TurnRequestPeakYaw = requested;
                }
            }
            InOutState.TurnRequestTimer = std::max(InOutState.TurnRequestTimer, 0.25F);
        }
        else if (!inTurn && (InOutState.TurnRequestTimer > 0.0F))
        {
            InOutState.TurnRequestTimer = std::max(0.0F, InOutState.TurnRequestTimer - InDeltaSeconds);
        }

        const bool waitingForTurnClip{(InOutState.TurnRequestTimer > 0.0F) && stationary && !inTurn};
        // 没有 Turn 片段可播时不能永远停在原地：搜索冷却/等待窗口结束后退回控制器追视角。
        // 非 RM Turn 片段（RootPolicy != Extract）也不提供 RootYawDelta，同样由控制器按片段速率补角。
        if (!inTurn && (InOutState.TurnRequestTimer <= 0.0F) && InOutState.TurnActive)
        {
            InOutState.TurnActive = false;
            InOutState.TurnRequestYaw = 0.0F;
            InOutState.TurnRequestPeakYaw = 0.0F;
            InOutState.TurnCooldown = 0.20F;
        }
        const bool rootMotionTurn{InRootMotionTurn};
        const bool holdForTurnSearch{waitingForTurnClip && !InTurnClip};
        const float previousYaw{InOutState.Yaw};
        // RM Turn 的 yaw 由 RootYawDelta 提供；控制器只在没有 root yaw 的路径上补角：
        // 等待搜索的 0.25 s 内保持不动，窗口结束或片段是非 RM 时按片段/回退速率追视角。
        const float appliedRate{(smallTurn || rootMotionTurn || holdForTurnSearch) ? 0.0F : InTurnRateRadPerSec};
        InOutState.Yaw = ApproachAngle(InOutState.Yaw, desiredYaw, appliedRate * InDeltaSeconds);
        InOutState.YawRate = (InDeltaSeconds > 1.0e-5F) ? ((InOutState.Yaw - previousYaw) / InDeltaSeconds) : 0.0F;

        // 移动转身：头胸先导。身体追控制帧期间上身提前朝目标方向偏一点，身体跟上后
        // 误差自然收敛、先导也收回；直行时误差≈0，先导带有 0.05 rad 死区不会来回扭。
        // 小角度站立转向仍用完整 desiredDelta 只扭上身；进入大角度/片段转身时 twist
        // 快速收回，避免叠加成双转（此时 stationary 分支给 0）。
        // 先导方向取“视角 − 身体”的剩余角：身体追控制帧很紧，控制帧−身体的瞬时差很小，
        // 用它会算出几乎没有先导；视角误差才是玩家感知的“还要转多少”。
        // 冲刺是全身前倾的单片段步态，不再叠加“上半身追视角”的先导，避免
        // 相机绕到侧面时躯干在冲刺中段持续扭转。
        const float leadSource{sprintActive ? 0.0F
                               : stationary ? desiredDelta
                                            : std::remainder(viewYaw - InOutState.Yaw, 6.2831853F)};
        const float leadMagnitude{std::clamp(std::fabs(leadSource) - 0.05F, 0.0F, InMovingLeadRad)};
        const float lead{std::copysign(leadMagnitude, leadSource)};
        // 站立大角度转身要先等 Turn 片段搜索（约 4–5 tick），这几帧如果全身完全不动就是
        // “先顿一下再转”。等待窗口里让头胸先导，片段一起来再收回；移动转身全程先导。
        const float upperBodyTarget{smallTurn ? desiredDelta : (stationary ? (holdForTurnSearch ? lead : 0.0F) : lead)};
        const float upperBodyRate{(upperBodyTarget == 0.0F) ? (inTurn ? 4.0F : 10.0F) : 8.0F};
        InOutState.UpperBodyYaw =
            ApproachAngle(InOutState.UpperBodyYaw, upperBodyTarget, upperBodyRate * InDeltaSeconds);
    }

    /**
     * @brief 预测器的地形查询：从脚底向上偏移后向下 trace 场景，返回高度与支撑法线。
     *
     * 预测器的 @c GroundProbe 是纯函数指针；场景对象只作为只读上下文传入，不进入动画层。
     */
}  // namespace Cbl::Demo::AnimationLab
