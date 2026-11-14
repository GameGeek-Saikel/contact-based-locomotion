// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabAnimation.cpp
 * @brief 动画 Lab 的姿态层：动画集解析、面向控制与 pivot 软锁。
 *
 * Motion Matching 是唯一的姿态来源；本文件只保存宿主侧的片段元数据、面向/上身先导
 * 与 pivot 软锁，不推进 MotionRuntime。
 */

#include <AnimationLab/Lab/LabInternal.h>

#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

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
        // 资产可能把 Run / Jog 分开；Run 优先，Jog 是 UAL 的奔跑循环回退。
        set.RunLoop = findFirst({"Run_Loop", "Run_Fwd_Loop"});
        set.RunEnter = findFirst({"Run_Start", "Run_Enter", "Run_Entry"});
        set.RunExit = findFirst({"Run_Stop", "Run_End", "Run_Exit"});
        set.JogLoop = findFirst({"Jog_Fwd_Loop", "Jog_Loop"});
        set.JogEnter = findFirst({"Jog_Start", "Jog_Enter", "Jog_Entry"});
        set.JogExit = findFirst({"Jog_Stop", "Jog_End", "Jog_Exit"});
        return set;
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
     * @brief 移动相机转向的支撑脚 pivot 锁。
     *
     * 相机转向时身体在转、支撑脚在世界里本该静止：纯动画姿态会把鞋底跟着身体一起
     * 横移（实测支撑脚横向 0.8 m/s）。这里把承重最大的支撑脚锚在世界里，让身体绕它
     * 转；换脚/离开支撑相时锚点按 0.10 s 渐出，同一只脚在渐出完成前不重锚。断距
     * 0.14 m：超过它说明身体已经走出这一步的范围，先把锚点贴回脚位再渐出。
     *
     * 只在“身体自己在转”（相机转向/入弯刹车）时启用；纯 WASD 换向时身体偏航
     * 速率为 0，8 向步态已经覆盖方向变化，不需要 pivot。
     */
    void UpdateTurnPivotLock(LabApp& InOutApp, Anim::Pose& InOutPose, float InDeltaSeconds) noexcept
    {
        InOutApp.TurnPivotDebug = Anim::FootAnchorDebug{};
        if (!InOutApp.Settings.TurnPivot || InOutApp.PivotLock.IsActive() || !InOutApp.Kernel.Active)
        {
            InOutApp.TurnPivotLock.Reset();
            return;
        }
        const float planarSpeed{std::sqrt((InOutApp.Movement.Velocity.x * InOutApp.Movement.Velocity.x) +
                                          (InOutApp.Movement.Velocity.z * InOutApp.Movement.Velocity.z))};
        const bool running{(InOutApp.Movement.GaitTarget > 1.5F) || InOutApp.Movement.Sprint.Active() ||
                           InOutApp.Movement.Sprint.RunBraking};
        // 只认“身体绕支撑脚在转”：相机转向或身体自己的偏航速率。冲刺键位换向
        // （W→WA/WD）身体朝向不变、只有行进方向被 Lean 转向拉过去，支撑脚应该跟着
        // 步幅走，锚定反而会把脚钉住再弹回（粘连 + 腿部跳变）。
        const float viewError{std::fabs(std::remainder(InOutApp.Movement.ViewYaw - InOutApp.Movement.Yaw, 6.2831853F))};
        const bool turning{(std::fabs(InOutApp.Movement.ViewYawRate) > 0.40F) || (viewError > 0.15F) ||
                           (std::fabs(InOutApp.Movement.YawRate) > 0.60F)};
        // 横移（纯 A/D 或侧向为主的斜向）不锚：身体在转（跟随相机），但行进方向在
        // 侧面——把承重脚钉住会让腿在侧移中越拉越长，释放时弹回（粘连 + 腿部跳变）。
        // pivot 只服务“面朝方向≈行进方向”的转弯。
        const bool forwardTravel{InOutApp.Movement.CleanInput.y > 0.30F};
        // 只服务奔跑：走路的支撑相占空比高、脚本来就在地面上滚，锚定会和动画抢
        // 脚位（实测走路相机转向的驱动脚滑移从 0.79 涨到 3.3 m/s）。
        if (!running || !turning || !forwardTravel || !InOutApp.Movement.HasMoveInput || (planarSpeed < 1.20F))
        {
            InOutApp.TurnPivotLock.Reset();
            return;
        }

        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        // 选**已 settled 且载荷最大**的支撑脚：刚落地的前两帧脚还在被惯性化带到
        // 接触面，这时锚定会把脚拽向还没站稳的位置；权威层的 SupportFoot 按脚速
        // 选出，换步瞬间会在两脚之间跳。
        std::int32_t support{-1};
        float bestLoad{0.0F};
        for (std::uint32_t foot{0U}; (foot < InOutApp.Kernel.FootCount) && (foot < skeleton.Feet.size()); ++foot)
        {
            const LabFootContact& contact{InOutApp.Kernel.Feet[foot]};
            // 奔跑支撑相只有 5–7 tick：等 3 tick 再锚，落地那两 tick 的横向速度
            // （1.2 m/s）已经漏过去了。落地当 tick 就锚，渐入 0.04 s 把落脚的冲量抹平。
            if (!contact.Stance || (InOutApp.Kernel.FootValid[foot] == 0U))
            {
                continue;
            }
            if (contact.LoadShare > bestLoad)
            {
                bestLoad = contact.LoadShare;
                support = static_cast<std::int32_t>(foot);
            }
        }
        // 没有权威支撑脚时传 -1：锚点按 0.10 s 渐出，比在两只脚之间来回跳更稳。
        Anim::Vec3 footWorld{};
        if (support >= 0)
        {
            const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
            const Anim::Vec3 bodyPosition{
                InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
            footWorld =
                bodyPosition +
                Anim::Rotate(yaw, FootContactPoint(InOutPose, skeleton.Feet[static_cast<std::size_t>(support)]));
        }
        Anim::FootAnchorConfig config{};
        // 奔跑转向时身体/速度会落后步幅方向 0.2 rad 左右（1.2 m/s 横拖），pivot 要
        // 真把承重脚按在世界里：0.65 权重挡不住，断裂距离 0.10 m 又在一个支撑相内
        // 就被跨过。加大权重与断裂窗口，让腿吸收残差（正常关节弯曲范围内），换脚
        // 仍由渐出承担。
        config.MaxWeight = 0.90F;
        config.FadeInSeconds = 0.04F;
        config.FadeOutSeconds = 0.10F;
        config.BreakDistance = 0.22F;
        InOutApp.TurnPivotLock.Tick(
            InOutPose,
            skeleton,
            support,
            footWorld,
            Anim::Vec3{InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z},
            InOutApp.Movement.Yaw,
            InDeltaSeconds,
            config,
            &InOutApp.TurnPivotDebug);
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
            InOutApp.PivotLock.Reset();
            return;
        }

        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        const bool wantPivot{InOutApp.Movement.TurnActive &&
                             (InSelectedTurn || InOutApp.PivotLock.IsActive() || InOutApp.PivotLock.Foot() >= 0)};
        std::int32_t support{-1};
        if (wantPivot)
        {
            const std::int32_t activeFoot{InOutApp.PivotLock.Foot()};
            if ((activeFoot >= 0) && (static_cast<std::size_t>(activeFoot) < InOutApp.MotionReport.FootCount) &&
                (InOutApp.MotionReport.Feet[activeFoot].Phase == Anim::FootPhase::Support))
            {
                support = activeFoot;
            }
            else
            {
                support = SelectPivotFoot(InOutApp, InOutPose);
            }
        }

        Anim::Vec3 footWorld{};
        if ((support >= 0) && (static_cast<std::size_t>(support) < skeleton.Feet.size()))
        {
            const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
            const Anim::Vec3 bodyPosition{
                InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
            footWorld =
                bodyPosition +
                Anim::Rotate(yaw, FootContactPoint(InOutPose, skeleton.Feet[static_cast<std::size_t>(support)]));
        }
        else
        {
            support = -1;
        }

        // 站立 pivot：权重上限 1.0，锚定 0.40 s 后按当前脚位重锚，避免整段转身拧腿。
        Anim::FootAnchorConfig config{};
        config.MaxWeight = 1.0F;
        config.RefreshSeconds = 0.40F;
        InOutApp.PivotLock.Tick(
            InOutPose,
            skeleton,
            support,
            footWorld,
            Anim::Vec3{InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z},
            InOutApp.Movement.Yaw,
            InDeltaSeconds,
            config);
    }

    /**
     * @brief 双支撑副脚锚定：主脚由 MovementAuthority 约束，副脚用 IK 吸收残差。
     *
     * 只修改显示姿态，不写运行时搜索状态；与站立 Turn 的 PivotLock 互斥。
     */
    void UpdateSecondaryFootLock(LabApp& InOutApp, Anim::Pose& InOutPose, float InDeltaSeconds) noexcept
    {
        if (!InOutApp.Settings.SecondaryFootLock || InOutApp.PivotLock.IsActive() ||
            InOutApp.TurnPivotLock.IsActive() || !InOutApp.Kernel.Active)
        {
            InOutApp.SecondaryLock.Reset();
            InOutApp.SecondaryLockDebug = Anim::FootAnchorDebug{};
            return;
        }
        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        const std::int32_t mainFoot{static_cast<std::int32_t>(InOutApp.Movement.MovementAuthority.SupportFoot)};
        const bool runGait{(InOutApp.Movement.GaitTarget > 1.5F) || InOutApp.Movement.Sprint.Active() ||
                           InOutApp.Movement.Sprint.RunBraking};
        // 双支撑副脚锚点只服务“慢速站定/走稳”的双脚支撑。奔跑收跑、急停保持段与
        // 高速滑行里，身体要在一只脚上减速 0.2–0.5 m，锚点会把腿逐渐拉长，断裂
        // 那一帧整条腿弹回——就是“脚粘在地板上、腿闪一下”。这些状态一律不锚。
        const float planarSpeed{std::sqrt((InOutApp.Movement.Velocity.x * InOutApp.Movement.Velocity.x) +
                                          (InOutApp.Movement.Velocity.z * InOutApp.Movement.Velocity.z))};
        const bool anchorStateBlocked{InOutApp.Movement.Intent.Braking || (InOutApp.Movement.BrakeHoldSeconds > 0.0F) ||
                                      (planarSpeed > 0.80F)};
        const bool sideInput{
            (std::fabs(InOutApp.Movement.CleanInput.x) > 0.15F) &&
            (std::fabs(InOutApp.Movement.CleanInput.x) > (std::fabs(InOutApp.Movement.CleanInput.y) * 1.20F))};
        if (runGait || sideInput || anchorStateBlocked)
        {
            InOutApp.SecondaryLock.Reset();
            InOutApp.SecondaryLockDebug = Anim::FootAnchorDebug{};
            return;
        }
        bool otherSupport{false};
        std::int32_t otherFoot{-1};
        for (std::uint32_t foot{0U}; foot < InOutApp.MotionReport.FootCount; ++foot)
        {
            if ((static_cast<std::int32_t>(foot) != mainFoot) &&
                (InOutApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support) && (foot < skeleton.Feet.size()))
            {
                otherSupport = true;
                otherFoot = static_cast<std::int32_t>(foot);
                break;
            }
        }
        const std::int32_t secondary{otherSupport ? otherFoot : -1};
        Anim::Vec3 footWorld{};
        if ((secondary >= 0) && (static_cast<std::size_t>(secondary) < skeleton.Feet.size()))
        {
            const Anim::Quat bodyYaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
            const Anim::Vec3 footModel{FootContactPoint(InOutPose, skeleton.Feet[static_cast<std::size_t>(secondary)])};
            const Anim::Vec3 footRotated{Anim::Rotate(bodyYaw, footModel)};
            footWorld = Anim::Vec3{InOutApp.Movement.Position.x + footRotated.X,
                                   InOutApp.Movement.Position.y + footRotated.Y,
                                   InOutApp.Movement.Position.z + footRotated.Z};
        }

        // 双支撑副脚：软权重上限 0.85，不重锚（换脚/释放由渐出承担）。
        // 断裂距离按“腿被拉直之前”给：身体在减速/换向时脚被锚住，超过它就渐出，
        // 脚回到动画轨迹。旧实现没有断裂判据，锚点把腿拉长到 IK 夹紧，
        // 释放那一帧整条腿弹回，就是“脚粘在地板上、腿闪一下”。
        Anim::FootAnchorConfig config{};
        config.MaxWeight = 0.75F;
        config.FadeInSeconds = 0.08F;
        config.FadeOutSeconds = 0.12F;
        // 站定/走稳时身体相对支撑脚会移动 0.1–0.2 m，这是正常的重心转移，不是断裂。
        config.BreakDistance = 0.18F;
        InOutApp.SecondaryLock.Tick(
            InOutPose,
            skeleton,
            secondary,
            footWorld,
            Anim::Vec3{InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z},
            InOutApp.Movement.Yaw,
            InDeltaSeconds,
            config,
            &InOutApp.SecondaryLockDebug);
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
        /** 站立时头/腰最多扭 45°；再大的角必须由 Turn 片段的身体转动完成。 */
        constexpr float UpperBodyLimit{0.7853982F};
        /** 超过 50° 才起 Turn 片段；与 45° 上限留 5° 迟滞，避免相机在阈值上抖动。 */
        constexpr float TurnStartLimit{0.8727F};
        const float viewYaw{ViewYawOf(InCamera)};
        const float speed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};
        const bool sprintActive{InOutState.Sprint.Active()};
        // 移动中跟控制帧；Run 的 8 向循环相对身体取方向权重，因此身体不能
        // 强行对准速度；站立/原地转身才跟原始视角。
        const float desiredYaw{ResolveDesiredYaw(InOutState, viewYaw)};
        const float desiredDelta{std::remainder(desiredYaw - InOutState.Yaw, 6.2831853F)};
        const bool stationary{!InOutState.HasMoveInput && (speed < 0.20F)};
        InOutState.TurnCooldown = std::max(0.0F, InOutState.TurnCooldown - InDeltaSeconds);

        // 站立转身只走 authored Turn 片段：身体 yaw 由片段的 root motion 驱动
        // （LabQuery 消费 RootDeltaYaw）。控制器在站立时**不再**直接转身体——旧实现
        // 用 2.5 rad/s 追相机，Idle 里整只脚会在地面上扫弧（滑步），而且 turn 片段
        // 永远等不到起手条件。剩余角由头/腰承担，上限 45°。
        if ((InOutState.TurnRequestTimer <= 0.0F) && !inTurn && InOutState.TurnActive)
        {
            // 搜索窗口内没拿到 Turn 片段：放弃本次请求，冷却后重试；身体原地不动。
            InOutState.TurnActive = false;
            InOutState.TurnRequestYaw = 0.0F;
            InOutState.TurnRequestPeakYaw = 0.0F;
            InOutState.TurnCooldown = 0.20F;
        }
        if (stationary && !inTurn && !sprintActive && !InOutState.TurnActive && (InOutState.TurnCooldown <= 0.0F) &&
            (std::fabs(desiredDelta) > TurnStartLimit))
        {
            InOutState.TurnActive = true;
            InOutState.TurnRequestYaw = desiredDelta;
            InOutState.TurnRequestPeakYaw = desiredDelta;
            InOutState.TurnRequestTimer = 0.25F;
        }
        const bool rootMotionTurn{InRootMotionTurn};
        if (inTurn && InOutState.TurnActive)
        {
            // 片段一旦开播就完整播完：目标角在起手时固定，身体角度只能沿片段 root
            // 继续走。相机回摆不取消、不反向、也不重新起一段；片段结束后剩余角
            // 交给头/腰（≤45°），超过上限时由冷却后的下一次请求再起一段。
            InOutState.TurnRequestTimer = std::max(InOutState.TurnRequestTimer, 0.25F);
        }
        else if (!inTurn && (InOutState.TurnRequestTimer > 0.0F))
        {
            InOutState.TurnRequestTimer = std::max(0.0F, InOutState.TurnRequestTimer - InDeltaSeconds);
        }
        // 非 RM fallback：没有 RootYawDelta，身体由下面的控制器按片段速率补角。补到
        // 相机方向后结束请求——这类片段的末帧检测可能因为循环播放永远等不到，请求
        // 不结束会让查询一直只允许 Turn 片段。
        if (inTurn && !rootMotionTurn && InOutState.TurnActive && stationary && (std::fabs(desiredDelta) < 0.10F))
        {
            InOutState.TurnActive = false;
            InOutState.TurnRequestTimer = 0.0F;
            InOutState.TurnRequestYaw = 0.0F;
            InOutState.TurnRequestPeakYaw = 0.0F;
            InOutState.TurnCooldown = 0.20F;
        }

        const float previousYaw{InOutState.Yaw};
        // 站立：控制器不写 yaw（Turn 片段的 root motion 在 LabQuery 里消费）；
        // 移动：按控制帧角速度转身。非 RM Turn 片段（缺 RM 资产时的 fallback）没有
        // RootYawDelta，仍然由控制器按片段速率补角，否则身体永远不转。
        const bool waitingForClip{stationary && !inTurn};
        const float appliedRate{(rootMotionTurn || waitingForClip) ? 0.0F : InTurnRateRadPerSec};
        InOutState.Yaw = ApproachAngle(InOutState.Yaw, desiredYaw, appliedRate * InDeltaSeconds);
        InOutState.YawRate = (InDeltaSeconds > 1.0e-5F) ? ((InOutState.Yaw - previousYaw) / InDeltaSeconds) : 0.0F;

        // 移动转身：头胸先导。身体追控制帧期间上身提前朝目标方向偏一点，身体跟上后
        // 误差自然收敛、先导也收回；直行时误差≈0，先导带有 0.05 rad 死区不会来回扭。
        // 先导方向取“视角 − 身体”的剩余角：身体追控制帧很紧，控制帧−身体的瞬时差很小，
        // 用它会算出几乎没有先导；视角误差才是玩家感知的“还要转多少”。
        // Run 是全身前倾的步态，不再叠加“上半身追视角”的先导，避免
        // 相机绕到侧面时躯干在奔跑中段持续扭转。
        const float leadSource{sprintActive ? 0.0F
                               : stationary ? desiredDelta
                                            : std::remainder(viewYaw - InOutState.Yaw, 6.2831853F)};
        const float leadMagnitude{std::clamp(std::fabs(leadSource) - 0.05F, 0.0F, InMovingLeadRad)};
        const float lead{std::copysign(leadMagnitude, leadSource)};
        // 站立：头/腰直接对齐相机，但**限幅 45°**。多出来的角只能由身体（Turn 片段）
        // 完成；旧实现把 140°/160° 的 48°/68° 剩余角全压到脊柱上，就是“拧成麻花”。
        // 片段播放期间同一条限幅：身体在转，头/腰保持朝相机先导，剩余角自然收敛。
        const float upperBodyTarget{stationary ? std::clamp(desiredDelta, -UpperBodyLimit, UpperBodyLimit) : lead};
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