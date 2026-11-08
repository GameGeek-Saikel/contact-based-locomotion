// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabSprint.cpp
 * @brief 动画 Lab 的奔跑/冲刺步态：片段解析、阶段切换、查询标签与速度朝向。
 *
 * 优先 Run_*（Run_Start/Run_Loop/Run_Stop），其次 Jog 循环，最后回退 Sprint。
 * MM 与 --no-mm 状态机只消费同一份 LabSprintProfile / LabSprintState，避免
 * 两边各写一套时长与标签规则。内部仍沿用 Sprint 命名以兼容现有探针/录制。
 */

#include <AnimationLab/Lab/LabInternal.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        /** Sprint_Exit 的制动段上限；UAL 的片段在约 0.47 s 后保持静止。 */
        constexpr float MaxStopSeconds{0.55F};

        [[nodiscard]] float ClipDuration(const LabApp& InApp, std::int32_t InClip) noexcept
        {
            if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InApp.Asset.Animations.size()))
            {
                return 0.0F;
            }
            return InApp.Asset.Animations[static_cast<std::size_t>(InClip)].Duration;
        }

        [[nodiscard]] const char* ClipName(const LabApp& InApp, std::int32_t InClip) noexcept
        {
            if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InApp.Asset.Animations.size()))
            {
                return "";
            }
            return InApp.Asset.Animations[static_cast<std::size_t>(InClip)].Name.c_str();
        }

        void ResetSprintPhase(LabSprintState& InOutState) noexcept
        {
            InOutState.Phase = LabSprintPhase::None;
            InOutState.PhaseSeconds = 0.0F;
            InOutState.EntrySpeedMps = 0.0F;
            InOutState.ExitSpeedMps = 0.0F;
        }

        void BeginSprintPhase(LabSprintState& InOutState, LabSprintPhase InPhase, float InCurrentSpeedMps) noexcept
        {
            InOutState.Phase = InPhase;
            InOutState.PhaseSeconds = 0.0F;
            if (InPhase == LabSprintPhase::Enter)
            {
                InOutState.EntrySpeedMps = InCurrentSpeedMps;
                InOutState.ExitSpeedMps = 0.0F;
            }
            else if (InPhase == LabSprintPhase::Exit)
            {
                InOutState.ExitSpeedMps = InCurrentSpeedMps;
                InOutState.EntrySpeedMps = 0.0F;
            }
            else
            {
                InOutState.EntrySpeedMps = InCurrentSpeedMps;
                InOutState.ExitSpeedMps = 0.0F;
            }
        }

        /**
         * @brief 用脚相对根的峰峰水平位移估计循环步态速度。
         *
         * 数据库的 FootSample.PositionLocal 已经是相对根骨的位置，因此对 InPlace /
         * Extract 两种根策略都成立。它用于 RM 片段的兜底速度，以及诊断根运动是否
         * 与脚实际踏出的步幅一致。
         */
        [[nodiscard]] float MeasureStrideSpeed(const Anim::MotionDatabase& InDatabase,
                                               const Anim::ClipInfo& InClip) noexcept
        {
            if (!(InClip.Duration > 1.0e-4F) || (InClip.FrameCount < 2U) ||
                (InClip.FirstFrame >= InDatabase.Frames.size()))
            {
                return 0.0F;
            }
            const std::uint32_t frameEnd{
                std::min(InClip.FirstFrame + InClip.FrameCount, static_cast<std::uint32_t>(InDatabase.Frames.size()))};
            float excursionSum{0.0F};
            std::uint32_t validFeet{0U};
            for (std::size_t footIndex{0U}; footIndex < InDatabase.SkeletonData.Feet.size(); ++footIndex)
            {
                float excursion{0.0F};
                for (std::uint32_t from{InClip.FirstFrame}; from < frameEnd; ++from)
                {
                    const Anim::MotionFrame& a{InDatabase.Frames[from]};
                    if (footIndex >= a.FootCount)
                    {
                        continue;
                    }
                    for (std::uint32_t to{from + 1U}; to < frameEnd; ++to)
                    {
                        const Anim::MotionFrame& b{InDatabase.Frames[to]};
                        if (footIndex >= b.FootCount)
                        {
                            continue;
                        }
                        const Anim::Vec3& pa{a.Feet[footIndex].PositionLocal};
                        const Anim::Vec3& pb{b.Feet[footIndex].PositionLocal};
                        const float dx{pb.X - pa.X};
                        const float dz{pb.Z - pa.Z};
                        excursion = std::max(excursion, std::sqrt((dx * dx) + (dz * dz)));
                    }
                }
                if (excursion > 0.0F)
                {
                    excursionSum += excursion;
                    ++validFeet;
                }
            }
            if (validFeet == 0U)
            {
                return 0.0F;
            }
            return (2.0F * (excursionSum / static_cast<float>(validFeet))) / InClip.Duration;
        }
    }  // namespace

    void PrepareSprintDatabaseForRootMotion(Anim::MotionDatabase& InOutDatabase) noexcept
    {
        constexpr float GaitSpeedMps{3.7F};
        bool patched{false};
        const std::uint32_t gaitTags{Anim::ToMask(Anim::ClipTag::Run) | Anim::ToMask(Anim::ClipTag::Jog) |
                                     Anim::ToMask(Anim::ClipTag::Sprint)};
        for (Anim::ClipInfo& info : InOutDatabase.Clips)
        {
            if ((info.Tags & gaitTags) == 0U)
            {
                continue;
            }
            // 循环按 gait speed 播放；Enter/Exit 是转场 one-shot，按 1x 播放。
            const float speed{Anim::HasTag(info.Tags, Anim::ClipTag::Loop) ? GaitSpeedMps : 0.0F};
            info.AuthoredSpeedMps = speed;
            const std::uint32_t first{info.FirstFrame};
            const std::uint32_t last{
                std::min(first + info.FrameCount, static_cast<std::uint32_t>(InOutDatabase.Frames.size()))};
            for (std::uint32_t frame{first}; frame < last; ++frame)
            {
                InOutDatabase.Frames[frame].AuthoredSpeedMps = speed;
            }
            patched = true;
        }
        if (patched)
        {
            std::fprintf(stderr, "animation lab: --rm 下奔跑/冲刺改用输入积分（RM 根位移与原地步幅不匹配）\n");
        }
    }

    void ResolveSprintProfile(LabApp& InOutApp) noexcept
    {
        LabSprintProfile profile{};
        const LabAnimationSet& animations{InOutApp.Animations};

        // Run 优先；UAL 没有 Run 资产时用 Jog 循环作为奔跑，Sprint 只作最后回退。
        // --sprint-shield 是显式测试 Sprint 资产的开关，不能让 Run/Jog 悄悄覆盖它。
        const bool hasSprint{(animations.Sprint >= 0) || (animations.SprintShield >= 0)};
        const bool preferSprint{InOutApp.Settings.SprintShield && hasSprint};
        const bool useRun{!preferSprint && (animations.RunLoop >= 0)};
        const bool useJog{!preferSprint && !useRun && (animations.JogLoop >= 0)};
        const bool useSprint{preferSprint || (!useRun && !useJog && hasSprint)};
        if (useRun)
        {
            profile.LoopClip = animations.RunLoop;
            profile.EnterClip = animations.RunEnter;
            profile.ExitClip = animations.RunExit;
            profile.GaitTag = Anim::ToMask(Anim::ClipTag::Run);
            profile.EnterTag = Anim::ToMask(Anim::ClipTag::RunEnter);
            profile.ExitTag = Anim::ToMask(Anim::ClipTag::RunExit);
            profile.EnterMaxEntrySpeedMps = 1.5F;
        }
        else if (useJog)
        {
            profile.LoopClip = animations.JogLoop;
            profile.EnterClip = animations.JogEnter;
            profile.ExitClip = animations.JogExit;
            profile.GaitTag = Anim::ToMask(Anim::ClipTag::Jog);
            profile.EnterTag = Anim::ToMask(Anim::ClipTag::RunEnter);
            profile.ExitTag = Anim::ToMask(Anim::ClipTag::RunExit);
            profile.EnterMaxEntrySpeedMps = 1.5F;
        }
        else if (useSprint)
        {
            const bool hasRegular{animations.Sprint >= 0};
            const bool hasShield{animations.SprintShield >= 0};
            const bool requestShield{InOutApp.Settings.SprintShield};
            if (requestShield && !hasShield)
            {
                std::fprintf(stderr,
                             "animation lab: --sprint-shield 指定但资产缺少 Sprint_Shield_Loop；回退 Sprint_Loop\n");
            }
            if (hasRegular && (!requestShield || !hasShield))
            {
                profile.LoopClip = animations.Sprint;
                profile.UseShield = false;
            }
            else
            {
                profile.LoopClip = animations.SprintShield;
                profile.UseShield = true;
                if (!requestShield)
                {
                    std::fprintf(stderr, "animation lab: 资产缺少 Sprint_Loop；自动使用 UAL2 Sprint_Shield_Loop\n");
                }
            }
            profile.EnterClip = animations.SprintEnter;
            profile.ExitClip = animations.SprintExit;
            profile.GaitTag = Anim::ToMask(Anim::ClipTag::Sprint);
            profile.EnterTag = Anim::ToMask(Anim::ClipTag::SprintEnter);
            profile.ExitTag = Anim::ToMask(Anim::ClipTag::SprintExit);
            profile.EnterMaxEntrySpeedMps = 0.35F;
        }

        profile.Enabled = profile.LoopClip >= 0;
        profile.EnterClip = (ClipDuration(InOutApp, profile.EnterClip) > 0.0F) ? profile.EnterClip : -1;
        profile.ExitClip = (ClipDuration(InOutApp, profile.ExitClip) > 0.0F) ? profile.ExitClip : -1;
        profile.EnterSeconds = ClipDuration(InOutApp, profile.EnterClip);
        profile.ExitSeconds = ClipDuration(InOutApp, profile.ExitClip);
        // Sprint_Exit 后 1.2 s 是静止保持；Run/Jog 的 Stop 若存在则按整段播放。
        profile.StopSeconds = (profile.ExitSeconds > 0.0F) ? (profile.GaitTag == Anim::ToMask(Anim::ClipTag::Sprint)
                                                                  ? std::min(profile.ExitSeconds, MaxStopSeconds)
                                                                  : profile.ExitSeconds)
                                                           : 0.0F;
        profile.PlayOneShots = (useRun || useJog) && (profile.HasEnter() || profile.HasExit());
        profile.LoopSpeedMps = 3.7F;

        if (profile.Enabled && InOutApp.MotionMatchingReady)
        {
            const char* loopName{ClipName(InOutApp, profile.LoopClip)};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            for (const Anim::ClipInfo& info : database.Clips)
            {
                if (info.Name != loopName)
                {
                    continue;
                }
                if (info.AuthoredSpeedMps > 0.0F)
                {
                    profile.LoopSpeedMps = info.AuthoredSpeedMps;
                }
                else
                {
                    const float strideSpeed{MeasureStrideSpeed(database, info)};
                    if (strideSpeed > 0.5F)
                    {
                        profile.LoopSpeedMps = strideSpeed;
                    }
                }
                break;
            }
        }

        if (!profile.Enabled)
        {
            std::fprintf(stderr, "animation lab: 资产缺少 Run/Jog/Sprint 循环；Shift 将保持步行\n");
        }
        InOutApp.Sprint = profile;
    }

    void UpdateSprintIntent(LabMoveState& InOutState,
                            const LabMoveConfig& InConfig,
                            bool InSprintHeld,
                            bool InWantsMove,
                            float InCurrentSpeedMps) noexcept
    {
        LabSprintState& sprint{InOutState.Sprint};
        sprint.Intent = InConfig.Sprint.Enabled && InSprintHeld && InWantsMove;
        if (!InConfig.Sprint.Enabled)
        {
            ResetSprintPhase(sprint);
            return;
        }

        if (sprint.Intent)
        {
            if ((sprint.Phase == LabSprintPhase::None) || (sprint.Phase == LabSprintPhase::Exit))
            {
                // Run/Jog 资产提供起跑片段时从 Walk 也能播；Sprint 仍只在低速静止起步
                // 时播（UAL 的 Sprint_Enter 宽站姿不适合从 Walk 混入）。
                const bool useOneShots{InConfig.UseSprintOneShots || InConfig.Sprint.PlayOneShots};
                const bool useEnter{useOneShots && InConfig.Sprint.HasEnter() &&
                                    (InCurrentSpeedMps <= InConfig.Sprint.EnterMaxEntrySpeedMps)};
                BeginSprintPhase(sprint, useEnter ? LabSprintPhase::Enter : LabSprintPhase::Loop, InCurrentSpeedMps);
            }
            return;
        }

        if ((sprint.Phase == LabSprintPhase::Enter) || (sprint.Phase == LabSprintPhase::Loop))
        {
            // 松 Shift 但仍按着方向键：直接回 Walk。Run/Jog 的 Stop 片段只在完整停下时
            // 播放；Sprint_Exit 还带 1.2 s 静止保持，默认仍不播。
            const bool useOneShots{InConfig.UseSprintOneShots || InConfig.Sprint.PlayOneShots};
            const bool canBrake{useOneShots && InConfig.Sprint.HasExit() &&
                                (InCurrentSpeedMps > (InConfig.MaxSpeedMps * 0.5F))};
            if (!InWantsMove && canBrake)
            {
                BeginSprintPhase(sprint, LabSprintPhase::Exit, InCurrentSpeedMps);
            }
            else
            {
                ResetSprintPhase(sprint);
            }
        }
        else if ((sprint.Phase == LabSprintPhase::Exit) && InWantsMove)
        {
            // 收跑途中重新按方向：退出制动，回到 Walk；若 Shift 仍按着会在上面重新 Enter。
            ResetSprintPhase(sprint);
        }
    }

    void AdvanceSprintPhaseFromAnimation(LabApp& InOutApp, float InDeltaSeconds) noexcept
    {
        LabSprintState& sprint{InOutApp.Movement.Sprint};
        if (sprint.Phase == LabSprintPhase::None)
        {
            sprint.PhaseSeconds = 0.0F;
            return;
        }
        sprint.PhaseSeconds += std::max(0.0F, InDeltaSeconds);
        if (sprint.Phase == LabSprintPhase::Loop)
        {
            return;
        }

        const std::int32_t expected{SprintClipForPhase(InOutApp.Sprint, sprint.Phase)};
        const float targetSeconds{(sprint.Phase == LabSprintPhase::Enter) ? InOutApp.Sprint.EnterSeconds
                                                                          : InOutApp.Sprint.StopSeconds};
        const bool hasTarget{(expected >= 0) && (targetSeconds > 0.0F)};
        const bool playing{(expected >= 0) && (InOutApp.Player.GetClipIndex() == expected)};
        const float clipTime{InOutApp.Player.GetTime()};
        if (playing)
        {
            // 片段实际时间优先；搜索/过渡延迟时 PhaseSeconds 作为兜底，不让阶段卡死。
            sprint.PhaseSeconds = std::max(sprint.PhaseSeconds, clipTime);
        }
        const bool endedByClip{playing && hasTarget && (clipTime >= std::max(0.0F, targetSeconds - 1.0e-3F))};
        const bool endedByTimer{hasTarget && (sprint.PhaseSeconds >= (targetSeconds + 0.25F))};
        if (!endedByClip && !endedByTimer)
        {
            return;
        }

        if (sprint.Phase == LabSprintPhase::Enter)
        {
            sprint.Phase = LabSprintPhase::Loop;
            // 标记加速斜坡已完成：Loop 阶段用 PhaseSeconds < EnterSeconds 判断是否
            // 还处于“跳过 Enter 后的追赶”窗口。
            sprint.PhaseSeconds = InOutApp.Sprint.EnterSeconds;
            sprint.EntrySpeedMps = 0.0F;
        }
        else
        {
            ResetSprintPhase(sprint);
        }
    }

    std::int32_t SprintClipForPhase(const LabSprintProfile& InProfile, LabSprintPhase InPhase) noexcept
    {
        switch (InPhase)
        {
            case LabSprintPhase::Enter:
                return InProfile.EnterClip;
            case LabSprintPhase::Loop:
                return InProfile.LoopClip;
            case LabSprintPhase::Exit:
                return InProfile.ExitClip;
            case LabSprintPhase::None:
                break;
        }
        return -1;
    }

    void ApplySprintQueryTags(const LabSprintProfile& InProfile,
                              const LabSprintState& InState,
                              Anim::MotionQuery& InOutQuery) noexcept
    {
        if (!InProfile.Enabled || !InState.Active())
        {
            return;
        }
        // Exit 阶段没有移动输入，宿主可能已经打了 Idle flag；one-shot 标签必须
        // 优先于 Idle-only，否则收跑片段永远选不到。
        InOutQuery.Flags &= ~(Anim::MotionQueryFlagIdle | Anim::MotionQueryFlagLocomotion);
        InOutQuery.Flags |= Anim::MotionQueryFlagLockSelection;
        switch (InState.Phase)
        {
            case LabSprintPhase::Enter:
                InOutQuery.RequiredClipTags = InProfile.GaitTag | InProfile.EnterTag;
                InOutQuery.MaxCandidateFrameOffset = 1U;
                break;
            case LabSprintPhase::Loop:
                InOutQuery.RequiredClipTags = InProfile.GaitTag | Anim::ToMask(Anim::ClipTag::Loop);
                if (InProfile.UseShield)
                {
                    InOutQuery.RequiredClipTags |= Anim::ToMask(Anim::ClipTag::SprintShield);
                }
                else if (InProfile.GaitTag == Anim::ToMask(Anim::ClipTag::Sprint))
                {
                    InOutQuery.ExcludedClipTags = Anim::ToMask(Anim::ClipTag::SprintShield);
                }
                break;
            case LabSprintPhase::Exit:
                InOutQuery.RequiredClipTags = InProfile.GaitTag | InProfile.ExitTag;
                InOutQuery.MaxCandidateFrameOffset = 1U;
                break;
            case LabSprintPhase::None:
                break;
        }
    }

    float ResolveDesiredYaw(const LabMoveState& InState, float InViewYaw) noexcept
    {
        const float speed{
            std::sqrt((InState.Velocity.x * InState.Velocity.x) + (InState.Velocity.z * InState.Velocity.z))};
        if (InState.Sprint.Active())
        {
            // 冲刺只锁前向姿态：身体必须对准实际位移方向，而不是相机/意图方向。
            // 速度高时用速度；起步速度低时用 wish 先把身体转过去；两者都很小时保持。
            if (speed >= 0.25F)
            {
                return std::atan2(InState.Velocity.x, InState.Velocity.z);
            }
            const float desiredSquared{(InState.DesiredVelocity.x * InState.DesiredVelocity.x) +
                                       (InState.DesiredVelocity.z * InState.DesiredVelocity.z)};
            if (desiredSquared > 1.0e-4F)
            {
                return std::atan2(InState.DesiredVelocity.x, InState.DesiredVelocity.z);
            }
            if (speed > 0.05F)
            {
                return std::atan2(InState.Velocity.x, InState.Velocity.z);
            }
            return InState.Yaw;
        }

        const bool moving{InState.HasMoveInput || (speed >= 0.20F)};
        return moving ? InState.ControlYaw : InViewYaw;
    }
}  // namespace Cbl::Demo::AnimationLab
