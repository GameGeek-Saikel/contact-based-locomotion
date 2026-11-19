// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabSprint.cpp
 * @brief 动画 Lab 的奔跑/冲刺步态：片段解析、阶段切换、查询标签与速度朝向。
 *
 * 优先 Run_*（Run_Start/Run_Loop/Run_Stop），其次 UAL 的 8 向 Jog 循环；
 * Sprint 动画不再进入 Lab。Motion Matching 只消费同一份 Profile/State，避免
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
            InOutState.ReachedRunSpeed = false;
            InOutState.EnterPlayed = false;
        }

        void BeginSprintPhase(LabSprintState& InOutState, LabSprintPhase InPhase, float InCurrentSpeedMps) noexcept
        {
            InOutState.Phase = InPhase;
            InOutState.PhaseSeconds = 0.0F;
            InOutState.ReachedRunSpeed = false;
            if (InPhase == LabSprintPhase::Enter)
            {
                InOutState.EntrySpeedMps = InCurrentSpeedMps;
                InOutState.ExitSpeedMps = 0.0F;
                InOutState.EnterPlayed = true;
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
        constexpr float GaitSpeedMps{2.8F};
        bool patched{false};
        const std::uint32_t gaitTags{Anim::ToMask(Anim::ClipTag::Run) | Anim::ToMask(Anim::ClipTag::Jog)};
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
            std::fprintf(stderr,
                         "animation lab: --rm run/sprint uses input integration (RM root motion does not match "
                         "in-place stride)\n");
        }
    }

    void ResolveSprintProfile(LabApp& InOutApp) noexcept
    {
        LabSprintProfile profile{};
        const LabAnimationSet& animations{InOutApp.Animations};

        // Sprint 已移除：Run 优先；UAL 没有 Run 资产时用 Jog 循环作为奔跑。
        const bool useRun{animations.RunLoop >= 0};
        const bool useJog{!useRun && (animations.JogLoop >= 0)};
        if (useRun)
        {
            profile.LoopClip = animations.RunLoop;
            profile.EnterClip = animations.RunEnter;
            profile.ExitClip = animations.RunExit;
            profile.GaitTag = Anim::ToMask(Anim::ClipTag::Run);
            profile.EnterTag = Anim::ToMask(Anim::ClipTag::RunEnter);
            profile.ExitTag = Anim::ToMask(Anim::ClipTag::RunExit);
            // 从步行速度（1.07 m/s）按 Shift 也播 authored Enter：Jog 循环的支撑相
            // 只有 12–14%，直接进 Loop 时身体会浮空约 0.4 s、平均加速度只有约
            // 2 m/s²，支撑脚还会滑 3.5 m/s。Enter 的蹬地段是现成的 run-up，但开头
            // 的蓄力蹲姿会让步行起跑先停一下；先保留完整蓄力（实测 0.77 s 到 5 m/s、
            // 起步脚滑 1.72 m/s），按观感再决定是否跳过蓄力。
            profile.EnterMaxEntrySpeedMps = 1.30F;
        }
        else if (useJog)
        {
            profile.LoopClip = animations.JogLoop;
            profile.EnterClip = animations.JogEnter;
            profile.ExitClip = animations.JogExit;
            profile.GaitTag = Anim::ToMask(Anim::ClipTag::Jog);
            profile.EnterTag = Anim::ToMask(Anim::ClipTag::RunEnter);
            profile.ExitTag = Anim::ToMask(Anim::ClipTag::RunExit);
            // 从步行速度（1.07 m/s）按 Shift 也播 authored Enter：Jog 循环的支撑相
            // 只有 12–14%，直接进 Loop 时身体会浮空约 0.4 s、平均加速度只有约
            // 2 m/s²，支撑脚还会滑 3.5 m/s。Enter 的蹬地段是现成的 run-up，但开头
            // 的蓄力蹲姿会让步行起跑先停一下；先保留完整蓄力（实测 0.77 s 到 5 m/s、
            // 起步脚滑 1.72 m/s），按观感再决定是否跳过蓄力。
            profile.EnterMaxEntrySpeedMps = 1.30F;
        }

        profile.Enabled = profile.LoopClip >= 0;
        profile.EnterClip = (ClipDuration(InOutApp, profile.EnterClip) > 0.0F) ? profile.EnterClip : -1;
        profile.ExitClip = (ClipDuration(InOutApp, profile.ExitClip) > 0.0F) ? profile.ExitClip : -1;
        profile.EnterSeconds = ClipDuration(InOutApp, profile.EnterClip);
        profile.ExitSeconds = ClipDuration(InOutApp, profile.ExitClip);
        profile.StopSeconds = profile.ExitSeconds;
        profile.PlayOneShots = (useRun || useJog) && (profile.HasEnter() || profile.HasExit());
        profile.LoopSpeedMps = 2.8F;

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
            std::fprintf(stderr, "animation lab: asset has no Run/Jog loop; Shift keeps walking\n");
        }
        InOutApp.Sprint = profile;
    }

    void UpdateSprintIntent(LabMoveState& InOutState,
                            const LabMoveConfig& InConfig,
                            bool InSprintHeld,
                            bool InWantsMove,
                            float InCurrentSpeedMps,
                            float InDeltaSeconds) noexcept
    {
        LabSprintState& sprint{InOutState.Sprint};
        // 快速转向宽限：在“快速转向进行中且速度还没回到 Run 档”时豁免低速退 Run，
        // 避免转体中途闪 Walk。宽限按实际时间衰减，有界（≤0.8 s），不改变低速收跑语义。
        // 只豁免**切向**（90°–135°）：接近反向（>143°）必须走急停/退 Walk，否则反向
        // 制动会被 Run 的步幅权威顶住刹不下来（--key-brake 的 run_ws 要真的停住再退）。
        bool fastTurn{false};
        if (InOutState.Steering.Valid && InOutState.Steering.FastTurn)
        {
            const float velocityYaw{static_cast<float>(std::atan2(InOutState.Velocity.x, InOutState.Velocity.z))};
            const float lead{std::fabs(std::remainder(InOutState.Steering.Yaw - velocityYaw, 6.2831853F))};
            fastTurn = lead < 2.50F;
        }
        if (fastTurn)
        {
            sprint.FastTurnGraceSeconds = 0.80F;
        }
        sprint.FastTurnGraceSeconds = std::max(0.0F, sprint.FastTurnGraceSeconds - std::max(0.0F, InDeltaSeconds));
        sprint.Intent = InConfig.Sprint.Enabled && InSprintHeld && InWantsMove;
        if (!InConfig.Sprint.Enabled)
        {
            ResetSprintPhase(sprint);
            sprint.LowSpeedExit = false;
            return;
        }
        if (!InSprintHeld)
        {
            sprint.LowSpeedExit = false;
        }
        if (sprint.BrakeWalk)
        {
            if (InOutState.BrakeHoldSeconds > 0.0F)
            {
                // 急转制动把阶段清回 None 时还要记住“这一轮已经跑起来过”：否则
                // 速度掉到 0.5 m/s 以下、Shift 还按着，状态机会把它当成全新起步，
                // 在转身中途重新钉回 Jog_Enter。
                ResetSprintPhase(sprint);
                sprint.LowSpeedExit = true;
                sprint.BrakeWalk = true;
                return;
            }
            sprint.BrakeWalk = false;
        }

        if (sprint.Intent)
        {
            if (sprint.LowSpeedExit)
            {
                if (InCurrentSpeedMps < InConfig.SprintReenterSpeedMps)
                {
                    ResetSprintPhase(sprint);
                    return;
                }
                sprint.LowSpeedExit = false;
            }
            if (sprint.Active() && (sprint.Phase == LabSprintPhase::Loop) &&
                (InCurrentSpeedMps >= InConfig.SprintCruiseSpeedMps))
            {
                sprint.ReachedRunSpeed = true;
            }
            if (sprint.Active() && (sprint.Phase == LabSprintPhase::Loop) && sprint.ReachedRunSpeed &&
                (InCurrentSpeedMps < InConfig.SprintExitSpeedMps) && (sprint.FastTurnGraceSeconds <= 0.0F))
            {
                // 反向/碰撞把 Run 速度压到 Walk 档以下时，Jog 会以 0.2× 摆腿：
                // 一个支撑相要等半秒以上，推进力被接触门控清零。退回 Walk 先恢复
                // 步态，速度回到可跑范围再进 Run。
                ResetSprintPhase(sprint);
                sprint.LowSpeedExit = true;
                return;
            }
            // 只给纯前后起跑播 Enter；对角/侧向用 Jog 循环起步。
            const Math::Vec3 sprintWish{InOutState.Intent.WishDirection()};
            const float forwardDot{(sprintWish.x * std::sin(InOutState.Yaw)) +
                                   (sprintWish.z * std::cos(InOutState.Yaw))};
            // 只有“向前起跑”有 authored Enter（Jog_Enter / 45° 对角版本）。纯侧移
            // （A/D）与后退（S、A+S、D+S）没有对应资产：继续播正向前蹬的 Enter
            // 会让腿朝前、身体横移/往后，蓄力段还会把身体按住 0.2 s。这些方向
            // 直接从对应 8 向循环起步。
            const bool forwardStart{forwardDot >= InConfig.Sprint.EnterMinForwardCosine};
            if ((sprint.Phase == LabSprintPhase::None) || (sprint.Phase == LabSprintPhase::Exit))
            {
                // Run/Jog 资产提供起跑片段时从 Walk 也能播；没有起跑片段时直接进 Loop。
                const bool useOneShots{InConfig.UseSprintOneShots || InConfig.Sprint.PlayOneShots};
                const bool useEnter{useOneShots && InConfig.Sprint.HasEnter() && forwardStart &&
                                    (InCurrentSpeedMps <= InConfig.Sprint.EnterMaxEntrySpeedMps)};
                BeginSprintPhase(sprint, useEnter ? LabSprintPhase::Enter : LabSprintPhase::Loop, InCurrentSpeedMps);
                if (useEnter && (InCurrentSpeedMps > 0.60F))
                {
                    // 从步行速度起跑：跳过 Enter 的蓄力蹲姿，阶段时钟直接从蹬地段开始。
                    sprint.PhaseSeconds = std::max(0.0F, InConfig.Sprint.EnterWindupSeconds);
                }
            }
            else if ((sprint.Phase == LabSprintPhase::Loop) && !sprint.EnterPlayed &&
                     (sprint.PhaseSeconds < InConfig.SprintEnterGraceSeconds) && InConfig.Sprint.HasEnter() &&
                     forwardStart && (InCurrentSpeedMps <= (InConfig.Sprint.EnterMaxEntrySpeedMps + 0.30F)))
            {
                // 输入顺序容错：Shift+A 先起了侧移循环（A 没有 authored Enter），随后
                // 才补按 W 变成 Shift+A+W。只要还在起步窗口内、速度没起来，补播
                // authored Enter，让“W 先按还是 A 先按”得到一致的表现。
                BeginSprintPhase(sprint, LabSprintPhase::Enter, InCurrentSpeedMps);
            }
            return;
        }

        if ((sprint.Phase == LabSprintPhase::Enter) || (sprint.Phase == LabSprintPhase::Loop))
        {
            // 松 Shift 但仍按着方向键：直接回 Walk。Run/Jog 的 Stop 片段只在完整停下时播放。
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
        // UAL 的 Jog 没有 Run_Start：Enter 阶段没有可播片段时，计时器/片段进度都不会
        // 闭合，阶段会永远卡在 Enter（实测 sprint 时间 0、动画在 8 向 Jog 里打转）。
        if ((sprint.Phase == LabSprintPhase::Enter) && ((expected < 0) || !(InOutApp.Sprint.EnterSeconds > 0.0F)))
        {
            sprint.Phase = LabSprintPhase::Loop;
            sprint.PhaseSeconds = 0.0F;
            sprint.EntrySpeedMps = 0.0F;
            return;
        }
        const float targetSeconds{(sprint.Phase == LabSprintPhase::Enter) ? InOutApp.Sprint.EnterSeconds
                                                                          : InOutApp.Sprint.StopSeconds};
        const bool hasTarget{(expected >= 0) && (targetSeconds > 0.0F)};
        // 片段进度不能只看 Player 的资产片段：对角起跑是另外两条资产片段
        // （Jog_Fwd_L_Enter / Jog_Fwd_R_Enter），Player.GetClipIndex() 与 profile 的
        // EnterClip 不相等。旧实现因此判定“没在播”，只能等 target + 0.25 s 的兜底
        // 计时器，片段在末帧被钉住 4–5 tick —— 这就是起步动画与 Loop 的接缝卡死。
        // 现在按数据库当前片段的标签取时间，任何一条 Enter/Exit 都能闭合阶段。
        float clipTime{-1.0F};
        if (InOutApp.MotionMatchingReady)
        {
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            if (selected < database.Clips.size())
            {
                const std::uint32_t phaseTag{(sprint.Phase == LabSprintPhase::Enter) ? InOutApp.Sprint.EnterTag
                                                                                     : InOutApp.Sprint.ExitTag};
                if (Anim::HasTag(database.Clips[selected].Tags, static_cast<Anim::ClipTag>(phaseTag)))
                {
                    clipTime = InOutApp.MotionReport.FrameTime;
                }
            }
        }
        if ((clipTime < 0.0F) && (expected >= 0) && (InOutApp.Player.GetClipIndex() == expected))
        {
            clipTime = InOutApp.Player.GetTime();
        }
        const bool playing{clipTime >= 0.0F};
        if (playing)
        {
            // 片段实际时间优先；搜索/过渡延迟时 PhaseSeconds 作为兜底，不让阶段卡死。
            sprint.PhaseSeconds = std::max(sprint.PhaseSeconds, clipTime);
        }
        // 交接提前一个采样：末帧不再被钉住。片段在最后一帧已经收敛到目标循环的首帧
        // 姿态（生成器保证），所以提前一帧切 Loop 不会看到相位跳变。
        constexpr float HandoffLeadSeconds{0.02F};
        const bool endedByClip{playing && hasTarget &&
                               (clipTime >= std::max(0.0F, targetSeconds - HandoffLeadSeconds))};
        const bool endedByTimer{hasTarget && (sprint.PhaseSeconds >= (targetSeconds + 0.10F))};
        if (!endedByClip && !endedByTimer)
        {
            return;
        }

        if (sprint.Phase == LabSprintPhase::Enter)
        {
            if (InOutApp.Settings.TraceMm)
            {
                std::printf("PHASE enter->loop t=%llu clipTime=%.3f target=%.3f playing=%u byClip=%u byTimer=%u "
                            "phase=%.3f\n",
                            static_cast<unsigned long long>(InOutApp.Tick),
                            static_cast<double>(clipTime),
                            static_cast<double>(targetSeconds),
                            playing ? 1U : 0U,
                            endedByClip ? 1U : 0U,
                            endedByTimer ? 1U : 0U,
                            static_cast<double>(sprint.PhaseSeconds));
            }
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
        // 优先于 Idle-only，否则收跑片段永远选不到。Loop 保留 locomotion flag，
        // 否则连续 8 向 Run 层不会激活。
        InOutQuery.Flags &= ~Anim::MotionQueryFlagIdle;
        switch (InState.Phase)
        {
            case LabSprintPhase::Enter:
                InOutQuery.Flags &= ~(Anim::MotionQueryFlagLocomotion | Anim::MotionQueryFlagRun);
                InOutQuery.Flags |= Anim::MotionQueryFlagLockSelection;
                InOutQuery.RequiredClipTags = InProfile.GaitTag | InProfile.EnterTag;
                InOutQuery.MaxCandidateFrameOffset = 1U;
                break;
            case LabSprintPhase::Loop:
                // Loop 不锁单片段：8 个方向循环都参与搜索/连续混合。
                InOutQuery.Flags |= Anim::MotionQueryFlagLocomotion | Anim::MotionQueryFlagRun;
                InOutQuery.RequiredClipTags = InProfile.GaitTag | Anim::ToMask(Anim::ClipTag::Loop);
                break;
            case LabSprintPhase::Exit:
                InOutQuery.Flags &= ~(Anim::MotionQueryFlagLocomotion | Anim::MotionQueryFlagRun);
                InOutQuery.Flags |= Anim::MotionQueryFlagLockSelection;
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
        // Run 使用完整 8 向循环：身体跟控制帧（相机方向），速度方向相对身体
        // 取 8 向权重；不再像单前向 Sprint 那样把身体强行对准速度。
        const bool moving{InState.HasMoveInput || (speed >= 0.20F)};
        return moving ? InState.ControlYaw : InViewYaw;
    }
}  // namespace Cbl::Demo::AnimationLab
