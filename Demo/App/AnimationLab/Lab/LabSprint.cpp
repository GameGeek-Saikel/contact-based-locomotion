// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabSprint.cpp
 * @brief 动画 Lab 的冲刺步态：片段解析、阶段切换、查询标签与速度朝向。
 *
 * 冲刺是单片段前向步态（UAL 只有 Sprint_Enter / Sprint_Loop / Sprint_Exit）。
 * 本文件把“意图 → 阶段 → 片段/速度”集中在一处，MM 与 --no-mm 状态机只消费
 * 同一份 LabSprintProfile / LabSprintState，避免两边各写一套时长与标签规则。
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
        for (Anim::ClipInfo& info : InOutDatabase.Clips)
        {
            if (!Anim::HasTag(info.Tags, Anim::ClipTag::Sprint))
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
            std::fprintf(stderr, "animation lab: --rm 下冲刺改用输入积分（RM 根位移与原地步幅不匹配）\n");
        }
    }

    void ResolveSprintProfile(LabApp& InOutApp) noexcept
    {
        LabSprintProfile profile{};
        const bool hasRegular{InOutApp.Animations.Sprint >= 0};
        const bool hasShield{InOutApp.Animations.SprintShield >= 0};
        const bool requestShield{InOutApp.Settings.SprintShield};

        if (requestShield && !hasShield)
        {
            std::fprintf(stderr,
                         "animation lab: --sprint-shield 指定但资产缺少 Sprint_Shield_Loop；回退 Sprint_Loop\n");
        }
        if (hasRegular && (!requestShield || !hasShield))
        {
            profile.LoopClip = InOutApp.Animations.Sprint;
            profile.UseShield = false;
        }
        else if (hasShield)
        {
            profile.LoopClip = InOutApp.Animations.SprintShield;
            profile.UseShield = true;
            if (!requestShield)
            {
                // 自定义资产可能只有盾牌循环；自动回退比直接禁用冲刺更兼容。
                std::fprintf(stderr, "animation lab: 资产缺少 Sprint_Loop；自动使用 UAL2 Sprint_Shield_Loop\n");
            }
        }

        profile.Enabled = profile.LoopClip >= 0;
        profile.EnterClip =
            (ClipDuration(InOutApp, InOutApp.Animations.SprintEnter) > 0.0F) ? InOutApp.Animations.SprintEnter : -1;
        profile.ExitClip =
            (ClipDuration(InOutApp, InOutApp.Animations.SprintExit) > 0.0F) ? InOutApp.Animations.SprintExit : -1;
        profile.EnterSeconds = ClipDuration(InOutApp, profile.EnterClip);
        profile.ExitSeconds = ClipDuration(InOutApp, profile.ExitClip);
        // 只取制动段；完整 Sprint_Exit 后 1.2 s 是静止保持，阶段会提前交给 Idle。
        profile.StopSeconds = (profile.ExitSeconds > 0.0F) ? std::min(profile.ExitSeconds, MaxStopSeconds) : 0.0F;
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
            std::fprintf(stderr, "animation lab: 资产缺少 Sprint 循环；Shift 将保持步行\n");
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
                // 默认不播 Sprint_Enter：UAL 起跑 one-shot 的宽站姿在膝盖处外翻
                // （横向约 0.15 m），从 Walk 混入会短暂出现罗圈腿。用 Loop + Enter
                // 时长做加速斜坡；只有显式开启 one-shot 且低速起步时才播放。
                const bool useEnter{InConfig.UseSprintOneShots && InConfig.Sprint.HasEnter() &&
                                    (InCurrentSpeedMps <= InConfig.SprintEnterMaxEntrySpeedMps)};
                BeginSprintPhase(sprint, useEnter ? LabSprintPhase::Enter : LabSprintPhase::Loop, InCurrentSpeedMps);
            }
            return;
        }

        if ((sprint.Phase == LabSprintPhase::Enter) || (sprint.Phase == LabSprintPhase::Loop))
        {
            // 松 Shift 但仍按着方向键：直接回 Walk。Sprint_Exit 是“停下来”的制动片段，
            // 在继续移动时整段播放会让角色先停住再走，前 0.47 s 之后还有 1.2 s 静止姿势。
            // 只有松开全部移动输入、且速度足够高时才进入 Exit。
            // Sprint_Exit 的制动姿势膝盖横向偏移约 0.38 m，默认不播；直接减速，
            // 由 BuildMotionQuery 的速度阈值切 Idle。one-shot 开启时保留 authored 收跑。
            const bool canBrake{InConfig.UseSprintOneShots && InConfig.Sprint.HasExit() &&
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
        InOutQuery.Flags |= Anim::MotionQueryFlagLockSelection;
        switch (InState.Phase)
        {
            case LabSprintPhase::Enter:
                InOutQuery.RequiredClipTags =
                    Anim::ToMask(Anim::ClipTag::Sprint) | Anim::ToMask(Anim::ClipTag::SprintEnter);
                InOutQuery.MaxCandidateFrameOffset = 1U;
                break;
            case LabSprintPhase::Loop:
                InOutQuery.RequiredClipTags = Anim::ToMask(Anim::ClipTag::Sprint) | Anim::ToMask(Anim::ClipTag::Loop);
                if (InProfile.UseShield)
                {
                    InOutQuery.RequiredClipTags |= Anim::ToMask(Anim::ClipTag::SprintShield);
                }
                else
                {
                    InOutQuery.ExcludedClipTags = Anim::ToMask(Anim::ClipTag::SprintShield);
                }
                break;
            case LabSprintPhase::Exit:
                InOutQuery.RequiredClipTags =
                    Anim::ToMask(Anim::ClipTag::Sprint) | Anim::ToMask(Anim::ClipTag::SprintExit);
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
