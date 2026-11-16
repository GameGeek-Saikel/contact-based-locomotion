// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabTuning.cpp
 * @brief 实时调参实现：逐片段内核发力覆盖、连接性过滤与材质摩擦切换。
 *
 * 位移权威、材质摩擦表等需要内核装配的控制在 LabDebugControls.cpp；本文件保持
 * 无内核求解依赖，供纯宿主侧单元测试单独编译。调参写入的是内核输入（力、时间、
 * 方向、制动、滑移门限），不写动画姿态或 authored 片段。
 */

#include <AnimationLab/Lab/LabTuning.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string_view>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        /** 这些标签的片段没有接入移动查询（Jump/Land/Roll/Swim/Crouch/已移除的 Sprint）。 */
        constexpr std::uint32_t ExcludedClipTags{
            Anim::ToMask(Anim::ClipTag::Crouch) | Anim::ToMask(Anim::ClipTag::Jump) |
            Anim::ToMask(Anim::ClipTag::Land) | Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
            Anim::ToMask(Anim::ClipTag::Sprint) | Anim::ToMask(Anim::ClipTag::SprintEnter) |
            Anim::ToMask(Anim::ClipTag::SprintExit) | Anim::ToMask(Anim::ClipTag::SprintShield)};

        /** 由 Lab 运动图实际消费的片段类别。 */
        constexpr std::uint32_t RoutedClipTags{
            Anim::ToMask(Anim::ClipTag::Idle) | Anim::ToMask(Anim::ClipTag::Walk) | Anim::ToMask(Anim::ClipTag::Jog) |
            Anim::ToMask(Anim::ClipTag::Run) | Anim::ToMask(Anim::ClipTag::RunEnter) |
            Anim::ToMask(Anim::ClipTag::RunExit) | Anim::ToMask(Anim::ClipTag::TurnLeft) |
            Anim::ToMask(Anim::ClipTag::TurnRight) | Anim::ToMask(Anim::ClipTag::LeanLeft) |
            Anim::ToMask(Anim::ClipTag::LeanRight)};

        [[nodiscard]] std::string_view AssetClipName(const LabApp& InApp, std::int32_t InClip) noexcept
        {
            if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InApp.Asset.Animations.size()))
            {
                return {};
            }
            return InApp.Asset.Animations[static_cast<std::size_t>(InClip)].Name;
        }

        [[nodiscard]] bool MatchesOneShot(const LabApp& InApp,
                                          std::string_view InName,
                                          std::int32_t InRunClip,
                                          std::int32_t InJogClip) noexcept
        {
            return ((InRunClip >= 0) && (InName == AssetClipName(InApp, InRunClip))) ||
                   ((InJogClip >= 0) && (InName == AssetClipName(InApp, InJogClip)));
        }
    }  // namespace

    [[nodiscard]] LabClipTuning DefaultLabClipTuning() noexcept
    {
        return LabClipTuning{};
    }

    void ResetLabClipTuning(LabApp& InOutApp) noexcept
    {
        std::size_t count{InOutApp.ClipTuning.size()};
        if (InOutApp.MotionMatchingReady)
        {
            count = InOutApp.MotionRuntime.GetDatabase().Clips.size();
        }
        InOutApp.ClipTuning.assign(count, DefaultLabClipTuning());
    }

    [[nodiscard]] LabLegTuning& LegTuningForFoot(LabClipTuning& InOutTuning, std::uint32_t InFoot) noexcept
    {
        return InOutTuning.Legs[static_cast<std::size_t>(std::min<std::uint32_t>(InFoot, 1U))];
    }

    [[nodiscard]] const LabLegTuning& LegTuningForFoot(const LabClipTuning& InTuning, std::uint32_t InFoot) noexcept
    {
        return InTuning.Legs[static_cast<std::size_t>(std::min<std::uint32_t>(InFoot, 1U))];
    }

    [[nodiscard]] bool LabClipTagsConnected(std::uint32_t InTags) noexcept
    {
        if ((InTags & ExcludedClipTags) != 0U)
        {
            return false;
        }
        return (InTags & RoutedClipTags) != 0U;
    }

    [[nodiscard]] bool LabClipConnectedToRuntime(const LabApp& InApp, std::uint32_t InClip) noexcept
    {
        if (!InApp.MotionMatchingReady)
        {
            return false;
        }
        const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
        if (InClip >= database.Clips.size())
        {
            return false;
        }
        const Anim::ClipInfo& clip{database.Clips[InClip]};
        if (!LabClipTagsConnected(clip.Tags))
        {
            return false;
        }
        const std::string_view name{clip.Name};
        // 冲刺 one-shot 只在当前资产真的解析出对应片段、且状态机会播放时才算接入。
        if (Anim::HasTag(clip.Tags, Anim::ClipTag::RunEnter))
        {
            return InApp.Sprint.Enabled && InApp.Sprint.HasEnter() &&
                   MatchesOneShot(InApp, name, InApp.Animations.RunEnter, InApp.Animations.JogEnter);
        }
        if (Anim::HasTag(clip.Tags, Anim::ClipTag::RunExit))
        {
            return InApp.Sprint.Enabled && InApp.Sprint.HasExit() &&
                   MatchesOneShot(InApp, name, InApp.Animations.RunExit, InApp.Animations.JogExit);
        }
        // Run 循环只有被 ResolveSprintProfile 选中时才进入运动图；Jog 八向由连续层消费。
        if (Anim::HasTag(clip.Tags, Anim::ClipTag::Run))
        {
            return InApp.Sprint.Enabled && (InApp.Sprint.LoopClip >= 0) &&
                   (name == AssetClipName(InApp, InApp.Sprint.LoopClip));
        }
        if (Anim::HasTag(clip.Tags, Anim::ClipTag::LeanLeft) || Anim::HasTag(clip.Tags, Anim::ClipTag::LeanRight))
        {
            return InApp.Sprint.Enabled;
        }
        return true;
    }

    [[nodiscard]] const char* LabClipName(const LabApp& InApp, std::uint32_t InClip) noexcept
    {
        if (!InApp.MotionMatchingReady)
        {
            return "?";
        }
        const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
        if (InClip >= database.Clips.size())
        {
            return "?";
        }
        return database.Clips[InClip].Name.c_str();
    }
}  // namespace Cbl::Demo::AnimationLab
