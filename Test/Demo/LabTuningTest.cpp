// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabTuningTest.cpp
 * @brief 逐片段内核发力调参的纯宿主侧回归：默认值、重置与连接性过滤。
 *
 * 这里不加载 GLB、不打开窗口：只验证面板写入的覆盖默认与 authored 行为一致，
 * 并确认未接入运动图的动画资产不会出现在可编辑片段集合里。
 */

#include <AnimationLab/Lab/LabForceConfig.h>
#include <AnimationLab/Lab/LabTuning.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace Cbl::Demo::AnimationLab
{
    TEST(LabTuning, DefaultsUseAutomaticValues)
    {
        const LabClipTuning tuning{DefaultLabClipTuning()};
        for (const LabLegTuning& leg : tuning.Legs)
        {
            EXPECT_LT(leg.ForceNewtons, 0.0F);
            EXPECT_LT(leg.WindupSeconds, 0.0F);
            EXPECT_FLOAT_EQ(leg.FollowThroughSeconds, 0.0F);
            EXPECT_FLOAT_EQ(leg.DirectionDegrees, 0.0F);
            EXPECT_LT(leg.BrakeCoefficient, 0.0F);
            EXPECT_LT(leg.SlipLimitMeters, 0.0F);
        }
    }

    TEST(LabTuning, ResetKeepsClipCountAndRestoresDefaults)
    {
        LabApp app{};
        app.ClipTuning.resize(3U);
        app.ClipTuning[1U].Legs[0].ForceNewtons = 640.0F;
        app.ClipTuning[2U].Legs[1].WindupSeconds = 0.20F;
        app.ClipTuning[2U].Legs[1].SlipLimitMeters = 0.08F;
        ResetLabClipTuning(app);
        ASSERT_EQ(app.ClipTuning.size(), 3U);
        for (const LabClipTuning& tuning : app.ClipTuning)
        {
            for (const LabLegTuning& leg : tuning.Legs)
            {
                EXPECT_LT(leg.ForceNewtons, 0.0F);
                EXPECT_LT(leg.WindupSeconds, 0.0F);
                EXPECT_LT(leg.BrakeCoefficient, 0.0F);
                EXPECT_LT(leg.SlipLimitMeters, 0.0F);
            }
        }
    }

    TEST(LabTuning, LegAccessorsClampToTwoLegs)
    {
        LabClipTuning tuning{};
        LegTuningForFoot(tuning, 0U).ForceNewtons = 300.0F;
        LegTuningForFoot(tuning, 1U).ForceNewtons = 700.0F;
        EXPECT_FLOAT_EQ(LegTuningForFoot(tuning, 0U).ForceNewtons, 300.0F);
        EXPECT_FLOAT_EQ(LegTuningForFoot(tuning, 1U).ForceNewtons, 700.0F);
        // 越界索引回退到右腿，不会写到数组外。
        EXPECT_FLOAT_EQ(LegTuningForFoot(tuning, 9U).ForceNewtons, 700.0F);
        const LabClipTuning& constTuning{tuning};
        EXPECT_FLOAT_EQ(LegTuningForFoot(constTuning, 7U).ForceNewtons, 700.0F);
    }

    TEST(LabTuning, ConnectedTagsExcludeUnwiredAssets)
    {
        EXPECT_TRUE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Walk)));
        EXPECT_TRUE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Idle)));
        EXPECT_TRUE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::TurnLeft) | Anim::ToMask(Anim::ClipTag::Turn90)));
        EXPECT_TRUE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::RunEnter)));
        EXPECT_TRUE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::LeanRight)));

        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Jump)));
        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Land)));
        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Roll)));
        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Swim)));
        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Crouch) | Anim::ToMask(Anim::ClipTag::Idle)));
        EXPECT_FALSE(LabClipTagsConnected(Anim::ToMask(Anim::ClipTag::Sprint)));
        EXPECT_FALSE(LabClipTagsConnected(0U));
    }
    TEST(LabForceConfig, ParsesPerLegParameters)
    {
        constexpr std::string_view toml{R"(
[clips."Walk_Fwd_Loop"]
force_n = [900.0, 810.0]
windup_s = [0.08, 0.12]
follow_through_s = [0.02, 0.03]
direction_deg = [-4.0, 6.0]
brake_coefficient = [0.7, 0.6]
slip_limit_m = [0.045, 0.05]
)"};
        std::vector<LabForceConfigEntry> entries{};
        std::string error{};
        ASSERT_TRUE(ParseLabForceConfig(toml, entries, error)) << error;
        ASSERT_EQ(entries.size(), 1U);
        EXPECT_EQ(entries[0].ClipName, "Walk_Fwd_Loop");
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].ForceNewtons, 900.0F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].ForceNewtons, 810.0F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].WindupSeconds, 0.08F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].WindupSeconds, 0.12F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].FollowThroughSeconds, 0.02F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].DirectionDegrees, -4.0F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].BrakeCoefficient, 0.6F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].SlipLimitMeters, 0.05F);
    }

    TEST(LabForceConfig, SingleValueAppliesToBothLegs)
    {
        constexpr std::string_view toml{R"(
[clips."Idle_Loop"]
force_n = 300.0
windup_s = 0.10
)"};
        std::vector<LabForceConfigEntry> entries{};
        std::string error{};
        ASSERT_TRUE(ParseLabForceConfig(toml, entries, error)) << error;
        ASSERT_EQ(entries.size(), 1U);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].ForceNewtons, 300.0F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].ForceNewtons, 300.0F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[0].WindupSeconds, 0.10F);
        EXPECT_FLOAT_EQ(entries[0].Tuning.Legs[1].WindupSeconds, 0.10F);
    }

    TEST(LabForceConfig, RejectsUnknownKeysAndOutOfRangeValues)
    {
        std::vector<LabForceConfigEntry> entries{};
        std::string error{};
        EXPECT_FALSE(ParseLabForceConfig("[clips.\"Walk\"]\nunknown = 1.0\n", entries, error));
        EXPECT_FALSE(error.empty());
        EXPECT_FALSE(ParseLabForceConfig("[clips.\"Walk\"]\nforce_n = [1.0, 2.0, 3.0]\n", entries, error));
        EXPECT_FALSE(ParseLabForceConfig("[clips.\"Walk\"]\nwindup_s = -2.0\n", entries, error));
    }
}  // namespace Cbl::Demo::AnimationLab
