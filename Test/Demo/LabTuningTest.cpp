// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabTuningTest.cpp
 * @brief 逐片段内核发力调参的纯宿主侧回归：默认值、重置与连接性过滤。
 *
 * 这里不加载 GLB、不打开窗口：只验证面板写入的覆盖默认与 authored 行为一致，
 * 并确认未接入运动图的动画资产不会出现在可编辑片段集合里。
 */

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
            EXPECT_LT(leg.SlipSpeedLimitMps, 0.0F);
        }
    }

    TEST(LabTuning, ResetKeepsClipCountAndRestoresDefaults)
    {
        LabApp app{};
        app.ClipTuning.resize(3U);
        app.ClipTuning[1U].Legs[0].ForceNewtons = 640.0F;
        app.ClipTuning[2U].Legs[1].WindupSeconds = 0.20F;
        app.ClipTuning[2U].Legs[1].SlipSpeedLimitMps = 0.08F;
        ResetLabClipTuning(app);
        ASSERT_EQ(app.ClipTuning.size(), 3U);
        for (const LabClipTuning& tuning : app.ClipTuning)
        {
            for (const LabLegTuning& leg : tuning.Legs)
            {
                EXPECT_LT(leg.ForceNewtons, 0.0F);
                EXPECT_LT(leg.WindupSeconds, 0.0F);
                EXPECT_LT(leg.BrakeCoefficient, 0.0F);
                EXPECT_LT(leg.SlipSpeedLimitMps, 0.0F);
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
}  // namespace Cbl::Demo::AnimationLab
