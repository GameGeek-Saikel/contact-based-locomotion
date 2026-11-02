// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationFixtures.h
 * @brief 动画运行时测试替身：11 关节合成骨架、程序化步态与平地支撑查询。
 *
 * 骨架刻意让膝盖在绑定姿势下保持弯曲，避免两骨 IK 在“完全伸直”奇异点被限位拒绝。
 */

#pragma once

#include <Animation/Animation.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Tests
{
    inline constexpr float FixtureGroundHeight{0.05F};
    inline constexpr float FixturePi{3.14159265358979323846F};

    [[nodiscard]] inline Anim::Skeleton MakeAnimationSkeleton()
    {
        using namespace Anim;
        Skeleton skeleton{};
        const auto add = [&skeleton](const char* name, int parent, Vec3 translation)
        {
            Joint joint{};
            joint.Name = name;
            joint.Parent = parent;
            joint.BindLocal.Translation = translation;
            skeleton.Joints.push_back(joint);
        };
        add("root", -1, Vec3{0.0F, 0.0F, 0.0F});
        add("pelvis", 0, Vec3{0.0F, 0.90F, 0.0F});
        add("thigh_l", 1, Vec3{-0.10F, 0.0F, 0.0F});
        add("calf_l", 2, Vec3{0.0F, -0.38F, 0.08F});
        add("foot_l", 3, Vec3{0.0F, -0.42F, -0.08F});
        add("toe_l", 4, Vec3{0.0F, -0.05F, 0.12F});
        add("heel_l", 4, Vec3{0.0F, -0.05F, -0.08F});
        add("thigh_r", 1, Vec3{0.10F, 0.0F, 0.0F});
        add("calf_r", 7, Vec3{0.0F, -0.38F, 0.08F});
        add("foot_r", 8, Vec3{0.0F, -0.42F, -0.08F});
        add("toe_r", 9, Vec3{0.0F, -0.05F, 0.12F});
        add("heel_r", 9, Vec3{0.0F, -0.05F, -0.08F});
        skeleton.RootJoint = 0;
        skeleton.SimulatedBone = 1;
        skeleton.HipJoint = 1;

        FootDefinition left{};
        left.Name = "left";
        left.Hip = 2;
        left.Knee = 3;
        left.Ankle = 4;
        left.Toe = 5;
        left.Heel = 6;
        skeleton.Feet.push_back(left);
        FootDefinition right{};
        right.Name = "right";
        right.Hip = 7;
        right.Knee = 8;
        right.Ankle = 9;
        right.Toe = 10;
        right.Heel = 11;
        skeleton.Feet.push_back(right);
        (void)skeleton.BuildParentOrder();
        return skeleton;
    }

    [[nodiscard]] inline Anim::ClipData MakeAnimationClip(const Anim::Skeleton& InSkeleton,
                                                          const char* InName,
                                                          float InDuration,
                                                          float InLift,
                                                          float InSwing,
                                                          std::uint32_t InTags,
                                                          bool InIdle)
    {
        using namespace Anim;
        ClipData clip{};
        clip.Name = InName;
        clip.Duration = InDuration;
        clip.SampleRate = 60.0F;
        clip.Looping = true;
        clip.Tags = InTags;
        clip.RootPolicy = RootMotionPolicy::InPlace;
        const int frameCount{static_cast<int>(std::max(2.0F, std::round(InDuration * 60.0F)))};
        clip.Frames.resize(static_cast<std::size_t>(frameCount));
        for (int frame{0}; frame < frameCount; ++frame)
        {
            const float time{InDuration * static_cast<float>(frame) / static_cast<float>(frameCount)};
            const float phase{2.0F * FixturePi * time / InDuration};
            std::vector<Transform> local;
            local.reserve(InSkeleton.Joints.size());
            for (const Joint& joint : InSkeleton.Joints)
            {
                local.push_back(joint.BindLocal);
            }
            local[1].Translation.Y += 0.02F * std::sin(phase * 2.0F);
            if (!InIdle)
            {
                local[2].Rotation = FromAxisAngle(Vec3{1.0F, 0.0F, 0.0F}, 0.22F * std::sin(phase));
                local[7].Rotation = FromAxisAngle(Vec3{1.0F, 0.0F, 0.0F}, -0.22F * std::sin(phase));
            }
            local[4].Translation.Y += InLift * std::max(0.0F, std::sin(phase));
            local[9].Translation.Y += InLift * std::max(0.0F, -std::sin(phase));
            local[4].Translation.Z += InSwing * std::sin(phase);
            local[9].Translation.Z -= InSwing * std::sin(phase);
            clip.Frames[static_cast<std::size_t>(frame)].Local = std::move(local);
        }
        return clip;
    }

    [[nodiscard]] inline std::vector<Anim::ClipData> MakeAnimationClips(const Anim::Skeleton& InSkeleton)
    {
        using namespace Anim;
        std::vector<ClipData> clips{};
        clips.push_back(MakeAnimationClip(
            InSkeleton, "Idle", 2.0F, 0.0F, 0.0F, ToMask(ClipTag::Idle) | ToMask(ClipTag::Loop), true));
        clips.push_back(MakeAnimationClip(
            InSkeleton, "Walk", 1.0F, 0.10F, 0.10F, ToMask(ClipTag::Walk) | ToMask(ClipTag::Loop), false));
        clips.push_back(MakeAnimationClip(
            InSkeleton, "Run", 0.7F, 0.16F, 0.16F, ToMask(ClipTag::Jog) | ToMask(ClipTag::Loop), false));
        return clips;
    }

    [[nodiscard]] inline Anim::DatabaseBuildResult BuildAnimationDatabase(Anim::MotionDatabase& OutDatabase)
    {
        const Anim::Skeleton skeleton{MakeAnimationSkeleton()};
        return Anim::DatabaseBuilder::Build(
            skeleton, MakeAnimationClips(skeleton), Anim::DatabaseBuildOptions{}, OutDatabase);
    }

    [[nodiscard]] inline Anim::MotionQuery MakeFlatQuery(std::uint64_t InTick, float InSpeed)
    {
        using namespace Anim;
        MotionQuery query{};
        query.Tick = InTick;
        query.DeltaSeconds = 1.0F / 60.0F;
        query.Position = Vec3{0.0F, FixtureGroundHeight, 0.0F};
        query.Velocity = Vec3{0.0F, 0.0F, InSpeed};
        query.Yaw = 0.0F;
        query.Grounded = 1U;
        query.Trajectory[0] = TrajectorySample{Vec2{0.0F, InSpeed * 0.2F}, Vec2{0.0F, 1.0F}, 0.2F};
        query.Trajectory[1] = TrajectorySample{Vec2{0.0F, InSpeed * 0.4F}, Vec2{0.0F, 1.0F}, 0.4F};
        query.Trajectory[2] = TrajectorySample{Vec2{0.0F, InSpeed * 0.6F}, Vec2{0.0F, 1.0F}, 0.6F};
        for (std::uint32_t foot{0U}; foot < 2U; ++foot)
        {
            SupportPlane& support{query.Supports[query.SupportCount++]};
            support.Point = Vec3{foot == 0U ? -0.10F : 0.10F, FixtureGroundHeight, 0.0F};
            support.Normal = Vec3{0.0F, 1.0F, 0.0F};
            support.FootIndex = foot;
            support.Flags = static_cast<std::uint32_t>(SupportPlaneFlag::Confirmed) |
                            static_cast<std::uint32_t>(foot == 0U ? SupportPlaneFlag::Toe : SupportPlaneFlag::Heel);
        }
        return query;
    }

    [[nodiscard]] inline Anim::Pose PoseFromFrame(const Anim::MotionDatabase& InDatabase, std::uint32_t InFrame)
    {
        Anim::Pose pose{};
        const Anim::MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame != nullptr)
        {
            pose.Local = frame->Local;
            pose.ComputeGlobals(InDatabase.SkeletonData);
        }
        return pose;
    }
}  // namespace Cbl::Tests
