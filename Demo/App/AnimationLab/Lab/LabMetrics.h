// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabMetrics.h
 * @brief 动画 Lab 的逐 tick 质量指标：关节步长、种植脚速度、腿部几何。
 *
 * 指标只服务探针与录制统计，不写运行时状态；采样函数是内联的，调用方决定是否
 * 每 tick 采样。可视化主路径不包含本头。
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    [[nodiscard]] inline Anim::Vec3 FootContactPoint(const Anim::Pose& InPose,
                                                     const Anim::FootDefinition& InFoot) noexcept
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

    /** 采样运行时输出，量化过渡是否真的连续；monkey 与 steady 场景共用。 */
    struct LabMotionMetrics
    {
        std::vector<Anim::Vec3> PreviousJoints{};
        std::array<Anim::Vec3, Anim::MaxFeet> PreviousPlantedFeet{};
        std::array<Anim::Vec3, Anim::MaxFeet> PreviousPlantedLocal{};
        std::array<std::uint32_t, Anim::MaxFeet> SupportTicks{};
        std::array<bool, Anim::MaxFeet> PreviousPlantedValid{};
        float MaxJointStepMeters{0.0F};
        std::uint32_t MaxJointStepTick{0U};
        std::uint32_t MaxJointStepJoint{0U};
        std::uint32_t MaxJointStepClip{0U};
        std::uint32_t MaxJointStepFrame{0U};
        float MaxJointStepTime{0.0F};
        bool MaxJointStepTransition{false};
        float MaxPlantedFootSpeedMps{0.0F};
        std::uint32_t MaxPlantedFootTick{0U};
        std::uint32_t MaxPlantedFootClip{0U};
        std::uint32_t MaxPlantedFootFrame{0U};
        std::uint32_t MaxPlantedFootIndex{0U};
        std::uint32_t MaxPlantedFootPhase{0U};
        float MaxPlantedFootHeight{0.0F};
        float MaxPlantedFootLocalSpeed{0.0F};
        float MaxPlantedFootBodySpeed{0.0F};
        float MaxPlantedFootAuthoredSpeed{0.0F};
        float MaxPlantedFootDbSpeed{0.0F};
        std::uint32_t MaxPlantedFootSupportTicks{0U};
        double TotalPlantedFootSpeed{0.0};
        std::uint32_t PlantedFootSamples{0U};
        std::uint32_t ClampedFootTicks{0U};
        std::uint32_t ClipChanges{0U};
        std::uint32_t LastClip{0xFFFFFFFFU};
        std::uint32_t FrameChanges{0U};
        std::uint32_t LastFrame{0xFFFFFFFFU};
        std::uint32_t TransitionTicks{0U};
        std::uint32_t TransitionStarts{0U};
        /** 移动输入仍按下时却选中 Turn 片段的 tick 数；应为 0。 */
        std::uint32_t TurnWhileMovingTicks{0U};
        float MaxSearchMicros{0.0F};
        double TotalSearchMicros{0.0};
        std::uint32_t SearchSamples{0U};
        /** 显示姿态（含 FootGrounding）的关节加速度峰值；用于定位平地腿部抖动。 */
        float MaxDisplayJointAccelerationMps2{0.0F};
        std::uint32_t MaxDisplayAccelerationTick{0U};
        std::uint32_t MaxDisplayAccelerationJoint{0U};
        std::vector<Anim::Vec3> PreviousDisplayJoints{};
        std::vector<Anim::Vec3> PreviousDisplayVelocities{};
        Anim::Vec3 PreviousCharacterPosition{};
        float PreviousCharacterYaw{0.0F};
        bool HasPreviousCharacter{false};
        std::uint32_t PreviousSelectedClip{0xFFFFFFFFU};

        [[nodiscard]] float AveragePlantedFootSpeed() const noexcept
        {
            return (PlantedFootSamples > 0U)
                       ? static_cast<float>(TotalPlantedFootSpeed / static_cast<double>(PlantedFootSamples))
                       : 0.0F;
        }

        void Reset() noexcept
        {
            PreviousJoints.clear();
            PreviousPlantedFeet.fill(Anim::Vec3{});
            PreviousPlantedLocal.fill(Anim::Vec3{});
            SupportTicks.fill(0U);
            PreviousPlantedValid.fill(false);
            MaxJointStepMeters = 0.0F;
            MaxJointStepTick = 0U;
            MaxJointStepJoint = 0U;
            MaxJointStepClip = 0U;
            MaxJointStepFrame = 0U;
            MaxJointStepTime = 0.0F;
            MaxJointStepTransition = false;
            MaxPlantedFootSpeedMps = 0.0F;
            MaxPlantedFootTick = 0U;
            MaxPlantedFootClip = 0U;
            MaxPlantedFootFrame = 0U;
            MaxPlantedFootIndex = 0U;
            MaxPlantedFootPhase = 0U;
            MaxPlantedFootHeight = 0.0F;
            MaxPlantedFootLocalSpeed = 0.0F;
            MaxPlantedFootBodySpeed = 0.0F;
            MaxPlantedFootAuthoredSpeed = 0.0F;
            MaxPlantedFootDbSpeed = 0.0F;
            MaxPlantedFootSupportTicks = 0U;
            TotalPlantedFootSpeed = 0.0;
            PlantedFootSamples = 0U;
            ClampedFootTicks = 0U;
            ClipChanges = 0U;
            LastClip = 0xFFFFFFFFU;
            FrameChanges = 0U;
            LastFrame = 0xFFFFFFFFU;
            TransitionTicks = 0U;
            TransitionStarts = 0U;
            TurnWhileMovingTicks = 0U;
            MaxSearchMicros = 0.0F;
            TotalSearchMicros = 0.0;
            SearchSamples = 0U;
            MaxDisplayJointAccelerationMps2 = 0.0F;
            MaxDisplayAccelerationTick = 0U;
            MaxDisplayAccelerationJoint = 0U;
            PreviousDisplayJoints.clear();
            PreviousDisplayVelocities.clear();
            PreviousCharacterPosition = Anim::Vec3{};
            PreviousCharacterYaw = 0.0F;
            HasPreviousCharacter = false;
            PreviousSelectedClip = 0xFFFFFFFFU;
        }

        void Sample(const LabApp& InApp, float InDeltaSeconds) noexcept
        {
            if (!InApp.MotionMatchingReady)
            {
                return;
            }
            const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
            const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
            const Anim::MotionReport& report{InApp.MotionReport};

            if (report.SearchMicroseconds > 0.0F)
            {
                MaxSearchMicros = std::max(MaxSearchMicros, report.SearchMicroseconds);
                TotalSearchMicros += static_cast<double>(report.SearchMicroseconds);
                ++SearchSamples;
            }
            if (report.SelectedClip != LastClip)
            {
                ++ClipChanges;
                LastClip = report.SelectedClip;
            }
            if (report.SelectedFrame != LastFrame)
            {
                ++FrameChanges;
                LastFrame = report.SelectedFrame;
            }
            if (report.TransitionActive)
            {
                ++TransitionTicks;
            }
            if (report.TransitionStarted)
            {
                ++TransitionStarts;
            }
            const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
            if ((report.SelectedClip < database.Clips.size()) && InApp.Movement.HasMoveInput &&
                (Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                 Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::TurnRight)))
            {
                ++TurnWhileMovingTicks;
            }

            const Anim::Vec3 characterPosition{
                InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
            bool teleported{false};
            float yawStep{0.0F};
            if (HasPreviousCharacter)
            {
                const float moved{Anim::Length(characterPosition - PreviousCharacterPosition)};
                yawStep = std::fabs(std::remainder(InApp.Movement.Yaw - PreviousCharacterYaw, 6.2831853F));
                teleported = (moved > 0.75F) || (yawStep > 0.75F);
            }
            const bool clipStable{PreviousSelectedClip == report.SelectedClip};
            const bool selectedTurn{(report.SelectedClip < database.Clips.size()) &&
                                    (Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                                     Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::TurnRight))};
            // 只在稳定播放时量种植脚；crossfade、换片段、turn、monkey 重置位置/朝向都不算脚滑。
            // 角色转向时支撑脚本来就在世界空间绕脚掌 pivot，不能用世界位移判脚滑。
            const bool stableFootSample{!report.TransitionActive && clipStable && !teleported && !selectedTurn &&
                                        (yawStep < 0.01F)};

            if (pose.Global.size() != PreviousJoints.size())
            {
                PreviousJoints.clear();
                PreviousJoints.reserve(pose.Global.size());
                for (const Anim::Transform& transform : pose.Global)
                {
                    PreviousJoints.push_back(transform.Translation);
                }
            }
            else if (!PreviousJoints.empty())
            {
                for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                {
                    const float step{Anim::Length(pose.Global[joint].Translation - PreviousJoints[joint])};
                    const bool bodyJoint{(joint < 11U) || ((joint >= 31U) && (joint < 35U)) || (joint >= 55U)};
                    if (bodyJoint && (step > MaxJointStepMeters))
                    {
                        MaxJointStepMeters = step;
                        MaxJointStepTick = static_cast<std::uint32_t>(InApp.Tick);
                        MaxJointStepJoint = static_cast<std::uint32_t>(joint);
                        MaxJointStepClip = report.SelectedClip;
                        MaxJointStepFrame = report.SelectedFrame;
                        MaxJointStepTime = report.FrameTime;
                        MaxJointStepTransition = report.TransitionActive;
                    }
                    PreviousJoints[joint] = pose.Global[joint].Translation;
                }
            }

            const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InApp.Movement.Yaw)};
            const Anim::Vec3 position{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
            for (std::uint32_t foot{0U}; (foot < report.FootCount) && (foot < skeleton.Feet.size()); ++foot)
            {
                const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                Anim::Vec3 reference{pose.JointPosition(definition.Ankle) + definition.SoleOffset};
                if ((definition.Toe >= 0) && (definition.Heel >= 0))
                {
                    reference = ((pose.JointPosition(definition.Toe) + pose.JointPosition(definition.Heel)) * 0.5F) +
                                definition.SoleOffset;
                }
                else if (definition.Toe >= 0)
                {
                    reference = pose.JointPosition(definition.Toe) + definition.SoleOffset;
                }
                else if (definition.Heel >= 0)
                {
                    reference = pose.JointPosition(definition.Heel) + definition.SoleOffset;
                }
                // 种植脚的世界速度要用实际接触点：toe/ball 骨，而不是 toe+ankle 的平均点。
                // 平均点在 heel-strike → toe-off 的脚掌滚动中会自己移动，会把正常滚动误判成脚滑。
                Anim::Vec3 contactReference{reference};
                if (definition.Toe >= 0)
                {
                    contactReference = pose.JointPosition(definition.Toe) + definition.SoleOffset;
                }
                else if (definition.Heel >= 0)
                {
                    contactReference = pose.JointPosition(definition.Heel) + definition.SoleOffset;
                }
                const Anim::Vec3 world{position + Anim::Rotate(yaw, contactReference)};
                // 脚锁在 Lab 默认关闭时 LockPhase 恒为 Swing；但数据库的 Support 相仍然是
                // 真实的种植区间。门禁必须至少能在无脚锁时量到脚滑，否则“0 样本”会被当成通过。
                // 刚进入 Support 的 1–2 帧是 landing 过渡，in-place 片段在接触瞬间还没有
                // 反向脚速；先跳过它，避免把正常落地的速度差当成持续脚滑。
                const bool support{(report.Feet[foot].Phase == Anim::FootPhase::Support)};
                SupportTicks[foot] = support ? (SupportTicks[foot] + 1U) : 0U;
                const bool settledSupport{support && (SupportTicks[foot] >= 3U)};
                const bool planted{(report.Feet[foot].LockPhase == Anim::FootLockPhase::Planted) || settledSupport};
                if ((report.Feet[foot].Flags & 4U) != 0U)
                {
                    ++ClampedFootTicks;
                }
                if (stableFootSample && planted && PreviousPlantedValid[foot] && (InDeltaSeconds > 1.0e-5F))
                {
                    const float speed{Anim::Length(world - PreviousPlantedFeet[foot]) / InDeltaSeconds};
                    const float localSpeed{Anim::Length(contactReference - PreviousPlantedLocal[foot]) /
                                           InDeltaSeconds};
                    if (speed > MaxPlantedFootSpeedMps)
                    {
                        MaxPlantedFootSpeedMps = speed;
                        MaxPlantedFootLocalSpeed = localSpeed;
                        MaxPlantedFootBodySpeed =
                            Anim::Length(Anim::Vec3{InApp.Movement.Velocity.x, 0.0F, InApp.Movement.Velocity.z});
                        if ((report.SelectedClip < database.Clips.size()) &&
                            (report.SelectedFrame < database.Frames.size()))
                        {
                            MaxPlantedFootAuthoredSpeed = database.Clips[report.SelectedClip].AuthoredSpeedMps;
                            if (foot < database.Frames[report.SelectedFrame].FootCount)
                            {
                                MaxPlantedFootDbSpeed =
                                    Anim::Length(database.Frames[report.SelectedFrame].Feet[foot].VelocityLocal);
                            }
                        }
                        MaxPlantedFootTick = static_cast<std::uint32_t>(InApp.Tick);
                        MaxPlantedFootClip = report.SelectedClip;
                        MaxPlantedFootFrame = report.SelectedFrame;
                        MaxPlantedFootIndex = foot;
                        MaxPlantedFootPhase = static_cast<std::uint32_t>(report.Feet[foot].Phase);
                        MaxPlantedFootHeight = contactReference.Y;
                        MaxPlantedFootSupportTicks = SupportTicks[foot];
                    }
                    TotalPlantedFootSpeed += static_cast<double>(speed);
                    ++PlantedFootSamples;
                }
                PreviousPlantedValid[foot] = planted && stableFootSample;
                PreviousPlantedFeet[foot] = world;
                PreviousPlantedLocal[foot] = contactReference;
            }
            // 显示姿态包含 FootGrounding/IK；单独统计关节加速度，定位平地“一颤一颤”。
            const Anim::Pose& display{InApp.DisplayPose};
            if (display.IsValid(skeleton.Joints.size()) && (InDeltaSeconds > 1.0e-5F))
            {
                if (PreviousDisplayJoints.size() != display.Global.size())
                {
                    PreviousDisplayJoints.resize(display.Global.size());
                    PreviousDisplayVelocities.assign(display.Global.size(), Anim::Vec3{});
                    for (std::size_t joint{0U}; joint < display.Global.size(); ++joint)
                    {
                        PreviousDisplayJoints[joint] = display.Global[joint].Translation;
                    }
                }
                else
                {
                    for (std::size_t joint{0U}; joint < display.Global.size(); ++joint)
                    {
                        bool legJoint{false};
                        for (const Anim::FootDefinition& foot : skeleton.Feet)
                        {
                            if ((static_cast<std::int32_t>(joint) == foot.Hip) ||
                                (static_cast<std::int32_t>(joint) == foot.Knee) ||
                                (static_cast<std::int32_t>(joint) == foot.Ankle) ||
                                (static_cast<std::int32_t>(joint) == foot.Toe) ||
                                (static_cast<std::int32_t>(joint) == foot.Heel))
                            {
                                legJoint = true;
                                break;
                            }
                        }
                        const Anim::Vec3 point{display.Global[joint].Translation};
                        const Anim::Vec3 velocity{(point - PreviousDisplayJoints[joint]) / InDeltaSeconds};
                        const Anim::Vec3 acceleration{(velocity - PreviousDisplayVelocities[joint]) / InDeltaSeconds};
                        const float step{Anim::Length(point - PreviousDisplayJoints[joint])};
                        if (legJoint && (step < 0.25F))
                        {
                            const float accelerationLength{Anim::Length(acceleration)};
                            if (accelerationLength > MaxDisplayJointAccelerationMps2)
                            {
                                MaxDisplayJointAccelerationMps2 = accelerationLength;
                                MaxDisplayAccelerationTick = static_cast<std::uint32_t>(InApp.Tick);
                                MaxDisplayAccelerationJoint = static_cast<std::uint32_t>(joint);
                            }
                        }
                        PreviousDisplayJoints[joint] = point;
                        PreviousDisplayVelocities[joint] = velocity;
                    }
                }
            }
            PreviousCharacterPosition = characterPosition;
            PreviousCharacterYaw = InApp.Movement.Yaw;
            HasPreviousCharacter = true;
            PreviousSelectedClip = report.SelectedClip;
        }
    };

    /** 腿部几何诊断：检测罗圈腿/超伸/脚踝扭转。 */
    struct LabLegMetrics
    {
        float MaxKneeLateral{0.0F};
        /** 同一 max 样本在骨盆右轴上的真实横向分量（排除身体 yaw 后的膝外翻）。 */
        float MaxKneeLateralBody{0.0F};
        /** 整个样本窗口内骨盆右轴横向分量的最大绝对值（真正的外翻门禁）。 */
        float MaxKneeLateralBodyAbs{0.0F};
        std::uint32_t MaxKneeLateralBodyTick{0U};
        std::uint32_t MaxKneeLateralBodyFoot{0U};
        std::uint32_t MaxKneeLateralBodyClip{0U};
        std::uint32_t MaxKneeLateralTick{0U};
        std::uint32_t MaxKneeLateralFoot{0U};
        std::uint32_t MaxKneeLateralClip{0U};
        float MaxKneeLateralSource{0.0F};
        float MaxKneeLateralDelta{0.0F};
        std::uint32_t MaxKneeLateralDeltaTick{0U};
        std::uint32_t MaxKneeLateralDeltaFrame{0U};
        std::uint32_t MaxKneeLateralDeltaPrevious{0U};
        float MaxLegRatio{0.0F};
        std::uint32_t MaxLegRatioTick{0U};
        std::uint32_t MaxLegRatioFoot{0U};
        std::uint32_t MaxLegRatioClip{0U};
        /** 取到最大腿伸直比时的源帧比例：区分“片段本身就直”和“过渡把它拉直”。 */
        float MaxLegRatioSource{0.0F};
        /**
         * @brief 过渡期间的腿伸直比峰值（只做诊断，不入门禁）。
         *
         * inertialization 在 old/target 两个姿态之间按关节插值，中间帧可能比两端更直；
         * 这是过渡机制的已知行为，稳态几何仍由 @c MaxLegRatio 门禁。分开统计后，
         * 探针既不会把过渡尖峰误当成“片段腿是直的”，也仍然打印出来供人工判断。
         */
        float MaxLegRatioTransition{0.0F};
        float MaxAnkleTwist{0.0F};
        std::uint32_t MaxAnkleTwistTick{0U};
        std::uint32_t MaxAnkleTwistFoot{0U};
        std::uint32_t MaxAnkleTwistClip{0U};
        /** 取到最大膝横向时，连续方向层是否生效及其平滑角。 */
        bool MaxKneeLateralContinuous{false};
        float MaxKneeLateralBlendAngle{0.0F};
        bool MaxKneeLateralTransition{false};
        float MaxKneeLateralTransitionWeight{0.0F};
        std::uint32_t MaxKneeLateralGroundingFlags{0U};
        float MaxKneeLateralGroundingLift{0.0F};
        float MaxKneeLateralGroundingPitch{0.0F};
        std::uint32_t KneeLateralFrames{0U};
        std::uint32_t ExtensionFrames{0U};
        std::uint32_t AnkleTwistFrames{0U};
        /** 源帧局部姿态的复用缓冲：整 tick 只需一次 ComputeGlobals。 */
        Anim::Pose SourcePose{};

        void Reset() noexcept
        {
            MaxKneeLateral = 0.0F;
            MaxKneeLateralBody = 0.0F;
            MaxKneeLateralBodyAbs = 0.0F;
            MaxKneeLateralBodyTick = 0U;
            MaxKneeLateralBodyFoot = 0U;
            MaxKneeLateralBodyClip = 0U;
            MaxKneeLateralTick = 0U;
            MaxKneeLateralFoot = 0U;
            MaxKneeLateralSource = 0.0F;
            MaxKneeLateralDelta = 0.0F;
            MaxKneeLateralDeltaTick = 0U;
            MaxKneeLateralDeltaFrame = 0U;
            MaxKneeLateralDeltaPrevious = 0U;
            MaxLegRatio = 0.0F;
            MaxLegRatioTick = 0U;
            MaxLegRatioFoot = 0U;
            MaxLegRatioSource = 0.0F;
            MaxLegRatioTransition = 0.0F;
            MaxAnkleTwist = 0.0F;
            MaxAnkleTwistTick = 0U;
            MaxAnkleTwistFoot = 0U;
            MaxKneeLateralContinuous = false;
            MaxKneeLateralBlendAngle = 0.0F;
            MaxKneeLateralTransition = false;
            MaxKneeLateralTransitionWeight = 0.0F;
            MaxKneeLateralGroundingFlags = 0U;
            MaxKneeLateralGroundingLift = 0.0F;
            MaxKneeLateralGroundingPitch = 0.0F;
            KneeLateralFrames = 0U;
            ExtensionFrames = 0U;
            AnkleTwistFrames = 0U;
        }

        void Sample(const LabApp& InApp) noexcept
        {
            if (!InApp.MotionMatchingReady)
            {
                return;
            }
            const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
            const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
            const Anim::Skeleton& skeleton{database.SkeletonData};
            const Anim::MotionFrame* sourceFrame{database.GetFrame(InApp.MotionReport.SelectedFrame)};
            if (sourceFrame != nullptr)
            {
                SourcePose.Local = sourceFrame->Local;
                SourcePose.ComputeGlobals(skeleton);
            }
            else
            {
                SourcePose = pose;
            }
            for (std::uint32_t foot{0U}; (foot < skeleton.Feet.size()) && (foot < Anim::MaxFeet); ++foot)
            {
                const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                if (!skeleton.IsFootValid(definition))
                {
                    continue;
                }
                const Anim::Vec3 hip{pose.JointPosition(definition.Hip)};
                const Anim::Vec3 knee{pose.JointPosition(definition.Knee)};
                const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                const Anim::Vec3 axis{ankle - hip};
                const float axisSquared{Anim::LengthSquared(axis)};
                const float t{(axisSquared > 1.0e-8F)
                                  ? Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)
                                  : 0.0F};
                const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                const float lateral{std::fabs(knee.X - lineX)};
                const float l1{Anim::Length(knee - hip)};
                const float l2{Anim::Length(ankle - knee)};
                const float ratio{(l1 + l2 > 1.0e-5F) ? (Anim::Length(axis) / (l1 + l2)) : 0.0F};
                const Anim::Quat bind{skeleton.Joints[static_cast<std::size_t>(definition.Ankle)].BindLocal.Rotation};
                const Anim::Quat local{pose.Local[static_cast<std::size_t>(definition.Ankle)].Rotation};
                const float twist{
                    2.0F * std::acos(Anim::Clamp(
                               std::fabs(Anim::Dot(Anim::Normalize(local), Anim::Normalize(bind))), 0.0F, 1.0F))};
                const Anim::Vec3 sourceHip{SourcePose.JointPosition(definition.Hip)};
                const Anim::Vec3 sourceKnee{SourcePose.JointPosition(definition.Knee)};
                const Anim::Vec3 sourceAnkle{SourcePose.JointPosition(definition.Ankle)};
                const Anim::Vec3 sourceAxis{sourceAnkle - sourceHip};
                const float sourceAxisSquared{Anim::LengthSquared(sourceAxis)};
                const float sourceT{
                    (sourceAxisSquared > 1.0e-8F)
                        ? Anim::Clamp(Anim::Dot(sourceKnee - sourceHip, sourceAxis) / sourceAxisSquared, 0.0F, 1.0F)
                        : 0.0F};
                const float sourceLineX{sourceHip.X + ((sourceAnkle.X - sourceHip.X) * sourceT)};
                const float sourceLateral{std::fabs(sourceKnee.X - sourceLineX)};
                const Anim::Quat hipRotation{pose.Global[static_cast<std::size_t>(definition.Hip)].Rotation};
                const Anim::Vec3 hipRight{Anim::Rotate(hipRotation, Anim::Vec3{1.0F, 0.0F, 0.0F})};
                const Anim::Vec3 kneeOffset{knee - (hip + (axis * t))};
                const float bodyLateral{Anim::Dot(kneeOffset, hipRight)};
                if (std::fabs(bodyLateral) > std::fabs(MaxKneeLateralBodyAbs))
                {
                    MaxKneeLateralBodyAbs = bodyLateral;
                    MaxKneeLateralBodyTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxKneeLateralBodyFoot = foot;
                    MaxKneeLateralBodyClip = InApp.MotionReport.SelectedClip;
                }
                const float lateralDelta{std::fabs(lateral - sourceLateral)};
                if (lateralDelta > MaxKneeLateralDelta)
                {
                    MaxKneeLateralDelta = lateralDelta;
                    MaxKneeLateralDeltaTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxKneeLateralDeltaFrame = InApp.MotionReport.SelectedFrame;
                    MaxKneeLateralDeltaPrevious = InApp.MotionReport.PreviousFrame;
                }
                if (lateral > MaxKneeLateral)
                {
                    MaxKneeLateral = lateral;
                    MaxKneeLateralBody = bodyLateral;
                    MaxKneeLateralTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxKneeLateralFoot = foot;
                    MaxKneeLateralClip = InApp.MotionReport.SelectedClip;
                    MaxKneeLateralSource = sourceLateral;
                    MaxKneeLateralContinuous = InApp.MotionRuntime.IsContinuousLocomotionActive(InApp.MotionQuery);
                    MaxKneeLateralBlendAngle = InApp.MotionRuntime.GetLocomotionBlendAngle();
                    MaxKneeLateralTransition = InApp.MotionReport.TransitionActive;
                    MaxKneeLateralTransitionWeight = InApp.MotionReport.TransitionWeight;
                    MaxKneeLateralGroundingFlags = InApp.GroundingDebug.Flags[foot];
                    MaxKneeLateralGroundingLift = InApp.GroundingDebug.Lift[foot];
                    MaxKneeLateralGroundingPitch = InApp.GroundingDebug.PitchWeight[foot];
                }
                if (InApp.MotionReport.TransitionActive)
                {
                    MaxLegRatioTransition = std::max(MaxLegRatioTransition, ratio);
                }
                else if (ratio > MaxLegRatio)
                {
                    MaxLegRatio = ratio;
                    MaxLegRatioTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxLegRatioFoot = foot;
                    MaxLegRatioClip = InApp.MotionReport.SelectedClip;
                    const float sourceL1{Anim::Length(sourceKnee - sourceHip)};
                    const float sourceL2{Anim::Length(sourceAnkle - sourceKnee)};
                    MaxLegRatioSource =
                        (sourceL1 + sourceL2 > 1.0e-5F) ? (Anim::Length(sourceAxis) / (sourceL1 + sourceL2)) : 0.0F;
                }
                if (twist > MaxAnkleTwist)
                {
                    MaxAnkleTwist = twist;
                    MaxAnkleTwistTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxAnkleTwistFoot = foot;
                    MaxAnkleTwistClip = InApp.MotionReport.SelectedClip;
                }
                if (lateral > 0.08F)
                {
                    ++KneeLateralFrames;
                }
                if (ratio > 0.995F)
                {
                    ++ExtensionFrames;
                }
                if (twist > 1.20F)
                {
                    ++AnkleTwistFrames;
                }
            }
        }
    };

}  // namespace Cbl::Demo::AnimationLab
