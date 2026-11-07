// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationLabMain.cpp
 * @brief 动画 Lab：WASD + C&S 驱动角色，经典 Motion Matching 选择姿态；保留硬切换状态机作为 --no-mm 回退。
 */

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Animation/MotionAdapter.h>
#include <Demo/Asset/GltfLoader.h>
#include <Demo/Kit/Core/Screenshot.h>
#include <Demo/Kit/Core/Window.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Render/SkinnedModel.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/TestCourse.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <Animation/Runtime.h>

#include <SDL3/SDL.h>
#include <glad/glad.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <AnimationLab/Lab/LabRecording.h>
#include <AnimationLab/Lab/LabState.h>

namespace
{
    namespace Anim = Cbl::Anim;
    namespace Asset = Cbl::Demo::Asset;
    namespace HostAnim = Cbl::Demo::Animation;
    namespace Core = Cbl::Demo::Core;
    namespace Debug = Cbl::Demo::Debug;
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;
    namespace Scene = Cbl::Demo::Scene;
    using namespace Cbl::Demo::AnimationLab;

    /** 过渡方式：true = target + 衰减偏移的 inertialization；false = 旧 source/target crossfade。 */
    bool gUseInertialization{true};
    bool gFootGrounding{true};
    float gFixedControlYaw{0.0F};
    bool gFixedControlYawSet{false};
    /** --camera-freeze：相机快转时冻结控制帧（检查模式）。默认关闭，转向保持连续。 */
    bool gCameraFreeze{false};
    /** --move-turn-rate / --fast-turn-rate 的覆盖值；0 表示用 LabMoveConfig 的默认分档。 */
    float gMoveTurnRate{0.0F};
    float gFastTurnRate{0.0F};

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
    [[nodiscard]] Anim::Vec3 FootContactPoint(const Anim::Pose& InPose, const Anim::FootDefinition& InFoot) noexcept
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
                const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InApp.Movement.Yaw)};
                const Anim::Vec3 position{
                    InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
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
        std::uint32_t KneeLateralFrames{0U};
        std::uint32_t ExtensionFrames{0U};
        std::uint32_t AnkleTwistFrames{0U};

        void Reset() noexcept
        {
            MaxKneeLateral = 0.0F;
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
            const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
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
                const Anim::MotionFrame& sourceFrame{
                    InApp.MotionRuntime.GetDatabase().Frames[InApp.MotionReport.SelectedFrame]};
                Anim::Pose source{};
                source.Local = sourceFrame.Local;
                source.ComputeGlobals(InApp.MotionRuntime.GetDatabase().SkeletonData);
                const Anim::Vec3 sourceHip{source.JointPosition(definition.Hip)};
                const Anim::Vec3 sourceKnee{source.JointPosition(definition.Knee)};
                const Anim::Vec3 sourceAnkle{source.JointPosition(definition.Ankle)};
                const Anim::Vec3 sourceAxis{sourceAnkle - sourceHip};
                const float sourceAxisSquared{Anim::LengthSquared(sourceAxis)};
                const float sourceT{
                    (sourceAxisSquared > 1.0e-8F)
                        ? Anim::Clamp(Anim::Dot(sourceKnee - sourceHip, sourceAxis) / sourceAxisSquared, 0.0F, 1.0F)
                        : 0.0F};
                const float sourceLineX{sourceHip.X + ((sourceAnkle.X - sourceHip.X) * sourceT)};
                const float sourceLateral{std::fabs(sourceKnee.X - sourceLineX)};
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
                    MaxKneeLateralTick = static_cast<std::uint32_t>(InApp.Tick);
                    MaxKneeLateralFoot = foot;
                    MaxKneeLateralClip = InApp.MotionReport.SelectedClip;
                    MaxKneeLateralSource = sourceLateral;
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

    [[nodiscard]] const char* CurrentClipName(const LabApp& InApp) noexcept
    {
        const int32_t clip{InApp.Player.GetClipIndex()};
        if ((clip < 0) || (static_cast<std::size_t>(clip) >= InApp.Asset.Animations.size()))
        {
            return "?";
        }
        return InApp.Asset.Animations[static_cast<std::size_t>(clip)].Name.c_str();
    }

    [[nodiscard]] Math::Vec3 MoveTowards(const Math::Vec3& InCurrent,
                                         const Math::Vec3& InTarget,
                                         float InMaxDelta) noexcept
    {
        const Math::Vec3 delta{InTarget - InCurrent};
        const float distance{glm::length(delta)};
        if ((distance <= InMaxDelta) || !(distance > 0.0F))
        {
            return InTarget;
        }
        return InCurrent + ((delta / distance) * InMaxDelta);
    }

    [[nodiscard]] float ApproachAngle(float InCurrent, float InTarget, float InMaxDelta) noexcept
    {
        constexpr float TwoPi{6.283185307179586F};
        const float delta{std::remainder(InTarget - InCurrent, TwoPi)};
        return InCurrent + std::clamp(delta, -InMaxDelta, InMaxDelta);
    }

    /**
     * @brief 水平圆 vs AABB 的极简 collide-and-slide；低台阶跳过，交给地面吸附抬脚。
     */
    void ResolveHorizontalCollisions(LabMoveState& InOutState,
                                     const Scene::SceneCollision& InCollision,
                                     const LabMoveConfig& InConfig) noexcept
    {
        const float feet{InOutState.Position.y};
        for (int pass{0}; pass < 4; ++pass)
        {
            bool hit{false};
            InCollision.ForEachBox(
                [&](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial)
                {
                    if (InMax.y <= feet + InConfig.StepHeightMeters)
                    {
                        return;
                    }
                    if (InMin.y >= feet + InConfig.HeightMeters)
                    {
                        return;
                    }

                    const float closestX{std::clamp(InOutState.Position.x, InMin.x, InMax.x)};
                    const float closestZ{std::clamp(InOutState.Position.z, InMin.z, InMax.z)};
                    float normalX{InOutState.Position.x - closestX};
                    float normalZ{InOutState.Position.z - closestZ};
                    const float distanceSquared{(normalX * normalX) + (normalZ * normalZ)};
                    const float radius{InConfig.RadiusMeters};
                    if (distanceSquared >= (radius * radius))
                    {
                        return;
                    }

                    float depth{0.0F};
                    if (distanceSquared > 1.0e-8F)
                    {
                        const float distance{std::sqrt(distanceSquared)};
                        normalX /= distance;
                        normalZ /= distance;
                        depth = radius - distance;
                    }
                    else
                    {
                        const float toMinX{InOutState.Position.x - InMin.x};
                        const float toMaxX{InMax.x - InOutState.Position.x};
                        const float toMinZ{InOutState.Position.z - InMin.z};
                        const float toMaxZ{InMax.z - InOutState.Position.z};
                        const float minPenetration{std::min({toMinX, toMaxX, toMinZ, toMaxZ})};
                        if (minPenetration == toMinX)
                        {
                            normalX = -1.0F;
                            normalZ = 0.0F;
                            depth = toMinX + radius;
                        }
                        else if (minPenetration == toMaxX)
                        {
                            normalX = 1.0F;
                            normalZ = 0.0F;
                            depth = toMaxX + radius;
                        }
                        else if (minPenetration == toMinZ)
                        {
                            normalX = 0.0F;
                            normalZ = -1.0F;
                            depth = toMinZ + radius;
                        }
                        else
                        {
                            normalX = 0.0F;
                            normalZ = 1.0F;
                            depth = toMaxZ + radius;
                        }
                    }

                    InOutState.Position.x += normalX * depth;
                    InOutState.Position.z += normalZ * depth;
                    const float normalVelocity{(InOutState.Velocity.x * normalX) + (InOutState.Velocity.z * normalZ)};
                    if (normalVelocity < 0.0F)
                    {
                        InOutState.Velocity.x -= normalX * normalVelocity;
                        InOutState.Velocity.z -= normalZ * normalVelocity;
                    }
                    hit = true;
                });
            if (!hit)
            {
                break;
            }
        }
    }

    /** @return 相机视线（水平）偏航。 */
    [[nodiscard]] float ViewYawOf(const Scene::Camera& InCamera) noexcept
    {
        const Math::Vec3 view{InCamera.GetForwardDirection()};
        return std::atan2(view.x, view.z);
    }

    /**
     * @brief 移动中按朝向误差插值的转向速率（rad/s）。
     *
     * 小误差（< @c FastTurnStartRad）走 @c MovingTurnRateRadPerSec，相机微动不晃；
     * 大误差（> @c FastTurnFullRad）走 @c FastMovingTurnRateRadPerSec，快速转向；
     * 中间用 smoothstep 过渡，避免角速度突变在动画里表现为一下折角。
     */
    [[nodiscard]] float EvaluateMovingTurnRate(const LabMoveConfig& InConfig, float InErrorRad) noexcept
    {
        const float magnitude{std::fabs(InErrorRad)};
        if (magnitude <= InConfig.FastTurnStartRad)
        {
            return InConfig.MovingTurnRateRadPerSec;
        }
        if (magnitude >= InConfig.FastTurnFullRad)
        {
            return InConfig.FastMovingTurnRateRadPerSec;
        }
        const float span{InConfig.FastTurnFullRad - InConfig.FastTurnStartRad};
        const float t{(magnitude - InConfig.FastTurnStartRad) / std::max(span, 1.0e-4F)};
        const float smooth{t * t * (3.0F - (2.0F * t))};
        return InConfig.MovingTurnRateRadPerSec +
               ((InConfig.FastMovingTurnRateRadPerSec - InConfig.MovingTurnRateRadPerSec) * smooth);
    }

    /**
     * @brief 更新相机相对控制帧。
     *
     * 相机可以比角色转得快得多；如果 WASD/朝向直接跟原始视角，鼠标甩到角色正面时
     * 身体/速度/查询会在几帧内错开 180°，搜索只能选 Walk_Bwd。控制帧按角色可转速率
     * 跟随视角，移动与朝向始终落在角色能做到的角速度内；站立时用 8 rad/s 快速对齐。
     */
    void UpdateControlYaw(LabMoveState& InOutState,
                          const Scene::Camera& InCamera,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          bool InMoving) noexcept
    {
        const float deltaSeconds{std::max(InDeltaSeconds, 1.0e-5F)};
        if (gFixedControlYawSet)
        {
            InOutState.ControlYaw = gFixedControlYaw;
            InOutState.ControlValid = true;
            return;
        }
        const float viewYaw{ViewYawOf(InCamera)};
        if (!InOutState.ControlValid)
        {
            InOutState.ControlYaw = InOutState.Yaw;
            InOutState.LastViewYaw = viewYaw;
            InOutState.ControlValid = true;
        }
        const float viewDelta{std::remainder(viewYaw - InOutState.LastViewYaw, 6.2831853F)};
        InOutState.LastViewYaw = viewYaw;
        if (!InMoving)
        {
            InOutState.ControlFreezeTimer = 0.0F;
        }
        else if (InConfig.FreezeControlWhileCameraSpins &&
                 (std::fabs(viewDelta) > (InConfig.ControlFreezeRateRadPerSec * deltaSeconds)))
        {
            // 相机甩得比角色能转的快：冻结控制帧，角色保持当前走向，相机只负责观察。
            // 0.15 s 后再按误差分档追上视角。阈值跟着角色能力走：写死 3 rad/s 时，
            // 鼠标转 180° 的常用速度就会一直触发冻结，看起来像“角色不跟着转”。
            InOutState.ControlFreezeTimer = 0.15F;
        }
        InOutState.ControlFreezeTimer = std::max(0.0F, InOutState.ControlFreezeTimer - deltaSeconds);
        if (InOutState.ControlFreezeTimer > 0.0F)
        {
            return;
        }
        const float error{std::remainder(viewYaw - InOutState.ControlYaw, 6.2831853F)};
        const float rate{InMoving ? EvaluateMovingTurnRate(InConfig, error) : 8.0F};
        InOutState.ControlYaw = ApproachAngle(InOutState.ControlYaw, viewYaw, rate * deltaSeconds);
    }

    /**
     * @brief 把角色贴到脚下的支撑面，并拦住不可行走的陡坡。
     *
     * 上台阶立即贴合；落差大于本 tick 允许的下降量时按 @c MaxFallSpeedMps 限速下降，
     * 而不是瞬移（1.2 m 平台一步踩空会被瞬间吸到地面）。陡于 @c MaxWalkableSlopeCos 的
     * 上坡不整体回退水平位移，只消掉沿坡向上的分量：正面撞坡停在坡脚，侧向仍可沿坡缘移动。
     */
    void StickToGround(LabMoveState& InOutState,
                       const Scene::SceneCollision& InCollision,
                       const LabMoveConfig& InConfig,
                       const Math::Vec3& InPreviousPosition,
                       float InDeltaSeconds) noexcept
    {
        const Scene::SurfaceHit ground{InCollision.RaycastDown(
            Math::Vec3{InOutState.Position.x, InOutState.Position.y + 1.0F, InOutState.Position.z}, 3.0F)};
        if (!ground.HasHit)
        {
            return;
        }
        if (ground.Point.y > (InOutState.Position.y + InConfig.StepHeightMeters))
        {
            // 中心已经进入抬升面（坡体侧面/台沿）：退回水平位移，避免直接穿进坡体。
            InOutState.Position.x = InPreviousPosition.x;
            InOutState.Position.z = InPreviousPosition.z;
            return;
        }

        // 陡坡：坡面法线的水平分量指向下坡。只消掉“往上坡走”的分量，角色停在坡脚；
        // 侧向沿坡缘移动不受影响。这里不能按“本 tick 抬升是否超过某个阈值”判断：
        // 被挡住后速度每 tick 从 0 重新加速，低速时单 tick 抬升低于阈值，逐 tick 地
        // 从门限下渗过去（实测 5 s 内沿 50° 坡爬了 0.5 m）。判据必须只看坡面与运动方向。
        const float horizontalSquared{(ground.Normal.x * ground.Normal.x) + (ground.Normal.z * ground.Normal.z)};
        const bool supportNear{ground.Point.y >= (InOutState.Position.y - 0.10F)};
        if (supportNear && (ground.Normal.y < InConfig.MaxWalkableSlopeCos) && (horizontalSquared > 1.0e-6F))
        {
            const float inverseHorizontal{1.0F / std::sqrt(horizontalSquared)};
            const Math::Vec3 downhill{ground.Normal.x * inverseHorizontal, 0.0F, ground.Normal.z * inverseHorizontal};
            const float uphillStep{((InOutState.Position.x - InPreviousPosition.x) * downhill.x) +
                                   ((InOutState.Position.z - InPreviousPosition.z) * downhill.z)};
            if (uphillStep < 0.0F)
            {
                InOutState.Position.x -= downhill.x * uphillStep;
                InOutState.Position.z -= downhill.z * uphillStep;
            }
            const float uphillSpeed{(InOutState.Velocity.x * downhill.x) + (InOutState.Velocity.z * downhill.z)};
            if (uphillSpeed < 0.0F)
            {
                InOutState.Velocity.x -= downhill.x * uphillSpeed;
                InOutState.Velocity.z -= downhill.z * uphillSpeed;
            }
        }

        // 前缘探针：中心还在地面时，胶囊前半已经会插进陡坡。按半径提前截断，移动壳与
        // 预测器用同一条规则；可行走坡不触发。只处理“前缘地面高于脚底”的上坡情形。
        const Math::Vec3 stepDelta{
            InOutState.Position.x - InPreviousPosition.x, 0.0F, InOutState.Position.z - InPreviousPosition.z};
        const float stepLength{glm::length(stepDelta)};
        if (stepLength > 1.0e-6F)
        {
            const Math::Vec3 forward{stepDelta / stepLength};
            const Math::Vec3 aheadPosition{InOutState.Position.x + (forward.x * InConfig.RadiusMeters),
                                           InOutState.Position.y,
                                           InOutState.Position.z + (forward.z * InConfig.RadiusMeters)};
            const Scene::SurfaceHit ahead{
                InCollision.RaycastDown(Math::Vec3{aheadPosition.x, aheadPosition.y + 1.0F, aheadPosition.z}, 3.0F)};
            if (ahead.HasHit && (ahead.Kind == Scene::SurfaceHitKind::Triangle) &&
                (ahead.Point.y > (InOutState.Position.y + InConfig.StepHeightMeters)))
            {
                // 坡体侧面：前缘顶面高于台阶高，即使法线朝上也不能从侧面跨上去。
                InOutState.Position.x = InPreviousPosition.x;
                InOutState.Position.z = InPreviousPosition.z;
                const float intoSlope{(InOutState.Velocity.x * forward.x) + (InOutState.Velocity.z * forward.z)};
                if (intoSlope > 0.0F)
                {
                    InOutState.Velocity.x -= forward.x * intoSlope;
                    InOutState.Velocity.z -= forward.z * intoSlope;
                }
                return;
            }
            if (ahead.HasHit && (ahead.Normal.y < InConfig.MaxWalkableSlopeCos) &&
                (ahead.Point.y > (InOutState.Position.y + 0.02F)))
            {
                const float aheadHorizontalSquared{(ahead.Normal.x * ahead.Normal.x) +
                                                   (ahead.Normal.z * ahead.Normal.z)};
                if (aheadHorizontalSquared > 1.0e-6F)
                {
                    const float inverseHorizontal{1.0F / std::sqrt(aheadHorizontalSquared)};
                    const Math::Vec3 downhill{
                        ahead.Normal.x * inverseHorizontal, 0.0F, ahead.Normal.z * inverseHorizontal};
                    const float uphillStep{((InOutState.Position.x - InPreviousPosition.x) * downhill.x) +
                                           ((InOutState.Position.z - InPreviousPosition.z) * downhill.z)};
                    if (uphillStep < 0.0F)
                    {
                        InOutState.Position.x -= downhill.x * uphillStep;
                        InOutState.Position.z -= downhill.z * uphillStep;
                    }
                }
                const float intoSlope{(InOutState.Velocity.x * forward.x) + (InOutState.Velocity.z * forward.z)};
                if (intoSlope > 0.0F)
                {
                    InOutState.Velocity.x -= forward.x * intoSlope;
                    InOutState.Velocity.z -= forward.z * intoSlope;
                }
            }
        }

        const float dropLimit{InConfig.MaxFallSpeedMps * InDeltaSeconds};
        InOutState.Position.y = (ground.Point.y >= (InOutState.Position.y - dropLimit))
                                    ? ground.Point.y
                                    : (InOutState.Position.y - dropLimit);
    }

    void StepMovement(LabMoveState& InOutState,
                      const Scene::SceneCollision& InCollision,
                      const bool* InKeys,
                      float InDeltaSeconds,
                      const LabMoveConfig& InConfig) noexcept
    {
        const bool keyW{InKeys[SDL_SCANCODE_W]};
        const bool keyA{InKeys[SDL_SCANCODE_A]};
        const bool keyS{InKeys[SDL_SCANCODE_S]};
        const bool keyD{InKeys[SDL_SCANCODE_D]};
        if (keyW && !InOutState.PrevW)
        {
            InOutState.ForwardKey = 1;
        }
        if (keyS && !InOutState.PrevS)
        {
            InOutState.ForwardKey = -1;
        }
        if (keyA && !InOutState.PrevA)
        {
            InOutState.LateralKey = -1;
        }
        if (keyD && !InOutState.PrevD)
        {
            InOutState.LateralKey = 1;
        }
        if (!keyW && !keyS)
        {
            InOutState.ForwardKey = 0;
        }
        if (!keyA && !keyD)
        {
            InOutState.LateralKey = 0;
        }
        // 相反方向键同时按住时取最后按下的一侧，避免 W+D 按 A 的过渡帧变成纯 W
        // （WD→WA 会先经过 W），也避免 A/D、W/S 对按直接抵消成零。
        float forwardInput{(keyW && keyS) ? static_cast<float>(InOutState.ForwardKey)
                                          : ((keyW ? 1.0F : 0.0F) - (keyS ? 1.0F : 0.0F))};
        float rightInput{(keyA && keyD) ? static_cast<float>(InOutState.LateralKey)
                                        : ((keyD ? 1.0F : 0.0F) - (keyA ? 1.0F : 0.0F))};
        InOutState.PrevW = keyW;
        InOutState.PrevA = keyA;
        InOutState.PrevS = keyS;
        InOutState.PrevD = keyD;
        if (InOutState.AnalogValid)
        {
            // 游戏手柄左摇杆：x = 右，y = 前；幅度保留为模拟量速度。
            forwardInput = std::clamp(InOutState.AnalogInput.x, -1.0F, 1.0F);
            rightInput = std::clamp(InOutState.AnalogInput.y, -1.0F, 1.0F);
        }

        // 用控制帧而不是原始视角；相机可以继续自由绕角色转，但输入方向不会瞬变。
        const Math::Vec3 cameraForward{std::sin(InOutState.ControlYaw), 0.0F, std::cos(InOutState.ControlYaw)};
        const Math::Vec3 cameraRight{-std::cos(InOutState.ControlYaw), 0.0F, std::sin(InOutState.ControlYaw)};

        Math::Vec3 wish{(cameraForward * forwardInput) + (cameraRight * rightInput)};
        if (glm::length(wish) > 1.0F)
        {
            wish = Math::SafeNormalize(wish);
        }

        const bool wantsMove{(std::fabs(forwardInput) + std::fabs(rightInput)) > 0.0F};
        InOutState.HasMoveInput = wantsMove;
        InOutState.DesiredVelocity = wish * InConfig.MaxSpeedMps;
        const float currentSpeed{glm::length(Math::Vec3{InOutState.Velocity.x, 0.0F, InOutState.Velocity.z})};
        if (InConfig.EnableVelocitySteering && wantsMove && (currentSpeed > 0.05F))
        {
            // 移动中相机可瞬间转 180°，但速度方向不能瞬间跟着反；否则身体还在
            // 向前、速度已经向后，搜索会切 Walk_Bwd，整条骨架持续后仰。
            // 速度方向与身体朝向共用 MovingTurnRateRadPerSec 限速转向，保持
            // 身体/速度夹角小，始终走 Forward Walk。
            const float velocityYaw{std::atan2(InOutState.Velocity.x, InOutState.Velocity.z)};
            const float wishYaw{std::atan2(wish.x, wish.z)};
            const float delta{std::remainder(wishYaw - velocityYaw, 6.2831853F)};
            const float maxStep{InConfig.MovingTurnRateRadPerSec * InDeltaSeconds};
            const float newYaw{velocityYaw + std::clamp(delta, -maxStep, maxStep)};
            const float newSpeed{
                std::min(currentSpeed + (InConfig.AccelerationMps2 * InDeltaSeconds), InConfig.MaxSpeedMps)};
            InOutState.Velocity = Math::Vec3{std::sin(newYaw) * newSpeed, 0.0F, std::cos(newYaw) * newSpeed};
        }
        else
        {
            const float rate{(glm::dot(wish, wish) > 0.0F) ? InConfig.AccelerationMps2 : InConfig.DecelerationMps2};
            InOutState.Velocity = MoveTowards(InOutState.Velocity, InOutState.DesiredVelocity, rate * InDeltaSeconds);
        }
        InOutState.Velocity.y = 0.0F;

        const Math::Vec3 previousPosition{InOutState.Position};
        if (!InConfig.RootMotionDriven)
        {
            InOutState.Position.x += InOutState.Velocity.x * InDeltaSeconds;
            InOutState.Position.z += InOutState.Velocity.z * InDeltaSeconds;
        }
        ResolveHorizontalCollisions(InOutState, InCollision, InConfig);
        StickToGround(InOutState, InCollision, InConfig, previousPosition, InDeltaSeconds);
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

        const std::string& clipName{InOutApp.Asset.Animations[static_cast<std::size_t>(InClip)].Name};
        const float authoredAngle{(clipName.find("180") != std::string::npos) ? 3.141592653589793F
                                                                              : 1.570796326794897F};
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
    void StepAnimationState(LabApp& InOutApp, const Scene::Camera& InCamera, float InDeltaSeconds) noexcept
    {
        constexpr float Pi{3.141592653589793F};
        constexpr float TwoPi{6.283185307179586F};
        // 45° 以下平滑转；45°–100° 用 Turn90；大于等于 100° 用 Turn180。
        // 之前 112.5°–157.5° 没有 Turn 片段，会以 10 rad/s 纯控制器转身（无动画）。
        constexpr float Threshold90{Pi * 0.25F};
        constexpr float Threshold180{Pi * 0.5555556F};
        constexpr float SmoothTurnRateRadPerSec{6.0F};

        if (InOutApp.Turn.Active)
        {
            InOutApp.Turn.Elapsed += InDeltaSeconds;
            const float duration{InOutApp.Turn.Duration > 0.0F ? InOutApp.Turn.Duration : 1.0F};
            const float alpha{std::clamp(InOutApp.Turn.Elapsed / duration, 0.0F, 1.0F)};
            InOutApp.Movement.Yaw =
                InOutApp.Turn.StartYaw + ((InOutApp.Turn.TargetYaw - InOutApp.Turn.StartYaw) * alpha);
            const float clipDuration{InOutApp.Asset.Animations[static_cast<std::size_t>(InOutApp.Turn.Clip)].Duration};
            InOutApp.Player.SetTime(std::min(InOutApp.Turn.Elapsed * TurnPlaybackRate, clipDuration - 1.0e-4F));
            if (InOutApp.Turn.Elapsed >= duration)
            {
                InOutApp.Turn.Active = false;
                InOutApp.Movement.Yaw = InOutApp.Turn.TargetYaw;
            }
            return;
        }

        const float viewYaw{ViewYawOf(InCamera)};
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        const bool moving{InOutApp.Movement.HasMoveInput || (speed >= 0.20F)};
        const float desiredYaw{moving ? InOutApp.Movement.ControlYaw : viewYaw};
        const float delta{std::remainder(desiredYaw - InOutApp.Movement.Yaw, TwoPi)};
        if (std::fabs(delta) >= Threshold180)
        {
            const int32_t clip{delta > 0.0F ? InOutApp.Animations.Turn180Left : InOutApp.Animations.Turn180Right};
            if (StartTurn(InOutApp, clip, delta))
            {
                return;
            }
        }
        else if (std::fabs(delta) >= Threshold90)
        {
            const int32_t clip{delta > 0.0F ? InOutApp.Animations.Turn90Left : InOutApp.Animations.Turn90Right};
            if (StartTurn(InOutApp, clip, delta))
            {
                return;
            }
        }

        InOutApp.Movement.Yaw =
            ApproachAngle(InOutApp.Movement.Yaw, desiredYaw, SmoothTurnRateRadPerSec * InDeltaSeconds);
        SetClipHard(InOutApp, SelectWalkClip(InOutApp.Animations, InOutApp.Movement.Velocity, InOutApp.Movement.Yaw));
        InOutApp.Player.Advance(InDeltaSeconds);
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
        const bool moving{InOutState.HasMoveInput || (speed >= 0.20F)};
        // 移动中跟控制帧（已经按角色角速度限速），站立/原地转身才跟原始视角。
        const float desiredYaw{moving ? InOutState.ControlYaw : viewYaw};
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
        if (!inTurn && !InOutState.HasMoveInput && (InOutState.TurnCooldown <= 0.0F) &&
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
        const float leadSource{stationary ? desiredDelta : std::remainder(viewYaw - InOutState.Yaw, 6.2831853F)};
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
    [[nodiscard]] Anim::TrajectoryGroundSample ProbeTrajectoryGround(const Anim::Vec3& InPosition,
                                                                     const void* InUserData) noexcept
    {
        const auto* collision{static_cast<const Scene::SceneCollision*>(InUserData)};
        if (collision == nullptr)
        {
            return Anim::TrajectoryGroundSample{};
        }
        const Scene::SurfaceHit hit{
            collision->RaycastDown(Math::Vec3{InPosition.X, InPosition.Y + 1.5F, InPosition.Z}, 4.0F)};
        Anim::TrajectoryGroundSample sample{};
        if (hit.HasHit)
        {
            sample.HasHit = true;
            sample.Height = hit.Point.y;
            sample.Normal = Anim::Vec3{hit.Normal.x, hit.Normal.y, hit.Normal.z};
            switch (hit.Kind)
            {
                case Scene::SurfaceHitKind::Ground:
                    sample.Kind = Anim::TrajectoryGroundKind::Ground;
                    break;
                case Scene::SurfaceHitKind::Box:
                    sample.Kind = Anim::TrajectoryGroundKind::Box;
                    break;
                case Scene::SurfaceHitKind::Triangle:
                    sample.Kind = Anim::TrajectoryGroundKind::Triangle;
                    break;
                case Scene::SurfaceHitKind::None:
                    break;
            }
        }
        return sample;
    }

    void BuildMotionQuery(LabApp& InApp,
                          const Scene::SceneCollision& InCollision,
                          float InDeltaSeconds,
                          const LabMoveConfig& InConfig,
                          Anim::MotionQuery& OutQuery) noexcept
    {
        OutQuery = Anim::MotionQuery{};
        OutQuery.Tick = InApp.Tick;
        OutQuery.DeltaSeconds = InDeltaSeconds;
        OutQuery.Position = Anim::Vec3{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
        OutQuery.Velocity = Anim::Vec3{InApp.Movement.Velocity.x, InApp.Movement.Velocity.y, InApp.Movement.Velocity.z};
        OutQuery.Yaw = InApp.Movement.Yaw;
        OutQuery.YawRate = InApp.Movement.YawRate;
        OutQuery.Mode = Anim::AuthorityMode::Blended;
        OutQuery.Grounded = 1U;
        OutQuery.Gravity = 9.81F;
        OutQuery.TimeScale = 1.0F;

        const float horizontalSpeed{
            glm::length(Math::Vec3{InApp.Movement.Velocity.x, 0.0F, InApp.Movement.Velocity.z})};
        // 快速移动转身时加快步频：同样的身体角速度下支撑相更短，脚被身体拖着扫过的
        // 距离更小。只调播放率，位移仍由输入速度积分；RM 路径不调（根位移由片段给出，
        // 加速播放会连带改变实际位移）。
        const float turnDemand{std::min(
            1.0F, std::fabs(InApp.Movement.YawRate) / std::max(InConfig.FastMovingTurnRateRadPerSec, 1.0e-3F))};
        if (!InConfig.RootMotionDriven && (horizontalSpeed > 0.20F) && (turnDemand > 0.05F))
        {
            OutQuery.TimeScale = 1.0F + (InConfig.MovingTurnCadenceGain * turnDemand);
        }
        const bool stopping{!InApp.Movement.HasMoveInput && !InApp.Movement.TurnActive &&
                            (InApp.Movement.TurnRequestTimer <= 0.0F) && (horizontalSpeed < 0.75F)};
        if (stopping || (!InApp.Movement.TurnActive && (InApp.Movement.TurnCooldown > 0.0F) &&
                         (horizontalSpeed < 0.20F) && !InApp.Movement.HasMoveInput))
        {
            // 停止/转向收尾只允许 Idle。松键后如果不强制切 Idle，Walk 会按 bodySpeed
            // 继续减速播放（播放率下限 0.2×），看起来就是慢放；在 0.75 m/s 就切 Idle，
            // Walk 最低只到 ~0.68×，剩下的减速交给 200 ms crossfade。
            OutQuery.Flags |= Anim::MotionQueryFlagIdle;
        }
        // 移动中只允许 locomotion 片段：对角输入（W+A/W+D）在 4 cardinal 数据库里没有
        // 精确匹配，Idle 的零位移特征有时更便宜，会把搜索钉在 Idle（脚滑）。该 flag
        // 让当前不是 Walk/Jog 时强制切到移动片段，已是 Walk/Jog 时仍按改进阈值换向。
        if (InApp.Movement.HasMoveInput || (horizontalSpeed >= 0.75F))
        {
            OutQuery.Flags |= Anim::MotionQueryFlagLocomotion;
        }
        // Turn-in-place 片段只适合站立/慢速。移动中播放 90/180 原地转身片段会把
        // 宽站姿/交叉步混进 Walk，正是快速点按 WASD 时罗圈腿的主要来源。
        // 移动转向改用限速面向跟随（默认 2.5 rad/s）+ locomotion 片段。
        if ((InApp.Movement.TurnRequestTimer > 0.0F) && (horizontalSpeed < 0.20F) && !InApp.Movement.HasMoveInput)
        {
            // 目标角会随相机重定向；片段分类仍用本次请求的峰值角，避免 180° 被
            // 已经转过一部分后的剩余角误判成 90° 片段。
            const float turnYaw{(std::fabs(InApp.Movement.TurnRequestPeakYaw) > 1.0e-4F)
                                    ? InApp.Movement.TurnRequestPeakYaw
                                    : InApp.Movement.TurnRequestYaw};
            OutQuery.Flags |= (turnYaw > 0.0F) ? Anim::MotionQueryFlagTurnLeft : Anim::MotionQueryFlagTurnRight;
            if (std::fabs(turnYaw) > 1.75F)
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn180;
            }
            else
            {
                OutQuery.Flags |= Anim::MotionQueryFlagTurn90;
            }
        }

        const Anim::Pose& pose{InApp.MotionRuntime.GetFinalPose()};
        const Anim::Skeleton& skeleton{InApp.MotionRuntime.GetDatabase().SkeletonData};
        if (pose.IsValid(skeleton.Joints.size()))
        {
            for (std::size_t index{0U}; (index < skeleton.Feet.size()) && (OutQuery.SupportCount < Anim::MaxSupports);
                 ++index)
            {
                const Anim::FootDefinition& foot{skeleton.Feet[index]};
                if (!skeleton.IsFootValid(foot))
                {
                    continue;
                }
                Anim::Vec3 reference{pose.JointPosition(foot.Ankle) + foot.SoleOffset};
                if ((foot.Toe >= 0) && (foot.Heel >= 0))
                {
                    reference =
                        ((pose.JointPosition(foot.Toe) + pose.JointPosition(foot.Heel)) * 0.5F) + foot.SoleOffset;
                }
                else if (foot.Toe >= 0)
                {
                    reference = pose.JointPosition(foot.Toe) + foot.SoleOffset;
                }
                else if (foot.Heel >= 0)
                {
                    reference = pose.JointPosition(foot.Heel) + foot.SoleOffset;
                }

                // 支撑面来自脚下实际 trace，而不是写死 y=0/+Y：台阶/斜坡/高台才能给出
                // 正确的平面点与法线。查询契约要求支撑面在模型空间。
                const Math::Vec3 worldFoot{InApp.Movement.Position +
                                           RotateY(Math::Vec3{reference.X, 0.0F, reference.Z}, InApp.Movement.Yaw)};
                const Scene::SurfaceHit ground{InCollision.RaycastDown(
                    Math::Vec3{worldFoot.x, InApp.Movement.Position.y + 2.0F, worldFoot.z}, 4.0F)};
                Anim::SupportPlane& plane{OutQuery.Supports[OutQuery.SupportCount++]};
                if (ground.HasHit)
                {
                    const Math::Vec3 localPoint{RotateY(ground.Point - InApp.Movement.Position, -InApp.Movement.Yaw)};
                    const Math::Vec3 localNormal{RotateY(ground.Normal, -InApp.Movement.Yaw)};
                    plane.Point = Anim::Vec3{localPoint.x, localPoint.y, localPoint.z};
                    plane.Normal = Anim::Vec3{localNormal.x, localNormal.y, localNormal.z};
                    plane.Friction = Scene::SceneCollision::FrictionOf(ground.Material);
                }
                else
                {
                    plane.Point = Anim::Vec3{reference.X, -InApp.Movement.Position.y, reference.Z};
                    plane.Normal = Anim::Vec3{0.0F, 1.0F, 0.0F};
                    plane.Friction = 0.9F;
                }
                plane.FootIndex = static_cast<std::uint32_t>(index);
                plane.Flags = static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Confirmed);
            }
        }

        InCollision.ForEachBox(
            [&OutQuery, &InApp](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
            {
                if (OutQuery.EnvironmentCount >= Anim::MaxEnvironmentProxies)
                {
                    return;
                }
                const Math::Vec3 center{
                    (InMin.x + InMax.x) * 0.5F, (InMin.y + InMax.y) * 0.5F, (InMin.z + InMax.z) * 0.5F};
                const Math::Vec3 relative{RotateY(center - InApp.Movement.Position, -InApp.Movement.Yaw)};
                if (((relative.x * relative.x) + (relative.z * relative.z)) > 36.0F)
                {
                    return;
                }
                Anim::EnvironmentProxy& proxy{OutQuery.Environment[OutQuery.EnvironmentCount++]};
                proxy.Center = Anim::Vec3{relative.x, relative.y, relative.z};
                proxy.Radii = Anim::Vec2{std::max(0.05F, (InMax.x - InMin.x) * 0.5F),
                                         std::max(0.05F, (InMax.z - InMin.z) * 0.5F)};
                proxy.HeightMin = InMin.y - InApp.Movement.Position.y;
                proxy.HeightMax = InMax.y - InApp.Movement.Position.y;
                proxy.Type = static_cast<std::uint32_t>(InMaterial);
                proxy.Confidence = 1.0F;
            });

        // 前向预测：从当前速度出发，按与移动壳相同的加减速/转向限速预测 0.2–1.2 s，
        // 再用同一条圆-盒规则截断/贴墙滑动。环境盒体只参与预测，不改变移动壳本身。
        // 预测器在 Animation/Trajectory.h；这里只负责把状态、限速与场景盒体接进去。
        const Anim::MotionDatabase& database{InApp.MotionRuntime.GetDatabase()};
        constexpr std::uint32_t MaxPredictionObstacles{64U};
        std::array<Anim::TrajectoryObstacle, MaxPredictionObstacles> obstacles{};
        std::uint32_t obstacleCount{0U};
        const float reach{(database.TrajectoryTimes[Anim::TrajectorySampleCount - 1U] * InConfig.MaxSpeedMps) + 2.0F};
        InCollision.ForEachBox(
            [&](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial)
            {
                if (obstacleCount >= MaxPredictionObstacles)
                {
                    return;
                }
                const float closestX{std::clamp(InApp.Movement.Position.x, InMin.x, InMax.x)};
                const float closestZ{std::clamp(InApp.Movement.Position.z, InMin.z, InMax.z)};
                const float dx{InApp.Movement.Position.x - closestX};
                const float dz{InApp.Movement.Position.z - closestZ};
                if (((dx * dx) + (dz * dz)) > (reach * reach))
                {
                    return;
                }
                obstacles[obstacleCount++] = Anim::TrajectoryObstacle{Anim::Vec3{InMin.x, InMin.y, InMin.z},
                                                                      Anim::Vec3{InMax.x, InMax.y, InMax.z}};
            });

        Anim::TrajectoryPredictionInput prediction{};
        prediction.Position =
            Anim::Vec3{InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
        prediction.Velocity =
            Anim::Vec3{InApp.Movement.Velocity.x, InApp.Movement.Velocity.y, InApp.Movement.Velocity.z};
        prediction.DesiredVelocity = Anim::Vec3{
            InApp.Movement.DesiredVelocity.x, InApp.Movement.DesiredVelocity.y, InApp.Movement.DesiredVelocity.z};
        prediction.Yaw = InApp.Movement.Yaw;
        prediction.ControlYaw = InApp.Movement.ControlYaw;
        prediction.Times = database.TrajectoryTimes;
        prediction.MaxSpeedMps = InConfig.MaxSpeedMps;
        prediction.AccelerationMps2 = InConfig.AccelerationMps2;
        prediction.DecelerationMps2 = InConfig.DecelerationMps2;
        // 关闭 steering 时查询与控制器一样瞬间跟意图；开启时用移动档的角速度。
        prediction.TurnRateRadPerSec = InConfig.EnableVelocitySteering ? InConfig.MovingTurnRateRadPerSec : 1.0e6F;
        prediction.CharacterRadiusMeters = InConfig.RadiusMeters;
        prediction.CharacterHeightMeters = InConfig.HeightMeters;
        prediction.StepHeightMeters = InConfig.StepHeightMeters;
        // 目标驱动曲线：与 O3DE TrajectoryQuery 同思路，0.2–1.2 s 的位置弯向 wish；
        // 90°/135° 以内的转向弯，接近 180° 的 S 后撤保持直线。
        prediction.PositionBias = 2.0F;
        prediction.MaxCurveAngleRadians = 2.0943951F;
        prediction.GroundProbe = ProbeTrajectoryGround;
        prediction.GroundUserData = &InCollision;
        prediction.MaxWalkableSlopeCos = InConfig.MaxWalkableSlopeCos;
        prediction.MaxFallSpeedMps = InConfig.MaxFallSpeedMps;
        prediction.SlopeStandoffMeters = InConfig.RadiusMeters;
        Anim::PredictTrajectory(prediction,
                                std::span<const Anim::TrajectoryObstacle>(obstacles.data(), obstacleCount),
                                InApp.LastPrediction);
        OutQuery.Trajectory = InApp.LastPrediction.Samples;

        // 迎面上墙/障碍：预测不再前进、末速度也归零，但输入仍按着。locomotion 查询会把
        // 候选钉在 Walk 上，表现成贴墙原地踏步；这里改成 Idle-only，等预测重新畅通
        // （转向或离开）后自然恢复移动。
        if (InApp.LastPrediction.HeadOnBlocked && (InApp.LastPrediction.PredictedDistanceMeters < 0.10F))
        {
            OutQuery.Flags &= ~Anim::MotionQueryFlagLocomotion;
            OutQuery.Flags |= Anim::MotionQueryFlagIdle;
        }
    }

    void TickMotionMatching(LabApp& InOutApp,
                            const Scene::SceneCollision& InCollision,
                            const Scene::Camera& InCamera,
                            float InDeltaSeconds,
                            const LabMoveConfig& InConfig) noexcept
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return;
        }
        InOutApp.Tick += 1U;
        float turnRateRadPerSec{8.0F};
        bool inTurnClip{false};
        const int32_t currentClip{InOutApp.Player.GetClipIndex()};
        if ((currentClip >= 0) && (static_cast<std::size_t>(currentClip) < InOutApp.Asset.Animations.size()))
        {
            const std::string& clipName{InOutApp.Asset.Animations[static_cast<std::size_t>(currentClip)].Name};
            if (clipName.find("Turn180") != std::string::npos)
            {
                turnRateRadPerSec = 1.88F;
                inTurnClip = true;
            }
            else if (clipName.find("Turn90") != std::string::npos)
            {
                turnRateRadPerSec = 0.79F;
                inTurnClip = true;
            }
        }
        bool rootMotionTurn{false};
        bool reportedTurn{false};
        if (InOutApp.MotionMatchingReady &&
            (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size()))
        {
            const Anim::ClipInfo& currentClipInfo{
                InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
            reportedTurn = Anim::HasTag(currentClipInfo.Tags, Anim::ClipTag::TurnLeft) ||
                           Anim::HasTag(currentClipInfo.Tags, Anim::ClipTag::TurnRight);
            rootMotionTurn = reportedTurn && (currentClipInfo.RootPolicy == Anim::RootMotionPolicy::Extract);
        }
        const float movingSpeed{
            glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        if (InOutApp.Movement.HasMoveInput && !InOutApp.Movement.PreviousMoveInput)
        {
            // 起步沿：取消当前过渡并立即搜索。Idle 阶段 10 Hz 搜索可能正在做一次
            // Idle→Idle 帧切换（BlendActive=true），它会挡住起步搜索，角色先加速
            // 0.1–0.3 s 而动画还停在 Idle，看起来就是起步平移。
            InOutApp.MotionRuntime.CancelTransition();
            InOutApp.Movement.DirectionSearchCooldown = 0.0F;
        }
        InOutApp.Movement.PreviousMoveInput = InOutApp.Movement.HasMoveInput;
        if (InOutApp.Movement.HasMoveInput)
        {
            // 普通移动输入优先：站立转身片段不能继续播；立即取消过渡并请求下一次搜索。
            InOutApp.Movement.TurnRequestTimer = 0.0F;
            InOutApp.Movement.TurnRequestYaw = 0.0F;
            InOutApp.Movement.TurnRequestPeakYaw = 0.0F;
            InOutApp.Movement.TurnActive = false;
            if (inTurnClip || reportedTurn)
            {
                // 取消 Turn 片段后不再受片段速率约束；具体用慢档还是快档由下面的误差分档决定。
                InOutApp.MotionRuntime.CancelTransition();
                inTurnClip = false;
                turnRateRadPerSec = InConfig.FastMovingTurnRateRadPerSec;
            }
        }
        if (InOutApp.Movement.HasMoveInput || (movingSpeed >= 0.20F))
        {
            // 移动/滑行时按朝向误差选档：小误差走慢档（相机微动不晃），大误差走快档
            // （甩视角 180° 不再等 1.26 s）。Turn 片段自身的 0.79/1.88 rad/s 更低，
            // min 会保留它，快档不会把片段转身顶掉。
            //
            // 档位用“视角到身体”的剩余角，而不是“控制帧到身体”的瞬时差：身体追的是
            // 控制帧，而控制帧本身也在追视角；只看后者时身体刚开始只落后一点点，会一直
            // 落在慢档，控制帧跑远后才被动提速，两段串联的滞后让甩视角仍然要 1 s 以上。
            const float controlError{std::remainder(InOutApp.Movement.ControlYaw - InOutApp.Movement.Yaw, 6.2831853F)};
            const float viewError{std::remainder(ViewYawOf(InCamera) - InOutApp.Movement.Yaw, 6.2831853F)};
            const float rateError{(std::fabs(viewError) > std::fabs(controlError)) ? viewError : controlError};
            turnRateRadPerSec = std::min(turnRateRadPerSec, EvaluateMovingTurnRate(InConfig, rateError));
        }
        InOutApp.Movement.DirectionSearchCooldown =
            std::max(0.0F, InOutApp.Movement.DirectionSearchCooldown - InDeltaSeconds);
        if (InOutApp.Movement.HasMoveInput && (movingSpeed > 0.40F) &&
            (InOutApp.Movement.DirectionSearchCooldown <= 0.0F))
        {
            // 距离匹配的 18% 改进阈值会压住“前向 Walk → 侧向/后退 Walk”的方向切换：
            // 方向片段只便宜约 4%，普通搜索不会切。默认数据库只有 4 个 cardinal Walk，
            // 对角输入（W+A/W+D = 45°）正好落在两片之间；阈值若仍是 >45°，强制搜索不会
            // 触发，搜索会一直停在 Idle（脚下滑动）。改为 >30° 就强制搜索一次，让脚切到
            // 最近的 cardinal 片段；0.2 s 冷却避免每 tick 重开过渡。
            const float velocityYaw{std::atan2(InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.z)};
            const float localDelta{std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)};
            if (std::fabs(localDelta) > 0.52F)
            {
                InOutApp.MotionRuntime.RequestSearch();
                InOutApp.Movement.DirectionSearchCooldown = 0.20F;
            }
        }
        // 停止输入：walk 只按 bodySpeed 减速播放，播放率最低 0.2×，松键后看起来就是
        // 慢放。速度降到 0.75 m/s 时立刻取消过渡并请求一次 Idle-only 搜索，把减速交给
        // 200 ms crossfade，而不是让 Walk 原地慢放。
        const bool stopping{!InOutApp.Movement.HasMoveInput && !InOutApp.Movement.TurnActive &&
                            (InOutApp.Movement.TurnRequestTimer <= 0.0F) && (movingSpeed < 0.75F)};
        if (stopping)
        {
            if (!InOutApp.Movement.StopRequested)
            {
                InOutApp.MotionRuntime.CancelTransition();
                InOutApp.Movement.StopRequested = true;
            }
        }
        else
        {
            InOutApp.Movement.StopRequested = false;
        }
        const bool wasTurnActive{InOutApp.Movement.TurnActive};
        StepFacing(InOutApp.Movement,
                   InCamera,
                   InDeltaSeconds,
                   turnRateRadPerSec,
                   inTurnClip,
                   rootMotionTurn,
                   InConfig.MovingTurnUpperBodyLeadRad);
        if (wasTurnActive != InOutApp.Movement.TurnActive)
        {
            // 新请求立即强制搜索，避免“先停 0.25 s 再突然开始转”；重定向取消时
            // 也立即搜索，尽快切回 Idle/Walk。
            InOutApp.MotionRuntime.RequestSearch();
        }
        BuildMotionQuery(InOutApp, InCollision, InDeltaSeconds, InConfig, InOutApp.MotionQuery);
        InOutApp.MotionRuntime.Tick(InOutApp.MotionQuery, InDeltaSeconds);
        InOutApp.MotionReport = InOutApp.MotionRuntime.GetReport();
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        if (InConfig.RootMotionDriven && (InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
            (database.Clips[InOutApp.MotionReport.SelectedClip].RootPolicy == Anim::RootMotionPolicy::Extract))
        {
            // 姿势里的水平根位移已在 MotionRuntime::SampleFrame 剥离；这里消费同一 tick 的
            // RootDelta，让角色位置由动画驱动，避免“输入积分 + 动画根位移”双倍移动。
            const Math::Vec3 previousPosition{InOutApp.Movement.Position};
            InOutApp.Movement.Position.x += InOutApp.MotionReport.RootDelta.X;
            InOutApp.Movement.Position.z += InOutApp.MotionReport.RootDelta.Z;
            ResolveHorizontalCollisions(InOutApp.Movement, InCollision, InConfig);
            StickToGround(InOutApp.Movement, InCollision, InConfig, previousPosition, InDeltaSeconds);
        }
        bool selectedTurnClip{false};
        if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
        {
            const Anim::ClipInfo& selected{
                InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip]};
            selectedTurnClip = Anim::HasTag(selected.Tags, Anim::ClipTag::TurnLeft) ||
                               Anim::HasTag(selected.Tags, Anim::ClipTag::TurnRight);
            if ((selected.RootPolicy == Anim::RootMotionPolicy::Extract) &&
                (Anim::HasTag(selected.Tags, Anim::ClipTag::TurnLeft) ||
                 Anim::HasTag(selected.Tags, Anim::ClipTag::TurnRight)))
            {
                // RM Turn：pose 已剥离 root yaw，这里把 root yaw 加回角色。
                // 直接应用是为了让模型和 Turn 片段的步态保持同一节奏；
                // 之前按 crossfade 权重延迟应用会让腿先进入 Turn、身体还没转，反而更明显。
                InOutApp.Movement.Yaw =
                    std::remainder(InOutApp.Movement.Yaw + InOutApp.MotionReport.RootDeltaYaw, 6.2831853F);
                InOutApp.Movement.YawRate = 0.0F;
                if (InOutApp.Movement.TurnActive)
                {
                    const float targetYaw{
                        std::remainder(InOutApp.Movement.TurnStartYaw + InOutApp.Movement.TurnRequestYaw, 6.2831853F)};
                    const float remaining{std::remainder(targetYaw - InOutApp.Movement.Yaw, 6.2831853F)};
                    const bool reached{(std::fabs(remaining) <= 0.035F)};
                    const bool clipEnded{InOutApp.MotionReport.FrameTime >= (selected.Duration - 1.0e-3F)};
                    if (reached || clipEnded)
                    {
                        const Math::Vec3 view{InCamera.GetForwardDirection()};
                        const float viewYaw{std::atan2(view.x, view.z)};
                        const float remainingCamera{std::remainder(viewYaw - InOutApp.Movement.Yaw, 6.2831853F)};
                        if (reached && !clipEnded && (std::fabs(remainingCamera) > 0.35F))
                        {
                            // 120°/140°/160° 的第一段 Turn90 到 90° 后立即接下一段，
                            // 不回到 Idle、也不吃 0.2 s cooldown；否则身体会停一下再转，
                            // 看起来像轻微踉跄。
                            const float segment{
                                std::copysign(std::min(std::fabs(remainingCamera), 1.5707963F), remainingCamera)};
                            InOutApp.Movement.TurnStartYaw = InOutApp.Movement.Yaw;
                            InOutApp.Movement.TurnRequestYaw = segment;
                            InOutApp.Movement.TurnRequestPeakYaw = segment;
                            InOutApp.Movement.TurnRequestTimer = 0.25F;
                            InOutApp.Movement.TurnCooldown = 0.0F;
                            InOutApp.MotionRuntime.RequestSearch();
                        }
                        else
                        {
                            // 到达最终目标角，或者片段自然结束：清请求并强制下一次搜索。
                            InOutApp.Movement.TurnActive = false;
                            InOutApp.Movement.TurnRequestTimer = 0.0F;
                            InOutApp.Movement.TurnRequestYaw = 0.0F;
                            InOutApp.Movement.TurnRequestPeakYaw = 0.0F;
                            InOutApp.Movement.TurnCooldown = 0.20F;
                            InOutApp.MotionRuntime.RequestSearch();
                        }
                    }
                }
            }
        }

        const int32_t assetClip{HostAnim::GetAssetClipIndex(InOutApp.MotionAssets, InOutApp.MotionReport.SelectedClip)};
        if (assetClip >= 0)
        {
            InOutApp.Player.SetClip(assetClip);
            InOutApp.Player.SetTime(InOutApp.MotionReport.FrameTime);
        }
        Anim::Pose displayPose{InOutApp.MotionRuntime.GetFinalPose()};
        ApplyUpperBodyTwist(displayPose, InOutApp.UpperBodyJoints, InOutApp.Movement.UpperBodyYaw);
        UpdatePivotLock(InOutApp, displayPose, selectedTurnClip, InDeltaSeconds);
        if (InConfig.EnableFootGrounding)
        {
            FootGroundingInput groundingInput{};
            groundingInput.Collision = &InCollision;
            groundingInput.Report = &InOutApp.MotionReport;
            groundingInput.Position =
                Anim::Vec3{InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
            groundingInput.Yaw = InOutApp.Movement.Yaw;
            groundingInput.Velocity =
                Anim::Vec3{InOutApp.Movement.Velocity.x, InOutApp.Movement.Velocity.y, InOutApp.Movement.Velocity.z};
            groundingInput.HasMoveInput = InOutApp.Movement.HasMoveInput;
            groundingInput.DeltaSeconds = InDeltaSeconds;
            UpdateFootGrounding(InOutApp.Grounding,
                                MakeFootGroundingConfig(InConfig),
                                groundingInput,
                                database.SkeletonData,
                                displayPose,
                                InOutApp.GroundingDebug);
        }
        InOutApp.DisplayPose = displayPose;
        if (!HostAnim::ApplyMotionPose(
                InOutApp.Player, InOutApp.Asset, InOutApp.MotionAssets, displayPose, InOutApp.JointMatrices))
        {
            InOutApp.MotionMatchingReady = false;
            std::fprintf(stderr, "motion matching pose apply failed; falling back to state machine\n");
        }
    }

    /** 脚部修正调试：脚底 -> 目标、目标 -> 支撑面、支撑法线。 */
    void DrawFootGrounding(Debug::DebugDraw& InOutDraw, const FootGroundingDebug& InDebug) noexcept
    {
        constexpr Math::Vec3 StanceColor{0.20F, 0.95F, 0.35F};
        constexpr Math::Vec3 SwingColor{1.00F, 0.72F, 0.20F};
        constexpr Math::Vec3 ClampColor{1.00F, 0.25F, 0.20F};
        constexpr Math::Vec3 SurfaceColor{0.35F, 0.75F, 1.00F};
        for (std::uint32_t foot{0U}; foot < InDebug.FootCount; ++foot)
        {
            const bool clamped{HasFlag(InDebug.Flags[foot], FootGroundingFlag::IkClamped) ||
                               HasFlag(InDebug.Flags[foot], FootGroundingFlag::Unreachable)};
            const Math::Vec3 color{
                clamped ? ClampColor
                        : ((InDebug.Phase[foot] == FootGroundingPhase::Stance) ? StanceColor : SwingColor)};
            const Anim::Vec3 sole{InDebug.SoleWorld[foot]};
            const Anim::Vec3 target{InDebug.TargetWorld[foot]};
            const Math::Vec3 soleWorld{sole.X, sole.Y, sole.Z};
            const Math::Vec3 targetWorld{target.X, target.Y, target.Z};
            InOutDraw.AddLine(soleWorld, targetWorld, color);
            InOutDraw.AddCross(targetWorld, 0.05F, color);
            if (HasFlag(InDebug.Flags[foot], FootGroundingFlag::HasSurface))
            {
                const Anim::Vec3 surface{InDebug.SurfacePoint[foot]};
                const Anim::Vec3 normal{InDebug.SurfaceNormal[foot]};
                const Math::Vec3 surfaceWorld{surface.X, surface.Y, surface.Z};
                InOutDraw.AddLine(targetWorld, surfaceWorld, SurfaceColor);
                InOutDraw.AddArrow(
                    surfaceWorld, surfaceWorld + Math::Vec3{normal.X, normal.Y, normal.Z} * 0.15F, SurfaceColor, 0.03F);
            }
        }
    }

    void DrawMotionTrajectory(Debug::DebugDraw& InOutDraw,
                              const Anim::MotionQuery& InQuery,
                              const Anim::MotionReport& InReport,
                              const Anim::MotionDatabase& InDatabase,
                              const Anim::TrajectoryPredictionResult& InPrediction) noexcept
    {
        const Math::Vec3 origin{InQuery.Position.X, InQuery.Position.Y + 0.04F, InQuery.Position.Z};
        const glm::mat3 yawMatrix{glm::mat3_cast(glm::angleAxis(InQuery.Yaw, Math::Vec3{0.0F, 1.0F, 0.0F}))};
        // 预测采样带地形高度：斜坡上把线段画在坡面之上，而不是埋进地面。
        const auto toWorld = [&yawMatrix, &origin](float InX, float InZ, float InHeight)
        {
            const Math::Vec3 offset{yawMatrix * Math::Vec3{InX, 0.0F, InZ}};
            return Math::Vec3{origin.x + offset.x, InHeight + 0.04F, origin.z + offset.z};
        };

        constexpr Math::Vec3 QueryColor{0.15F, 0.85F, 1.0F};
        constexpr Math::Vec3 ContactColor{1.0F, 0.24F, 0.18F};
        Math::Vec3 previous{origin};
        bool firstContactDrawn{false};
        for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
        {
            const Math::Vec3 point{toWorld(InQuery.Trajectory[sample].Position.X,
                                           InQuery.Trajectory[sample].Position.Y,
                                           InPrediction.SampleHeights[sample])};
            // 接触段用红色：位置已被障碍物截断/沿墙滑动，不再是自由预测。
            const bool contact{Anim::HasFlag(InPrediction.Flags[sample], Anim::TrajectorySampleFlag::Contact)};
            const Math::Vec3 color{contact ? ContactColor : QueryColor};
            InOutDraw.AddArrow(previous, point, color, contact ? 0.06F : 0.05F);
            InOutDraw.AddCross(point, contact ? 0.065F : 0.04F, color);
            if (contact && !firstContactDrawn)
            {
                // 首次接触加一根竖向标记，截图里能直接看出“预测在这里被挡住”。
                InOutDraw.AddLine(point, point + Math::Vec3{0.0F, 0.30F, 0.0F}, ContactColor);
                firstContactDrawn = true;
            }
            previous = point;
        }

        if (const Anim::MotionFrame* frame{InDatabase.GetFrame(InReport.SelectedFrame)}; frame != nullptr)
        {
            constexpr Math::Vec3 CandidateColor{1.0F, 0.72F, 0.12F};
            previous = origin;
            for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
            {
                const Math::Vec3 point{toWorld(
                    frame->Features[(sample * 2U) + 0U], frame->Features[(sample * 2U) + 1U], InQuery.Position.Y)};
                InOutDraw.AddArrow(previous, point, CandidateColor, 0.04F);
                InOutDraw.AddCross(point, 0.035F, CandidateColor);
                previous = point;
            }
        }
    }

    void PrintUsage() noexcept
    {
        std::printf("CBLAnimationLab: motion matching animation lab\n"
                    "  --model PATH\n"
                    "  --supplement PATH\n"
                    "  --no-supplement\n"
                    "  --headless\n"
                    "  --frames N\n"
                    "  --hidden\n"
                    "  --monkey\n"
                    "  --steady\n"
                    "  --stop-probe\n"
                    "  --start-probe\n"
                    "  --transition-probe\n"
                    "  --crossfade (compare legacy source/target crossfade)\n"
                    "  --camera-freeze (freeze the control frame during over-speed camera spins; check mode)\n"
                    "  --camera-follow-probe (verify smoothed camera follow on stair steps/deep drops)\n"
                    "  --camera-steer (legacy: continuous steering is now the default)\n"
                    "  --camera-spin-probe\n"
                    "  --fore-aft-probe\n"
                    "  --continuous-probe\n"
                    "  --native-8-probe\n"
                    "  --opposite-probe\n"
                    "  --keyboard-8way-probe (keyboard W->WA->W->WD gate)\n"
                    "  --no-continuous (single-clip MM; default is 8-way continuous blend)\n"
                    "  --cost-probe\n"
                    "  --spin\n"
                    "  --turn-probe\n"
                    "  --turn-move-probe\n"
                    "  --reverse-probe\n"
                    "  --replay PATH (replay a recorded input CSV)\n"
                    "  --record-selftest\n"
                    "  --pivot-lock\n"
                    "  --no-pivot-lock\n"
                    "  --auto-walk\n"
                    "  --auto-move-turn (hold W and pan the camera to inspect moving turns)\n"
                    "  --auto-spin\n"
                    "  --auto-turn\n"
                    "  --rm (requires --mm)\n"
                    "  --no-rm-turn\n"
                    "  --scene flat|full|course (interactive default: course)\n"
                    "  --terrain-probe (walk every course zone; forces course when --scene is unset)\n"
                    "  --prediction-probe (wall stop/slide + 0.45 m block; requires --mm)\n"
                    "  --diagonal (native 8-way Walk search; default)\n"
                    "  --no-diagonal (4-cardinal Walk search A/B)\n"
                    "  --seed N\n"
                    "  --spawn X,Z (start position; default 0,0)\n"
                    "  --move-turn-rate RAD (moving turn rate for small corrections; default 2.5)\n"
                    "  --fast-turn-rate RAD (moving turn rate for large turns; default 6.0)\n"
                    "  --cam-yaw RAD (orbit eye azimuth; default 3.0)\n"
                    "  --cam-pitch RAD (orbit eye elevation; default 0.28)\n"
                    "  --cam-distance M (orbit distance; default 5.5)\n"
                    "  --no-mm\n"
                    "  --no-trajectory\n"
                    "  --no-foot-grounding\n"
                    "  --foot-debug\n"
                    "  --fixed-control-yaw <rad> (debug side view)\n"
                    "  --fixed-dt 0.0166667\n"
                    "  --screenshot PATH\n");
    }

    [[nodiscard]] bool ParseOptions(int argc, char** argv, Options& OutOptions) noexcept
    {
        for (int index{1}; index < argc; ++index)
        {
            const char* argument{argv[index]};
            if ((std::strcmp(argument, "--model") == 0) && ((index + 1) < argc))
            {
                OutOptions.ModelPath = argv[++index];
                continue;
            }
            if ((std::strcmp(argument, "--supplement") == 0) && ((index + 1) < argc))
            {
                OutOptions.SupplementPath = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--no-supplement") == 0)
            {
                OutOptions.NoSupplement = true;
                continue;
            }
            if ((std::strcmp(argument, "--fixed-dt") == 0) && ((index + 1) < argc))
            {
                OutOptions.FixedDeltaSeconds = static_cast<float>(std::atof(argv[++index]));
                if (!(OutOptions.FixedDeltaSeconds > 0.0F))
                {
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--frames") == 0) && ((index + 1) < argc))
            {
                OutOptions.FrameLimit = std::max(0, std::atoi(argv[++index]));
                continue;
            }
            if ((std::strcmp(argument, "--screenshot") == 0) && ((index + 1) < argc))
            {
                OutOptions.ScreenshotPath = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--headless") == 0)
            {
                OutOptions.Headless = true;
                continue;
            }
            if (std::strcmp(argument, "--hidden") == 0)
            {
                OutOptions.Hidden = true;
                continue;
            }
            if (std::strcmp(argument, "--monkey") == 0)
            {
                OutOptions.Monkey = true;
                continue;
            }
            if (std::strcmp(argument, "--steady") == 0)
            {
                OutOptions.Steady = true;
                continue;
            }
            if (std::strcmp(argument, "--stop-probe") == 0)
            {
                OutOptions.StopProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--start-probe") == 0)
            {
                OutOptions.StartProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--transition-probe") == 0)
            {
                OutOptions.TransitionProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--crossfade") == 0)
            {
                OutOptions.CrossfadeTransition = true;
                continue;
            }
            if (std::strcmp(argument, "--camera-steer") == 0)
            {
                // 历史选项：持续转向从 2026-11 起是默认行为。保留解析以免旧脚本报错。
                continue;
            }
            if (std::strcmp(argument, "--camera-freeze") == 0)
            {
                OutOptions.CameraFreeze = true;
                continue;
            }
            if (std::strcmp(argument, "--camera-spin-probe") == 0)
            {
                OutOptions.CameraSpinProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--camera-follow-probe") == 0)
            {
                OutOptions.CameraFollowProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--fore-aft-probe") == 0)
            {
                OutOptions.ForeAftProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--continuous-probe") == 0)
            {
                OutOptions.ContinuousProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--native-8-probe") == 0)
            {
                OutOptions.Native8Probe = true;
                continue;
            }
            if (std::strcmp(argument, "--opposite-probe") == 0)
            {
                OutOptions.OppositeProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--keyboard-8way-probe") == 0)
            {
                OutOptions.Keyboard8WayProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--no-continuous") == 0)
            {
                OutOptions.Continuous = false;
                continue;
            }
            if (std::strcmp(argument, "--cost-probe") == 0)
            {
                OutOptions.CostProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--auto-walk") == 0)
            {
                OutOptions.AutoWalk = true;
                continue;
            }
            if (std::strcmp(argument, "--auto-move-turn") == 0)
            {
                OutOptions.AutoMoveTurn = true;
                continue;
            }
            if (std::strcmp(argument, "--spin") == 0)
            {
                OutOptions.Spin = true;
                continue;
            }
            if (std::strcmp(argument, "--turn-probe") == 0)
            {
                OutOptions.TurnProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--turn-move-probe") == 0)
            {
                OutOptions.MovingTurnProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--reverse-probe") == 0)
            {
                OutOptions.ReverseProbe = true;
                continue;
            }
            if ((std::strcmp(argument, "--replay") == 0) && ((index + 1) < argc))
            {
                OutOptions.ReplayPath = argv[++index];
                continue;
            }
            if (std::strcmp(argument, "--record-selftest") == 0)
            {
                OutOptions.RecordSelfTest = true;
                continue;
            }

            if (std::strcmp(argument, "--pivot-lock") == 0)
            {
                OutOptions.PivotLock = true;
                continue;
            }
            if (std::strcmp(argument, "--no-pivot-lock") == 0)
            {
                OutOptions.PivotLock = false;
                continue;
            }
            if (std::strcmp(argument, "--auto-spin") == 0)
            {
                OutOptions.AutoSpin = true;
                continue;
            }
            if (std::strcmp(argument, "--auto-turn") == 0)
            {
                OutOptions.AutoTurn = true;
                continue;
            }
            if (std::strcmp(argument, "--rm") == 0)
            {
                OutOptions.RootMotionAssets = true;
                continue;
            }
            if (std::strcmp(argument, "--no-rm-turn") == 0)
            {
                OutOptions.NoRootMotionTurns = true;
                continue;
            }
            if ((std::strcmp(argument, "--scene") == 0) && ((index + 1) < argc))
            {
                const char* scene{argv[++index]};
                if (std::strcmp(scene, "flat") == 0)
                {
                    OutOptions.Scene = LabScene::Flat;
                }
                else if (std::strcmp(scene, "full") == 0)
                {
                    OutOptions.Scene = LabScene::Full;
                }
                else if (std::strcmp(scene, "course") == 0)
                {
                    OutOptions.Scene = LabScene::Course;
                }
                else
                {
                    std::fprintf(stderr, "unknown scene: %s\n", scene);
                    return false;
                }
                OutOptions.SceneSpecified = true;
                continue;
            }
            if (std::strcmp(argument, "--prediction-probe") == 0)
            {
                OutOptions.PredictionProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--terrain-probe") == 0)
            {
                OutOptions.TerrainProbe = true;
                continue;
            }
            if (std::strcmp(argument, "--diagonal") == 0)
            {
                OutOptions.DiagonalClips = true;
                continue;
            }
            if (std::strcmp(argument, "--no-diagonal") == 0)
            {
                OutOptions.DiagonalClips = false;
                continue;
            }
            if (std::strcmp(argument, "--mm") == 0)
            {
                OutOptions.MotionMatching = true;
                continue;
            }
            if (std::strcmp(argument, "--no-mm") == 0)
            {
                OutOptions.MotionMatching = false;
                continue;
            }
            if (std::strcmp(argument, "--no-foot-grounding") == 0)
            {
                OutOptions.FootGrounding = false;
                continue;
            }
            if (std::strcmp(argument, "--foot-debug") == 0)
            {
                OutOptions.DrawFootGrounding = true;
                continue;
            }
            if (std::strcmp(argument, "--fixed-control-yaw") == 0)
            {
                if ((index + 1) >= argc)
                {
                    std::fprintf(stderr, "--fixed-control-yaw requires a value\n");
                    return false;
                }
                char* end{nullptr};
                const float value{std::strtof(argv[++index], &end)};
                if ((end == argv[index]) || !std::isfinite(value))
                {
                    std::fprintf(stderr, "invalid --fixed-control-yaw\n");
                    return false;
                }
                OutOptions.FixedControlYaw = value;
                OutOptions.FixedControlYawSet = true;
                continue;
            }
            if (std::strcmp(argument, "--no-trajectory") == 0)
            {
                OutOptions.DrawTrajectory = false;
                continue;
            }
            if ((std::strcmp(argument, "--seed") == 0) && ((index + 1) < argc))
            {
                OutOptions.Seed = static_cast<std::uint32_t>(std::max(1, std::atoi(argv[++index])));
                continue;
            }
            if ((std::strcmp(argument, "--move-turn-rate") == 0) && ((index + 1) < argc))
            {
                OutOptions.MoveTurnRate = static_cast<float>(std::atof(argv[++index]));
                if (!(OutOptions.MoveTurnRate > 0.0F))
                {
                    std::fprintf(stderr, "--move-turn-rate must be positive\n");
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--fast-turn-rate") == 0) && ((index + 1) < argc))
            {
                OutOptions.FastTurnRate = static_cast<float>(std::atof(argv[++index]));
                if (!(OutOptions.FastTurnRate > 0.0F))
                {
                    std::fprintf(stderr, "--fast-turn-rate must be positive\n");
                    return false;
                }
                continue;
            }
            if ((std::strcmp(argument, "--spawn") == 0) && ((index + 1) < argc))
            {
                const char* value{argv[++index]};
                float spawnX{0.0F};
                float spawnZ{0.0F};
                if (std::sscanf(value, "%f,%f", &spawnX, &spawnZ) != 2)
                {
                    std::fprintf(stderr, "invalid --spawn (expected x,z): %s\n", value);
                    return false;
                }
                OutOptions.Spawn = Math::Vec3{spawnX, 0.0F, spawnZ};
                continue;
            }
            if ((std::strcmp(argument, "--cam-yaw") == 0) && ((index + 1) < argc))
            {
                OutOptions.CameraYaw = static_cast<float>(std::atof(argv[++index]));
                continue;
            }
            if ((std::strcmp(argument, "--cam-pitch") == 0) && ((index + 1) < argc))
            {
                OutOptions.CameraPitch = static_cast<float>(std::atof(argv[++index]));
                continue;
            }
            if ((std::strcmp(argument, "--cam-distance") == 0) && ((index + 1) < argc))
            {
                OutOptions.CameraDistance = static_cast<float>(std::atof(argv[++index]));
                continue;
            }
            std::fprintf(stderr, "unknown argument: %s\n", argument);
            return false;
        }
        return true;
    }

    [[nodiscard]] std::string DefaultSecondaryModelPath(bool InRootMotion)
    {
        const char* fileName{InRootMotion ? "UAL2_RM.glb" : "UAL2.glb"};
#ifdef CBL_DEMO_ASSET_DIR
        return std::string{CBL_DEMO_ASSET_DIR} + "/UniversalAnimationLibrary2/" + fileName;
#else
        return std::string{"Demo/Assets/UniversalAnimationLibrary2/"} + fileName;
#endif
    }

    [[nodiscard]] bool FileExists(const char* InPath) noexcept
    {
        if (InPath == nullptr)
        {
            return false;
        }
        std::FILE* stream{std::fopen(InPath, "rb")};
        if (stream == nullptr)
        {
            return false;
        }
        (void)std::fclose(stream);
        return true;
    }

    /**
     * @brief 从数据库解析 8 个方向 Walk 循环，配置运行时连续方向混合。
     *
     * 方向约定：0=前，+45°=左前，+90°=左，+180°=后，-90°=右；与 UAL 的
     * Walk_Fwd/Fwd_L/.../Fwd_R 命名一致。缺失任一片段时关闭混合并打印。
     */

    [[nodiscard]] std::string ResolveModelPath(const Options& InOptions) noexcept
    {
        if (!InOptions.ModelPath.empty())
        {
            return InOptions.ModelPath;
        }
        const char* fileName{InOptions.RootMotionAssets ? "UAL1_RM.glb" : "UAL1.glb"};
#ifdef CBL_DEMO_ASSET_DIR
        return std::string{CBL_DEMO_ASSET_DIR} + "/UniversalAnimationLibrary/" + fileName;
#else
        return std::string{"Demo/Assets/UniversalAnimationLibrary/"} + fileName;
#endif
    }

    [[nodiscard]] std::string ResolveRootMotionTurnPath(const char* InDirectory, const char* InFileName) noexcept
    {
#ifdef CBL_DEMO_ASSET_DIR
        return std::string{CBL_DEMO_ASSET_DIR} + "/" + InDirectory + "/" + InFileName;
#else
        return std::string{"Demo/Assets/"} + InDirectory + "/" + InFileName;
#endif
    }

    /**
     * @brief 直接读取 UAL1，并把 UAL2 的 Walk/Turn 片段合并到同一骨架；不生成新资产。
     */
    [[nodiscard]] bool LoadLab(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        InOutApp.RootMotionDriven = InOptions.RootMotionAssets;
        InOutApp.PivotLockEnabled = InOptions.PivotLock;
        InOutApp.SceneKind = InOptions.Scene;
        InOutApp.MoveTurnRate = InOptions.MoveTurnRate;
        InOutApp.FastTurnRate = InOptions.FastTurnRate;
        const std::string modelPath{ResolveModelPath(InOptions)};
        InOutApp.ModelPath = modelPath;
        if (!Asset::LoadGltf(modelPath.c_str(), InOutApp.Asset))
        {
            std::fprintf(stderr, "asset load failed: %s\n", modelPath.c_str());
            return false;
        }

        if (!InOptions.NoSupplement)
        {
            const std::string secondaryPath{InOptions.SupplementPath.empty()
                                                ? DefaultSecondaryModelPath(InOptions.RootMotionAssets)
                                                : InOptions.SupplementPath};
            if (FileExists(secondaryPath.c_str()))
            {
                if (!Asset::LoadAnimationSupplement(secondaryPath.c_str(), InOutApp.Asset))
                {
                    std::fprintf(stderr, "animation supplement load failed: %s\n", secondaryPath.c_str());
                }
                else
                {
                    InOutApp.SupplementPath = secondaryPath;
                }
            }
            else
            {
                std::fprintf(stderr, "animation supplement missing: %s\n", secondaryPath.c_str());
            }
        }

        InOutApp.Animations = BuildAnimationSet(InOutApp.Asset);
        if ((InOutApp.Animations.Idle < 0) ||
            (static_cast<std::size_t>(InOutApp.Animations.Idle) >= InOutApp.Asset.Animations.size()))
        {
            std::fprintf(stderr, "asset has no Idle_Loop or Idle animation: %s\n", modelPath.c_str());
            return false;
        }

        InOutApp.Player.Initialize(InOutApp.Asset);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        InOutApp.Player.Evaluate(InOutApp.JointMatrices);
        switch (InOptions.Scene)
        {
            case LabScene::Full:
                InOutApp.Scene.Build();
                break;
            case LabScene::Course:
                InOutApp.Scene.BuildCourse();
                break;
            case LabScene::Flat:
            default:
                InOutApp.Scene.BuildFlat();
                break;
        }

        std::string motionError{};
        if (!HostAnim::BuildMotionAssets(InOutApp.Player, InOutApp.Asset, InOutApp.MotionAssets, motionError))
        {
            std::fprintf(stderr, "motion asset build failed: %s\n", motionError.c_str());
        }
        else
        {
            const Anim::Skeleton& skeleton{InOutApp.MotionAssets.Skeleton};
            const std::int32_t neck{FindJointAny(skeleton, {"neck_01", "neck"})};
            const std::int32_t head{FindJointAny(skeleton, {"Head", "head", "head_01"})};
            InOutApp.UpperBodyJoints = {skeleton.FindJoint("spine_01"),
                                        skeleton.FindJoint("spine_02"),
                                        skeleton.FindJoint("spine_03"),
                                        neck,
                                        head};
            ResetPivot(InOutApp);
            if (!InOptions.NoRootMotionTurns)
            {
                constexpr const char* RootMotionAssets[2][2]{{"UniversalAnimationLibrary", "UAL1_RM.glb"},
                                                             {"UniversalAnimationLibrary2", "UAL2_RM.glb"}};
                for (const auto& rootMotion : RootMotionAssets)
                {
                    const std::string rootMotionPath{ResolveRootMotionTurnPath(rootMotion[0], rootMotion[1])};
                    if (!FileExists(rootMotionPath.c_str()))
                    {
                        continue;
                    }
                    Asset::GltfAsset rootMotionAsset{};
                    if (!Asset::LoadGltf(rootMotionPath.c_str(), rootMotionAsset))
                    {
                        continue;
                    }
                    std::string appendError{};
                    if (HostAnim::AppendRootMotionTurnClips(
                            InOutApp.MotionAssets, InOutApp.Asset, rootMotionAsset, appendError))
                    {
                        std::printf("RM turn clips: merged %s\n", rootMotionPath.c_str());
                    }
                    else
                    {
                        std::fprintf(stderr, "RM turn clips unavailable: %s\n", appendError.c_str());
                    }
                }
            }
            Anim::MotionDatabase database{};
            const Anim::DatabaseBuildResult build{HostAnim::BuildMotionDatabase(InOutApp.MotionAssets, database)};
            for (const std::string& warning : build.Warnings)
            {
                std::printf("motion matching warning: %s\n", warning.c_str());
            }
            if (!build.Success)
            {
                std::fprintf(stderr, "motion database build failed: %s\n", build.Error.c_str());
            }
            else if (!InOutApp.MotionRuntime.Initialize(
                         std::move(database), MakeMotionConfig(InOptions.DiagonalClips, InOptions.RootMotionAssets)))
            {
                std::fprintf(stderr, "motion runtime initialization failed\n");
            }
            else
            {
                InOutApp.MotionMatchingReady = true;
                std::printf("motion matching ready: %u frames / %zu clips\n",
                            InOutApp.MotionRuntime.GetDatabase().FrameCount(),
                            InOutApp.MotionRuntime.GetDatabase().Clips.size());
            }
        }
        return true;
    }

    /**
     * @brief 猴子测试：模拟用户输入，覆盖 Idle、八向 Walk 与四种转向，并校验片段真正切换。
     */
    [[nodiscard]] bool RunMonkey(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        constexpr std::uint32_t BlockTicks{24U};
        constexpr std::uint32_t WalkBlockCount{72U};
        constexpr std::uint32_t TurnStopTicks{150U};
        constexpr std::uint32_t TurnResumeTicks{90U};
        constexpr float Pi{3.141592653589793F};
        constexpr std::array<float, 4> TurnAngles{Pi * 0.5F, -Pi * 0.5F, Pi, -Pi};
        constexpr const char* WalkNames[4]{"Walk_Fwd_Loop", "Walk_L_Loop", "Walk_Bwd_Loop", "Walk_R_Loop"};

        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};

        bool seenIdle{false};
        std::array<bool, 4> seenWalk{};
        LabMotionMetrics metrics{};
        bool seenTurn90Left{false};
        bool seenTurn90Right{false};
        bool seenTurn180Left{false};
        bool seenTurn180Right{false};

        const auto recordClip = [&]()
        {
            std::string name{};
            if (InOptions.MotionMatching && InOutApp.MotionMatchingReady &&
                (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size()))
            {
                name = InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip].Name;
            }
            else
            {
                const int32_t clip{InOutApp.Player.GetClipIndex()};
                if ((clip >= 0) && (static_cast<std::size_t>(clip) < InOutApp.Asset.Animations.size()))
                {
                    name = InOutApp.Asset.Animations[static_cast<std::size_t>(clip)].Name;
                }
            }
            if (name == "Idle_Loop")
            {
                seenIdle = true;
            }
            for (std::size_t index{0U}; index < seenWalk.size(); ++index)
            {
                if (name == WalkNames[index])
                {
                    seenWalk[index] = true;
                }
            }
            seenTurn90Left = seenTurn90Left || (name == "Turn90_L");
            seenTurn90Right = seenTurn90Right || (name == "Turn90_R");
            seenTurn180Left = seenTurn180Left || (name == "Turn180_L");
            seenTurn180Right = seenTurn180Right || (name == "Turn180_R");
        };

        const auto sampleMotion = [&]() { metrics.Sample(InOutApp, 1.0F / 60.0F); };

        recordClip();
        std::array<int, 9> actions{0, 1, 2, 3, 4, 5, 6, 7, 8};
        std::uint32_t random{InOptions.Seed};
        const auto nextRandom = [&random]()
        {
            random = (random * 1664525U) + 1013904223U;
            return random;
        };
        for (std::size_t index{actions.size()}; index > 1U; --index)
        {
            const std::size_t other{nextRandom() % index};
            std::swap(actions[index - 1U], actions[other]);
        }

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        for (std::uint32_t frame{0U}; frame < (WalkBlockCount * BlockTicks); ++frame)
        {
            if ((frame % BlockTicks) == 0U)
            {
                const int action{actions[(frame / BlockTicks) % actions.size()]};
                keys.fill(false);
                keys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                keys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                keys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                keys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
            }
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    camera,
                    keys.data(),
                    1.0F / 60.0F,
                    moveConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }
            recordClip();
            sampleMotion();
        }

        // 第二阶段：先松开 W 让速度降下来，再做四种相机朝向的 standing turn；
        // 最后恢复 W，验证转身后能回到 locomotion。移动中的 180° 不再硬塞
        // turn-in-place 片段，而是由 2.5 rad/s 限速朝向跟随 + 方向 Walk 处理。
        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;
        std::array<bool, SDL_SCANCODE_COUNT> stopKeys{};
        for (const float angle : TurnAngles)
        {
            // 每个 standing turn 从同一 yaw 起点测，避免上一次 180° 的 yaw
            // 让下一次的“最短角差”变成 0/360，覆盖不到对应方向的片段。
            InOutApp.Movement = LabMoveState{};
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            const float cameraYaw{-(angle + (Pi * 0.5F))};
            camera.SetOrbitAngles(cameraYaw, 0.0F);
            for (std::uint32_t frame{0U}; frame < (TurnStopTicks + TurnResumeTicks); ++frame)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        (frame < TurnStopTicks) ? stopKeys.data() : walkKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
                recordClip();
                sampleMotion();
            }
        }

        const Math::Vec3 movedPosition{InOutApp.Movement.Position};
        bool turnClassOk{true};
        if (!InOptions.MotionMatching)
        {
            struct TurnCase
            {
                float DeltaDegrees;
                bool ExpectTurn;
                int32_t ExpectedClip;
                const char* Label;
            };
            const std::array<TurnCase, 18> cases{{
                {30.0F, false, -1, "30->smooth"},
                {60.0F, true, InOutApp.Animations.Turn90Left, "60->Turn90_L"},
                {90.0F, true, InOutApp.Animations.Turn90Left, "90->Turn90_L"},
                {99.0F, true, InOutApp.Animations.Turn90Left, "99->Turn90_L"},
                {101.0F, true, InOutApp.Animations.Turn180Left, "101->Turn180_L"},
                {120.0F, true, InOutApp.Animations.Turn180Left, "120->Turn180_L"},
                {140.0F, true, InOutApp.Animations.Turn180Left, "140->Turn180_L"},
                {160.0F, true, InOutApp.Animations.Turn180Left, "160->Turn180_L"},
                {175.0F, true, InOutApp.Animations.Turn180Left, "175->Turn180_L"},
                {-30.0F, false, -1, "-30->smooth"},
                {-60.0F, true, InOutApp.Animations.Turn90Right, "-60->Turn90_R"},
                {-90.0F, true, InOutApp.Animations.Turn90Right, "-90->Turn90_R"},
                {-99.0F, true, InOutApp.Animations.Turn90Right, "-99->Turn90_R"},
                {-101.0F, true, InOutApp.Animations.Turn180Right, "-101->Turn180_R"},
                {-120.0F, true, InOutApp.Animations.Turn180Right, "-120->Turn180_R"},
                {-140.0F, true, InOutApp.Animations.Turn180Right, "-140->Turn180_R"},
                {-160.0F, true, InOutApp.Animations.Turn180Right, "-160->Turn180_R"},
                {-175.0F, true, InOutApp.Animations.Turn180Right, "-175->Turn180_R"},
            }};
            std::array<bool, SDL_SCANCODE_COUNT> noKeys{};
            for (const TurnCase& test : cases)
            {
                InOutApp.Movement = LabMoveState{};
                InOutApp.Turn = LabTurnState{};
                ResetPivot(InOutApp);
                InOutApp.Player.SetClip(InOutApp.Animations.Idle);
                InOutApp.Player.SetTime(0.0F);
                const float radians{test.DeltaDegrees * (Pi / 180.0F)};
                camera.SetOrbitAngles(-radians - (Pi * 0.5F), 0.0F);
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        noKeys.data(),
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
                const bool startedTurn{InOutApp.Turn.Active};
                const bool clipOk{test.ExpectTurn ? (InOutApp.Player.GetClipIndex() == test.ExpectedClip)
                                                  : (InOutApp.Player.GetClipIndex() == InOutApp.Animations.Idle)};
                if ((startedTurn != test.ExpectTurn) || !clipOk)
                {
                    std::printf("MONKEY_TURN_CLASS_FAIL %s active=%u actual=%s\n",
                                test.Label,
                                startedTurn ? 1U : 0U,
                                CurrentClipName(InOutApp));
                    turnClassOk = false;
                }
            }
            std::printf("MONKEY_TURN_CLASS ok=%u\n", turnClassOk ? 1U : 0U);
        }
        else
        {
            std::printf("MONKEY_TURN_CLASS skipped (motion matching)\n");
        }

        bool oneShotOk{true};
        if (InOutApp.MotionMatchingReady)
        {
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            for (const Anim::ClipInfo& clip : database.Clips)
            {
                if (clip.Looping || (clip.FrameCount < 2U) || Anim::HasTag(clip.Tags, Anim::ClipTag::TurnLeft) ||
                    Anim::HasTag(clip.Tags, Anim::ClipTag::TurnRight))
                {
                    // Turn180 的非 RM 版本首末姿态本来就接近（朝向由控制器补），
                    // 不能用“首末不同”判断采样是否正确。
                    continue;
                }
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                Anim::Pose last{};
                last.Local = database.Frames[clip.FirstFrame + clip.FrameCount - 1U].Local;
                last.ComputeGlobals(database.SkeletonData);
                float difference{0.0F};
                for (std::size_t joint{0U}; joint < first.Global.size(); ++joint)
                {
                    difference = std::max(
                        difference, Anim::Length(first.Global[joint].Translation - last.Global[joint].Translation));
                }
                if (difference < 0.005F)
                {
                    std::printf(
                        "MONKEY_ONESHOT_BAD clip=%s delta=%.4f\n", clip.Name.c_str(), static_cast<double>(difference));
                    oneShotOk = false;
                }
            }
        }

        bool ok{seenIdle && oneShotOk};
        for (std::size_t index{0U}; index < seenWalk.size(); ++index)
        {
            if (!seenWalk[index])
            {
                std::printf("MONKEY_MISSING walk=%s\n", WalkNames[index]);
                ok = false;
            }
        }
        if (!seenTurn90Left)
        {
            std::printf("MONKEY_MISSING turn=Turn90_L\n");
            ok = false;
        }
        if (!seenTurn90Right)
        {
            std::printf("MONKEY_MISSING turn=Turn90_R\n");
            ok = false;
        }
        if (!seenTurn180Left)
        {
            std::printf("MONKEY_MISSING turn=Turn180_L\n");
            ok = false;
        }
        if (!seenTurn180Right)
        {
            std::printf("MONKEY_MISSING turn=Turn180_R\n");
            ok = false;
        }
        ok = ok && turnClassOk;
        if (InOptions.MotionMatching &&
            (!InOutApp.MotionMatchingReady || (InOutApp.MotionReport.EvaluatedFrames == 0U)))
        {
            std::printf("MONKEY_MISSING mm ready=%u evaluated=%u\n",
                        InOutApp.MotionMatchingReady ? 1U : 0U,
                        InOutApp.MotionReport.EvaluatedFrames);
            ok = false;
        }
        if (glm::dot(movedPosition, movedPosition) < 0.25F)
        {
            std::printf("MONKEY_MISSING movement pos=(%.2f,%.2f,%.2f)\n",
                        static_cast<double>(movedPosition.x),
                        static_cast<double>(movedPosition.y),
                        static_cast<double>(movedPosition.z));
            ok = false;
        }
        if (InOptions.MotionMatching && InOutApp.MotionMatchingReady)
        {
            if (metrics.MaxJointStepMeters >= 0.13F)
            {
                std::printf("MONKEY_SMOOTH_FAIL jointStep=%.4f\n", static_cast<double>(metrics.MaxJointStepMeters));
                ok = false;
            }
            if (metrics.PlantedFootSamples == 0U)
            {
                std::printf("MONKEY_SMOOTH_FAIL plantedFootSamples=0\n");
                ok = false;
            }
            else if (metrics.AveragePlantedFootSpeed() >= 1.00F)
            {
                std::printf("MONKEY_SMOOTH_FAIL plantedFootAvg=%.4f\n",
                            static_cast<double>(metrics.AveragePlantedFootSpeed()));
                ok = false;
            }
            if (metrics.TurnWhileMovingTicks > 0U)
            {
                std::printf("MONKEY_TURN_MOVING ticks=%u\n", metrics.TurnWhileMovingTicks);
                ok = false;
            }
        }

        const double averageSearchMicros{(metrics.SearchSamples > 0U)
                                             ? (metrics.TotalSearchMicros / static_cast<double>(metrics.SearchSamples))
                                             : 0.0};
        std::printf("MONKEY_STATS seed=%u mode=%s idle=%u walk=%u/4 turns=%u%u%u%u turnClass=%u "
                    "mmClips=%u mmFrames=%u mmStarts=%u mmTrans=%u searchUsAvg=%.1f searchUsMax=%.1f "
                    "jointStep=%.4f@%u j%u c%s f%u t%.2f tr%u plantedFootSpeed=%.3f(%u foot=%u phase=%u h=%.3f "
                    "local=%.3f body=%.3f authored=%.3f db=%.3f age=%u avg=%.3f) turnMoving=%u "
                    "pos=(%.2f,%.2f,%.2f)\n",
                    static_cast<unsigned>(InOptions.Seed),
                    InOptions.MotionMatching ? "mm" : "sm",
                    seenIdle ? 1U : 0U,
                    static_cast<unsigned>(std::count(seenWalk.begin(), seenWalk.end(), true)),
                    seenTurn90Left ? 1U : 0U,
                    seenTurn90Right ? 1U : 0U,
                    seenTurn180Left ? 1U : 0U,
                    seenTurn180Right ? 1U : 0U,
                    turnClassOk ? 1U : 0U,
                    metrics.ClipChanges,
                    metrics.FrameChanges,
                    metrics.TransitionStarts,
                    metrics.TransitionTicks,
                    averageSearchMicros,
                    static_cast<double>(metrics.MaxSearchMicros),
                    static_cast<double>(metrics.MaxJointStepMeters),
                    metrics.MaxJointStepTick,
                    metrics.MaxJointStepJoint,
                    (metrics.MaxJointStepClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                        ? InOutApp.MotionRuntime.GetDatabase().Clips[metrics.MaxJointStepClip].Name.c_str()
                        : "?",
                    metrics.MaxJointStepFrame,
                    static_cast<double>(metrics.MaxJointStepTime),
                    metrics.MaxJointStepTransition ? 1U : 0U,
                    static_cast<double>(metrics.MaxPlantedFootSpeedMps),
                    metrics.PlantedFootSamples,
                    metrics.MaxPlantedFootIndex,
                    metrics.MaxPlantedFootPhase,
                    static_cast<double>(metrics.MaxPlantedFootHeight),
                    static_cast<double>(metrics.MaxPlantedFootLocalSpeed),
                    static_cast<double>(metrics.MaxPlantedFootBodySpeed),
                    static_cast<double>(metrics.MaxPlantedFootAuthoredSpeed),
                    static_cast<double>(metrics.MaxPlantedFootDbSpeed),
                    metrics.MaxPlantedFootSupportTicks,
                    static_cast<double>(metrics.AveragePlantedFootSpeed()),
                    metrics.TurnWhileMovingTicks,
                    static_cast<double>(movedPosition.x),
                    static_cast<double>(movedPosition.y),
                    static_cast<double>(movedPosition.z));
        std::printf("%s seed=%u\n", ok ? "MONKEY_OK" : "MONKEY_FAIL", static_cast<unsigned>(InOptions.Seed));
        return ok;
    }

    /** @brief 诊断：用纯左移查询打印 Walk 片段代价，确认方向特征是否对齐。 */
    [[nodiscard]] bool RunCostProbe(LabApp& InOutApp) noexcept
    {
        if (!InOutApp.MotionMatchingReady || (InOutApp.MotionRuntime.GetDatabase().Frames.size() <= 29U))
        {
            std::printf("COST_PROBE no database\n");
            return false;
        }
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        Anim::MotionSearch search{};
        Anim::Pose pose{};
        pose.Local = database.Frames[9U + 20U].Local;
        pose.ComputeGlobals(database.SkeletonData);
        Anim::PoseHistory history{};
        history.Initialize(8U, database.SkeletonData.Joints.size());
        history.Push(pose);
        Anim::MotionQuery query{};
        query.DeltaSeconds = 1.0F / 60.0F;
        query.Grounded = 1U;
        query.Velocity = Anim::Vec3{1.2F, 0.0F, 0.0F};
        for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
        {
            const float time{0.2F * static_cast<float>(sample + 1U)};
            query.Trajectory[sample].Time = time;
            query.Trajectory[sample].Position = Anim::Vec2{1.2F * time, 0.0F};
            query.Trajectory[sample].Direction = Anim::Vec2{0.0F, 1.0F};
        }
        const Anim::QueryFeatures features{
            search.ExtractQueryFeatures(database, query, pose, history, query.DeltaSeconds)};
        Anim::SearchConfig config{};
        config.Mode = Anim::SearchMode::BruteForce;
        std::printf("COST_QUERY traj=(%.2f,%.2f) (%.2f,%.2f) (%.2f,%.2f) valid=%u\n",
                    static_cast<double>(features.Values[0]),
                    static_cast<double>(features.Values[1]),
                    static_cast<double>(features.Values[2]),
                    static_cast<double>(features.Values[3]),
                    static_cast<double>(features.Values[4]),
                    static_cast<double>(features.Values[5]),
                    features.Valid ? 1U : 0U);
        for (std::size_t index{0U}; index < database.Clips.size(); ++index)
        {
            const Anim::ClipInfo& clip{database.Clips[index]};
            if (clip.Name.find("Walk_") == std::string::npos)
            {
                continue;
            }
            const std::uint32_t frameIndex{clip.FirstFrame + std::min<std::uint32_t>(20U, clip.FrameCount - 1U)};
            const Anim::MotionFrame& frame{database.Frames[frameIndex]};
            std::printf("COST %s cost=%.4f traj=(%.2f,%.2f)(%.2f,%.2f)(%.2f,%.2f) dir=(%.2f,%.2f)\n",
                        clip.Name.c_str(),
                        static_cast<double>(search.ComputeCost(database, query, features, frameIndex, config)),
                        static_cast<double>(frame.Features[0]),
                        static_cast<double>(frame.Features[1]),
                        static_cast<double>(frame.Features[2]),
                        static_cast<double>(frame.Features[3]),
                        static_cast<double>(frame.Features[4]),
                        static_cast<double>(frame.Features[5]),
                        static_cast<double>(frame.Features[6]),
                        static_cast<double>(frame.Features[7]));
        }
        for (const Anim::ClipInfo& clip : database.Clips)
        {
            if (clip.Name.find("Walk_") != std::string::npos)
            {
                float maxLateral{0.0F};
                float yawSum{0.0F};
                std::uint32_t maxFrame{0U};
                for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                {
                    const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                    Anim::Pose sample{};
                    sample.Local = frame.Local;
                    sample.ComputeGlobals(database.SkeletonData);
                    const Anim::Vec3 frameForward{Anim::Rotate(
                        sample.JointRotation(database.SkeletonData.SimulatedBone), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    yawSum += Anim::YawFromDirection(frameForward);
                    for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                    {
                        const Anim::Vec3 hip{sample.JointPosition(foot.Hip)};
                        const Anim::Vec3 knee{sample.JointPosition(foot.Knee)};
                        const Anim::Vec3 ankle{sample.JointPosition(foot.Ankle)};
                        const Anim::Vec3 axis{ankle - hip};
                        const float axisSquared{Anim::LengthSquared(axis)};
                        const float t{(axisSquared > 1.0e-8F)
                                          ? Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)
                                          : 0.0F};
                        const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                        const float lateral{std::fabs(knee.X - lineX)};
                        if (lateral > maxLateral)
                        {
                            maxLateral = lateral;
                            maxFrame = frameIndex;
                        }
                    }
                }
                const Anim::MotionFrame& maxFrameData{database.Frames[clip.FirstFrame + maxFrame]};
                Anim::Pose maxPose{};
                maxPose.Local = maxFrameData.Local;
                maxPose.ComputeGlobals(database.SkeletonData);
                const Anim::Vec3 bodyForward{Anim::Rotate(maxPose.JointRotation(database.SkeletonData.SimulatedBone),
                                                          Anim::Vec3{0.0F, 0.0F, 1.0F})};
                std::printf("WALKLEG %s lateral=%.4f frame=%u bodyYaw=%.1f avgYaw=%.1f\n",
                            clip.Name.c_str(),
                            static_cast<double>(maxLateral),
                            maxFrame,
                            static_cast<double>(Anim::YawFromDirection(bodyForward) * 57.2957795F),
                            static_cast<double>((yawSum / static_cast<float>(clip.FrameCount)) * 57.2957795F));
                continue;
            }
            if ((clip.Name.find("Turn90") == std::string::npos) && (clip.Name.find("Turn180") == std::string::npos))
            {
                continue;
            }
            float maxLateral{0.0F};
            float maxRatio{0.0F};
            for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
            {
                const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                Anim::Pose sample{};
                sample.Local = frame.Local;
                sample.ComputeGlobals(database.SkeletonData);
                for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                {
                    const Anim::Vec3 hip{sample.JointPosition(foot.Hip)};
                    const Anim::Vec3 knee{sample.JointPosition(foot.Knee)};
                    const Anim::Vec3 ankle{sample.JointPosition(foot.Ankle)};
                    const Anim::Vec3 axis{ankle - hip};
                    const float axisSquared{Anim::LengthSquared(axis)};
                    const float t{(axisSquared > 1.0e-8F)
                                      ? Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)
                                      : 0.0F};
                    const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                    maxLateral = std::max(maxLateral, std::fabs(knee.X - lineX));
                    const float l1{Anim::Length(knee - hip)};
                    const float l2{Anim::Length(ankle - knee)};
                    if (l1 + l2 > 1.0e-5F)
                    {
                        maxRatio = std::max(maxRatio, Anim::Length(axis) / (l1 + l2));
                    }
                }
            }
            float totalYaw{0.0F};
            float totalDistance{0.0F};
            for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
            {
                const Anim::MotionFrame& frame{database.Frames[clip.FirstFrame + frameIndex]};
                totalYaw += frame.RootYawDelta;
                totalDistance += Anim::Length(frame.RootDelta);
            }
            float bodyYawStart{0.0F};
            float bodyYawEnd{0.0F};
            float rootYawStart{0.0F};
            float rootYawEnd{0.0F};
            float pelvisYawStart{0.0F};
            float pelvisYawEnd{0.0F};
            if (clip.FrameCount > 0U)
            {
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                Anim::Pose last{};
                last.Local = database.Frames[clip.FirstFrame + clip.FrameCount - 1U].Local;
                last.ComputeGlobals(database.SkeletonData);
                const Anim::Vec3 firstForward{Anim::Rotate(first.JointRotation(database.SkeletonData.SimulatedBone),
                                                           Anim::Vec3{0.0F, 0.0F, 1.0F})};
                const Anim::Vec3 lastForward{Anim::Rotate(last.JointRotation(database.SkeletonData.SimulatedBone),
                                                          Anim::Vec3{0.0F, 0.0F, 1.0F})};
                bodyYawStart = Anim::YawFromDirection(firstForward) * 57.2957795F;
                bodyYawEnd = Anim::YawFromDirection(lastForward) * 57.2957795F;
                const std::int32_t rootJoint{database.SkeletonData.RootJoint};
                if (rootJoint >= 0)
                {
                    const Anim::Vec3 firstRoot{
                        Anim::Rotate(first.JointRotation(rootJoint), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 lastRoot{
                        Anim::Rotate(last.JointRotation(rootJoint), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    rootYawStart = Anim::YawFromDirection(firstRoot) * 57.2957795F;
                    rootYawEnd = Anim::YawFromDirection(lastRoot) * 57.2957795F;
                }
                const std::int32_t hip{database.SkeletonData.HipJoint};
                if (hip >= 0)
                {
                    const Anim::Vec3 firstHip{Anim::Rotate(first.JointRotation(hip), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 lastHip{Anim::Rotate(last.JointRotation(hip), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    pelvisYawStart = Anim::YawFromDirection(firstHip) * 57.2957795F;
                    pelvisYawEnd = Anim::YawFromDirection(lastHip) * 57.2957795F;
                }
            }
            std::printf("TURNROOT %s policy=%u frames=%u totalYaw=%.1f totalDistance=%.3f "
                        "bodyYaw=%.1f->%.1f rootYaw=%.1f->%.1f pelvisYaw=%.1f->%.1f duration=%.2f\n",
                        clip.Name.c_str(),
                        static_cast<unsigned>(clip.RootPolicy),
                        clip.FrameCount,
                        static_cast<double>(totalYaw * 57.2957795F),
                        static_cast<double>(totalDistance),
                        static_cast<double>(bodyYawStart),
                        static_cast<double>(bodyYawEnd),
                        static_cast<double>(rootYawStart),
                        static_cast<double>(rootYawEnd),
                        static_cast<double>(pelvisYawStart),
                        static_cast<double>(pelvisYawEnd),
                        static_cast<double>(clip.Duration));
            float footTravel{0.0F};
            if (clip.FrameCount > 0U)
            {
                Anim::Pose first{};
                first.Local = database.Frames[clip.FirstFrame].Local;
                first.ComputeGlobals(database.SkeletonData);
                for (const Anim::FootDefinition& foot : database.SkeletonData.Feet)
                {
                    const Anim::Vec3 start{first.JointPosition(foot.Ankle)};
                    float maxTravel{0.0F};
                    for (std::uint32_t frameIndex{0U}; frameIndex < clip.FrameCount; ++frameIndex)
                    {
                        Anim::Pose sample{};
                        sample.Local = database.Frames[clip.FirstFrame + frameIndex].Local;
                        sample.ComputeGlobals(database.SkeletonData);
                        maxTravel = std::max(maxTravel, Anim::Length(sample.JointPosition(foot.Ankle) - start));
                    }
                    footTravel = std::max(footTravel, maxTravel);
                }
            }
            std::printf("TURNLEG %s lateral=%.4f ratio=%.4f footTravel=%.3f\n",
                        clip.Name.c_str(),
                        static_cast<double>(maxLateral),
                        static_cast<double>(maxRatio),
                        static_cast<double>(footTravel));
        }
        return true;
    }

    /**
     * @brief 稳定行走 / 停步场景：固定 W 十秒再松开，量测过渡与脚锁，不混入连续换向。
     */
    [[nodiscard]] bool RunSteady(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        LabMotionMetrics metrics{};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        const auto step = [&](const bool* InKeys, std::uint32_t InTicks)
        {
            for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        InKeys,
                        1.0F / 60.0F,
                        moveConfig,
                        InOptions.MotionMatching);
                if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
                {
                    InOutApp.Player.Evaluate(InOutApp.JointMatrices);
                }
                metrics.Sample(InOutApp, 1.0F / 60.0F);
            }
        };

        std::array<bool, SDL_SCANCODE_COUNT> walkKeys{};
        walkKeys[SDL_SCANCODE_W] = true;
        step(walkKeys.data(), 60U);
        metrics.Reset();
        step(walkKeys.data(), 540U);
        const Math::Vec3 walkEnd{InOutApp.Movement.Position};
        std::array<bool, SDL_SCANCODE_COUNT> stopKeys{};
        step(stopKeys.data(), 180U);

        const float distance{glm::length(Math::Vec3{walkEnd.x, 0.0F, walkEnd.z})};
        // 最大伸展时 SolveTwoBoneIk 会夹紧（Toe-off 很常见），夹紧本身不是滑动；
        // 真正的滑动门禁是“种植脚世界位移速度”。夹紧计数只防回归到 500+ 的持续夹紧。
        const bool smooth{(metrics.MaxJointStepMeters < 0.12F) && (metrics.PlantedFootSamples > 0U) &&
                          (metrics.AveragePlantedFootSpeed() < 0.60F) && (metrics.ClampedFootTicks < 400U)};
        const bool ok{(distance > 1.0F) && (metrics.ClipChanges > 0U) && smooth};
        std::printf(
            "STEADY_STATS mode=%s distance=%.2f smooth=%u clips=%u frames=%u starts=%u trans=%u "
            "maxJointStep=%.4f plantedFoot=%.3f@%u c%s foot=%u phase=%u h=%.3f local=%.3f body=%.3f authored=%.3f "
            "db=%.3f age=%u avg=%.3f "
            "clamp=%u "
            "searchUsAvg=%.1f "
            "pos=(%.2f,%.2f,%.2f)\n",
            InOptions.MotionMatching ? "mm" : "sm",
            static_cast<double>(distance),
            smooth ? 1U : 0U,
            metrics.ClipChanges,
            metrics.FrameChanges,
            metrics.TransitionStarts,
            metrics.TransitionTicks,
            static_cast<double>(metrics.MaxJointStepMeters),
            static_cast<double>(metrics.MaxPlantedFootSpeedMps),
            metrics.MaxPlantedFootTick,
            (metrics.MaxPlantedFootClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                ? InOutApp.MotionRuntime.GetDatabase().Clips[metrics.MaxPlantedFootClip].Name.c_str()
                : "?",
            metrics.MaxPlantedFootIndex,
            metrics.MaxPlantedFootPhase,
            static_cast<double>(metrics.MaxPlantedFootHeight),
            static_cast<double>(metrics.MaxPlantedFootLocalSpeed),
            static_cast<double>(metrics.MaxPlantedFootBodySpeed),
            static_cast<double>(metrics.MaxPlantedFootAuthoredSpeed),
            static_cast<double>(metrics.MaxPlantedFootDbSpeed),
            metrics.MaxPlantedFootSupportTicks,
            static_cast<double>(metrics.AveragePlantedFootSpeed()),
            metrics.ClampedFootTicks,
            (metrics.SearchSamples > 0U) ? (metrics.TotalSearchMicros / static_cast<double>(metrics.SearchSamples))
                                         : 0.0,
            static_cast<double>(InOutApp.Movement.Position.x),
            static_cast<double>(InOutApp.Movement.Position.y),
            static_cast<double>(InOutApp.Movement.Position.z));
        std::printf("%s\n", ok ? "STEADY_OK" : "STEADY_FAIL");
        return ok;
    }

    /**
     * @brief 停步探针：满速行走后松键，验证 Walk→Idle 及时切换、不被 0.2× 慢放留在屏幕上。
     *
     * 松键后身体从 1.2 m/s 以 8 m/s² 减速；播放率 = bodySpeed / 片段标定速度（Walk 1.1），
     * 下限 0.2×。旧逻辑要等速度掉到 0.2 才允许 Idle，Walk 会以 0.2× 爬行 0.2–0.5 s。
     * 现在速度 <0.75 就取消过渡并强制 Idle 搜索，Walk 最低约 0.68×。
     */
    [[nodiscard]] bool RunStopProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WalkTicks{180U};
        constexpr std::uint32_t StopTicks{120U};
        constexpr std::uint32_t IdleTickLimit{12U};
        constexpr float MinWalkScale{0.55F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        for (std::uint32_t index{0U}; index < WalkTicks; ++index)
        {
            tick();
        }
        const float releaseSpeed{
            glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        const std::string releaseClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
        keys.fill(false);
        std::uint32_t idleTick{StopTicks};
        std::uint32_t walkAfterStop{0U};
        float minWalkScale{10.0F};
        bool sawBackward{false};
        for (std::uint32_t index{0U}; index < StopTicks; ++index)
        {
            tick();
            const char* name{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            if ((idleTick == StopTicks) && (std::strcmp(name, "Idle_Loop") == 0))
            {
                idleTick = index;
                continue;
            }
            if (idleTick != StopTicks)
            {
                continue;
            }
            ++walkAfterStop;
            if (std::string{name}.find("Walk_Bwd") != std::string::npos)
            {
                sawBackward = true;
            }
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
            const float authored{(selected < database.Clips.size()) ? database.Clips[selected].AuthoredSpeedMps : 0.0F};
            const float speed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            minWalkScale =
                std::min(minWalkScale,
                         Anim::RootMotionLedger::ComputePlaybackScale(speed, authored, Anim::DistanceMatchingConfig{}));
        }
        const bool releaseOk{(releaseSpeed > 1.0F) && (releaseClip.find("Walk") != std::string::npos)};
        const bool idleOk{idleTick <= IdleTickLimit};
        const bool scaleOk{minWalkScale >= MinWalkScale};
        const bool ok{InOutApp.MotionMatchingReady && releaseOk && idleOk && scaleOk && !sawBackward};
        std::printf("STOP_STATS release=%.2f clip=%s idleTick=%u walkTicks=%u minScale=%.2f bwd=%u\n",
                    static_cast<double>(releaseSpeed),
                    releaseClip.c_str(),
                    idleTick,
                    walkAfterStop,
                    (minWalkScale > 9.0F) ? 0.0 : static_cast<double>(minWalkScale),
                    sawBackward ? 1U : 0U);
        std::printf("%s\n", ok ? "STOP_OK" : "STOP_FAIL");
        return ok;
    }

    /**
     * @brief 起步探针：从 Idle 按 W，检查 Walk 是否立即选中、起步位移与种植脚速度。
     *
     * 起步时身体会立刻加速，如果动画还在 Idle（或 Idle→Walk 过渡太长），脚没有向后
     * 踩地，角色就会整体前移一点。这里量：Walk 首次选中的 tick、选中前身体位移、
     * 起步段种植脚最大速度。
     */
    [[nodiscard]] bool RunStartProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t IdleTicks{90U};
        constexpr std::uint32_t StartTicks{60U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        for (std::uint32_t index{0U}; index < IdleTicks; ++index)
        {
            tick();
        }
        LabMotionMetrics metrics{};
        metrics.Reset();
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_W] = true;
        std::uint32_t walkTick{StartTicks};
        std::uint32_t transitionTicks{0U};
        float preWalk{0.0F};
        for (std::uint32_t index{0U}; index < StartTicks; ++index)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            if (InOutApp.MotionReport.TransitionActive)
            {
                ++transitionTicks;
            }
            const std::string name{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            if ((walkTick == StartTicks) && (name.find("Walk") != std::string::npos))
            {
                walkTick = index;
                const Math::Vec3 moved{InOutApp.Movement.Position - startPosition};
                preWalk = glm::length(Math::Vec3{moved.x, 0.0F, moved.z});
            }
        }
        const bool walkOk{walkTick <= 2U};
        const bool glideOk{preWalk < 0.05F};
        const bool plantedOk{metrics.MaxPlantedFootSpeedMps < 1.20F};
        const bool stepOk{metrics.MaxJointStepMeters < 0.10F};
        const bool ok{InOutApp.MotionMatchingReady && walkOk && glideOk && plantedOk && stepOk};
        std::printf("START_STATS walkTick=%u preWalk=%.3f transitionTicks=%u planted=%.2f jointStep=%.4f\n",
                    walkTick,
                    static_cast<double>(preWalk),
                    transitionTicks,
                    static_cast<double>(metrics.MaxPlantedFootSpeedMps),
                    static_cast<double>(metrics.MaxJointStepMeters));
        std::printf("%s\n", ok ? "START_OK" : "START_FAIL");
        return ok;
    }

    /**
     * @brief 过渡质量探针：交替 W/A/D/S，比较过渡期与稳态的踝/膝速度和关节步长。
     *
     * crossfade 双实例会把目标片段速度按权重从 0 拉到 1，过渡期肢体速度容易和稳态
     * 不一致；inertialization 让目标片段从切换起全速播放，只叠加衰减偏移。这里用
     * 稳态行走的最大踝速度与过渡期最大值做比值门禁。
     */
    [[nodiscard]] bool RunTransitionProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WarmupTicks{120U};
        constexpr std::uint32_t SteadyTicks{120U};
        constexpr std::uint32_t BlockTicks{30U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
        std::array<std::int32_t, 4> joints{
            Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint};
        if (skeleton.Feet.size() > 0U)
        {
            joints[0] = skeleton.Feet[0].Ankle;
            joints[1] = skeleton.Feet[0].Knee;
        }
        if (skeleton.Feet.size() > 1U)
        {
            joints[2] = skeleton.Feet[1].Ankle;
            joints[3] = skeleton.Feet[1].Knee;
        }
        const auto validJoint = [&skeleton](std::int32_t InJoint)
        { return (InJoint >= 0) && (static_cast<std::size_t>(InJoint) < skeleton.Joints.size()); };
        std::array<Anim::Vec3, 4> previousPositions{};
        std::array<Anim::Vec3, 4> currentPositions{};
        bool hasPrevious{false};
        const auto capture = [&]()
        {
            const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
            for (std::size_t index{0U}; index < joints.size(); ++index)
            {
                currentPositions[index] = validJoint(joints[index]) ? pose.JointPosition(joints[index]) : Anim::Vec3{};
            }
        };
        std::array<float, 4> speeds{};
        float maxStep{0.0F};
        const auto measure = [&]()
        {
            maxStep = 0.0F;
            for (std::size_t index{0U}; index < joints.size(); ++index)
            {
                const Anim::Vec3 delta{currentPositions[index] - previousPositions[index]};
                const float distance{Anim::Length(delta)};
                speeds[index] = hasPrevious ? (distance / DeltaSeconds) : 0.0F;
                maxStep = std::max(maxStep, distance);
            }
            previousPositions = currentPositions;
            hasPrevious = true;
        };
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
        {
            tick();
        }
        capture();
        measure();
        float steadyAnkle{0.0F};
        float steadyKnee{0.0F};
        float steadyStep{0.0F};
        for (std::uint32_t index{0U}; index < SteadyTicks; ++index)
        {
            tick();
            capture();
            measure();
            steadyAnkle = std::max(steadyAnkle, std::max(speeds[0], speeds[2]));
            steadyKnee = std::max(steadyKnee, std::max(speeds[1], speeds[3]));
            steadyStep = std::max(steadyStep, maxStep);
        }
        constexpr std::array<SDL_Scancode, 6> BlockKeys{
            SDL_SCANCODE_A, SDL_SCANCODE_D, SDL_SCANCODE_W, SDL_SCANCODE_D, SDL_SCANCODE_A, SDL_SCANCODE_W};
        float transitionAnkle{0.0F};
        float transitionKnee{0.0F};
        float transitionStep{0.0F};
        std::uint32_t transitionTicks{0U};
        std::uint32_t switches{0U};
        std::uint32_t previousClip{0xFFFFFFFFU};
        for (const SDL_Scancode blockKey : BlockKeys)
        {
            keys.fill(false);
            keys[blockKey] = true;
            for (std::uint32_t index{0U}; index < BlockTicks; ++index)
            {
                tick();
                capture();
                measure();
                const Anim::MotionReport& report{InOutApp.MotionReport};
                if (report.SelectedClip != previousClip)
                {
                    ++switches;
                    previousClip = report.SelectedClip;
                }
                if (report.TransitionActive)
                {
                    ++transitionTicks;
                    transitionAnkle = std::max(transitionAnkle, std::max(speeds[0], speeds[2]));
                    transitionKnee = std::max(transitionKnee, std::max(speeds[1], speeds[3]));
                    transitionStep = std::max(transitionStep, maxStep);
                }
            }
        }
        const float ratio{(steadyAnkle > 1.0e-4F) ? (transitionAnkle / steadyAnkle) : 0.0F};
        const bool ratioOk{(ratio > 0.0F) && (ratio <= 1.20F)};
        const bool stepOk{transitionStep < 0.06F};
        const bool sawTransitions{switches >= 2U && transitionTicks > 0U};
        const bool ok{InOutApp.MotionMatchingReady && ratioOk && stepOk && sawTransitions};
        std::printf("TRANSITION_STATS mode=%s steadyAnkle=%.2f transitionAnkle=%.2f ratio=%.2f "
                    "steadyKnee=%.2f transitionKnee=%.2f steadyStep=%.4f transitionStep=%.4f "
                    "switches=%u transitionTicks=%u\n",
                    gUseInertialization ? "inertialization" : "crossfade",
                    static_cast<double>(steadyAnkle),
                    static_cast<double>(transitionAnkle),
                    static_cast<double>(ratio),
                    static_cast<double>(steadyKnee),
                    static_cast<double>(transitionKnee),
                    static_cast<double>(steadyStep),
                    static_cast<double>(transitionStep),
                    switches,
                    transitionTicks);
        std::printf("%s\n", ok ? "TRANSITION_OK" : "TRANSITION_FAIL");
        return ok;
    }

    /** @brief 快速点按 WASD + 相机快速旋转，暴露脚锁导致的腿型/脚踝变形。 */
    [[nodiscard]] bool RunSpin(LabApp& InOutApp) noexcept
    {
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        moveConfig.EnableVelocitySteering = false;
        constexpr std::uint32_t BlockTicks{8U};
        constexpr std::array<int, 9> Actions{0, 1, 2, 3, 4, 5, 6, 7, 8};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        LabMotionMetrics motion{};
        LabLegMetrics legs{};
        float cameraYaw{0.0F};
        for (std::uint32_t frame{0U}; frame < 720U; ++frame)
        {
            if ((frame % BlockTicks) == 0U)
            {
                const int action{Actions[(frame / BlockTicks) % Actions.size()]};
                keys.fill(false);
                keys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                keys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                keys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                keys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
            }
            cameraYaw += 0.02F;
            if ((frame > 0U) && ((frame % 90U) == 0U))
            {
                cameraYaw += (((frame / 90U) % 2U) == 0U) ? 1.45F : -1.45F;
            }
            camera.SetOrbitAngles(cameraYaw, 0.0F);
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
            motion.Sample(InOutApp, 1.0F / 60.0F);
            legs.Sample(InOutApp);
        }

        // 几何门禁：膝横向偏移/腿伸直/脚踝扭转超过阈值就失败，而不是只打印。
        const bool geometryOk{(legs.MaxKneeLateral < 0.12F) && (legs.MaxLegRatio < 0.9995F) &&
                              (legs.MaxAnkleTwist < 1.20F)};
        const bool ok{InOutApp.MotionMatchingReady && (InOutApp.Tick > 0U) && (motion.TurnWhileMovingTicks == 0U) &&
                      geometryOk};
        const auto clipName = [&](std::uint32_t InClip) -> const char*
        {
            const auto& clips{InOutApp.MotionRuntime.GetDatabase().Clips};
            return (InClip < clips.size()) ? clips[InClip].Name.c_str() : "?";
        };
        std::printf("SPIN_STATS kneeLateral=%.4f src=%.4f delta=%.4f@%u@%u f%u->%u foot%u c%s "
                    "legRatio=%.4f@%u foot%u c%s src=%.4f transLegRatio=%.4f ankleTwist=%.3f@%u foot%u c%s "
                    "badFrames lateral=%u ext=%u ankle=%u maxJointStep=%.4f plantedFoot=%.3f clips=%u starts=%u "
                    "turnMoving=%u "
                    "pos=(%.2f,%.2f,%.2f)\n",
                    static_cast<double>(legs.MaxKneeLateral),
                    static_cast<double>(legs.MaxKneeLateralSource),
                    static_cast<double>(legs.MaxKneeLateralDelta),
                    legs.MaxKneeLateralDeltaTick,
                    legs.MaxKneeLateralDeltaPrevious,
                    legs.MaxKneeLateralDeltaFrame,
                    legs.MaxKneeLateralTick,
                    legs.MaxKneeLateralFoot,
                    clipName(legs.MaxKneeLateralClip),
                    static_cast<double>(legs.MaxLegRatio),
                    legs.MaxLegRatioTick,
                    legs.MaxLegRatioFoot,
                    clipName(legs.MaxLegRatioClip),
                    static_cast<double>(legs.MaxLegRatioSource),
                    static_cast<double>(legs.MaxLegRatioTransition),
                    static_cast<double>(legs.MaxAnkleTwist),
                    legs.MaxAnkleTwistTick,
                    legs.MaxAnkleTwistFoot,
                    clipName(legs.MaxAnkleTwistClip),
                    legs.KneeLateralFrames,
                    legs.ExtensionFrames,
                    legs.AnkleTwistFrames,
                    static_cast<double>(motion.MaxJointStepMeters),
                    static_cast<double>(motion.MaxPlantedFootSpeedMps),
                    motion.ClipChanges,
                    motion.TransitionStarts,
                    motion.TurnWhileMovingTicks,
                    static_cast<double>(InOutApp.Movement.Position.x),
                    static_cast<double>(InOutApp.Movement.Position.y),
                    static_cast<double>(InOutApp.Movement.Position.z));
        std::puts(ok ? "SPIN_OK" : "SPIN_FAIL");
        if (!geometryOk)
        {
            std::printf("SPIN_GEOMETRY_FAIL knee=%.4f ratio=%.4f ankle=%.3f\n",
                        static_cast<double>(legs.MaxKneeLateral),
                        static_cast<double>(legs.MaxLegRatio),
                        static_cast<double>(legs.MaxAnkleTwist));
        }
        return ok;
    }

    /**
     * @brief 移动转向探针：W 保持移动，在 tick 90 把相机甩 180°，验证朝向跟随被限速、
     *        不再选 Turn 片段、并且确实切到非 Forward 的 Walk（脚有方向动画）。
     */
    [[nodiscard]] bool RunMovingTurnProbe(LabApp& InOutApp) noexcept
    {
        constexpr float Pi{3.141592653589793F};
        constexpr std::uint32_t WarmupFrames{90U};
        constexpr std::uint32_t TurnFrames{180U};
        Scene::Camera camera{};
        camera.SetOrbitAngles(0.0F, 0.0F);
        const Math::Vec3 view{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(view.x, view.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        if (InOutApp.MotionMatchingReady)
        {
            // 与可视化同一条路径：8 向连续层负责方向过渡，主片段只提供相位/状态。
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
            (void)ConfigureContinuousLocomotion(InOutApp, true, false);
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        LabMotionMetrics metrics{};
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        const float startYaw{InOutApp.Movement.Yaw};
        float previousYaw{startYaw};
        float maxYawRate{0.0F};
        float maxSpeed{0.0F};
        float maxBodyVelocityAngle{0.0F};
        std::uint32_t nonForwardWalkFrames{0U};
        std::uint32_t idleFrames{0U};
        std::uint32_t forwardWalkFrames{0U};
        std::uint32_t blendFrames{0U};
        /** 相机甩动后，身体转到目标的 85%（180° 的 153°）用了多少 tick。 */
        std::uint32_t turnResponseTicks{TurnFrames};
        /** 甩视角后身体第一次产生角位移的 tick；大于 1 就是“先顿一下再转”的死时间。 */
        std::uint32_t turnStartTicks{TurnFrames};
        /** 转身段支撑脚在世界空间的位移速度：身体绕 Y 轴快转时脚跟着走就是滑。 */
        float maxTurnFootSpeed{0.0F};
        /** 转身段的上身先导与步频加成峰值，证明这两层真的在工作。 */
        float maxUpperBodyLead{0.0F};
        float maxTimeScale{1.0F};
        std::array<Anim::Vec3, Anim::MaxFeet> previousFootWorld{};
        std::array<bool, Anim::MaxFeet> previousFootValid{};

        for (std::uint32_t frame{0U}; frame < (WarmupFrames + TurnFrames); ++frame)
        {
            if (frame == WarmupFrames)
            {
                camera.SetOrbitAngles(Pi, 0.0F);
            }
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
            metrics.Sample(InOutApp, 1.0F / 60.0F);
            const float yawStep{std::remainder(InOutApp.Movement.Yaw - previousYaw, 6.2831853F)};
            maxYawRate = std::max(maxYawRate, std::fabs(yawStep) * 60.0F);
            previousYaw = InOutApp.Movement.Yaw;
            if (frame >= WarmupFrames)
            {
                if ((turnStartTicks == TurnFrames) && (std::fabs(yawStep) > 1.0e-3F))
                {
                    turnStartTicks = frame - WarmupFrames;
                }
                maxUpperBodyLead = std::max(maxUpperBodyLead, std::fabs(InOutApp.Movement.UpperBodyYaw));
                maxTimeScale = std::max(maxTimeScale, InOutApp.MotionQuery.TimeScale);
                const float covered{std::fabs(std::remainder(InOutApp.Movement.Yaw - startYaw, 6.2831853F))};
                if ((turnResponseTicks == TurnFrames) && (covered >= (Pi * 0.85F)))
                {
                    turnResponseTicks = frame - WarmupFrames;
                }
                // 支撑脚世界位移：用脚掌接触点，逐脚比较上一 tick 的位置，只在 Support 相计入。
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                const Anim::Skeleton& skeleton{InOutApp.MotionRuntime.GetDatabase().SkeletonData};
                for (std::uint32_t foot{0U}; (foot < InOutApp.MotionReport.FootCount) && (foot < skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::FootDefinition& definition{skeleton.Feet[foot]};
                    const Anim::Vec3 localContact{FootContactPoint(pose, definition)};
                    const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                    const Anim::Vec3 body{
                        InOutApp.Movement.Position.x, InOutApp.Movement.Position.y, InOutApp.Movement.Position.z};
                    const Anim::Vec3 world{body + Anim::Rotate(yaw, localContact)};
                    const bool support{InOutApp.MotionReport.Feet[foot].Phase == Anim::FootPhase::Support};
                    if (support && previousFootValid[foot])
                    {
                        maxTurnFootSpeed =
                            std::max(maxTurnFootSpeed, Anim::Length(world - previousFootWorld[foot]) * 60.0F);
                    }
                    previousFootWorld[foot] = world;
                    previousFootValid[foot] = support;
                }
            }
            maxSpeed = std::max(
                maxSpeed, glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z}));
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            if (glm::length(velocity) > 0.10F)
            {
                const float velocityYaw{std::atan2(velocity.x, velocity.z)};
                maxBodyVelocityAngle = std::max(
                    maxBodyVelocityAngle, std::fabs(std::remainder(velocityYaw - InOutApp.Movement.Yaw, 6.2831853F)));
            }

            // 连续层激活时显示姿态来自 8 段方向混合，主片段是哪个方向都不影响观感；
            // 只有连续层没生效时，“主片段不是 Fwd”才真的意味着在播侧向/后退步态。
            const bool blendActive{InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery)};
            blendFrames += blendActive ? 1U : 0U;
            if (InOutApp.MotionReport.SelectedClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
            {
                const std::string& clipName{
                    InOutApp.MotionRuntime.GetDatabase().Clips[InOutApp.MotionReport.SelectedClip].Name};
                if (clipName == "Idle_Loop")
                {
                    ++idleFrames;
                }
                else if (clipName == "Walk_Fwd_Loop")
                {
                    ++forwardWalkFrames;
                }
                else if ((clipName.find("Walk_") != std::string::npos) && !blendActive)
                {
                    ++nonForwardWalkFrames;
                }
            }
        }

        const float yawDelta{std::fabs(std::remainder(InOutApp.Movement.Yaw - startYaw, 6.2831853F))};
        const float distance{glm::length(Math::Vec3{
            InOutApp.Movement.Position.x - startPosition.x, 0.0F, InOutApp.Movement.Position.z - startPosition.z})};
        const float maxTurnRate{std::max(moveConfig.MovingTurnRateRadPerSec, moveConfig.FastMovingTurnRateRadPerSec)};
        const bool rateOk{maxYawRate <= (maxTurnRate + 0.20F)};
        // 快速转向门禁：180° 甩视角后 0.9 s（54 tick）内身体必须转过 85%（153°）。
        // 旧版单一 2.5 rad/s 实测 85 tick；分档后应落在 40 tick 左右。
        const bool responseOk{turnResponseTicks <= 54U};
        // 连续转向门禁：甩视角后身体必须立刻开始转（≤2 tick），不能先顿一下再转。
        // --camera-freeze 是检查模式，冻结 0.15 s 是它的设计行为，不套用这条门禁。
        const bool startOk{moveConfig.FreezeControlWhileCameraSpins || (turnStartTicks <= 2U)};
        // 上身先导与步频加成必须真的生效：没有它们，快档只是把身体硬拧过去。
        const bool leadOk{maxUpperBodyLead > 0.10F};
        const bool cadenceOk{maxTimeScale > 1.05F};
        const bool ok{InOutApp.MotionMatchingReady && rateOk && responseOk && startOk && leadOk && cadenceOk &&
                      (yawDelta > 1.0F) && (distance > 0.5F) && (maxBodyVelocityAngle < 0.60F) &&
                      (nonForwardWalkFrames == 0U) && (metrics.TurnWhileMovingTicks == 0U) &&
                      (metrics.MaxJointStepMeters < 0.12F)};
        std::printf("TURN_MOVE_STATS maxYawRate=%.2f yawDelta=%.2f distance=%.2f maxSpeed=%.2f "
                    "bodyVelAngle=%.2f startTicks=%u responseTicks=%u turnFootSpeed=%.2f lead=%.0f cadence=%.2f "
                    "idle=%u fwd=%u nonForward=%u blend=%u clips=%u turnMoving=%u jointStep=%.4f\n",
                    static_cast<double>(maxYawRate),
                    static_cast<double>(yawDelta),
                    static_cast<double>(distance),
                    static_cast<double>(maxSpeed),
                    static_cast<double>(maxBodyVelocityAngle),
                    turnStartTicks,
                    turnResponseTicks,
                    static_cast<double>(maxTurnFootSpeed),
                    static_cast<double>(maxUpperBodyLead * 57.2957795F),
                    static_cast<double>(maxTimeScale),
                    idleFrames,
                    forwardWalkFrames,
                    nonForwardWalkFrames,
                    blendFrames,
                    metrics.ClipChanges,
                    metrics.TurnWhileMovingTicks,
                    static_cast<double>(metrics.MaxJointStepMeters));
        std::printf("%s\n", ok ? "TURN_MOVE_OK" : "TURN_MOVE_FAIL");
        return ok;
    }

    /**
     * @brief 反向视角探针：移动中把相机甩到角色正面，门禁不得选中反向 Walk 片段。
     *
     * 旧查询用相机相对的 DesiredVelocity（输入意图）直接外推未来轨迹：相机快速转到角色
     * 正面时，意图瞬间反向 180° 而身体/速度还在原方向，整条查询轨迹朝后，搜索只能拿
     * Walk_Bwd 去匹配；表现就是移动中持续播放“向后摔倒”的片段，并在 10 Hz 搜索下反复
     * 换片段形成倾斜抖动。这里覆盖瞬转 180°、周期性甩相机和连续绕转，除 S（真后退）外
     * 不允许出现 Walk_Bwd。
     */
    [[nodiscard]] bool RunReverseProbe(LabApp& InOutApp) noexcept
    {
        struct Scenario
        {
            const char* Name;
            float OrbitRateRadPerSec;
            std::uint32_t FlipTicks;
            std::uint32_t Ticks;
            std::uint32_t KeyMask;
            bool AllowBackward;
            const char* ExpectedClip;
        };
        constexpr std::array<Scenario, 13> Scenarios{{
            {"W_instant180", 0.0F, 0U, 150U, 1U, false, "Walk_Fwd_Loop"},
            {"A_instant180", 0.0F, 0U, 150U, 2U, false, "Walk_L_Loop"},
            {"D_instant180", 0.0F, 0U, 150U, 4U, false, "Walk_R_Loop"},
            {"S_instant180", 0.0F, 0U, 150U, 8U, true, "Walk_Bwd_Loop"},
            {"A_flip30", 0.0F, 30U, 300U, 2U, false, nullptr},
            {"WA_flip30", 0.0F, 30U, 300U, 3U, false, nullptr},
            {"WD_flip30", 0.0F, 30U, 300U, 5U, false, nullptr},
            {"W_spin4", 4.0F, 0U, 210U, 1U, false, "Walk_Fwd_Loop"},
            {"A_spin6", 6.0F, 0U, 210U, 2U, false, nullptr},
            {"WA_spin6", 6.0F, 0U, 210U, 3U, false, nullptr},
            {"WD_spin4", 4.0F, 0U, 210U, 5U, false, nullptr},
            {"WA_whip20", 20.0F, 0U, 210U, 3U, false, nullptr},
            {"WD_whip20", 20.0F, 0U, 210U, 5U, false, nullptr},
        }};
        constexpr std::array<SDL_Scancode, 4> ScenarioKeys{
            SDL_SCANCODE_W, SDL_SCANCODE_A, SDL_SCANCODE_D, SDL_SCANCODE_S};
        constexpr float Pi{3.141592653589793F};
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr std::uint32_t WarmupTicks{90U};

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        bool ok{InOutApp.MotionMatchingReady};
        for (const Scenario& scenario : Scenarios)
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
            keys.fill(false);
            for (std::size_t keyIndex{0U}; keyIndex < ScenarioKeys.size(); ++keyIndex)
            {
                if ((scenario.KeyMask & (1U << keyIndex)) != 0U)
                {
                    keys[ScenarioKeys[keyIndex]] = true;
                }
            }
            Scene::Camera camera{};
            camera.SetOrbitAngles(0.0F, 0.0F);
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
            const Math::Vec3 startPosition{InOutApp.Movement.Position};

            std::uint32_t forwardFrames{0U};
            std::uint32_t leftFrames{0U};
            std::uint32_t rightFrames{0U};
            std::uint32_t backwardFrames{0U};
            std::uint32_t otherFrames{0U};
            std::uint32_t expectedFrames{0U};
            std::uint32_t clipSwitches{0U};
            float maxDesiredAngle{0.0F};
            std::uint32_t previousClip{0xFFFFFFFFU};

            for (std::uint32_t tick{0U}; tick < scenario.Ticks; ++tick)
            {
                if (tick == WarmupTicks)
                {
                    if ((scenario.OrbitRateRadPerSec == 0.0F) && (scenario.FlipTicks == 0U))
                    {
                        camera.SetOrbitAngles(Pi, 0.0F);
                    }
                }
                else if (tick > WarmupTicks)
                {
                    if ((scenario.FlipTicks > 0U) && (((tick - WarmupTicks) % scenario.FlipTicks) == 0U))
                    {
                        camera.Orbit(Pi, 0.0F);
                    }
                    else if (scenario.OrbitRateRadPerSec != 0.0F)
                    {
                        camera.Orbit(scenario.OrbitRateRadPerSec * DeltaSeconds, 0.0F);
                    }
                }
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);

                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const std::uint32_t selected{InOutApp.MotionReport.SelectedClip};
                const std::string& name{(selected < database.Clips.size()) ? database.Clips[selected].Name : "?"};
                if (selected != previousClip)
                {
                    ++clipSwitches;
                    previousClip = selected;
                }
                if (name == "Walk_Fwd_Loop")
                {
                    ++forwardFrames;
                }
                else if (name == "Walk_L_Loop")
                {
                    ++leftFrames;
                }
                else if (name == "Walk_R_Loop")
                {
                    ++rightFrames;
                }
                else if (name.find("Walk_Bwd") != std::string::npos)
                {
                    ++backwardFrames;
                }
                else
                {
                    if (otherFrames == 0U)
                    {
                        std::printf("REVERSE_OTHER scene=%s clip=%s keys=%u\n",
                                    scenario.Name,
                                    name.c_str(),
                                    keys[SDL_SCANCODE_W] ? 1U : 0U);
                    }
                    ++otherFrames;
                }
                if ((scenario.ExpectedClip != nullptr) && (name == scenario.ExpectedClip))
                {
                    ++expectedFrames;
                }

                // 输入意图与身体朝向的最大夹角：相机甩到正面时应接近 180°，但查询
                // 必须按可达速度而不是这个瞬时意图预测。
                const Math::Vec3 desired{
                    InOutApp.Movement.DesiredVelocity.x, 0.0F, InOutApp.Movement.DesiredVelocity.z};
                if (glm::length(desired) > 0.05F)
                {
                    const float desiredYaw{std::atan2(desired.x, desired.z)};
                    maxDesiredAngle = std::max(
                        maxDesiredAngle, std::fabs(std::remainder(desiredYaw - InOutApp.Movement.Yaw, 6.2831853F)));
                }
            }

            const Math::Vec3 movedPosition{InOutApp.Movement.Position - startPosition};
            const float distance{glm::length(Math::Vec3{movedPosition.x, 0.0F, movedPosition.z})};
            const std::uint32_t walkFrames{forwardFrames + leftFrames + rightFrames + backwardFrames};
            const bool backwardOk{scenario.AllowBackward ? (backwardFrames > 0U) : (backwardFrames == 0U)};
            const bool expectedOk{(scenario.ExpectedClip == nullptr) || (expectedFrames > 0U)};
            const bool movedOk{distance > 0.5F};
            // 有持续输入时至少一半 tick 必须真的在走；否则就是停在 Idle 滑行。
            const bool walkedOk{walkFrames > (scenario.Ticks / 2U)};
            if (!backwardOk || !expectedOk || !movedOk || !walkedOk)
            {
                ok = false;
            }
            std::printf("REVERSE_STATS scene=%s rate=%.2f flip=%u keys=%d expected=%s fwd=%u left=%u right=%u "
                        "bwd=%u other=%u walk=%u switches=%u maxDesiredAngle=%.1f distance=%.2f %s\n",
                        scenario.Name,
                        static_cast<double>(scenario.OrbitRateRadPerSec),
                        scenario.FlipTicks,
                        static_cast<int>(scenario.KeyMask),
                        (scenario.ExpectedClip != nullptr) ? scenario.ExpectedClip : "-",
                        forwardFrames,
                        leftFrames,
                        rightFrames,
                        backwardFrames,
                        otherFrames,
                        walkFrames,
                        clipSwitches,
                        static_cast<double>(maxDesiredAngle * 57.2957795F),
                        static_cast<double>(distance),
                        (backwardOk && expectedOk && movedOk && walkedOk) ? "ok" : "FAIL");
        }
        std::printf("%s\n", ok ? "REVERSE_OK" : "REVERSE_FAIL");
        return ok;
    }

    /**
     * @brief 键盘对按/快速反向探针：复现 WD→WA 的 A/D 重叠，以及 W/S、A/D 快速来回。
     *
     * 期望：A 在 D 仍按住时按下，输入立即变为 WA（不是 W），动画连续扫过对角；
     * W/S、A/D 反向时速度过零但连续层不退出，主片段保持 Walk，不出现 Idle/Bwd/Turn 乱跳。
     */
    [[nodiscard]] bool RunOppositeProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            return false;
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        const auto localDirection = [&]()
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            return std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward));
        };
        LabMotionMetrics metrics{};
        metrics.Reset();
        // 1) WD 稳定后，在 D 仍按住时按 A：输入应立即变为 WA，而不是经过 W。
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = true;
        for (std::uint32_t index{0U}; index < 45U; ++index)
        {
            tick();
        }
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < 30U; ++index)
        {
            tick();
        }
        const float pairDirection{localDirection()};
        const float pairError{std::fabs(std::remainder(pairDirection - (Pi / 4.0F), 2.0F * Pi))};
        keys[SDL_SCANCODE_D] = false;
        std::uint32_t totalTicks{0U};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        std::uint32_t clipSwitches{0U};
        std::string previousClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
        for (std::uint32_t index{0U}; index < 45U; ++index)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            clipSwitches += (clip != previousClip) ? 1U : 0U;
            previousClip = clip;
        }
        // 2) W/S 快速来回：速度会过零，连续层必须保持 Walk 主片段。
        keys[SDL_SCANCODE_A] = false;
        for (std::uint32_t cycle{0U}; cycle < 6U; ++cycle)
        {
            keys[SDL_SCANCODE_W] = (cycle % 2U) == 0U;
            keys[SDL_SCANCODE_S] = (cycle % 2U) != 0U;
            for (std::uint32_t index{0U}; index < 15U; ++index)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
                clipSwitches += (clip != previousClip) ? 1U : 0U;
                previousClip = clip;
            }
        }
        // 3) A/D 快速来回：横向过零同样不能掉回 Idle/搜索。
        keys[SDL_SCANCODE_W] = false;
        keys[SDL_SCANCODE_S] = false;
        for (std::uint32_t cycle{0U}; cycle < 6U; ++cycle)
        {
            keys[SDL_SCANCODE_A] = (cycle % 2U) == 0U;
            keys[SDL_SCANCODE_D] = (cycle % 2U) != 0U;
            for (std::uint32_t index{0U}; index < 15U; ++index)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
                clipSwitches += (clip != previousClip) ? 1U : 0U;
                previousClip = clip;
            }
        }
        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const bool pairOk{pairError < 0.20F};
        const bool walkOk{walkRatio > 0.95F};
        const bool blendOk{blendRatio > 0.90F};
        const bool switchOk{clipSwitches <= 1U};
        const bool stepOk{metrics.MaxJointStepMeters < 0.12F};
        const bool ok{InOutApp.MotionMatchingReady && pairOk && walkOk && blendOk && switchOk && stepOk};
        std::printf("OPPOSITE_STATS pairDir=%.1f pairError=%.3f walkRatio=%.3f blendRatio=%.3f "
                    "clipSwitches=%u maxJointStep=%.4f\n",
                    static_cast<double>(pairDirection * 57.2957795F),
                    static_cast<double>(pairError),
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    clipSwitches,
                    static_cast<double>(metrics.MaxJointStepMeters));
        std::printf("%s\n", ok ? "OPPOSITE_OK" : "OPPOSITE_FAIL");
        return ok;
    }

    /**
     * @brief 键盘 8 向换键探针：W→WA→W→WD，检查连续层是否紧跟且没有过渡重开。
     *
     * 键盘只产生 45° 离散方向，玩家换键时必然经过 WA→W→WD 这类中间档。探针
     * 因此同时约束三件事：连续层全程激活；平滑方向与可达速度方向的夹角不超过
     * 0.22 rad；姿态关节步长低于 0.12 m。方向层如果退回两段线性/smoothstep，
     * 45° 锚点会出现折角或停顿；如果重新开启 inertialization，transitionStarts 会非零。
     */
    [[nodiscard]] bool RunKeyboard8WayProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr float RadToDeg{57.2957795F};
        constexpr std::uint32_t WarmupTicks{60U};
        constexpr std::uint32_t WaTicks{30U};
        constexpr std::uint32_t WOnlyTicks{10U};
        constexpr std::uint32_t WdTicks{75U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            return false;
        }
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        const auto localDirection = [&]() noexcept
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            return std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward));
        };
        std::vector<Anim::Vec3> previousJoints{};
        float maximumLagRadians{0.0F};
        float maximumJointStep{0.0F};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        std::uint32_t transitionStarts{0U};
        std::uint32_t clipSwitches{0U};
        std::uint32_t totalTicks{0U};
        std::uint32_t previousClip{0xFFFFFFFFU};
        const auto measure = [&]() noexcept
        {
            const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
            if (!previousJoints.empty() && (pose.Global.size() == previousJoints.size()))
            {
                for (std::size_t joint{0U}; joint < pose.Global.size(); ++joint)
                {
                    maximumJointStep = std::max(maximumJointStep,
                                                Anim::Length(pose.Global[joint].Translation - previousJoints[joint]));
                }
            }
            previousJoints.clear();
            previousJoints.reserve(pose.Global.size());
            for (const Anim::Transform& transform : pose.Global)
            {
                previousJoints.push_back(transform.Translation);
            }

            const Anim::MotionReport& report{InOutApp.MotionReport};
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const float speed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const bool walkClip{(report.SelectedClip < database.Clips.size()) &&
                                Anim::HasTag(database.Clips[report.SelectedClip].Tags, Anim::ClipTag::Walk)};
            if ((speed > 0.50F) && walkClip)
            {
                const float lag{std::fabs(
                    std::remainder(InOutApp.MotionRuntime.GetLocomotionBlendAngle() - localDirection(), Pi * 2.0F))};
                maximumLagRadians = std::max(maximumLagRadians, lag);
            }
            if (report.TransitionStarted)
            {
                ++transitionStarts;
            }
            if (report.SelectedClip != previousClip)
            {
                if (previousClip != 0xFFFFFFFFU)
                {
                    ++clipSwitches;
                }
                previousClip = report.SelectedClip;
            }
            if (walkClip)
            {
                ++walkTicks;
            }
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            ++totalTicks;
        };

        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
        {
            tick();
        }
        // 预热后清一次统计：Idle→Walk 的入口切换不计入换向窗口。
        previousJoints.clear();
        previousClip = 0xFFFFFFFFU;
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < WaTicks; ++index)
        {
            tick();
            measure();
        }
        const float waDirection{localDirection()};
        keys[SDL_SCANCODE_A] = false;
        for (std::uint32_t index{0U}; index < WOnlyTicks; ++index)
        {
            tick();
            measure();
        }
        keys[SDL_SCANCODE_D] = true;
        for (std::uint32_t index{0U}; index < WdTicks; ++index)
        {
            tick();
            measure();
        }
        const float wdDirection{localDirection()};
        const float blendDirection{InOutApp.MotionRuntime.GetLocomotionBlendAngle()};
        InOutApp.Movement.AnalogValid = false;

        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const float waError{std::fabs(std::remainder(waDirection - (Pi * 0.25F), Pi * 2.0F))};
        const float wdError{std::fabs(std::remainder(wdDirection + (Pi * 0.25F), Pi * 2.0F))};
        const float blendError{std::fabs(std::remainder(blendDirection + (Pi * 0.25F), Pi * 2.0F))};
        const bool walkOk{walkRatio > 0.99F};
        const bool blendOk{blendRatio > 0.99F};
        const bool transitionOk{transitionStarts == 0U};
        const bool switchesOk{clipSwitches == 0U};
        const bool lagOk{maximumLagRadians < 0.22F};
        const bool stepOk{maximumJointStep < 0.12F};
        const bool directionOk{(waError < 0.17F) && (wdError < 0.17F) && (blendError < 0.20F)};
        const bool ok{InOutApp.MotionMatchingReady && walkOk && blendOk && transitionOk && switchesOk && lagOk &&
                      stepOk && directionOk};
        std::printf("KEYBOARD8_STATS ticks=%u walkRatio=%.3f blendRatio=%.3f maxLagRad=%.3f "
                    "maxJointStep=%.4f waDeg=%.1f wdDeg=%.1f blendDeg=%.1f transitions=%u switches=%u\n",
                    totalTicks,
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    static_cast<double>(maximumLagRadians),
                    static_cast<double>(maximumJointStep),
                    static_cast<double>(waDirection * RadToDeg),
                    static_cast<double>(wdDirection * RadToDeg),
                    static_cast<double>(blendDirection * RadToDeg),
                    transitionStarts,
                    clipSwitches);
        std::printf("%s\n", ok ? "KEYBOARD8_OK" : "KEYBOARD8_FAIL");
        return ok;
    }

    /**
     * @brief 原生 8 向探针：连续层关闭，8 个方向输入应分别选中各自的 UAL2 原生 Walk 片段。
     *
     * 这是“原生 8 向”基线：不插值、不混合，只验证搜索/标签/方向代价确实把
     * Fwd/Fwd_L/L/.../Fwd_R 八个 authored loop 都选出来。
     */
    [[nodiscard]] bool RunNative8Probe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr std::array<const char*, 8> Expected{"Walk_Fwd_Loop",
                                                      "Walk_Fwd_L_Loop",
                                                      "Walk_L_Loop",
                                                      "Walk_Bwd_L_Loop",
                                                      "Walk_Bwd_Loop",
                                                      "Walk_Bwd_R_Loop",
                                                      "Walk_R_Loop",
                                                      "Walk_Fwd_R_Loop"};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
        (void)ConfigureContinuousLocomotion(InOutApp, false);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        std::uint32_t matches{0U};
        for (std::uint32_t index{0U}; index < Expected.size(); ++index)
        {
            const float angle{static_cast<float>(index) * (Pi / 4.0F)};
            InOutApp.Movement.AnalogInput = {std::cos(angle), -std::sin(angle)};
            InOutApp.Movement.AnalogValid = true;
            for (std::uint32_t settle{0U}; settle < 60U; ++settle)
            {
                tick();
            }
            const std::string actual{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            const bool match{actual == Expected[index]};
            matches += match ? 1U : 0U;
            std::printf("NATIVE8 angle=%u expected=%s actual=%s %s\n",
                        index * 45U,
                        Expected[index],
                        actual.c_str(),
                        match ? "ok" : "FAIL");
        }
        InOutApp.Movement.AnalogValid = false;
        const bool ok{InOutApp.MotionMatchingReady && (matches == Expected.size())};
        std::printf("NATIVE8_STATS checked=%zu matches=%u\n", Expected.size(), matches);
        std::printf("%s\n", ok ? "NATIVE8_OK" : "NATIVE8_FAIL");
        return ok;
    }

    /**
     * @brief 连续方向探针：模拟手柄左摇杆以 15° 步进扫 360°，验证 8 段混合覆盖所有角度。
     *
     * 每个角度保持 0.75 s，检查速度方向跟随输入、主片段仍是 Walk、连续混合激活；
     * 同时记录整个扫描的关节步长，防止方向插值在 45° 边界出现尖峰。
     */
    [[nodiscard]] bool RunContinuousProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        constexpr std::uint32_t AngleCount{24U};
        constexpr std::uint32_t SettleTicks{45U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        if (!ConfigureContinuousLocomotion(InOutApp, true))
        {
            std::printf("CONTINUOUS_STATS missing 8-way walk clips\n");
            std::printf("CONTINUOUS_FAIL\n");
            return false;
        }
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        LabMotionMetrics metrics{};
        metrics.Reset();
        float maxAngleError{0.0F};
        std::uint32_t totalTicks{0U};
        std::uint32_t walkTicks{0U};
        std::uint32_t blendTicks{0U};
        for (std::uint32_t angleIndex{0U}; angleIndex < AngleCount; ++angleIndex)
        {
            const float angle{static_cast<float>(angleIndex) * (2.0F * Pi / static_cast<float>(AngleCount))};
            InOutApp.Movement.AnalogInput = {std::cos(angle), -std::sin(angle)};
            InOutApp.Movement.AnalogValid = true;
            for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
            {
                tick();
                metrics.Sample(InOutApp, DeltaSeconds);
                ++totalTicks;
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
                blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
            }
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            const float localAngle{std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward))};
            const float error{std::fabs(std::remainder(localAngle - angle, 2.0F * Pi))};
            maxAngleError = std::max(maxAngleError, error);
        }
        // 用户场景：WD(-45°) 直接切 WA(+45°)。方向应沿 8 段连续扫过
        // Fwd_R→Fwd→Fwd_L，不能先做整体 pose crossfade 到 W、再跳到 WA。
        const float wdAngle{7.0F * Pi / 4.0F};
        const float waAngle{Pi / 4.0F};
        InOutApp.Movement.AnalogInput = {std::cos(wdAngle), -std::sin(wdAngle)};
        InOutApp.Movement.AnalogValid = true;
        for (std::uint32_t settle{0U}; settle < 30U; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        InOutApp.Movement.AnalogInput = {std::cos(waAngle), -std::sin(waAngle)};
        for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        {
            const Math::Vec3 forward{std::sin(InOutApp.Movement.Yaw), 0.0F, std::cos(InOutApp.Movement.Yaw)};
            const Math::Vec3 right{-std::cos(InOutApp.Movement.Yaw), 0.0F, std::sin(InOutApp.Movement.Yaw)};
            const Math::Vec3 left{-right.x, 0.0F, -right.z};
            const Math::Vec3 velocity{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z};
            const float localAngle{std::atan2(glm::dot(velocity, left), glm::dot(velocity, forward))};
            maxAngleError = std::max(maxAngleError, std::fabs(std::remainder(localAngle - waAngle, 2.0F * Pi)));
        }
        // 再做一次 W→S 级别的 135° 跳变，确认大角度也只是快速扫过原生方向。
        InOutApp.Movement.AnalogInput = {std::cos(Pi), -std::sin(Pi)};
        for (std::uint32_t settle{0U}; settle < SettleTicks; ++settle)
        {
            tick();
            metrics.Sample(InOutApp, DeltaSeconds);
            ++totalTicks;
            const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            walkTicks += (clip.find("Walk") != std::string::npos) ? 1U : 0U;
            blendTicks += InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery) ? 1U : 0U;
        }
        InOutApp.Movement.AnalogValid = false;
        const float walkRatio{(totalTicks > 0U) ? (static_cast<float>(walkTicks) / static_cast<float>(totalTicks))
                                                : 0.0F};
        const float blendRatio{(totalTicks > 0U) ? (static_cast<float>(blendTicks) / static_cast<float>(totalTicks))
                                                 : 0.0F};
        const bool angleOk{maxAngleError < 0.17F};
        const bool walkOk{walkRatio > 0.95F};
        const bool blendOk{blendRatio > 0.90F};
        const bool stepOk{metrics.MaxJointStepMeters < 0.12F};
        const bool ok{InOutApp.MotionMatchingReady && angleOk && walkOk && blendOk && stepOk};
        std::printf("CONTINUOUS_STATS angles=%u maxAngleError=%.3f walkRatio=%.3f blendRatio=%.3f "
                    "maxJointStep=%.4f\n",
                    AngleCount,
                    static_cast<double>(maxAngleError),
                    static_cast<double>(walkRatio),
                    static_cast<double>(blendRatio),
                    static_cast<double>(metrics.MaxJointStepMeters));
        std::printf("%s\n", ok ? "CONTINUOUS_OK" : "CONTINUOUS_FAIL");
        return ok;
    }

    /**
     * @brief 前后/左右切换探针：W→S 应直接减速倒退（Walk_Bwd），W→A 直接侧移（Walk_L）。
     *
     * 旧实现把速度方向按 2.5 rad/s 旋转，满速 W→S 会扫一个半径 0.48 m 的半圆，
     * 看起来就是“前后移动都要转圈”。现在速度直接向 wish 向量加减速、身体仍朝
     * 控制帧，动画按相对方向切 Fwd/Bwd/L/R；这里门禁身体不转、S 段后退、A 段左移。
     */
    [[nodiscard]] bool RunForeAftProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Movement.ControlYaw = InOutApp.Movement.Yaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        const auto tick = [&]()
        {
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        };
        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t index{0U}; index < 90U; ++index)
        {
            tick();
        }
        const float forwardYaw{InOutApp.Movement.ControlYaw};
        const Math::Vec3 forward{std::sin(forwardYaw), 0.0F, std::cos(forwardYaw)};
        const Math::Vec3 right{-std::cos(forwardYaw), 0.0F, std::sin(forwardYaw)};
        const float bodyBeforeS{InOutApp.Movement.Yaw};
        const Math::Vec3 positionBeforeS{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_W] = false;
        keys[SDL_SCANCODE_S] = true;
        for (std::uint32_t index{0U}; index < 120U; ++index)
        {
            tick();
        }
        const float sBodyDrift{std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyBeforeS, 2.0F * Pi))};
        const Math::Vec3 sMoved{InOutApp.Movement.Position - positionBeforeS};
        const float sForward{glm::dot(sMoved, forward)};
        const float sLateral{glm::dot(sMoved, right)};
        const float sVelocityForward{glm::dot(InOutApp.Movement.Velocity, forward)};
        const std::string sClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};

        const float bodyBeforeA{InOutApp.Movement.Yaw};
        const Math::Vec3 positionBeforeA{InOutApp.Movement.Position};
        keys[SDL_SCANCODE_S] = false;
        keys[SDL_SCANCODE_A] = true;
        for (std::uint32_t index{0U}; index < 90U; ++index)
        {
            tick();
        }
        const float aBodyDrift{std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyBeforeA, 2.0F * Pi))};
        const Math::Vec3 aMoved{InOutApp.Movement.Position - positionBeforeA};
        const float aLateral{glm::dot(aMoved, right)};
        const float aVelocityRight{glm::dot(InOutApp.Movement.Velocity, right)};
        const std::string aClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};

        const bool sOk{(sBodyDrift < 0.20F) && (std::fabs(sLateral) < 0.30F) && (sForward < -0.50F) &&
                       (sVelocityForward < -0.50F) && (sClip.find("Bwd") != std::string::npos)};
        const bool aOk{(aBodyDrift < 0.20F) && (aLateral < -0.40F) && (aVelocityRight < -0.50F) &&
                       (aClip.find("Walk_L") != std::string::npos)};
        const bool ok{InOutApp.MotionMatchingReady && sOk && aOk};
        std::printf("FORE_AFT sBodyDrift=%.3f sForward=%.2f sLateral=%.2f sClip=%s aBodyDrift=%.3f "
                    "aLateral=%.2f aClip=%s %s\n",
                    static_cast<double>(sBodyDrift),
                    static_cast<double>(sForward),
                    static_cast<double>(sLateral),
                    sClip.c_str(),
                    static_cast<double>(aBodyDrift),
                    static_cast<double>(aLateral),
                    aClip.c_str(),
                    (sOk && aOk) ? "ok" : "FAIL");
        std::printf("%s\n", ok ? "FORE_AFT_OK" : "FORE_AFT_FAIL");
        return ok;
    }

    /**
     * @brief 相机连续快转探针：默认连续转向（不冻结），\c --camera-freeze 的检查模式仍可用。
     *
     * 默认行为：按住 W 以 10 rad/s（高于角色 6 rad/s 的可转上限）转视角 0.5 s。角色必须从
     * 第一 tick 起就跟着转（startTicks ≤ 2，没有“先顿一下再转”的死时间），转向角速度达到
     * 快速档，停手后 1.5 s 内收敛到最终视角；全程不得出现反向步态。
     * 检查模式（@c FreezeControlWhileCameraSpins）：角色保持走向、相机绕角色观察，用于检查。
     */
    [[nodiscard]] bool RunCameraSpinProbe(LabApp& InOutApp) noexcept
    {
        constexpr float DeltaSeconds{1.0F / 60.0F};
        constexpr float Pi{3.141592653589793F};
        // 高于角色的快速转向上限 6 rad/s：相机转得比角色还快，最考验“是否连续跟”。
        constexpr float SpinRateRadPerSec{10.0F};
        constexpr std::uint32_t WarmupTicks{60U};
        constexpr std::uint32_t SpinTicks{30U};
        constexpr std::uint32_t SettleTicks{90U};

        struct Result
        {
            // 局部类不能用外围函数的自动变量做默认成员初值，用哨兵值代替。
            std::uint32_t StartTicks{0xFFFFFFFFU};
            float SpinDrift{0.0F};
            float SpinYawRate{0.0F};
            float SpinDistance{0.0F};
            float SettleDrift{0.0F};
            bool BackwardClip{false};
            bool BlendActive{true};
        };

        const auto run = [&](bool InFreeze) noexcept
        {
            Scene::Camera camera{};
            camera.SetDistance(5.5F);
            camera.SetOrbitAngles(3.0F, 0.28F);
            camera.SetTarget({0.0F, 1.0F, 0.0F});
            const Math::Vec3 initialView{camera.GetForwardDirection()};
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            if (InOutApp.MotionMatchingReady)
            {
                (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(true, InOutApp.RootMotionDriven));
                (void)ConfigureContinuousLocomotion(InOutApp, true, false);
            }
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
            moveConfig.FreezeControlWhileCameraSpins = InFreeze;
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            const auto tick = [&]()
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig, true);
                camera.SetTarget(
                    {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            };
            for (std::uint32_t index{0U}; index < WarmupTicks; ++index)
            {
                tick();
            }

            Result result{};
            float previousYaw{InOutApp.Movement.Yaw};
            const float bodyStart{previousYaw};
            const Math::Vec3 positionStart{InOutApp.Movement.Position};
            float orbitYaw{3.0F};
            for (std::uint32_t index{0U}; index < SpinTicks; ++index)
            {
                orbitYaw += SpinRateRadPerSec * DeltaSeconds;
                camera.SetOrbitAngles(orbitYaw, 0.28F);
                tick();
                const float step{std::fabs(std::remainder(InOutApp.Movement.Yaw - previousYaw, 2.0F * Pi))};
                previousYaw = InOutApp.Movement.Yaw;
                if ((result.StartTicks == 0xFFFFFFFFU) && (step > 1.0e-3F))
                {
                    result.StartTicks = index;
                }
                const std::string clip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
                result.BackwardClip = result.BackwardClip || (clip.find("Bwd") != std::string::npos);
                result.BlendActive =
                    result.BlendActive && InOutApp.MotionRuntime.IsContinuousLocomotionActive(InOutApp.MotionQuery);
            }
            result.SpinDrift = std::fabs(std::remainder(InOutApp.Movement.Yaw - bodyStart, 2.0F * Pi));
            result.SpinYawRate = result.SpinDrift / (static_cast<float>(SpinTicks) * DeltaSeconds);
            const Math::Vec3 moved{InOutApp.Movement.Position - positionStart};
            result.SpinDistance = glm::length(Math::Vec3{moved.x, 0.0F, moved.z});
            for (std::uint32_t index{0U}; index < SettleTicks; ++index)
            {
                tick();
            }
            const float finalView{ViewYawOf(camera)};
            result.SettleDrift = std::fabs(std::remainder(InOutApp.Movement.Yaw - finalView, 2.0F * Pi));
            const std::string finalClip{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            result.BackwardClip = result.BackwardClip || (finalClip.find("Bwd") != std::string::npos);
            return result;
        };

        const Result continuous{run(false)};
        const Result frozen{run(true)};
        // 连续模式：第一 tick 起步、转向速率达到快速档、停手后收敛、无反向步态。
        const bool continuousOk{InOutApp.MotionMatchingReady && (continuous.StartTicks <= 2U) &&
                                (continuous.SpinYawRate > 3.0F) && (continuous.SettleDrift < 0.35F) &&
                                !continuous.BackwardClip && continuous.BlendActive};
        // 检查模式：角色保持走向，相机只负责观察；停手后仍要收敛到最终视角。
        const bool freezeOk{(frozen.SpinDrift < 0.30F) && (frozen.SpinDistance > 0.40F) &&
                            (frozen.SettleDrift < 0.35F) && !frozen.BackwardClip};
        std::printf("CAMERA_SPIN mode=continuous startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f distance=%.2f "
                    "bwd=%u blend=%u %s\n",
                    continuous.StartTicks,
                    static_cast<double>(continuous.SpinYawRate),
                    static_cast<double>(continuous.SpinDrift),
                    static_cast<double>(continuous.SettleDrift),
                    static_cast<double>(continuous.SpinDistance),
                    continuous.BackwardClip ? 1U : 0U,
                    continuous.BlendActive ? 1U : 0U,
                    continuousOk ? "ok" : "FAIL");
        std::printf("CAMERA_SPIN mode=freeze startTicks=%u yawRate=%.2f drift=%.2f settle=%.3f distance=%.2f "
                    "bwd=%u %s\n",
                    frozen.StartTicks,
                    static_cast<double>(frozen.SpinYawRate),
                    static_cast<double>(frozen.SpinDrift),
                    static_cast<double>(frozen.SettleDrift),
                    static_cast<double>(frozen.SpinDistance),
                    frozen.BackwardClip ? 1U : 0U,
                    freezeOk ? "ok" : "FAIL");
        const bool ok{continuousOk && freezeOk};
        std::printf("%s\n", ok ? "CAMERA_SPIN_OK" : "CAMERA_SPIN_FAIL");
        return ok;
    }

    /** @brief 站立转向分层探针：小角度只扭上半身，大角度才让身体/片段参与。 */
    [[nodiscard]] bool RunTurnProbe(LabApp& InOutApp) noexcept
    {
        constexpr float Pi{3.141592653589793F};
        constexpr std::array<float, 8> Angles{30.0F, 45.0F, 60.0F, 90.0F, 120.0F, 140.0F, 160.0F, 180.0F};
        bool ok{true};
        std::printf("TURN_JOINTS spine1=%d spine2=%d spine3=%d neck=%d head=%d\n",
                    InOutApp.UpperBodyJoints[0],
                    InOutApp.UpperBodyJoints[1],
                    InOutApp.UpperBodyJoints[2],
                    InOutApp.UpperBodyJoints[3],
                    InOutApp.UpperBodyJoints[4]);
        for (const float degrees : Angles)
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Movement.Yaw = 0.0F;
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            if (InOutApp.MotionMatchingReady)
            {
                (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
            }

            Scene::Camera camera{};
            // Orbit yaw 与“视线世界 yaw”相差 -90°；这里要的是视线 yaw = degrees。
            camera.SetOrbitAngles(-((degrees * (Pi / 180.0F)) + (Pi * 0.5F)), 0.0F);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
            LabMotionMetrics motion{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousKnee{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousAnkle{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousKneeVelocity{};
            std::array<Anim::Vec3, Anim::MaxFeet> previousAnkleVelocity{};
            std::array<Anim::FootLockPhase, Anim::MaxFeet> previousPhase{};
            std::array<bool, Anim::MaxFeet> hasPrevious{};
            std::array<bool, Anim::MaxFeet> hasPhase{};
            float maxKneeAccel{0.0F};
            float maxAnkleAccel{0.0F};
            std::uint32_t maxKneeAccelFrame{0U};
            std::uint32_t maxKneeAccelClip{0U};
            std::uint32_t jitterReversals{0U};
            std::uint32_t footLockChanges{0U};
            bool sawTurnClip{false};
            bool sawPivot{false};
            bool hasPreviousPivot{false};
            std::int32_t previousPivotFoot{-1};
            Anim::Vec3 previousPivotWorld{};
            float maxPivotFootSpeed{0.0F};
            float maxPivotKneeLateral{0.0F};
            float maxDisplayKneeLateral{0.0F};
            std::vector<Anim::Vec3> previousDisplayJoints{};
            float maxDisplayJointStep{0.0F};
            /** 身体第一次产生角位移的 tick：站立转身如果先等片段搜索，这里会明显大于 0。 */
            std::uint32_t firstTurnTick{240U};
            /** 上身第一次先导的 tick：等待片段搜索期间也应该已经动了，否则就是“先顿一下”。 */
            std::uint32_t firstUpperTick{240U};
            for (std::uint32_t frame{0U}; frame < 240U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
                if ((firstTurnTick == 240U) && (std::fabs(InOutApp.Movement.Yaw) > 0.01F))
                {
                    firstTurnTick = frame;
                }
                if ((firstUpperTick == 240U) && (std::fabs(InOutApp.Movement.UpperBodyYaw) > 0.02F))
                {
                    firstUpperTick = frame;
                }
                motion.Sample(InOutApp, 1.0F / 60.0F);
                for (const Anim::FootDefinition& displayFoot : InOutApp.MotionAssets.Skeleton.Feet)
                {
                    if (!InOutApp.MotionAssets.Skeleton.IsFootValid(displayFoot))
                    {
                        continue;
                    }
                    const Anim::Vec3 hip{InOutApp.DisplayPose.JointPosition(displayFoot.Hip)};
                    const Anim::Vec3 knee{InOutApp.DisplayPose.JointPosition(displayFoot.Knee)};
                    const Anim::Vec3 ankle{InOutApp.DisplayPose.JointPosition(displayFoot.Ankle)};
                    const Anim::Vec3 axis{ankle - hip};
                    const float axisSquared{Anim::LengthSquared(axis)};
                    if (axisSquared > 1.0e-8F)
                    {
                        const float t{Anim::Clamp(Anim::Dot(knee - hip, axis) / axisSquared, 0.0F, 1.0F)};
                        const float lineX{hip.X + ((ankle.X - hip.X) * t)};
                        maxDisplayKneeLateral = std::max(maxDisplayKneeLateral, std::fabs(knee.X - lineX));
                    }
                }
                if (InOutApp.DisplayPose.Global.size() != previousDisplayJoints.size())
                {
                    previousDisplayJoints.clear();
                    previousDisplayJoints.reserve(InOutApp.DisplayPose.Global.size());
                    for (const Anim::Transform& transform : InOutApp.DisplayPose.Global)
                    {
                        previousDisplayJoints.push_back(transform.Translation);
                    }
                }
                else
                {
                    for (std::size_t joint{0U}; joint < InOutApp.DisplayPose.Global.size(); ++joint)
                    {
                        const float step{Anim::Length(InOutApp.DisplayPose.Global[joint].Translation -
                                                      previousDisplayJoints[joint])};
                        maxDisplayJointStep = std::max(maxDisplayJointStep, step);
                        previousDisplayJoints[joint] = InOutApp.DisplayPose.Global[joint].Translation;
                    }
                }
                if (InOutApp.PivotActive && (InOutApp.PivotFoot >= 0) &&
                    (static_cast<std::size_t>(InOutApp.PivotFoot) < InOutApp.MotionAssets.Skeleton.Feet.size()))
                {
                    const Anim::FootDefinition& pivotFoot{
                        InOutApp.MotionAssets.Skeleton.Feet[static_cast<std::size_t>(InOutApp.PivotFoot)]};
                    const Anim::Vec3 hip{InOutApp.DisplayPose.JointPosition(pivotFoot.Hip)};
                    const Anim::Vec3 knee{InOutApp.DisplayPose.JointPosition(pivotFoot.Knee)};
                    const Anim::Vec3 ankle{InOutApp.DisplayPose.JointPosition(pivotFoot.Ankle)};
                    const Anim::Vec3 legAxis{ankle - hip};
                    const float axisLengthSquared{Anim::LengthSquared(legAxis)};
                    if (axisLengthSquared > 1.0e-6F)
                    {
                        const float t{Anim::Clamp(Anim::Dot(knee - hip, legAxis) / axisLengthSquared, 0.0F, 1.0F)};
                        const Anim::Vec3 linePoint{hip + (legAxis * t)};
                        maxPivotKneeLateral = std::max(maxPivotKneeLateral, Anim::Length(knee - linePoint));
                    }
                    const Anim::Vec3 contact{FootContactPoint(InOutApp.DisplayPose, pivotFoot)};
                    const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, InOutApp.Movement.Yaw)};
                    const Anim::Vec3 world{Anim::Vec3{InOutApp.Movement.Position.x,
                                                      InOutApp.Movement.Position.y,
                                                      InOutApp.Movement.Position.z} +
                                           Anim::Rotate(yaw, contact)};
                    if (InOutApp.PivotFoot != previousPivotFoot)
                    {
                        hasPreviousPivot = false;
                        previousPivotFoot = InOutApp.PivotFoot;
                    }
                    if (hasPreviousPivot)
                    {
                        maxPivotFootSpeed =
                            std::max(maxPivotFootSpeed, Anim::Length(world - previousPivotWorld) * 60.0F);
                    }
                    previousPivotWorld = world;
                    hasPreviousPivot = true;
                    sawPivot = true;
                }
                else
                {
                    hasPreviousPivot = false;
                    previousPivotFoot = -1;
                }
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                const Anim::Pose& pose{InOutApp.MotionRuntime.GetFinalPose()};
                for (std::uint32_t foot{0U};
                     (foot < InOutApp.MotionReport.FootCount) && (foot < InOutApp.MotionAssets.Skeleton.Feet.size());
                     ++foot)
                {
                    const Anim::FootDefinition& definition{InOutApp.MotionAssets.Skeleton.Feet[foot]};
                    if (!InOutApp.MotionAssets.Skeleton.IsFootValid(definition))
                    {
                        continue;
                    }
                    const Anim::Vec3 knee{pose.JointPosition(definition.Knee)};
                    const Anim::Vec3 ankle{pose.JointPosition(definition.Ankle)};
                    if (hasPrevious[foot])
                    {
                        const Anim::Vec3 kneeVelocity{(knee - previousKnee[foot]) * 60.0F};
                        const Anim::Vec3 ankleVelocity{(ankle - previousAnkle[foot]) * 60.0F};
                        const Anim::Vec3 kneeAcceleration{(kneeVelocity - previousKneeVelocity[foot]) * 60.0F};
                        const Anim::Vec3 ankleAcceleration{(ankleVelocity - previousAnkleVelocity[foot]) * 60.0F};
                        const float kneeAccelLength{Anim::Length(kneeAcceleration)};
                        if (kneeAccelLength > maxKneeAccel)
                        {
                            maxKneeAccel = kneeAccelLength;
                            maxKneeAccelFrame = frame;
                            maxKneeAccelClip = InOutApp.MotionReport.SelectedClip;
                        }
                        maxAnkleAccel = std::max(maxAnkleAccel, Anim::Length(ankleAcceleration));
                        if ((Anim::Length(kneeVelocity) > 0.30F) &&
                            (Anim::Dot(kneeVelocity, previousKneeVelocity[foot]) <
                             (-0.25F * Anim::Length(kneeVelocity) * Anim::Length(previousKneeVelocity[foot]))))
                        {
                            ++jitterReversals;
                        }
                        if ((Anim::Length(ankleVelocity) > 0.30F) &&
                            (Anim::Dot(ankleVelocity, previousAnkleVelocity[foot]) <
                             (-0.25F * Anim::Length(ankleVelocity) * Anim::Length(previousAnkleVelocity[foot]))))
                        {
                            ++jitterReversals;
                        }
                        previousKneeVelocity[foot] = kneeVelocity;
                        previousAnkleVelocity[foot] = ankleVelocity;
                    }
                    previousKnee[foot] = knee;
                    previousAnkle[foot] = ankle;
                    hasPrevious[foot] = true;
                    const Anim::FootLockPhase phase{InOutApp.MotionReport.Feet[foot].LockPhase};
                    if (hasPhase[foot] && (phase != previousPhase[foot]))
                    {
                        ++footLockChanges;
                    }
                    previousPhase[foot] = phase;
                    hasPhase[foot] = true;
                }
                if ((InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
                    (Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                     Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnRight)))
                {
                    sawTurnClip = true;
                }
            }
            const float bodyDegrees{InOutApp.Movement.Yaw * (180.0F / Pi)};
            const float upperDegrees{InOutApp.Movement.UpperBodyYaw * (180.0F / Pi)};
            float headYawDegrees{0.0F};
            float pelvisYawDegrees{0.0F};
            const Anim::Skeleton& skeleton{InOutApp.MotionAssets.Skeleton};
            Anim::Pose probePose{InOutApp.DisplayPose};
            if (probePose.IsValid(skeleton.Joints.size()))
            {
                probePose.ComputeGlobals(skeleton);
                std::int32_t head{FindJointAny(skeleton, {"Head", "head", "head_01", "neck_01"})};
                std::int32_t pelvis{skeleton.FindJoint("pelvis")};
                if (pelvis < 0)
                {
                    pelvis = skeleton.FindJoint("spine_01");
                }
                if ((head >= 0) && (pelvis >= 0))
                {
                    const Anim::Vec3 headForward{
                        Anim::Rotate(probePose.JointRotation(head), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    const Anim::Vec3 pelvisForward{
                        Anim::Rotate(probePose.JointRotation(pelvis), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                    headYawDegrees = Anim::YawFromDirection(headForward) * (180.0F / Pi);
                    pelvisYawDegrees = Anim::YawFromDirection(pelvisForward) * (180.0F / Pi);
                }
            }
            std::printf("TURN_PROBE angle=%.0f bodyYaw=%.1f upperYaw=%.1f headYaw=%.1f pelvisYaw=%.1f "
                        "turnClip=%u plantedFoot=%.3f jointStep=%.3f kneeAccel=%.1f ankleAccel=%.1f "
                        "reversals=%u lockChanges=%u pivot=%u pivotSpeed=%.3f pivotKnee=%.3f "
                        "displayKnee=%.3f displayStep=%.3f startTick=%u upperStart=%u kneeFrame=%u kneeClip=%s\n",
                        degrees,
                        bodyDegrees,
                        upperDegrees,
                        headYawDegrees,
                        pelvisYawDegrees,
                        sawTurnClip ? 1U : 0U,
                        static_cast<double>(motion.MaxPlantedFootSpeedMps),
                        static_cast<double>(motion.MaxJointStepMeters),
                        static_cast<double>(maxKneeAccel),
                        static_cast<double>(maxAnkleAccel),
                        jitterReversals,
                        footLockChanges,
                        sawPivot ? 1U : 0U,
                        static_cast<double>(maxPivotFootSpeed),
                        static_cast<double>(maxPivotKneeLateral),
                        static_cast<double>(maxDisplayKneeLateral),
                        static_cast<double>(maxDisplayJointStep),
                        firstTurnTick,
                        firstUpperTick,
                        maxKneeAccelFrame,
                        (maxKneeAccelClip < InOutApp.MotionRuntime.GetDatabase().Clips.size())
                            ? InOutApp.MotionRuntime.GetDatabase().Clips[maxKneeAccelClip].Name.c_str()
                            : "?");
            if (degrees <= 45.0F)
            {
                if ((std::fabs(bodyDegrees) > 5.0F) || (std::fabs(upperDegrees) < (degrees * 0.5F)) || sawTurnClip)
                {
                    ok = false;
                }
            }
            else if ((std::fabs(bodyDegrees) + std::fabs(upperDegrees)) < (degrees * 0.8F))
            {
                ok = false;
            }
            if ((degrees >= 90.0F) && !sawTurnClip)
            {
                ok = false;
            }
            if ((degrees > 45.0F) && (footLockChanges > 0U))
            {
                // Turn 期间不应再开脚锁 IK；一旦相位切换重新出现，腿部抖动会回来。
                ok = false;
            }
            const float displayKneeLimit{(degrees > 170.0F) ? 0.18F : 0.14F};
            if ((degrees > 45.0F) && (maxDisplayKneeLateral > displayKneeLimit))
            {
                std::printf("TURN_DISPLAY_KNEE_FAIL angle=%.0f lateral=%.3f limit=%.3f\n",
                            degrees,
                            static_cast<double>(maxDisplayKneeLateral),
                            static_cast<double>(displayKneeLimit));
                ok = false;
            }
        }
        for (const float degrees : {30.0F, 120.0F, 180.0F})
        {
            InOutApp.Movement = LabMoveState{};
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
            Scene::Camera camera{};
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
            bool sawTurn{false};
            for (std::uint32_t frame{0U}; frame < 180U; ++frame)
            {
                const float target{degrees * (Pi / 180.0F) * std::min(1.0F, static_cast<float>(frame) / 120.0F)};
                camera.SetOrbitAngles(-(target + (Pi * 0.5F)), 0.0F);
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
                const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
                if ((InOutApp.MotionReport.SelectedClip < database.Clips.size()) &&
                    (Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnLeft) ||
                     Anim::HasTag(database.Clips[InOutApp.MotionReport.SelectedClip].Tags, Anim::ClipTag::TurnRight)))
                {
                    sawTurn = true;
                }
            }
            const float body{InOutApp.Movement.Yaw * (180.0F / Pi)};
            const float upper{InOutApp.Movement.UpperBodyYaw * (180.0F / Pi)};
            std::printf("TURN_SLOW angle=%.0f bodyYaw=%.1f upperYaw=%.1f turnClip=%u\n",
                        degrees,
                        static_cast<double>(body),
                        static_cast<double>(upper),
                        sawTurn ? 1U : 0U);
            if ((degrees < 45.0F) && ((std::fabs(body) > 5.0F) || (std::fabs(upper) < 20.0F)))
            {
                ok = false;
            }
            if ((degrees > 45.0F) && ((std::fabs(body) + std::fabs(upper)) < 100.0F))
            {
                ok = false;
            }
        }
        {
            // 重定向：先请求 180°，转到一半把相机收回到 45°；身体不应继续追旧 180° 目标。
            InOutApp.Movement = LabMoveState{};
            InOutApp.Turn = LabTurnState{};
            ResetPivot(InOutApp);
            InOutApp.Player.SetClip(InOutApp.Animations.Idle);
            InOutApp.Player.SetTime(0.0F);
            (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(false, InOutApp.RootMotionDriven));
            Scene::Camera camera{};
            camera.SetOrbitAngles(-(Pi + (Pi * 0.5F)), 0.0F);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
            for (std::uint32_t frame{0U}; frame < 30U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
            }
            camera.SetOrbitAngles(-((Pi * 0.25F) + (Pi * 0.5F)), 0.0F);
            for (std::uint32_t frame{0U}; frame < 150U; ++frame)
            {
                TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), 1.0F / 60.0F, moveConfig, true);
            }
            const float body{InOutApp.Movement.Yaw * (180.0F / Pi)};
            const bool retargetOk{(std::fabs(body) > 8.0F) && (std::fabs(body) < 72.0F) &&
                                  !InOutApp.Movement.TurnActive};
            std::printf("TURN_RETARGET bodyYaw=%.1f active=%u ok=%u\n",
                        static_cast<double>(body),
                        InOutApp.Movement.TurnActive ? 1U : 0U,
                        retargetOk ? 1U : 0U);
            if (!retargetOk)
            {
                ok = false;
            }
        }
        std::puts(ok ? "TURN_PROBE_OK" : "TURN_PROBE_FAIL");
        return ok;
    }

    // ===== 地形测试体系 =====
    // 测试场（TestScene::BuildCourse）把墙、低障碍、楼梯、坡、高台与窄梁摆在同一张平面图上。
    // 探针从 CourseLayout 的锚点进入每个分区，按住 W 走固定 tick，再按布局里的高度与坡度
    // 断言实际位移与支撑面。布局只有一份：改地形时断言跟着改，不会出现“地形改了、探针还
    // 按旧高度验证”的静默漂移。

    /** 一次地形直行的采样结果。 */
    struct TerrainSegment
    {
        Math::Vec3 Start{};
        Math::Vec3 End{};
        float PeakY{0.0F};
        /** 单 tick 最大上升量；用于抓“一步瞬移上台”的回归。 */
        float MaxRisePerTick{0.0F};
        /** 支撑面法线的最小 Y 分量（即 cos 坡度）；平地恒为 1。 */
        float MinSupportNormalY{1.0F};
        /** 逐脚支撑面的最大高差；台阶与窄梁上两脚会落在不同表面。 */
        float MaxSupportHeightDelta{0.0F};
        std::uint32_t ElevatedTicks{0U};
        std::uint32_t SupportTicks{0U};
    };

    /** 把角色放到测试场入口，并让相机视线与控制帧朝向一致。 */
    void PlaceOnCourse(LabApp& InOutApp,
                       Scene::Camera& InOutCamera,
                       Math::Vec3 InEntry,
                       float InYaw,
                       const Options& InOptions) noexcept
    {
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Position = InEntry;
        InOutApp.Movement.Yaw = InYaw;
        InOutApp.Movement.ControlYaw = InYaw;
        InOutApp.Movement.ControlValid = true;
        InOutApp.Movement.LastViewYaw = InYaw;
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        // 轨道偏航是“眼睛相对目标”的方位，与视线方向差半圈再减 90°；这里反解成
        // 让 ViewYawOf(camera) 恰好等于入口朝向，控制帧因此不会被转向逻辑拧一下。
        InOutCamera.SetOrbitAngles(std::remainder(-1.5707963F - InYaw, 6.2831853F), 0.18F);
        InOutCamera.SetTarget(InEntry + Math::Vec3{0.0F, 1.0F, 0.0F});
        if (InOptions.MotionMatching && InOutApp.MotionMatchingReady)
        {
            // 换分区等于换初始状态：重启运行时，避免上一段选中的帧、支撑脚与过渡污染这一段。
            InOutApp.MotionMatchingReady =
                InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOptions.DiagonalClips, InOptions.RootMotionAssets));
            if (InOutApp.MotionMatchingReady)
            {
                (void)ConfigureContinuousLocomotion(InOutApp, InOptions.Continuous, false);
            }
        }
    }

    /**
     * @brief 从入口直行 InTicks 个 tick，采样高度与逐脚支撑面。
     *
     * 步长固定 1/60 s，不跟随 --fixed-dt：下面的 tick 数与门限是按 60 Hz 标定的，跟随
     * 用户步长会让同一个用例在慢步长下走不够距离、在快步长下冲过头，看起来像地形坏了。
     */
    [[nodiscard]] TerrainSegment RunTerrainSegment(LabApp& InOutApp,
                                                   Scene::Camera& InOutCamera,
                                                   const Options& InOptions,
                                                   const LabMoveConfig& InConfig,
                                                   Math::Vec3 InEntry,
                                                   float InYaw,
                                                   std::uint32_t InTicks,
                                                   bool InStrafeRight,
                                                   float InElevatedThreshold) noexcept
    {
        PlaceOnCourse(InOutApp, InOutCamera, InEntry, InYaw, InOptions);

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = InStrafeRight;

        TerrainSegment segment{};
        segment.Start = InOutApp.Movement.Position;
        segment.PeakY = segment.Start.y;
        float previousY{segment.Start.y};
        constexpr float FixedStep{1.0F / 60.0F};
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    InOutCamera,
                    keys.data(),
                    FixedStep,
                    InConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }
            const Math::Vec3 position{InOutApp.Movement.Position};
            InOutCamera.SetTarget({position.x, position.y + 1.0F, position.z});

            segment.PeakY = std::max(segment.PeakY, position.y);
            segment.MaxRisePerTick = std::max(segment.MaxRisePerTick, position.y - previousY);
            previousY = position.y;
            if (position.y >= InElevatedThreshold)
            {
                ++segment.ElevatedTicks;
            }

            if (InOptions.MotionMatching && InOutApp.MotionMatchingReady && (InOutApp.MotionQuery.SupportCount > 0U))
            {
                float minNormalY{1.0F};
                float minHeight{std::numeric_limits<float>::max()};
                float maxHeight{std::numeric_limits<float>::lowest()};
                for (std::uint32_t index{0U}; index < InOutApp.MotionQuery.SupportCount; ++index)
                {
                    const Anim::SupportPlane& plane{InOutApp.MotionQuery.Supports[index]};
                    minNormalY = std::min(minNormalY, plane.Normal.Y);
                    minHeight = std::min(minHeight, plane.Point.Y);
                    maxHeight = std::max(maxHeight, plane.Point.Y);
                }
                segment.MinSupportNormalY = std::min(segment.MinSupportNormalY, minNormalY);
                if (InOutApp.MotionQuery.SupportCount > 1U)
                {
                    segment.MaxSupportHeightDelta = std::max(segment.MaxSupportHeightDelta, maxHeight - minHeight);
                }
                ++segment.SupportTicks;
            }
        }
        segment.End = InOutApp.Movement.Position;
        return segment;
    }

    /**
     * @brief 地形探针：逐分区驱动真实 TickLab，并按 CourseLayout 断言位移与支撑面。
     *
     * 覆盖墙（正面撞击 + 贴墙滑动）、低障碍（0.15/0.25 可上、0.45 阻挡）、楼梯（上行/下行/
     * 逐脚不同台面）、坡（12°/22°/32° 可走、50° 阻挡）、高台（上台 + 1.2 m 落差）与窄梁。
     */
    [[nodiscard]] bool RunTerrainProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const Scene::CourseLayout& layout{Scene::GetCourseLayout()};
        const Scene::SceneCollision& collision{InOutApp.Scene.GetCollision()};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        const bool mmReady{InOptions.MotionMatching && InOutApp.MotionMatchingReady};
        Scene::Camera camera{};
        std::uint32_t failures{0U};

        const bool courseLoaded{(collision.GetBoxCount() >= 18U) && (collision.GetTriangleCount() >= 12U)};
        if (!courseLoaded)
        {
            ++failures;
        }
        std::printf("TERRAIN_COURSE boxes=%zu triangles=%zu groundHalf=%.0f loaded=%u\n",
                    collision.GetBoxCount(),
                    collision.GetTriangleCount(),
                    static_cast<double>(layout.GroundHalfSize),
                    courseLoaded ? 1U : 0U);

        // 墙：正面必须停在“墙面 - 半径”处；贴墙走 W+D 时 X 被挡住、Z 继续滑。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Wall)};
            const float faceX{layout.WallMinX - moveConfig.RadiusMeters};
            const TerrainSegment frontal{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.05F)};
            const bool blocked{std::fabs(frontal.End.x - faceX) < 0.06F};
            const bool aligned{std::fabs(frontal.End.z - anchor.Entry.z) < 0.05F};
            const bool grounded{std::fabs(frontal.End.y) < 0.02F};
            const bool frontalPass{blocked && aligned && grounded};
            if (!frontalPass)
            {
                ++failures;
            }
            std::printf("TERRAIN wall faceX=%.2f endX=%.3f endZ=%.3f endY=%.3f blocked=%u aligned=%u grounded=%u %s\n",
                        static_cast<double>(faceX),
                        static_cast<double>(frontal.End.x),
                        static_cast<double>(frontal.End.z),
                        static_cast<double>(frontal.End.y),
                        blocked ? 1U : 0U,
                        aligned ? 1U : 0U,
                        grounded ? 1U : 0U,
                        frontalPass ? "PASS" : "FAIL");

            // 从墙前 1.5 m 起步：正面撞击的读数留给上一个用例，这里只看“X 停住、Z 继续滑”。
            const Math::Vec3 slideStart{layout.WallMinX - 1.5F, 0.0F, anchor.Entry.z};
            const TerrainSegment slide{
                RunTerrainSegment(InOutApp, camera, InOptions, moveConfig, slideStart, anchor.Yaw, 240U, true, 0.05F)};
            const float slideSpeed{
                glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
            const bool slideBlocked{std::fabs(slide.End.x - faceX) < 0.06F};
            const bool slid{(slide.End.z - slideStart.z) > 2.5F};
            const bool keptSpeed{slideSpeed > 0.6F};
            const bool slidePass{slideBlocked && slid && keptSpeed};
            if (!slidePass)
            {
                ++failures;
            }
            std::printf("TERRAIN wall_slide endX=%.3f dz=%.3f speed=%.2f blocked=%u slid=%u moving=%u %s\n",
                        static_cast<double>(slide.End.x),
                        static_cast<double>(slide.End.z - slideStart.z),
                        static_cast<double>(slideSpeed),
                        slideBlocked ? 1U : 0U,
                        slid ? 1U : 0U,
                        keptSpeed ? 1U : 0U,
                        slidePass ? "PASS" : "FAIL");
        }

        // 低障碍：0.15 / 0.25 m 两级要踩上去，0.45 m 一级按墙挡住。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::StepOver)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 540U, false, 0.05F)};
            const float blockedX{layout.StepCenterX[2] - (layout.StepDepth * 0.5F) - moveConfig.RadiusMeters};
            // 第二块（0.25 m）是“上得去”的最高一级，峰值必须落在它的顶面高度附近。
            const bool climbed{(run.PeakY > (layout.StepHeight[1U] - 0.02F)) &&
                               (run.PeakY < (layout.StepHeight[1U] + 0.02F))};
            const bool blocked{std::fabs(run.End.x - blockedX) < 0.08F};
            const bool grounded{std::fabs(run.End.y) < 0.02F};
            const bool pass{climbed && blocked && grounded};
            if (!pass)
            {
                ++failures;
            }
            std::printf(
                "TERRAIN steps peakY=%.3f endX=%.3f expectedX=%.2f endY=%.3f climbed=%u blocked=%u grounded=%u %s\n",
                static_cast<double>(run.PeakY),
                static_cast<double>(run.End.x),
                static_cast<double>(blockedX),
                static_cast<double>(run.End.y),
                climbed ? 1U : 0U,
                blocked ? 1U : 0U,
                grounded ? 1U : 0U,
                pass ? "PASS" : "FAIL");
        }

        // 楼梯：上行到平台高度、下行回到地面；台阶上两脚应落在不同台面。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Stairs)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 600U, false, 0.30F)};
            const float top{layout.StairRise * static_cast<float>(layout.StairCount)};
            const float flightEndX{layout.StairStartX +
                                   ((static_cast<float>(layout.StairCount) * layout.StairTread) * 2.0F) +
                                   layout.StairLanding};
            const bool climbed{(run.PeakY > (top - 0.03F)) && (run.PeakY < (top + 0.03F))};
            const bool descended{(run.End.y < 0.05F) && (run.End.x > (flightEndX + 0.3F))};
            const bool split{!mmReady || (run.MaxSupportHeightDelta > 0.08F)};
            const bool noTeleport{run.MaxRisePerTick < (layout.StairRise + 0.02F)};
            const bool pass{climbed && descended && split && noTeleport};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN stairs peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f feetSplit=%.3f maxRise=%.3f "
                        "climbed=%u descended=%u split=%u noTeleport=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(top),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        static_cast<double>(run.MaxSupportHeightDelta),
                        static_cast<double>(run.MaxRisePerTick),
                        climbed ? 1U : 0U,
                        descended ? 1U : 0U,
                        split ? 1U : 0U,
                        noTeleport ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 坡：12° / 22° / 32° 必须走到屋脊高度、下坡回到地面，支撑面法线等于 cos(坡度)；
        // 50° 对照坡必须被坡度门限挡在坡脚。
        for (const Scene::CourseSlope& slope : layout.Slopes)
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(slope.Zone)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.05F)};
            const float expectedPeak{Scene::GetSlopePeakHeight(slope)};
            const float expectedNormal{std::cos(slope.AngleDegrees * 0.017453292F)};
            const bool unwalkable{slope.Zone == Scene::CourseZone::SlopeUnwalkable};
            bool pass{false};
            if (unwalkable)
            {
                const bool blocked{run.End.x <= (layout.SlopeStartX + 0.12F)};
                const bool flat{run.PeakY < 0.10F};
                pass = blocked && flat;
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN slope name=%s angle=%.0f endX=%.3f maxX=%.2f peakY=%.3f blocked=%u flat=%u %s\n",
                            slope.Name,
                            static_cast<double>(slope.AngleDegrees),
                            static_cast<double>(run.End.x),
                            static_cast<double>(layout.SlopeStartX + 0.12F),
                            static_cast<double>(run.PeakY),
                            blocked ? 1U : 0U,
                            flat ? 1U : 0U,
                            pass ? "PASS" : "FAIL");
            }
            else
            {
                const bool climbed{std::fabs(run.PeakY - expectedPeak) < 0.08F};
                const bool crossed{run.End.x > ((layout.SlopeStartX + (2.0F * slope.HalfLength)) - 0.10F)};
                const bool grounded{std::fabs(run.End.y) < 0.05F};
                const bool normalOk{!mmReady || (std::fabs(run.MinSupportNormalY - expectedNormal) < 0.06F)};
                pass = climbed && crossed && grounded && normalOk;
                if (!pass)
                {
                    ++failures;
                }
                std::printf("TERRAIN slope name=%s angle=%.0f peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f "
                            "normalY=%.3f expectedNormalY=%.3f climbed=%u crossed=%u grounded=%u normal=%u %s\n",
                            slope.Name,
                            static_cast<double>(slope.AngleDegrees),
                            static_cast<double>(run.PeakY),
                            static_cast<double>(expectedPeak),
                            static_cast<double>(run.End.x),
                            static_cast<double>(run.End.y),
                            static_cast<double>(run.MinSupportNormalY),
                            static_cast<double>(expectedNormal),
                            climbed ? 1U : 0U,
                            crossed ? 1U : 0U,
                            grounded ? 1U : 0U,
                            normalOk ? 1U : 0U,
                            pass ? "PASS" : "FAIL");
            }
        }

        // 高台：经台阶上台到 1.2 m，再从远边走出；落差按 MaxFallSpeed 分多 tick 下降。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Platform)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 660U, false, 0.30F)};
            const bool onPlatform{std::fabs(run.PeakY - layout.PlatformHeight) < 0.03F};
            const bool dropped{(run.End.y < 0.05F) && (run.End.x > (layout.PlatformMaxX + 0.5F))};
            const bool pass{onPlatform && dropped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN platform peakY=%.3f expectedY=%.3f endX=%.3f endY=%.3f onPlatform=%u dropped=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(layout.PlatformHeight),
                        static_cast<double>(run.End.x),
                        static_cast<double>(run.End.y),
                        onPlatform ? 1U : 0U,
                        dropped ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 窄梁：脚中心离开梁面就掉回地面；梁高 0.25 m 可跨上，走满一段仍应保持在梁上。
        {
            const Scene::CourseAnchor& anchor{layout.AnchorOf(Scene::CourseZone::Beam)};
            const TerrainSegment run{RunTerrainSegment(
                InOutApp, camera, InOptions, moveConfig, anchor.Entry, anchor.Yaw, 420U, false, 0.20F)};
            const bool onBeam{(run.PeakY > (layout.BeamHeight - 0.01F)) && (run.PeakY < (layout.BeamHeight + 0.02F))};
            const bool walking{(run.ElevatedTicks > 120U) && (run.End.y > (layout.BeamHeight - 0.05F))};
            const bool pass{onBeam && walking};
            if (!pass)
            {
                ++failures;
            }
            std::printf("TERRAIN beam peakY=%.3f endY=%.3f elevatedTicks=%u onBeam=%u walking=%u %s\n",
                        static_cast<double>(run.PeakY),
                        static_cast<double>(run.End.y),
                        run.ElevatedTicks,
                        onBeam ? 1U : 0U,
                        walking ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        const bool ok{failures == 0U};
        std::printf("TERRAIN_PROBE %s failures=%u mm=%u\n", ok ? "OK" : "FAIL", failures, mmReady ? 1U : 0U);
        return ok;
    }

    /** 一段预测探针的统计。 */
    struct PredictionSegment
    {
        std::uint32_t ContactTicks{0U};
        std::uint32_t HeadOnTicks{0U};
        std::uint32_t IdleFlagTicks{0U};
        std::uint32_t IdleClipTicks{0U};
        std::uint32_t WalkClipTicks{0U};
        float MinPredictedDistance{std::numeric_limits<float>::max()};
        float LastPredictedDistance{0.0F};
        float LastFreeDistance{0.0F};
        float LastExitSpeed{0.0F};
        float LastContactTime{-1.0F};
        float LastSampleTime{0.0F};
        float LastSampleHeight{0.0F};
        float MaxSampleHeight{-std::numeric_limits<float>::max()};
        /** 预测末段越过指定阻挡平面 X 的最大值（> 0 表示预测穿墙）。 */
        float MaxOvershoot{0.0F};
        bool LastHeadOnBlocked{false};
        Math::Vec3 End{};
    };

    /**
     * @brief 从入口按住 W（可选 +D）直行，逐 tick 采样预测轨迹的接触、速度与选中的片段。
     *
     * @param InBlockPlaneX 阻挡面 X；@c NaN 表示不检查“预测越过阻挡面”的穿透。
     */
    [[nodiscard]] PredictionSegment RunPredictionSegment(LabApp& InOutApp,
                                                         Scene::Camera& InOutCamera,
                                                         const Options& InOptions,
                                                         const LabMoveConfig& InConfig,
                                                         Math::Vec3 InEntry,
                                                         float InYaw,
                                                         std::uint32_t InTicks,
                                                         bool InStrafeRight,
                                                         float InBlockPlaneX) noexcept
    {
        PlaceOnCourse(InOutApp, InOutCamera, InEntry, InYaw, InOptions);
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        keys[SDL_SCANCODE_D] = InStrafeRight;

        PredictionSegment segment{};
        constexpr float FixedStep{1.0F / 60.0F};
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    InOutCamera,
                    keys.data(),
                    FixedStep,
                    InConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }

            const Anim::TrajectoryPredictionResult& prediction{InOutApp.LastPrediction};
            if (prediction.FirstContactTimeSeconds >= 0.0F)
            {
                ++segment.ContactTicks;
                segment.LastContactTime = prediction.FirstContactTimeSeconds;
            }
            if (prediction.HeadOnBlocked)
            {
                ++segment.HeadOnTicks;
            }
            if ((InOutApp.MotionQuery.Flags & Anim::MotionQueryFlagIdle) != 0U)
            {
                ++segment.IdleFlagTicks;
            }
            segment.MinPredictedDistance = std::min(segment.MinPredictedDistance, prediction.PredictedDistanceMeters);
            segment.LastPredictedDistance = prediction.PredictedDistanceMeters;
            segment.LastFreeDistance = prediction.FreeDistanceMeters;
            segment.LastExitSpeed = prediction.ExitSpeedMps;
            segment.LastHeadOnBlocked = prediction.HeadOnBlocked;
            segment.LastSampleTime = prediction.Samples[Anim::TrajectorySampleCount - 1U].Time;
            segment.LastSampleHeight = prediction.SampleHeights[Anim::TrajectorySampleCount - 1U];
            segment.MaxSampleHeight = std::max(segment.MaxSampleHeight, segment.LastSampleHeight);
            if (std::isfinite(InBlockPlaneX))
            {
                const Math::Vec3 last{prediction.Samples[Anim::TrajectorySampleCount - 1U].Position.X,
                                      0.0F,
                                      prediction.Samples[Anim::TrajectorySampleCount - 1U].Position.Y};
                const Math::Vec3 world{RotateY(last, InOutApp.Movement.Yaw)};
                const float predictedX{InOutApp.Movement.Position.x + world.x};
                segment.MaxOvershoot = std::max(segment.MaxOvershoot, predictedX - InBlockPlaneX);
            }

            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const Anim::MotionReport& report{InOutApp.MotionReport};
            if (report.SelectedClip < database.Clips.size())
            {
                const std::string& name{database.Clips[report.SelectedClip].Name};
                if (name.find("Idle") != std::string::npos)
                {
                    ++segment.IdleClipTicks;
                }
                else if (name.find("Walk") != std::string::npos)
                {
                    ++segment.WalkClipTicks;
                }
            }

            const Math::Vec3 position{InOutApp.Movement.Position};
            InOutCamera.SetTarget({position.x, position.y + 1.0F, position.z});
            segment.End = position;
        }
        return segment;
    }

    /**
     * @brief 预测探针：1.2 s 前向可视距离、墙面截断、贴墙滑动与 0.45 m 台阶阻挡。
     *
     * 走真实 TickLab，因此同时验证宿主查询、Animation/Trajectory.h 与运行时 Idle 切换。
     */
    [[nodiscard]] bool RunPredictionProbe(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const Scene::CourseLayout& layout{Scene::GetCourseLayout()};
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        Scene::Camera camera{};
        std::uint32_t failures{0U};
        const bool mmReady{InOptions.MotionMatching && InOutApp.MotionMatchingReady};
        if (!mmReady)
        {
            std::printf("PREDICTION_PROBE FAIL motion matching not ready\n");
            return false;
        }

        constexpr float HalfPi{1.5707963267948966F};
        constexpr float Tolerance{0.03F};
        const float faceX{layout.WallMinX - moveConfig.RadiusMeters};
        const float noPlane{std::numeric_limits<float>::quiet_NaN()};

        // 开阔地：末端采样必须仍到 1.2 s，且 1.2 s 的可见距离明显超过旧 0.6 s 契约。
        {
            const PredictionSegment run{RunPredictionSegment(
                InOutApp, camera, InOptions, moveConfig, Math::Vec3{0.0F, 0.0F, 0.0F}, 0.0F, 90U, false, noPlane)};
            const bool timeOk{std::fabs(run.LastSampleTime - 1.2F) < 1.0e-4F};
            const bool reachOk{run.LastPredictedDistance > 1.25F};
            const bool freeOk{(run.ContactTicks == 0U) && !run.LastHeadOnBlocked};
            const bool pass{timeOk && reachOk && freeOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION free lastTime=%.2f predicted=%.3f contact=%u headOn=%u %s\n",
                        static_cast<double>(run.LastSampleTime),
                        static_cast<double>(run.LastPredictedDistance),
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        pass ? "PASS" : "FAIL");
        }

        // 墙面：预测被截面截断（不穿墙），贴住后仅允许 Idle，不再贴墙原地踏步。
        {
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.WallMinX - 1.2F, 0.0F, -14.0F},
                                                             HalfPi,
                                                             150U,
                                                             false,
                                                             faceX)};
            const bool blocked{run.LastHeadOnBlocked};
            const bool distanceOk{run.MinPredictedDistance < 0.10F};
            const bool overshootOk{run.MaxOvershoot < Tolerance};
            const bool idleOk{run.IdleFlagTicks > 20U};
            const bool clipOk{run.IdleClipTicks > 10U};
            const bool stopped{std::fabs(run.End.x - faceX) < 0.08F};
            const bool pass{blocked && distanceOk && overshootOk && idleOk && clipOk && stopped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION wall predicted=%.3f free=%.3f contact=%u headOn=%u overshoot=%.3f "
                        "idleFlag=%u idleClip=%u endX=%.3f faceX=%.2f %s\n",
                        static_cast<double>(run.LastPredictedDistance),
                        static_cast<double>(run.LastFreeDistance),
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.MaxOvershoot),
                        run.IdleFlagTicks,
                        run.IdleClipTicks,
                        static_cast<double>(run.End.x),
                        static_cast<double>(faceX),
                        pass ? "PASS" : "FAIL");
        }

        // 贴墙滑动：预测末端仍有切向速度，查询保持 Walk，不触发 Idle。
        {
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.WallMinX - 1.5F, 0.0F, -14.0F},
                                                             HalfPi,
                                                             180U,
                                                             true,
                                                             faceX)};
            const bool contact{run.ContactTicks > 30U};
            const bool moving{!run.LastHeadOnBlocked && (run.LastExitSpeed > 0.40F)};
            const bool walked{run.WalkClipTicks > 60U};
            const bool slid{std::fabs(run.End.z + 14.0F) > 0.80F};
            const bool overshootOk{run.MaxOvershoot < 0.05F};
            const bool pass{contact && moving && walked && slid && overshootOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slide contact=%u headOn=%u exit=%.2f walk=%u dz=%.2f overshoot=%.3f %s\n",
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.LastExitSpeed),
                        run.WalkClipTicks,
                        static_cast<double>(run.End.z + 14.0F),
                        static_cast<double>(run.MaxOvershoot),
                        pass ? "PASS" : "FAIL");
        }

        // 低台阶不挡预测；0.45 m 台阶按墙截断。
        {
            const float stepFaceX{layout.StepCenterX[2U] - (layout.StepDepth * 0.5F) - moveConfig.RadiusMeters};
            const PredictionSegment low{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{9.8F, 0.0F, layout.StepCenterZ},
                                                             HalfPi,
                                                             90U,
                                                             false,
                                                             noPlane)};
            const PredictionSegment high{RunPredictionSegment(InOutApp,
                                                              camera,
                                                              InOptions,
                                                              moveConfig,
                                                              Math::Vec3{stepFaceX - 0.9F, 0.0F, layout.StepCenterZ},
                                                              HalfPi,
                                                              150U,
                                                              false,
                                                              stepFaceX)};
            const bool lowPass{(low.ContactTicks == 0U) && !low.LastHeadOnBlocked};
            const bool highBlocked{high.LastHeadOnBlocked};
            const bool highDistance{high.MinPredictedDistance < 0.10F};
            const bool highOvershoot{high.MaxOvershoot < Tolerance};
            const bool highStopped{std::fabs(high.End.x - stepFaceX) < 0.08F};
            const bool pass{lowPass && highBlocked && highDistance && highOvershoot && highStopped};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION steps lowContact=%u highHeadOn=%u highPredicted=%.3f overshoot=%.3f "
                        "endX=%.3f faceX=%.2f %s\n",
                        low.ContactTicks,
                        high.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(high.LastPredictedDistance),
                        static_cast<double>(high.MaxOvershoot),
                        static_cast<double>(high.End.x),
                        static_cast<double>(stepFaceX),
                        pass ? "PASS" : "FAIL");
        }

        // 斜坡：50° 不可行走必须在坡脚截断预测；12° 可行走要跟着地面抬升，不能穿进坡体。
        {
            const Scene::CourseSlope& steep{layout.Slopes[3U]};
            const PredictionSegment blocked{RunPredictionSegment(InOutApp,
                                                                 camera,
                                                                 InOptions,
                                                                 moveConfig,
                                                                 Math::Vec3{4.0F, 0.0F, steep.CenterZ},
                                                                 HalfPi,
                                                                 240U,
                                                                 false,
                                                                 layout.SlopeStartX)};
            const bool contact{blocked.ContactTicks > 20U};
            const bool blockedOk{blocked.LastHeadOnBlocked};
            const bool distanceOk{blocked.MinPredictedDistance < 0.10F};
            const bool overshootOk{blocked.MaxOvershoot < 0.05F};
            const bool idleOk{blocked.IdleFlagTicks > 10U};
            const bool footOk{blocked.End.x <= (layout.SlopeStartX + 0.12F)};
            // 移动壳的前缘探针按半径提前停：中心应留在坡脚前，胶囊前半不插进坡面。
            const bool standoffOk{blocked.End.x <= (layout.SlopeStartX - 0.15F)};
            const bool pass{contact && blockedOk && distanceOk && overshootOk && idleOk && footOk && standoffOk};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope50 contact=%u headOn=%u predicted=%.3f overshoot=%.3f idle=%u "
                        "endX=%.3f slopeX=%.2f %s\n",
                        blocked.ContactTicks,
                        blocked.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(blocked.LastPredictedDistance),
                        static_cast<double>(blocked.MaxOvershoot),
                        blocked.IdleFlagTicks,
                        static_cast<double>(blocked.End.x),
                        static_cast<double>(layout.SlopeStartX),
                        pass ? "PASS" : "FAIL");

            const Scene::CourseSlope& gentle{layout.Slopes[0U]};
            const PredictionSegment climb{RunPredictionSegment(InOutApp,
                                                               camera,
                                                               InOptions,
                                                               moveConfig,
                                                               Math::Vec3{4.0F, 0.0F, gentle.CenterZ},
                                                               HalfPi,
                                                               240U,
                                                               false,
                                                               noPlane)};
            const bool freeContact{climb.ContactTicks == 0U};
            const bool notBlocked{!climb.LastHeadOnBlocked};
            const bool lifted{climb.MaxSampleHeight > 0.40F};
            const bool climbed{climb.End.x > (layout.SlopeStartX + 1.0F)};
            const bool climbPass{freeContact && notBlocked && lifted && climbed};
            if (!climbPass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope12 contact=%u headOn=%u endX=%.3f sampleH=%.2f %s\n",
                        climb.ContactTicks,
                        climb.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(climb.End.x),
                        static_cast<double>(climb.MaxSampleHeight),
                        climbPass ? "PASS" : "FAIL");
        }

        // 坡体侧面：从 -Z 侧走进 12° 坡的侧缘（避开相邻坡带），前缘探针必须把中心
        // 挡在侧缘外，而不是穿进去。坡顶在该 x 处高于台阶高，但法线仍是可行走坡。
        {
            const Scene::CourseSlope& slope{layout.Slopes[0U]};
            const float sideZ{slope.CenterZ - slope.HalfWidth};
            const PredictionSegment run{RunPredictionSegment(InOutApp,
                                                             camera,
                                                             InOptions,
                                                             moveConfig,
                                                             Math::Vec3{layout.SlopeStartX + 2.0F, 0.0F, sideZ - 0.50F},
                                                             0.0F,
                                                             240U,
                                                             false,
                                                             noPlane)};
            const bool contact{run.ContactTicks > 20U};
            const bool blocked{run.LastHeadOnBlocked};
            const bool stopped{(run.End.z < (sideZ - 0.15F)) && (run.End.z > (sideZ - 0.50F))};
            const bool idle{run.IdleFlagTicks > 10U};
            const bool pass{contact && blocked && stopped && idle};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION slope_side contact=%u headOn=%u endZ=%.3f sideZ=%.2f idle=%u %s\n",
                        run.ContactTicks,
                        run.LastHeadOnBlocked ? 1U : 0U,
                        static_cast<double>(run.End.z),
                        static_cast<double>(sideZ),
                        run.IdleFlagTicks,
                        pass ? "PASS" : "FAIL");
        }

        // 转向曲线：先按住 W 建立速度，再切到纯侧移 A。预测应在切换后弯向新目标，
        // 而不是继续沿原速度画直线；直行段作为近零曲率基线。
        {
            PlaceOnCourse(InOutApp, camera, Math::Vec3{0.0F, 0.0F, 0.0F}, 0.0F, InOptions);
            std::array<bool, SDL_SCANCODE_COUNT> keys{};
            keys[SDL_SCANCODE_W] = true;
            constexpr float FixedStep{1.0F / 60.0F};
            const auto curvatureOf = [](const Anim::TrajectoryPredictionResult& InPrediction) noexcept
            {
                const Anim::TrajectorySample& first{InPrediction.Samples[0U]};
                const Anim::TrajectorySample& last{InPrediction.Samples[Anim::TrajectorySampleCount - 1U]};
                const Anim::TrajectorySample& previous{InPrediction.Samples[Anim::TrajectorySampleCount - 2U]};
                const float ax{first.Position.X};
                const float az{first.Position.Y};
                const float bx{last.Position.X - previous.Position.X};
                const float bz{last.Position.Y - previous.Position.Y};
                const float aLength{std::sqrt((ax * ax) + (az * az))};
                const float bLength{std::sqrt((bx * bx) + (bz * bz))};
                if ((aLength < 1.0e-4F) || (bLength < 1.0e-4F))
                {
                    return 0.0F;
                }
                const float cross{(ax * bz) - (az * bx)};
                const float dot{(ax * bx) + (az * bz)};
                return std::fabs(std::atan2(cross, dot));
            };
            float baseline{0.0F};
            float peak{0.0F};
            for (std::uint32_t tick{0U}; tick < 60U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        keys.data(),
                        FixedStep,
                        moveConfig,
                        InOptions.MotionMatching);
                baseline = std::max(baseline, curvatureOf(InOutApp.LastPrediction));
            }
            keys[SDL_SCANCODE_W] = false;
            keys[SDL_SCANCODE_A] = true;
            for (std::uint32_t tick{0U}; tick < 30U; ++tick)
            {
                TickLab(InOutApp,
                        InOutApp.Scene.GetCollision(),
                        camera,
                        keys.data(),
                        FixedStep,
                        moveConfig,
                        InOptions.MotionMatching);
                peak = std::max(peak, curvatureOf(InOutApp.LastPrediction));
            }
            const bool baselineOk{baseline < 0.05F};
            const bool curved{peak > 0.20F};
            const bool pass{baselineOk && curved};
            if (!pass)
            {
                ++failures;
            }
            std::printf("PREDICTION curve baseline=%.3f peak=%.3f %s\n",
                        static_cast<double>(baseline),
                        static_cast<double>(peak),
                        pass ? "PASS" : "FAIL");
        }

        const bool ok{failures == 0U};
        std::printf("PREDICTION_PROBE %s failures=%u\n", ok ? "OK" : "FAIL", failures);
        return ok;
    }

    /**
     * @brief 让 --spawn 落在地形表面上。
     *
     * 直接写 y=0 会把角色放进台阶、高台或坡体内部：地面吸附只接受台阶高以内的抬升，
     * 落在高台里时角色会卡在几何内部，截图上什么也看不到。
     */
    void SnapSpawnToGround(LabApp& InOutApp) noexcept
    {
        const Scene::SurfaceHit ground{InOutApp.Scene.GetCollision().RaycastDown(
            Math::Vec3{InOutApp.Movement.Position.x, 50.0F, InOutApp.Movement.Position.z}, 100.0F)};
        if (ground.HasHit)
        {
            InOutApp.Movement.Position.y = ground.Point.y;
        }
    }

    [[nodiscard]] bool RunHeadless(LabApp& InOutApp, const Options& InOptions) noexcept
    {
        const std::uint32_t frames{(InOptions.FrameLimit > 0) ? static_cast<std::uint32_t>(InOptions.FrameLimit)
                                                              : 600U};
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement = LabMoveState{};
        InOutApp.Movement.Position = InOptions.Spawn;
        SnapSpawnToGround(InOutApp);
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        InOutApp.Turn = LabTurnState{};
        ResetPivot(InOutApp);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);

        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp.RootMotionDriven)};
        const Math::Vec3 startPosition{InOutApp.Movement.Position};
        for (std::uint32_t frame{0U}; frame < frames; ++frame)
        {
            TickLab(InOutApp,
                    InOutApp.Scene.GetCollision(),
                    camera,
                    keys.data(),
                    InOptions.FixedDeltaSeconds,
                    moveConfig,
                    InOptions.MotionMatching);
            if (!(InOptions.MotionMatching && InOutApp.MotionMatchingReady))
            {
                InOutApp.Player.Evaluate(InOutApp.JointMatrices);
            }
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
        }

        const float distance{glm::length(Math::Vec3{
            InOutApp.Movement.Position.x - startPosition.x, 0.0F, InOutApp.Movement.Position.z - startPosition.z})};
        bool ok{true};
        if (InOptions.MotionMatching)
        {
            if (!InOutApp.MotionMatchingReady)
            {
                std::printf("HEADLESS_FAIL mmReady=0\n");
                ok = false;
            }
            else if (InOutApp.MotionReport.EvaluatedFrames == 0U)
            {
                std::printf("HEADLESS_FAIL evaluated=0\n");
                ok = false;
            }
        }
        if ((frames >= 10U) && (distance < 0.02F))
        {
            std::printf("HEADLESS_FAIL distance=%.4f\n", static_cast<double>(distance));
            ok = false;
        }
        // 硬切换路径（--no-mm）：位移由 StepMovement 积分，与动画播放器无关，
        // 因此「状态机卡在 Idle、播放时间不推进」也能让上面的位移断言通过。
        // 这里直接断言状态机真的切进了某个 Walk 片段并推进了时间。
        if (!InOptions.MotionMatching && (frames >= 10U))
        {
            const std::int32_t clip{InOutApp.Player.GetClipIndex()};
            bool walkSelected{false};
            for (const std::int32_t walk : InOutApp.Animations.Walk)
            {
                walkSelected = walkSelected || ((walk >= 0) && (clip == walk));
            }
            const bool advanced{InOutApp.Player.GetTime() > 0.0F};
            if (!walkSelected || !advanced)
            {
                std::printf("HEADLESS_FAIL sm clip=%d walk=%u time=%.3f\n",
                            clip,
                            walkSelected ? 1U : 0U,
                            static_cast<double>(InOutApp.Player.GetTime()));
                ok = false;
            }
        }
        std::printf("ANIM_HEADLESS mode=%s frames=%u clip=%s time=%.3f pos=(%.2f,%.2f,%.2f) yaw=%.2f "
                    "distance=%.3f mmReady=%u evaluated=%u\n",
                    InOptions.MotionMatching ? "mm" : "sm",
                    frames,
                    CurrentClipName(InOutApp),
                    static_cast<double>(InOutApp.Player.GetTime()),
                    static_cast<double>(InOutApp.Movement.Position.x),
                    static_cast<double>(InOutApp.Movement.Position.y),
                    static_cast<double>(InOutApp.Movement.Position.z),
                    static_cast<double>(InOutApp.Movement.Yaw),
                    static_cast<double>(distance),
                    InOutApp.MotionMatchingReady ? 1U : 0U,
                    InOutApp.MotionReport.EvaluatedFrames);
        std::printf("%s\n", ok ? "HEADLESS_OK" : "HEADLESS_FAIL");
        return ok;
    }
}  // namespace
// 跨翻译单元共享的四步：状态构造、配置、pivot 复位与单 tick 推进。
// 它们仍留在可视化的翻译单元里（依赖本文件的匿名命名空间助手），但放进具名
// 命名空间，让 Lab/LabRecording.cpp 调用的是同一条运行时路径。
namespace Cbl::Demo::AnimationLab
{
    [[nodiscard]] LabMoveConfig MakeMoveConfig(bool InRootMotionDriven) noexcept
    {
        LabMoveConfig config{};
        config.RootMotionDriven = InRootMotionDriven;
        config.FreezeControlWhileCameraSpins = gCameraFreeze;
        // 不再把速度方向按 2.5 rad/s 旋转：W→S 会在满速下扫一个半径 ~0.48 m 的
        // 半圆，看起来就是“前后移动都要转圈”。现在速度直接向 wish 向量加减速：
        // S 先减速到 0 再倒退，A/D 直接侧移；身体仍朝控制帧，动画按相对方向切
        // Walk_Fwd/L/R/Bwd。相机甩动仍由控制帧/检查冻结保护。
        config.EnableVelocitySteering = false;
        config.EnableFootGrounding = gFootGrounding;
        // --move-turn-rate / --fast-turn-rate：只覆盖速率，分档区间保持默认。
        if (gMoveTurnRate > 0.0F)
        {
            config.MovingTurnRateRadPerSec = gMoveTurnRate;
        }
        if (gFastTurnRate > 0.0F)
        {
            config.FastMovingTurnRateRadPerSec = gFastTurnRate;
        }
        if (config.FastMovingTurnRateRadPerSec < config.MovingTurnRateRadPerSec)
        {
            config.FastMovingTurnRateRadPerSec = config.MovingTurnRateRadPerSec;
        }
        // 冻结阈值跟着角色能力走：相机比角色还快时才切检查模式。
        config.ControlFreezeRateRadPerSec = std::max(3.0F, config.FastMovingTurnRateRadPerSec * 1.2F);
        return config;
    }

    [[nodiscard]] Anim::RuntimeConfig MakeMotionConfig(bool InAllowDiagonal, bool InRootMotion) noexcept
    {
        Anim::RuntimeConfig config{};
        config.EnableDiagonalClips = InAllowDiagonal;
        config.EnableRootMotionExtraction = InRootMotion;
        // 10 Hz 搜索 + 350 ms 过渡。200 ms 时方向切换的偏移必须在 0.2 s 内把脚从
        // 旧相位拉到新相位，实测过渡期踝速度是稳态的 1.86×（crossfade 2.01×）。
        // 350 ms + inertialization + 直接 cardinal 切换（不再让速度按 2.5 rad/s 扫圆）
        // 把 W/A/D 方向切换的踝速度压到 1.12×；300 ms 时为 1.25×。
        config.SearchRateHz = 10.0F;
        config.Inertialization.HalfLifeSeconds = 0.18F;
        config.Inertialization.MaxDurationSeconds = 0.35F;
        config.Inertialization.IgnoreDeficit = true;
        config.Inertialization.UseFixedDuration = true;
        config.Inertialization.BlendDurationSeconds = 0.35F;
        // Turn 片段本身是 one-shot，root yaw 与片段时长绑定；过渡拉到 0.3 s 会让
        // 慢速 120° 转身在测试窗口内只完成 ~83°。转身保持 0.2 s。
        config.Inertialization.TurnBlendDurationSeconds = 0.20F;
        // 起步 Idle→Walk 用更短的过渡：300 ms 时身体已经加速而脚还在 Idle 相位，
        // 会看到明显的前移。0.18 s 让脚在新相位上的时间提前。
        config.Inertialization.StartBlendDurationSeconds = 0.18F;
        // 目标片段全速播放，切换瞬间的姿态差作为衰减偏移叠加；不再把两个片段同时
        // 推进后按权重混合（后者会让目标速度在过渡里从 0 拉到 1，看起来忽快忽慢）。
        config.UseInertialization = gUseInertialization;
        config.FootLock.MaxReachScale = 1.05F;
        config.FootLock.BreakDistance = 0.08F;
        config.FootLock.MaxRootDelta = 0.10F;
        config.Rebase.MaxIterations = 3U;
        config.Rebase.FloatTolerance = 0.04F;
        config.Rebase.MaxEmbed = 0.80F;
        config.EnableLongHorizon = false;
        config.EnableGroundRebase = false;
        // Lab 默认关闭脚锁：当前脚锁 IK 在快速换向时会把膝盖横向拉出，
        // 先保证腿型；脚锁的单元测试与引擎路径仍保留。
        config.EnableFootLock = false;
        config.EnableRootLedger = false;
        config.Search.ExcludedTags = Anim::ToMask(Anim::ClipTag::Jump) | Anim::ToMask(Anim::ClipTag::Land) |
                                     Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
                                     Anim::ToMask(Anim::ClipTag::Crouch);
        config.Search.ImprovementThreshold = 0.82F;
        config.Search.IgnoreSurroundingFrames = 12U;
        // 冷却必须覆盖一次姿态过渡，否则 10 Hz 搜索会在 0.35 s 过渡内反复重开，
        // 每次重开都把速度打出一个折角，表现为 10 Hz 的一抖一抖。
        config.Search.CooldownTicks = 21U;
        config.Search.DirectionWeight = 10.0F;
        config.Search.FrameContinuityWeight = 0.05F;
        return config;
    }

    void ResetPivot(LabApp& InOutApp) noexcept
    {
        InOutApp.PivotActive = false;
        InOutApp.PivotFoot = -1;
        InOutApp.PivotAnchorWorld = Anim::Vec3{};
        InOutApp.PivotWeight = 0.0F;
        InOutApp.PivotPlantedSeconds = 0.0F;
        InOutApp.PivotPreviousActive = false;
        InOutApp.PivotPreviousFoot = -1;
        InOutApp.PivotPreviousAnchorWorld = Anim::Vec3{};
        InOutApp.PivotPreviousWeight = 0.0F;
    }

    [[nodiscard]] bool ConfigureContinuousLocomotion(LabApp& InOutApp, bool InEnabled, bool InVerbose)
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return false;
        }
        if (!InEnabled)
        {
            InOutApp.MotionRuntime.SetLocomotionBlend(Anim::LocomotionBlendConfig{});
            return true;
        }
        constexpr std::array<const char*, 8> Names{"Walk_Fwd_Loop",
                                                   "Walk_Fwd_L_Loop",
                                                   "Walk_L_Loop",
                                                   "Walk_Bwd_L_Loop",
                                                   "Walk_Bwd_Loop",
                                                   "Walk_Bwd_R_Loop",
                                                   "Walk_R_Loop",
                                                   "Walk_Fwd_R_Loop"};
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        Anim::LocomotionBlendConfig config{};
        config.Enabled = true;
        config.MinSpeedMps = 0.0F;
        // 键盘方向是 45° 离散量，速度方向本身已由加减速限速平滑；方向层再按
        // 3 rad/s 慢跟会在每次换键后滞后 20–30°，脚和实际位移对不上，看起来
        // 就是换向处的停顿。这里把跟随速率提到 4.3 rad/s：既把滞后压到 0.2 rad
        // 内，又让 Catmull-Rom 的关节步长保持在 0.12 m 门禁以下。
        // DirectionRateGain 设为 0，避免 90°/180° 跳变时再叠加一段提速折角。
        config.MaxDirectionRateRadPerSec = 4.3F;
        config.DirectionRateGain = 0.0F;
        config.MaxDirectionRateLimitRadPerSec = 10.0F;
        constexpr float StepRadians{3.141592653589793F / 4.0F};
        for (std::size_t index{0U}; index < Names.size(); ++index)
        {
            std::uint32_t clipIndex{0U};
            bool found{false};
            for (std::size_t clip{0U}; clip < database.Clips.size(); ++clip)
            {
                if (database.Clips[clip].Name == Names[index])
                {
                    clipIndex = static_cast<std::uint32_t>(clip);
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                std::fprintf(stderr, "continuous locomotion: missing clip %s\n", Names[index]);
                config.Enabled = false;
                break;
            }
            config.ClipIndices[index] = clipIndex;
            config.DirectionsRadians[index] = static_cast<float>(index) * StepRadians;
        }
        InOutApp.MotionRuntime.SetLocomotionBlend(config);
        if (config.Enabled && InVerbose)
        {
            std::printf("continuous locomotion enabled: 8-way walk blend\n");
        }
        return config.Enabled;
    }

    /**
     * @brief 视觉循环与探针共用的唯一一步：移动 + 动画状态机。
     *
     * 这样 monkey 走的就是实际运行时的更新路径，而不是另写一套“函数测试”。
     */
    void TickLab(LabApp& InOutApp,
                 const Scene::SceneCollision& InCollision,
                 const Scene::Camera& InCamera,
                 const bool* InKeys,
                 float InDeltaSeconds,
                 const LabMoveConfig& InConfig,
                 bool InUseMotionMatching) noexcept
    {
        LabMoveConfig stepConfig{InConfig};
        if (!InUseMotionMatching)
        {
            // 状态机的方向切换是硬切；steering 只服务 MM 的连续转向。
            stepConfig.EnableVelocitySteering = false;
        }
        const bool hasMoveInput{InKeys[SDL_SCANCODE_W] || InKeys[SDL_SCANCODE_A] || InKeys[SDL_SCANCODE_D] ||
                                InKeys[SDL_SCANCODE_S]};
        const float speed{glm::length(Math::Vec3{InOutApp.Movement.Velocity.x, 0.0F, InOutApp.Movement.Velocity.z})};
        UpdateControlYaw(
            InOutApp.Movement, InCamera, InDeltaSeconds, stepConfig, (hasMoveInput != 0U) || (speed >= 0.20F));
        StepMovement(InOutApp.Movement, InCollision, InKeys, InDeltaSeconds, stepConfig);
        if (InUseMotionMatching && InOutApp.MotionMatchingReady)
        {
            TickMotionMatching(InOutApp, InCollision, InCamera, InDeltaSeconds, InConfig);
        }
        else
        {
            StepAnimationState(InOutApp, InCamera, InDeltaSeconds);
        }
    }

    /**
     * @brief 相机竖直跟随平滑探针：模拟台阶上下与高台落差，校验注视点不会单帧跳变。
     *
     * 只测 `SmoothFollowTarget` 的数学行为：台阶 0.18 m、平台落差 1.2 m；检查单 tick
     * 最大位移、0.5 s 后的残余误差和过冲。
     */
    [[nodiscard]] bool RunCameraFollowProbe() noexcept
    {
        constexpr float Dt{1.0F / 60.0F};
        constexpr float MaxAllowedStep{0.07F};
        struct Scenario
        {
            const char* Name;
            float StartY;
            float TargetY;
            float SettleLimit;
        };
        constexpr std::array<Scenario, 3> Scenarios{{
            {"stair_up", 1.0F, 1.18F, 0.01F},
            {"stair_down", 1.18F, 1.0F, 0.01F},
            {"platform_drop", 1.2F, 0.0F, 0.06F},
        }};

        bool ok{true};
        for (const Scenario& scenario : Scenarios)
        {
            Scene::CameraFollowState state{};
            Math::Vec3 target{0.0F, scenario.StartY, 0.0F};
            Math::Vec3 followed{Scene::SmoothFollowTarget(state, target, Dt)};
            float previous{followed.y};
            target.y = scenario.TargetY;
            float maxStep{0.0F};
            float settleError{0.0F};
            bool overshoot{false};
            for (int32_t tick{0}; tick < 120; ++tick)
            {
                followed = Scene::SmoothFollowTarget(state, target, Dt);
                const float step{std::fabs(followed.y - previous)};
                maxStep = std::max(maxStep, step);
                previous = followed.y;
                if (tick == 29)
                {
                    settleError = std::fabs(followed.y - scenario.TargetY);
                }
                if ((scenario.TargetY > scenario.StartY) && (followed.y > (scenario.TargetY + 1.0e-4F)))
                {
                    overshoot = true;
                }
                if ((scenario.TargetY < scenario.StartY) && (followed.y < (scenario.TargetY - 1.0e-4F)))
                {
                    overshoot = true;
                }
            }
            const bool scenarioOk{(maxStep <= MaxAllowedStep) && (settleError <= scenario.SettleLimit) && !overshoot};
            ok = ok && scenarioOk;
            std::printf("CAMERA_FOLLOW %s start=%.3f target=%.3f maxStep=%.4f settle=%.4f overshoot=%u %s\n",
                        scenario.Name,
                        static_cast<double>(scenario.StartY),
                        static_cast<double>(scenario.TargetY),
                        static_cast<double>(maxStep),
                        static_cast<double>(settleError),
                        overshoot ? 1U : 0U,
                        scenarioOk ? "PASS" : "FAIL");
        }
        std::printf("CAMERA_FOLLOW_PROBE %s\n", ok ? "OK" : "FAIL");
        return ok;
    }
}  // namespace Cbl::Demo::AnimationLab

namespace Cbl::Demo
{
    int RunAnimationLab(int argc, char** argv)
    {
        Options options{};
        for (int index{1}; index < argc; ++index)
        {
            if (std::strcmp(argv[index], "--help") == 0)
            {
                PrintUsage();
                return 0;
            }
        }
        if (!ParseOptions(argc, argv, options))
        {
            PrintUsage();
            return 2;
        }
        gUseInertialization = !options.CrossfadeTransition;
        gFootGrounding = options.FootGrounding;
        gFixedControlYaw = options.FixedControlYaw;
        gFixedControlYawSet = options.FixedControlYawSet;
        gCameraFreeze = options.CameraFreeze;
        gMoveTurnRate = options.MoveTurnRate;
        gFastTurnRate = options.FastTurnRate;
        if ((options.TerrainProbe || options.PredictionProbe) && !options.SceneSpecified)
        {
            // 两个探针都按测试地形的墙/台阶读数；未显式指定场景时自动切过去。
            options.Scene = LabScene::Course;
        }
        if (options.TerrainProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--terrain-probe requires --scene course\n");
            return 2;
        }
        if (options.PredictionProbe && (options.Scene != LabScene::Course))
        {
            std::fprintf(stderr, "--prediction-probe requires --scene course\n");
            return 2;
        }
        if (options.PredictionProbe && !options.MotionMatching)
        {
            std::fprintf(stderr, "--prediction-probe requires motion matching\n");
            return 2;
        }
        if (options.PredictionProbe && options.RootMotionAssets)
        {
            std::fprintf(stderr, "--prediction-probe requires input-driven movement (do not pass --rm)\n");
            return 2;
        }
        if (options.TerrainProbe && options.RootMotionAssets)
        {
            // 地形门禁按“输入积分”的固定位移标定；RM 路径的位置由片段 RootDelta 驱动，
            // 同样的 tick 数走不到同样的距离，读数只会误导。
            std::fprintf(stderr, "--terrain-probe requires input-driven movement (do not pass --rm)\n");
            return 2;
        }
        if (options.Headless && (options.ScreenshotPath != nullptr))
        {
            std::fprintf(stderr, "--screenshot requires visual mode (do not pass --headless)\n");
            return 2;
        }
        if (options.CameraFollowProbe)
        {
            return RunCameraFollowProbe() ? 0 : 3;
        }
        LabRecordingHeader replayHeader{};
        std::vector<LabReplaySample> replaySamples{};
        if (options.ReplayPath != nullptr)
        {
            if (!ReadLabRecording(options.ReplayPath, replayHeader, replaySamples))
            {
                std::fprintf(stderr, "replay: cannot read recording %s\n", options.ReplayPath);
                return 2;
            }
            // 回放沿用录制时的资产与运行配置，避免“同一输入、不同资产”造成的假差异。
            options.ModelPath = replayHeader.ModelPath;
            options.SupplementPath = replayHeader.SupplementPath;
            options.NoSupplement = replayHeader.NoSupplement;
            options.MotionMatching = replayHeader.MotionMatching;
            options.RootMotionAssets = replayHeader.RootMotion;
            options.NoRootMotionTurns = replayHeader.NoRootMotionTurns;
            options.DiagonalClips = replayHeader.Diagonal;
            options.PivotLock = replayHeader.PivotLock;
            options.Scene = replayHeader.Scene;
            options.MoveTurnRate = replayHeader.MoveTurnRate;
            options.FastTurnRate = replayHeader.FastTurnRate;
            gMoveTurnRate = options.MoveTurnRate;
            gFastTurnRate = options.FastTurnRate;
            gUseInertialization = replayHeader.Inertialization;
            if (replayHeader.FixedDeltaSeconds > 0.0F)
            {
                options.FixedDeltaSeconds = replayHeader.FixedDeltaSeconds;
            }
        }
        if (options.RootMotionAssets && !options.MotionMatching)
        {
            std::fprintf(stderr, "--rm requires motion matching (do not pass --no-mm)\n");
            return 2;
        }

        LabApp app{};
        if (!LoadLab(app, options))
        {
            return 1;
        }
        if (options.RecordSelfTest)
        {
            return RunRecordSelfTest(app) ? 0 : 3;
        }
        if (options.ReplayPath != nullptr)
        {
            return RunReplay(app, replayHeader, replaySamples) ? 0 : 3;
        }
        if (options.TerrainProbe)
        {
            return RunTerrainProbe(app, options) ? 0 : 3;
        }
        if (options.PredictionProbe)
        {
            return RunPredictionProbe(app, options) ? 0 : 3;
        }
        if (options.Monkey)
        {
            return RunMonkey(app, options) ? 0 : 3;
        }
        if (options.Steady)
        {
            return RunSteady(app, options) ? 0 : 3;
        }
        if (options.StopProbe)
        {
            return RunStopProbe(app) ? 0 : 3;
        }
        if (options.StartProbe)
        {
            return RunStartProbe(app) ? 0 : 3;
        }
        if (options.TransitionProbe)
        {
            return RunTransitionProbe(app) ? 0 : 3;
        }
        if (options.CostProbe)
        {
            return RunCostProbe(app) ? 0 : 3;
        }
        if (options.Spin)
        {
            return RunSpin(app) ? 0 : 3;
        }
        if (options.TurnProbe)
        {
            return RunTurnProbe(app) ? 0 : 3;
        }
        if (options.MovingTurnProbe)
        {
            return RunMovingTurnProbe(app) ? 0 : 3;
        }
        if (options.ReverseProbe)
        {
            return RunReverseProbe(app) ? 0 : 3;
        }
        if (options.CameraSpinProbe)
        {
            return RunCameraSpinProbe(app) ? 0 : 3;
        }
        if (options.ForeAftProbe)
        {
            return RunForeAftProbe(app) ? 0 : 3;
        }
        if (options.ContinuousProbe)
        {
            return RunContinuousProbe(app) ? 0 : 3;
        }
        if (options.Native8Probe)
        {
            return RunNative8Probe(app) ? 0 : 3;
        }
        if (options.OppositeProbe)
        {
            return RunOppositeProbe(app) ? 0 : 3;
        }
        if (options.Keyboard8WayProbe)
        {
            return RunKeyboard8WayProbe(app) ? 0 : 3;
        }
        if (options.Headless)
        {
            return RunHeadless(app, options) ? 0 : 1;
        }

        // 交互式展示默认打开测试地形：直接启动动画 Lab 就应该看到可走的墙、台阶与坡，而不是
        // 一块平地。所有探针 / headless / 回放在上面的分发里已经返回，读数仍按各自场景
        // （默认 flat）；--scene flat 显式回到平地，--scene full 仍是集成场景。
        if (!options.SceneSpecified && (app.SceneKind == LabScene::Flat))
        {
            app.Scene.BuildCourse();
            app.SceneKind = LabScene::Course;
            std::printf("scene: course (interactive default; pass --scene flat for flat ground)\n");
            (void)std::fflush(stdout);
        }

        const bool continuousEnabled{ConfigureContinuousLocomotion(app, options.Continuous)};
        if (!continuousEnabled && options.Continuous)
        {
            std::fprintf(stderr, "continuous locomotion unavailable; using single-clip gait\n");
        }

        Core::WindowConfig windowConfig{};
        windowConfig.Title = "CBL Animation Lab";
        windowConfig.Width = 1280;
        windowConfig.Height = 720;
        windowConfig.Hidden = options.Hidden;
        windowConfig.VSync = true;
        Core::Window window{windowConfig};
        if (!window.IsValid())
        {
            std::fprintf(stderr, "window/OpenGL initialization failed\n");
            return 1;
        }
        if (!app.SceneRenderer.Initialize(app.Scene))
        {
            std::fprintf(stderr, "scene renderer initialization failed\n");
            return 1;
        }
        if (!app.CharacterModel.Initialize(app.Asset))
        {
            std::fprintf(stderr, "skinned model initialization failed\n");
            return 1;
        }
        if (!app.TrajectoryDraw.Initialize())
        {
            std::fprintf(stderr, "debug draw initialization failed\n");
            return 1;
        }

        // 切到相对鼠标模式时，部分窗口后端会补发一次带大 xrel 的 warp motion；
        // 若不丢弃，启动瞬间会把相机/角色直接拧出 90°，随后再走 Walk，看起来就是踉跄。
        std::uint64_t mouseIgnoreUntilMs{SDL_GetTicks() + 150U};
        if (!options.Hidden)
        {
            (void)SDL_SetWindowRelativeMouseMode(window.GetHandle(), true);
        }

        Scene::Camera camera{};
        Scene::CameraFollowState cameraFollow{};
        camera.SetDistance(options.CameraDistance);
        camera.SetOrbitAngles(options.CameraYaw, options.CameraPitch);
        app.Movement.Position = options.Spawn;
        SnapSpawnToGround(app);
        camera.SetTarget(Scene::SmoothFollowTarget(
            cameraFollow, {app.Movement.Position.x, app.Movement.Position.y + 1.0F, app.Movement.Position.z}, 0.0F));
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        app.Movement.Yaw = std::atan2(initialView.x, initialView.z);

        const LabMoveConfig moveConfig{MakeMoveConfig(app.RootMotionDriven)};

        // 输入录制从启动第一帧开始；F9 落盘并把路径放进剪贴板，--replay 可逐帧复现。
        LabRecorder recorder{};
        recorder.Header.ModelPath = app.ModelPath;
        recorder.Header.SupplementPath = app.SupplementPath;
        recorder.Header.NoSupplement = options.NoSupplement;
        recorder.Header.MotionMatching = options.MotionMatching;
        recorder.Header.RootMotion = options.RootMotionAssets;
        recorder.Header.NoRootMotionTurns = options.NoRootMotionTurns;
        recorder.Header.Diagonal = options.DiagonalClips;
        recorder.Header.PivotLock = options.PivotLock;
        recorder.Header.Scene = app.SceneKind;
        recorder.Header.MoveTurnRate = app.MoveTurnRate;
        recorder.Header.FastTurnRate = app.FastTurnRate;
        recorder.Header.Inertialization = gUseInertialization;
        recorder.Header.Continuous = continuousEnabled;
        recorder.Header.FixedDeltaSeconds = options.FixedDeltaSeconds;
        std::string savedRecordingPath{};
        std::uint64_t savedRecordingUntilMs{0U};
        bool recordingSavedManually{false};
        if (!options.Hidden)
        {
            if (OpenStreamingRecording(recorder))
            {
                std::printf("ANIM_RECORDING %s\n", recorder.Path.c_str());
                std::printf("ANIM_RECORDING_SUMMARY %s.summary.txt\n", recorder.Path.c_str());
            }
            else
            {
                std::printf("ANIM_RECORDING_OPEN_FAILED\n");
            }
        }
        const auto saveRecording = [&]() -> void
        {
            if (recorder.File != nullptr)
            {
                // 已经在逐 tick 落盘；F9 只强制 flush、刷新统计并复制路径。
                std::fflush(recorder.File);
                WriteRecordingSummary(recorder, app, false);
                recordingSavedManually = true;
                savedRecordingPath = recorder.Path;
                savedRecordingUntilMs = SDL_GetTicks() + 8000U;
                (void)SDL_SetClipboardText(recorder.Path.c_str());
                std::printf("ANIM_RECORD_FLUSHED %s (path copied to clipboard, samples=%zu)\n",
                            recorder.Path.c_str(),
                            recorder.Samples.size());
                (void)std::fflush(stdout);
                return;
            }
            std::string path{};
            if (!SaveLabRecording(recorder, app, std::string{}, path))
            {
                std::printf("ANIM_RECORD_SAVE_FAILED samples=%zu\n", recorder.Samples.size());
                (void)std::fflush(stdout);
                return;
            }
            recordingSavedManually = true;
            savedRecordingPath = path;
            savedRecordingUntilMs = SDL_GetTicks() + 8000U;
            (void)SDL_SetClipboardText(path.c_str());
            std::printf("ANIM_RECORD_SAVED %s (path copied to clipboard, samples=%zu)\n",
                        path.c_str(),
                        recorder.Samples.size());
            (void)std::fflush(stdout);
        };
        std::printf("ANIM_RECORD_HINT recording+summary start automatically under Build/out/recordings; "
                    "F9 only flushes and copies the CSV path\n");
        (void)std::fflush(stdout);

        // 手柄左摇杆直接映射为连续方向/速度，驱动 8 段 Walk 混合；无手柄时退回键盘。
        SDL_Gamepad* gamepad{nullptr};
        const auto openFirstGamepad = [&gamepad]() noexcept
        {
            int count{0};
            SDL_JoystickID* ids{SDL_GetGamepads(&count)};
            if (ids != nullptr)
            {
                if (count > 0)
                {
                    gamepad = SDL_OpenGamepad(ids[0]);
                }
                SDL_free(ids);
            }
        };
        openFirstGamepad();

        bool running{true};
        float accumulator{0.0F};
        int32_t renderedFrames{0};
        std::uint64_t previousCounter{SDL_GetPerformanceCounter()};
        std::array<bool, SDL_SCANCODE_COUNT> autoWalkKeys{};
        autoWalkKeys[SDL_SCANCODE_W] = true;
        std::array<bool, SDL_SCANCODE_COUNT> autoSpinKeys{};
        std::array<bool, SDL_SCANCODE_COUNT> autoTurnKeys{};
        std::array<bool, SDL_SCANCODE_COUNT> autoMoveTurnKeys{};
        autoMoveTurnKeys[SDL_SCANCODE_W] = true;
        float autoMoveTurnYaw{options.CameraYaw};
        std::uint32_t autoSpinTick{0U};
        float autoSpinYaw{0.0F};
        constexpr std::array<int, 9> AutoSpinActions{0, 1, 2, 3, 4, 5, 6, 7, 8};

        while (running)
        {
            SDL_Event event{};
            while (SDL_PollEvent(&event))
            {
                if (event.type == SDL_EVENT_QUIT)
                {
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0) &&
                         (event.key.key == SDLK_ESCAPE))
                {
                    running = false;
                }
                else if ((event.type == SDL_EVENT_KEY_DOWN) && (event.key.repeat == 0) && (event.key.key == SDLK_F9))
                {
                    saveRecording();
                }
                else if (event.type == SDL_EVENT_MOUSE_MOTION)
                {
                    if (SDL_GetTicks() >= mouseIgnoreUntilMs)
                    {
                        camera.Orbit(static_cast<float>(event.motion.xrel) * 0.006F,
                                     static_cast<float>(event.motion.yrel) * 0.006F);
                    }
                }
                else if (event.type == SDL_EVENT_WINDOW_FOCUS_GAINED)
                {
                    if (!options.Hidden)
                    {
                        (void)SDL_SetWindowRelativeMouseMode(window.GetHandle(), true);
                        mouseIgnoreUntilMs = SDL_GetTicks() + 150U;
                    }
                }
                else if (event.type == SDL_EVENT_MOUSE_WHEEL)
                {
                    camera.Zoom(1.0F + (event.wheel.y * 0.10F));
                }
                else if (event.type == SDL_EVENT_GAMEPAD_ADDED)
                {
                    if (gamepad == nullptr)
                    {
                        gamepad = SDL_OpenGamepad(event.gdevice.which);
                    }
                }
                else if (event.type == SDL_EVENT_GAMEPAD_REMOVED)
                {
                    if ((gamepad != nullptr) && (SDL_GetGamepadID(gamepad) == event.gdevice.which))
                    {
                        SDL_CloseGamepad(gamepad);
                        gamepad = nullptr;
                    }
                }
            }

            const std::uint64_t now{SDL_GetPerformanceCounter()};
            const float wallDelta{static_cast<float>(now - previousCounter) /
                                  static_cast<float>(SDL_GetPerformanceFrequency())};
            previousCounter = now;

            if (options.AutoSpin)
            {
                if ((autoSpinTick % 8U) == 0U)
                {
                    const int action{AutoSpinActions[(autoSpinTick / 8U) % AutoSpinActions.size()]};
                    autoSpinKeys.fill(false);
                    autoSpinKeys[SDL_SCANCODE_W] = (action == 0) || (action == 1) || (action == 7);
                    autoSpinKeys[SDL_SCANCODE_S] = (action == 3) || (action == 4) || (action == 5);
                    autoSpinKeys[SDL_SCANCODE_A] = (action == 5) || (action == 6) || (action == 7);
                    autoSpinKeys[SDL_SCANCODE_D] = (action == 1) || (action == 2) || (action == 3);
                }
                autoSpinYaw += 0.02F;
                if ((autoSpinTick > 0U) && ((autoSpinTick % 90U) == 0U))
                {
                    autoSpinYaw += (((autoSpinTick / 90U) % 2U) == 0U) ? 1.45F : -1.45F;
                }
                camera.SetOrbitAngles(autoSpinYaw, 0.0F);
                ++autoSpinTick;
            }
            if (options.AutoTurn)
            {
                constexpr float Pi{3.141592653589793F};
                const float bodyYaw{std::atan2(initialView.x, initialView.z)};
                const float targetView{bodyYaw + (Pi * 0.5F)};
                camera.SetOrbitAngles(-(targetView + (Pi * 0.5F)), 0.0F);
            }
            if (options.AutoMoveTurn)
            {
                // 4 rad/s 的持续转向：刚好在角色快速转向上限以内，用来人工看移动转向。
                constexpr float PanRateRadPerSec{4.0F};
                autoMoveTurnYaw += PanRateRadPerSec * wallDelta;
                camera.SetOrbitAngles(autoMoveTurnYaw, 0.20F);
            }
            bool analogValid{false};
            glm::vec2 analogInput{0.0F, 0.0F};
            if (gamepad != nullptr)
            {
                constexpr float AxisMax{32767.0F};
                const float forward{-static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTY)) / AxisMax};
                const float right{static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTX)) / AxisMax};
                if (((forward * forward) + (right * right)) > 0.04F)
                {
                    analogValid = true;
                    analogInput = {forward, right};
                }
            }
            app.Movement.AnalogValid = analogValid;
            if (analogValid)
            {
                app.Movement.AnalogInput = analogInput;
            }
            const bool* keys{options.AutoMoveTurn
                                 ? autoMoveTurnKeys.data()
                                 : (options.AutoTurn
                                        ? autoTurnKeys.data()
                                        : (options.AutoSpin ? autoSpinKeys.data()
                                                            : (options.AutoWalk ? autoWalkKeys.data()
                                                                                : SDL_GetKeyboardState(nullptr))))};
            accumulator += std::clamp(wallDelta, 0.0F, 0.1F);
            std::uint32_t steps{0U};
            while ((accumulator >= options.FixedDeltaSeconds) && (steps < 6U))
            {
                accumulator -= options.FixedDeltaSeconds;
                TickLab(app,
                        app.Scene.GetCollision(),
                        camera,
                        keys,
                        options.FixedDeltaSeconds,
                        moveConfig,
                        options.MotionMatching);
                // 只平滑注视点高度：楼梯/台阶的根高度阶跃不再直接带起画面，
                // 水平方向仍即时跟随，避免角色走出画面。
                camera.SetTarget(Scene::SmoothFollowTarget(
                    cameraFollow,
                    {app.Movement.Position.x, app.Movement.Position.y + 1.0F, app.Movement.Position.z},
                    options.FixedDeltaSeconds));
                RecordLabSample(recorder, app, camera, keys);
                ++steps;
            }
            if (!(options.MotionMatching && app.MotionMatchingReady))
            {
                app.Player.Evaluate(app.JointMatrices);
            }

            const Math::Mat4 model{MakeModelTransform(app.Movement)};
            char windowTitle[256]{};
            if (!savedRecordingPath.empty() && (SDL_GetTicks() < savedRecordingUntilMs))
            {
                const std::string fileName{std::filesystem::path(savedRecordingPath).filename().string()};
                std::snprintf(windowTitle, sizeof(windowTitle), "CBL Animation Lab | REC SAVED | %s", fileName.c_str());
            }
            else
            {
                // 标题里带 WASD 掩码：截图/录像本身就能看出当时按了什么。
                char keyLabel[8]{};
                std::snprintf(keyLabel,
                              sizeof(keyLabel),
                              "%c%c%c%c",
                              keys[SDL_SCANCODE_W] ? 'W' : '-',
                              keys[SDL_SCANCODE_A] ? 'A' : '-',
                              keys[SDL_SCANCODE_D] ? 'D' : '-',
                              keys[SDL_SCANCODE_S] ? 'S' : '-');
                // bv = 身体相对原始视角；cv = 控制帧相对原始视角（相机甩得比角色快时 cv 变大）；
                // vb = 速度相对身体。动画只看控制帧，相机可以自由绕到正面做检查。
                const Math::Vec3 viewDir{camera.GetForwardDirection()};
                const float viewYaw{std::atan2(viewDir.x, viewDir.z)};
                const float bodyView{std::remainder(app.Movement.Yaw - viewYaw, 6.2831853F) * 57.2957795F};
                const float controlView{std::remainder(app.Movement.ControlYaw - viewYaw, 6.2831853F) * 57.2957795F};
                const float velocityYaw{std::atan2(app.Movement.Velocity.x, app.Movement.Velocity.z)};
                const float velocityBody{std::remainder(velocityYaw - app.Movement.Yaw, 6.2831853F) * 57.2957795F};
                char predictionLabel[32]{};
                if (app.LastPrediction.HeadOnBlocked)
                {
                    std::snprintf(predictionLabel,
                                  sizeof(predictionLabel),
                                  "blocked %.2fs",
                                  static_cast<double>(app.LastPrediction.FirstContactTimeSeconds));
                }
                else if (app.LastPrediction.FirstContactTimeSeconds >= 0.0F)
                {
                    std::snprintf(predictionLabel,
                                  sizeof(predictionLabel),
                                  "slide %.2fs",
                                  static_cast<double>(app.LastPrediction.FirstContactTimeSeconds));
                }
                else
                {
                    std::snprintf(predictionLabel, sizeof(predictionLabel), "free");
                }
                std::snprintf(windowTitle,
                              sizeof(windowTitle),
                              "CBL Animation Lab | %s | keys %s | bv %+.0f cv %+.0f vb %+.0f | cost %.3f | blend %.2f "
                              "| pred %s | REC",
                              CurrentClipName(app),
                              keyLabel,
                              static_cast<double>(bodyView),
                              static_cast<double>(controlView),
                              static_cast<double>(velocityBody),
                              static_cast<double>(app.MotionReport.Cost),
                              static_cast<double>(app.MotionReport.TransitionWeight),
                              predictionLabel);
            }
            SDL_SetWindowTitle(window.GetHandle(), windowTitle);

            int width{0};
            int height{0};
            SDL_GetWindowSizeInPixels(window.GetHandle(), &width, &height);
            glViewport(0, 0, std::max(width, 1), std::max(height, 1));
            glClearColor(0.055F, 0.065F, 0.085F, 1.0F);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST);

            app.SceneRenderer.Render(camera, width, height);
            const Math::Mat4 viewProjection{camera.GetProjectionMatrix(static_cast<float>(std::max(width, 1)) /
                                                                       static_cast<float>(std::max(height, 1))) *
                                            camera.GetViewMatrix()};
            if (app.CharacterModel.IsReady())
            {
                app.CharacterModel.SetJointMatrices(app.JointMatrices);
                app.CharacterModel.Render(model, viewProjection);
            }

            app.TrajectoryDraw.BeginFrame();
            app.TrajectoryDraw.SetDepthTestEnabled(false);
            if (options.DrawFootGrounding && app.MotionMatchingReady)
            {
                DrawFootGrounding(app.TrajectoryDraw, app.GroundingDebug);
            }
            if (options.DrawTrajectory && app.MotionMatchingReady)
            {
                DrawMotionTrajectory(app.TrajectoryDraw,
                                     app.MotionQuery,
                                     app.MotionReport,
                                     app.MotionRuntime.GetDatabase(),
                                     app.LastPrediction);
            }
            app.TrajectoryDraw.Submit(viewProjection);

            ++renderedFrames;
            const bool finish{(options.FrameLimit > 0) && (renderedFrames >= options.FrameLimit)};
            if ((options.ScreenshotPath != nullptr) && finish)
            {
                if (!Core::CaptureScreenshot(options.ScreenshotPath, width, height))
                {
                    std::fprintf(stderr, "screenshot failed: %s\n", options.ScreenshotPath);
                    running = false;
                    break;
                }
            }
            window.SwapBuffers();
            if (finish)
            {
                running = false;
            }
        }

        if (gamepad != nullptr)
        {
            SDL_CloseGamepad(gamepad);
            gamepad = nullptr;
        }

        // 正常退出时写 final summary 并关流；CSV 已经逐 tick 落盘，杀进程也不会丢整段。
        if (recorder.File != nullptr)
        {
            CloseStreamingRecording(recorder, app);
            (void)SDL_SetClipboardText(recorder.Path.c_str());
            std::printf("ANIM_RECORDING_FINAL %s (samples=%zu, path copied to clipboard)\n",
                        recorder.Path.c_str(),
                        recorder.Samples.size());
        }
        else if (!recordingSavedManually && !options.Hidden && !recorder.Samples.empty())
        {
            std::string path{};
            if (SaveLabRecording(recorder, app, std::string{}, path))
            {
                (void)SDL_SetClipboardText(path.c_str());
                std::printf("ANIM_RECORD_AUTOSAVED %s (samples=%zu, path copied to clipboard)\n",
                            path.c_str(),
                            recorder.Samples.size());
            }
        }

        std::printf("ANIM_IDLE clip=%s frames=%d time=%.3f pos=(%.2f,%.2f,%.2f)\n",
                    CurrentClipName(app),
                    renderedFrames,
                    static_cast<double>(app.Player.GetTime()),
                    static_cast<double>(app.Movement.Position.x),
                    static_cast<double>(app.Movement.Position.y),
                    static_cast<double>(app.Movement.Position.z));
        return 0;
    }
}  // namespace Cbl::Demo
