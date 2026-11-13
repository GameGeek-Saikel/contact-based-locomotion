// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootLock.cpp
 * @brief 两骨 IK 与脚锁状态机实现。
 */

#include <Animation/FootLock.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    using namespace Cbl::Anim;

    [[nodiscard]] Vec3 FootReference(const Pose& InPose, const FootDefinition& InFoot) noexcept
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

    [[nodiscard]] Vec3 RotateYaw(float InYaw, const Vec3& InValue) noexcept
    {
        return Rotate(FromAxisAngle(UpAxis, InYaw), InValue);
    }

    /** 模型空间 -> 世界空间；脚锁锚点必须存世界，否则角色前进时锚点会跟着模型走。 */
    [[nodiscard]] Vec3 ToWorld(const MotionQuery& InQuery, const Vec3& InModel) noexcept
    {
        return InQuery.Position + RotateYaw(InQuery.Yaw, InModel);
    }

    [[nodiscard]] Vec3 ToModel(const MotionQuery& InQuery, const Vec3& InWorld) noexcept
    {
        return RotateYaw(-InQuery.Yaw, InWorld - InQuery.Position);
    }

    [[nodiscard]] Vec3 DirectionToWorld(const MotionQuery& InQuery, const Vec3& InModel) noexcept
    {
        return RotateYaw(InQuery.Yaw, InModel);
    }

    [[nodiscard]] Vec3 DirectionToModel(const MotionQuery& InQuery, const Vec3& InWorld) noexcept
    {
        return RotateYaw(-InQuery.Yaw, InWorld);
    }

    [[nodiscard]] const SupportPlane* FindFootSupport(const MotionQuery& InQuery, std::uint32_t InFoot) noexcept
    {
        const SupportPlane* best{nullptr};
        for (std::uint32_t index{0U}; index < InQuery.SupportCount; ++index)
        {
            const SupportPlane& support{InQuery.Supports[index]};
            if ((support.FootIndex == InFoot) && HasSupportFlag(support.Flags, SupportPlaneFlag::Confirmed))
            {
                best = &support;
                if (HasSupportFlag(support.Flags, SupportPlaneFlag::Toe))
                {
                    return best;
                }
            }
        }
        return best;
    }

    [[nodiscard]] Quat JointGlobalRotation(const Pose& InPose, std::int32_t InJoint) noexcept
    {
        if ((InJoint < 0) || (InJoint >= static_cast<std::int32_t>(InPose.Global.size())))
        {
            return Quat{};
        }
        return Normalize(InPose.Global[static_cast<std::size_t>(InJoint)].Rotation);
    }

    [[nodiscard]] float KneeAngle(float InL1, float InL2, float InDistance) noexcept
    {
        const float cosine{((InL1 * InL1) + (InL2 * InL2) - (InDistance * InDistance)) / (2.0F * InL1 * InL2)};
        return std::acos(Clamp(cosine, -1.0F, 1.0F));
    }
}  // namespace

namespace Cbl::Anim
{
    bool SolveTwoBoneIk(Pose& InOutPose,
                        const Skeleton& InSkeleton,
                        const FootDefinition& InFoot,
                        const Vec3& InTargetModel,
                        const FootLockConfig& InConfig,
                        bool* OutClamped,
                        const Vec3* InPole) noexcept
    {
        if (OutClamped != nullptr)
        {
            *OutClamped = false;
        }
        if (!InSkeleton.IsFootValid(InFoot) || (InFoot.Toe < 0 && InFoot.Heel < 0))
        {
            return false;
        }
        if ((InFoot.Hip >= static_cast<std::int32_t>(InOutPose.Global.size())) ||
            (InFoot.Knee >= static_cast<std::int32_t>(InOutPose.Global.size())) ||
            (InFoot.Ankle >= static_cast<std::int32_t>(InOutPose.Global.size())))
        {
            return false;
        }

        const Vec3 hip{InOutPose.JointPosition(InFoot.Hip)};
        const Vec3 knee{InOutPose.JointPosition(InFoot.Knee)};
        const Vec3 ankle{InOutPose.JointPosition(InFoot.Ankle)};
        const Vec3 reference{FootReference(InOutPose, InFoot)};
        const Vec3 ankleOffset{ankle - reference};
        Vec3 target{InTargetModel + ankleOffset};

        const float l1{Length(knee - hip)};
        const float l2{Length(ankle - knee)};
        if (!(l1 > 1.0e-5F) || !(l2 > 1.0e-5F))
        {
            return false;
        }

        Vec3 axisVector{target - hip};
        float distance{Length(axisVector)};
        const float minimumDistance{std::max(std::fabs(l1 - l2) + 1.0e-4F, 0.10F * (l1 + l2))};
        const float maximumDistance{(l1 + l2) * Clamp(InConfig.MaxReachScale, 0.1F, 0.995F)};
        bool clamped{false};
        float clampAmount{0.0F};
        if (distance > maximumDistance)
        {
            clampAmount = distance - maximumDistance;
            target = hip + (axisVector * (maximumDistance / distance));
            clamped = true;
        }
        else if (distance < minimumDistance)
        {
            clampAmount = minimumDistance - distance;
            const Vec3 direction{(distance > 1.0e-5F) ? (axisVector * (1.0F / distance)) : Vec3{0.0F, 0.0F, 1.0F}};
            target = hip + (direction * minimumDistance);
            clamped = true;
        }
        if (clamped)
        {
            axisVector = target - hip;
            distance = Length(axisVector);
            // 毫米级夹紧不改变姿态质量，不升级为质量标记；超过 2 mm 才报告。
            if ((OutClamped != nullptr) && (clampAmount > 0.002F))
            {
                *OutClamped = true;
            }
        }
        if (!(distance > 1.0e-5F))
        {
            return false;
        }

        const float kneeAngle{KneeAngle(l1, l2, distance)};
        constexpr float MinKneeAngle{0.13F};
        constexpr float MaxKneeAngle{2.96705973F};
        if ((kneeAngle < MinKneeAngle) || (kneeAngle > MaxKneeAngle))
        {
            return false;
        }

        const Vec3 axisHat{axisVector * (1.0F / distance)};
        // 用当前膝盖方向作极向量，保持动画原本的膝盖弯曲平面；但腿接近伸直时
        // kneeOffset 几乎与髋→踝轴共线，投影后的极点方向被毫米级噪声主导，相邻
        // 两帧可能翻到另一侧——显示姿态里就是膝盖每秒数百 m/s² 的抖动。这里让
        // 模型前向（姿态空间恒定）随伸直程度**平滑**接管极点：阈值处没有方向
        // 硬切换，噪声权重随腿伸直连续降到 0，膝盖不会在两帧之间翻面。
        const Vec3 kneeOffset{knee - hip};
        Vec3 pole{(InPole != nullptr) ? *InPole : kneeOffset};
        pole -= axisHat * Dot(pole, axisHat);
        constexpr Vec3 ModelForward{0.0F, 0.0F, 1.0F};
        Vec3 forwardPole{ModelForward - (axisHat * Dot(ModelForward, axisHat))};
        if (LengthSquared(forwardPole) < 1.0e-6F)
        {
            constexpr Vec3 ModelRight{1.0F, 0.0F, 0.0F};
            forwardPole = ModelRight - (axisHat * Dot(ModelRight, axisHat));
        }
        const Vec3 forwardDirection{Normalize(forwardPole, ModelForward)};
        const float poleLength{std::sqrt(LengthSquared(pole))};
        const float strongPole{0.30F * l1};
        const float weakPole{0.08F * l1};
        const float forwardWeight{
            Clamp((strongPole - poleLength) / std::max(strongPole - weakPole, 1.0e-5F), 0.0F, 1.0F)};
        const Vec3 kneeDirection{(poleLength > 1.0e-5F) ? (pole * (1.0F / poleLength)) : forwardDirection};
        pole =
            Normalize((kneeDirection * (1.0F - forwardWeight)) + (forwardDirection * forwardWeight), forwardDirection);

        const float cosineHip{((l1 * l1) + (distance * distance) - (l2 * l2)) / (2.0F * l1 * distance)};
        const float sineHip{std::sqrt(std::max(0.0F, 1.0F - (cosineHip * cosineHip)))};
        const Vec3 kneeNew{hip + (axisHat * (l1 * cosineHip)) + (pole * (l1 * sineHip))};

        const Quat hipNow{JointGlobalRotation(InOutPose, InFoot.Hip)};
        const Quat kneeNow{JointGlobalRotation(InOutPose, InFoot.Knee)};
        const Quat ankleNow{JointGlobalRotation(InOutPose, InFoot.Ankle)};
        const std::int32_t hipParent{InSkeleton.Joints[static_cast<std::size_t>(InFoot.Hip)].Parent};
        const Quat hipParentRotation{JointGlobalRotation(InOutPose, hipParent)};

        const Quat deltaThigh{FromToRotation(Normalize(knee - hip), Normalize(kneeNew - hip))};
        const Quat hipGlobalNew{Normalize(deltaThigh * hipNow)};
        const Quat deltaCalf{FromToRotation(Normalize(ankle - knee), Normalize(target - kneeNew))};
        const Quat kneeGlobalNew{Normalize(deltaCalf * kneeNow)};

        InOutPose.Local[static_cast<std::size_t>(InFoot.Hip)].Rotation =
            Normalize(Inverse(hipParentRotation) * hipGlobalNew);
        InOutPose.Local[static_cast<std::size_t>(InFoot.Knee)].Rotation =
            Normalize(Inverse(hipGlobalNew) * kneeGlobalNew);
        InOutPose.Local[static_cast<std::size_t>(InFoot.Ankle)].Rotation = Normalize(Inverse(kneeGlobalNew) * ankleNow);
        return true;
    }

    void FootLockSolver::Initialize(std::uint32_t InFootCount)
    {
        FootCount = std::min(InFootCount, MaxFeet);
        States.fill(FootLockState{});
    }

    void FootLockSolver::Reset() noexcept
    {
        States.fill(FootLockState{});
    }

    const FootLockState& FootLockSolver::GetState(std::uint32_t InFoot) const noexcept
    {
        return States[std::min(InFoot, MaxFeet - 1U)];
    }

    void FootLockSolver::Tick(Pose& InOutPose,
                              const Skeleton& InSkeleton,
                              const MotionFrame& InFrame,
                              const MotionQuery& InQuery,
                              float InDeltaSeconds,
                              bool InClipChanged,
                              bool InTeleport,
                              const FootLockConfig& InConfig,
                              std::array<FootReport, MaxFeet>& OutReports,
                              std::uint32_t& OutFootCount,
                              bool InAllowPlant) noexcept
    {
        // 每 tick 的生效足数只取局部值：成员 FootCount 是 Initialize/ReadState 定下的容量。
        // 一旦把单帧的 FootCount 折进成员，某一帧为 0 就会把它永久打成 0——脚锁在本次运行内
        // 彻底失效，且 MotionReport 只报 FootCount=0，不产生任何质量标记。
        const std::uint32_t footCount{std::min<std::uint32_t>({FootCount,
                                                               static_cast<std::uint32_t>(InSkeleton.Feet.size()),
                                                               static_cast<std::uint32_t>(InFrame.FootCount),
                                                               MaxFeet})};
        OutFootCount = footCount;
        for (FootReport& report : OutReports)
        {
            report = FootReport{};
        }
        if (footCount == 0U)
        {
            return;
        }

        if (!InAllowPlant)
        {
            // 程序化 turn 片段没有 authored 接触相；强制种植只会产生不可达/夹紧。
            // 仍然填充 FootReport，保证 HUD/桥接看到完整足数。
            for (std::uint32_t foot{0U}; foot < footCount; ++foot)
            {
                FootLockState& state{States[foot]};
                state.Phase = FootLockPhase::Swing;
                state.Release = ReleaseReason::None;
                state.HasAnchor = false;
                state.Blend = 0.0F;
                FootReport& report{OutReports[foot]};
                report.Phase = (foot < InFrame.FootCount) ? InFrame.Feet[foot].Phase : FootPhase::None;
                report.LockPhase = FootLockPhase::Swing;
                report.Flags = (FindFootSupport(InQuery, foot) != nullptr) ? 2U : 0U;
                report.Anchor = InFrame.Feet[foot].PositionLocal;
                report.PlantedPoint = report.Anchor;
                report.GroundNormal = UpAxis;
            }
            return;
        }

        if (InTeleport)
        {
            Reset();
        }

        bool anyIk{false};
        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            bool targetClamped{false};
            FootLockState& state{States[footIndex]};
            const FootDefinition& foot{InSkeleton.Feet[footIndex]};
            const Vec3 reference{FootReference(InOutPose, foot)};
            const Vec3 referenceWorld{ToWorld(InQuery, reference)};
            const SupportPlane* support{(InQuery.Grounded != 0U) ? FindFootSupport(InQuery, footIndex) : nullptr};
            const FootPhase animationPhase{(footIndex < InFrame.FootCount) ? InFrame.Feet[footIndex].Phase
                                                                           : FootPhase::None};

            if (InClipChanged)
            {
                // 片段切换时不能把锚点瞬间丢掉：脚锁的 IK 偏移不在 MM 过渡里，
                // Blend 直接归零会让脚从锚点弹回动画位置——看起来就是“过渡丢失、
                // 动画硬切”。改为进入 Release，按 ReleaseDuration 渐出到新片段的
                // 脚位；渐出期间保持 HasAnchor，避免同一 tick 又被重新种植。
                if (state.HasAnchor)
                {
                    state.Phase = FootLockPhase::Release;
                    state.Release = ReleaseReason::ClipSwitch;
                    state.ReleaseSeconds = 0.0F;
                    state.Blend = 1.0F;
                }
                else
                {
                    state.Phase = FootLockPhase::Swing;
                    state.Release = ReleaseReason::ClipSwitch;
                    state.Blend = 0.0F;
                }
            }

            if (!state.HasAnchor)
            {
                if ((support != nullptr) && (animationPhase == FootPhase::Support))
                {
                    const Vec3 supportPointWorld{ToWorld(InQuery, support->Point)};
                    const Vec3 supportNormalWorld{Normalize(DirectionToWorld(InQuery, support->Normal), UpAxis)};
                    const Plane plane{MakePlane(supportPointWorld, supportNormalWorld)};
                    const float distance{std::fabs(SignedDistance(plane, referenceWorld))};
                    if (distance <= InConfig.PlantHeight)
                    {
                        state.Phase = FootLockPhase::Planted;
                        state.Release = ReleaseReason::None;
                        state.AnchorWorld = ProjectOnPlane(plane, referenceWorld);
                        state.Anchor = ToModel(InQuery, state.AnchorWorld);
                        state.GroundNormalWorld = supportNormalWorld;
                        state.GroundNormal = DirectionToModel(InQuery, state.GroundNormalWorld);
                        state.GroundOffset = MakePlane(state.Anchor, state.GroundNormal).Offset;
                        state.PlatformVelocity = support->Velocity;
                        state.Blend = 1.0F;
                        state.PlantedSeconds = 0.0F;
                        state.ReleaseSeconds = 0.0F;
                        state.HasAnchor = true;
                    }
                }
                if (!state.HasAnchor)
                {
                    state.Phase =
                        (animationPhase == FootPhase::Support) ? FootLockPhase::Pending : FootLockPhase::Swing;
                }
            }

            if (state.HasAnchor)
            {
                // 锚点在世界空间推进，再换算回当前模型空间给 IK 使用。
                // 这样角色前进/转向时脚仍钉在原来的世界接触点，而不是跟着模型滑走。
                state.AnchorWorld += state.PlatformVelocity * InDeltaSeconds;
                state.Anchor = ToModel(InQuery, state.AnchorWorld);
                state.GroundNormal = DirectionToModel(InQuery, state.GroundNormalWorld);
                state.GroundOffset = MakePlane(state.Anchor, state.GroundNormal).Offset;
                state.PlantedSeconds += InDeltaSeconds;

                bool release{false};
                ReleaseReason reason{ReleaseReason::None};
                if (support == nullptr)
                {
                    release = true;
                    reason = ReleaseReason::SupportLost;
                }
                else if (animationPhase == FootPhase::Swing)
                {
                    release = true;
                    reason = ReleaseReason::SupportLost;
                }
                else if (Length(Vec3{referenceWorld.X - state.AnchorWorld.X,
                                     0.0F,
                                     referenceWorld.Z - state.AnchorWorld.Z}) > InConfig.BreakDistance)
                {
                    release = true;
                    reason = ReleaseReason::Distance;
                }
                else if (Dot(state.GroundNormalWorld, UpAxis) < std::cos(InConfig.MaxNormalAngleRadians))
                {
                    release = true;
                    reason = ReleaseReason::Normal;
                }
                else if (Length(InFrame.RootDelta) > InConfig.MaxRootDelta)
                {
                    release = true;
                    reason = ReleaseReason::RootDelta;
                }
                else if (state.PlantedSeconds > InConfig.TimeoutSeconds)
                {
                    release = true;
                    reason = ReleaseReason::Timeout;
                }

                if (release && (state.Phase != FootLockPhase::Release))
                {
                    state.Phase = FootLockPhase::Release;
                    state.Release = reason;
                    state.ReleaseSeconds = 0.0F;
                    state.Blend = 1.0F;
                }

                if (state.Phase == FootLockPhase::Release)
                {
                    state.ReleaseSeconds += InDeltaSeconds;
                    state.Blend =
                        1.0F - Clamp(state.ReleaseSeconds / std::max(InConfig.ReleaseDuration, 1.0e-3F), 0.0F, 1.0F);
                    if (state.Blend <= 0.0F)
                    {
                        state.Phase = FootLockPhase::Swing;
                        state.HasAnchor = false;
                        state.Blend = 0.0F;
                    }
                }

                if (state.HasAnchor)
                {
                    Vec3 target{(state.Phase == FootLockPhase::Planted) ? state.Anchor
                                                                        : Lerp(reference, state.Anchor, state.Blend)};
                    // 只锁水平位移，垂直方向保留动画的踝高/足 roll。
                    // 若把鞋底硬压到支撑面，腿在支撑相末端会长期处于最大伸展，
                    // IK 每帧夹紧并把“种植脚”拖着走（实测 1.9–7.6 m/s）。
                    target.Y = reference.Y;
                    if (SolveTwoBoneIk(InOutPose, InSkeleton, foot, target, InConfig, &targetClamped))
                    {
                        anyIk = true;
                        // 目标不可达时保持世界锚点不动，让 IK 在最大伸展处夹紧。
                        // 旧实现把锚点改写到当前脚位置，支撑脚会跟着动画滑走；
                        // 在 1.6 m/s 行走中实测“种植脚”速度可达 7.5 m/s。
                        state.Phase =
                            (state.Phase == FootLockPhase::Release) ? FootLockPhase::Release : FootLockPhase::Planted;
                    }
                    else
                    {
                        state.Phase = FootLockPhase::Release;
                        state.Release = ReleaseReason::Unreachable;
                        state.Blend = 0.0F;
                        state.HasAnchor = false;
                    }
                }
            }

            FootReport& report{OutReports[footIndex]};
            report.LockPhase = state.Phase;
            report.Release = state.Release;
            report.Phase = (state.Phase == FootLockPhase::Planted || state.Phase == FootLockPhase::Release)
                               ? FootPhase::Support
                               : animationPhase;
            report.Anchor = state.Anchor;
            report.PlantedPoint = state.Anchor;
            report.GroundNormal = state.GroundNormal;
            report.GroundOffset = state.GroundOffset;
            report.Blend = state.Blend;
            report.Flags = (state.HasAnchor ? 1U : 0U) | ((support != nullptr) ? 2U : 0U) | (targetClamped ? 4U : 0U);
        }

        if (anyIk)
        {
            InOutPose.ComputeGlobals(InSkeleton);
        }
    }

    void FootLockSolver::WriteState(ByteWriter& InOutWriter) const
    {
        InOutWriter.U32(FootCount);
        for (std::uint32_t index{0U}; index < FootCount; ++index)
        {
            const FootLockState& state{States[index]};
            InOutWriter.U8(static_cast<std::uint8_t>(state.Phase));
            InOutWriter.U8(static_cast<std::uint8_t>(state.Release));
            InOutWriter.Bool(state.HasAnchor);
            InOutWriter.F32(state.Anchor.X);
            InOutWriter.F32(state.Anchor.Y);
            InOutWriter.F32(state.Anchor.Z);
            InOutWriter.F32(state.AnchorWorld.X);
            InOutWriter.F32(state.AnchorWorld.Y);
            InOutWriter.F32(state.AnchorWorld.Z);
            InOutWriter.F32(state.GroundNormal.X);
            InOutWriter.F32(state.GroundNormal.Y);
            InOutWriter.F32(state.GroundNormal.Z);
            InOutWriter.F32(state.GroundNormalWorld.X);
            InOutWriter.F32(state.GroundNormalWorld.Y);
            InOutWriter.F32(state.GroundNormalWorld.Z);
            InOutWriter.F32(state.PlatformVelocity.X);
            InOutWriter.F32(state.PlatformVelocity.Y);
            InOutWriter.F32(state.PlatformVelocity.Z);
            InOutWriter.F32(state.GroundOffset);
            InOutWriter.F32(state.Blend);
            InOutWriter.F32(state.PlantedSeconds);
            InOutWriter.F32(state.ReleaseSeconds);
        }
    }

    bool FootLockSolver::ReadState(ByteReader& InOutReader)
    {
        std::uint32_t footCount{0U};
        if (!InOutReader.U32(footCount) || (footCount > MaxFeet))
        {
            return false;
        }
        std::array<FootLockState, MaxFeet> states{};
        for (std::uint32_t index{0U}; index < footCount; ++index)
        {
            std::uint8_t phase{0U};
            std::uint8_t release{0U};
            FootLockState& state{states[index]};
            if (!InOutReader.U8(phase) || !InOutReader.U8(release) || !InOutReader.Bool(state.HasAnchor) ||
                !InOutReader.F32(state.Anchor.X) || !InOutReader.F32(state.Anchor.Y) ||
                !InOutReader.F32(state.Anchor.Z) || !InOutReader.F32(state.AnchorWorld.X) ||
                !InOutReader.F32(state.AnchorWorld.Y) || !InOutReader.F32(state.AnchorWorld.Z) ||
                !InOutReader.F32(state.GroundNormal.X) || !InOutReader.F32(state.GroundNormal.Y) ||
                !InOutReader.F32(state.GroundNormal.Z) || !InOutReader.F32(state.GroundNormalWorld.X) ||
                !InOutReader.F32(state.GroundNormalWorld.Y) || !InOutReader.F32(state.GroundNormalWorld.Z) ||
                !InOutReader.F32(state.PlatformVelocity.X) || !InOutReader.F32(state.PlatformVelocity.Y) ||
                !InOutReader.F32(state.PlatformVelocity.Z) || !InOutReader.F32(state.GroundOffset) ||
                !InOutReader.F32(state.Blend) || !InOutReader.F32(state.PlantedSeconds) ||
                !InOutReader.F32(state.ReleaseSeconds))
            {
                return false;
            }
            state.Phase = static_cast<FootLockPhase>(phase);
            state.Release = static_cast<ReleaseReason>(release);
        }
        States = states;
        FootCount = footCount;
        return true;
    }
}  // namespace Cbl::Anim
