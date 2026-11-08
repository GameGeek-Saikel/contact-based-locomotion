// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabFootGrounding.cpp
 * @brief 保守脚部修正：穿透抬脚、坡面脚掌朝向、摆动脚小幅台阶净空。
 */

#include <AnimationLab/Lab/LabFootGrounding.h>

#include <AnimationLab/Lab/LabState.h>

#include <Animation/FootLock.h>

#include <Demo/Kit/Scene/SceneCollision.h>

#include <algorithm>
#include <cmath>

namespace
{
    using namespace Cbl::Demo::AnimationLab;

    [[nodiscard]] Anim::Vec3 FootReference(const Anim::Pose& InPose, const Anim::FootDefinition& InFoot) noexcept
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

    [[nodiscard]] Anim::Vec3 ToWorld(const Anim::Vec3& InModel, const Anim::Vec3& InPosition, float InYaw) noexcept
    {
        return InPosition + Anim::Rotate(Anim::FromAxisAngle(Anim::UpAxis, InYaw), InModel);
    }

    [[nodiscard]] bool QuerySurface(const Scene::SceneCollision& InCollision,
                                    const Anim::Vec3& InWorld,
                                    Scene::SurfaceHit& OutHit) noexcept
    {
        OutHit = InCollision.RaycastDown(Math::Vec3{InWorld.X, InWorld.Y + 1.6F, InWorld.Z}, 3.6F);
        return OutHit.HasHit;
    }

    struct FootMeasurement
    {
        bool HasSole{false};
        bool HasSurface{false};
        bool HasToe{false};
        bool HasHeel{false};
        Anim::Vec3 SurfacePoint{};
        Anim::Vec3 SurfaceNormal{};
        Anim::Vec3 ToeNormal{};
        Anim::Vec3 HeelNormal{};
        float MaxPenetration{0.0F};
        /** 脚底参考点自身的穿透；Idle 的趾/跟标定偏差不算。 */
        float SolePenetration{0.0F};
        float MinHover{1.0e9F};
    };

    /** @brief 探脚底、趾、跟；返回最大穿透与最小悬空（不含 skin）。 */
    [[nodiscard]] FootMeasurement MeasureFoot(const Scene::SceneCollision& InCollision,
                                              const Anim::Pose& InPose,
                                              const Anim::FootDefinition& InFoot,
                                              const Anim::Vec3& InPosition,
                                              float InYaw) noexcept
    {
        FootMeasurement measurement{};
        const auto measureJoint = [&](std::int32_t InJoint, bool& OutHas, Anim::Vec3& OutNormal) noexcept
        {
            if (InJoint < 0)
            {
                return;
            }
            const Anim::Vec3 local{InPose.JointPosition(InJoint) + InFoot.SoleOffset};
            const Anim::Vec3 offset{
                Anim::Rotate(Anim::FromAxisAngle(Anim::UpAxis, InYaw), Anim::Vec3{local.X, 0.0F, local.Z})};
            const Anim::Vec3 world{InPosition.X + offset.X, InPosition.Y + local.Y, InPosition.Z + offset.Z};
            Scene::SurfaceHit hit{};
            if (!QuerySurface(InCollision, world, hit))
            {
                return;
            }
            measurement.HasSurface = true;
            OutHas = true;
            OutNormal = Anim::Vec3{hit.Normal.x, hit.Normal.y, hit.Normal.z};
            measurement.MaxPenetration = std::max(measurement.MaxPenetration, hit.Point.y - world.Y);
            measurement.MinHover = std::min(measurement.MinHover, world.Y - hit.Point.y);
        };

        const Anim::Vec3 sole{FootReference(InPose, InFoot)};
        const Anim::Vec3 soleWorld{ToWorld(sole, InPosition, InYaw)};
        Scene::SurfaceHit soleHit{};
        if (QuerySurface(InCollision, soleWorld, soleHit))
        {
            measurement.HasSole = true;
            measurement.HasSurface = true;
            measurement.SurfacePoint = Anim::Vec3{soleHit.Point.x, soleHit.Point.y, soleHit.Point.z};
            measurement.SurfaceNormal = Anim::Vec3{soleHit.Normal.x, soleHit.Normal.y, soleHit.Normal.z};
            measurement.SolePenetration = soleHit.Point.y - soleWorld.Y;
            measurement.MaxPenetration = std::max(measurement.MaxPenetration, measurement.SolePenetration);
            measurement.MinHover = std::min(measurement.MinHover, soleWorld.Y - soleHit.Point.y);
        }
        measureJoint(InFoot.Toe, measurement.HasToe, measurement.ToeNormal);
        measureJoint((InFoot.Heel >= 0) ? InFoot.Heel : InFoot.Ankle, measurement.HasHeel, measurement.HeelNormal);
        return measurement;
    }

    /**
     * @brief 用绑定姿势的脚局部 up 对齐支撑法线。
     *
     * UAL 的脚局部 Y 在绑定姿势下映射世界 +Y；运行时用同一局部轴对法线做最短弧旋转。
     */
    void AlignFootToNormal(Anim::Pose& InOutPose,
                           const Anim::Skeleton& InSkeleton,
                           const Anim::FootDefinition& InFoot,
                           const Anim::Vec3& InNormalModel,
                           float InWeight,
                           float InMaxRadians) noexcept
    {
        if ((InFoot.Ankle < 0) || !(InWeight > 0.0F))
        {
            return;
        }
        const Anim::Transform bind{InSkeleton.GetBindGlobal(InFoot.Ankle)};
        const Anim::Vec3 localUp{Anim::Rotate(Anim::Inverse(bind.Rotation), Anim::UpAxis)};
        const std::size_t ankleIndex{static_cast<std::size_t>(InFoot.Ankle)};
        const Anim::Quat ankleGlobal{InOutPose.Global[ankleIndex].Rotation};
        const Anim::Vec3 currentUp{Anim::Normalize(Anim::Rotate(ankleGlobal, localUp), Anim::UpAxis)};
        const float dot{std::clamp(Anim::Dot(currentUp, InNormalModel), -1.0F, 1.0F)};
        if (dot > 0.9995F)
        {
            return;
        }
        const Anim::Quat full{Anim::FromToRotation(currentUp, InNormalModel)};
        float weight{std::clamp(InWeight, 0.0F, 1.0F)};
        const float angle{2.0F * std::acos(std::clamp(std::fabs(full.W), 0.0F, 1.0F))};
        if (angle > InMaxRadians)
        {
            weight *= (InMaxRadians / angle);
        }
        const Anim::Quat delta{Anim::Slerp(Anim::Quat{}, full, weight)};
        const std::int32_t parent{InSkeleton.Joints[ankleIndex].Parent};
        const Anim::Quat parentGlobal{(parent >= 0) ? InOutPose.Global[static_cast<std::size_t>(parent)].Rotation
                                                    : Anim::Quat{}};
        InOutPose.Local[ankleIndex].Rotation = Anim::Normalize(Anim::Inverse(parentGlobal) * (delta * ankleGlobal));
    }
}  // namespace

namespace Cbl::Demo::AnimationLab
{
    FootGroundingConfig MakeFootGroundingConfig(const LabMoveConfig& InMove) noexcept
    {
        FootGroundingConfig config{};
        config.Enabled = InMove.EnableFootGrounding;
        return config;
    }

    void UpdateFootGrounding(FootGroundingState& InOutState,
                             const FootGroundingConfig& InConfig,
                             const FootGroundingInput& InInput,
                             const Anim::Skeleton& InSkeleton,
                             Anim::Pose& InOutPose,
                             FootGroundingDebug& OutDebug) noexcept
    {
        OutDebug = FootGroundingDebug{};
        const std::uint32_t footCount{
            std::min<std::uint32_t>({static_cast<std::uint32_t>(InSkeleton.Feet.size()),
                                     Anim::MaxFeet,
                                     (InInput.Report != nullptr) ? InInput.Report->FootCount : 0U})};
        OutDebug.FootCount = footCount;
        if (!InConfig.Enabled || (InInput.Collision == nullptr) || (InInput.Report == nullptr) || (footCount == 0U) ||
            (InSkeleton.RootJoint < 0) || !InOutPose.IsValid(InSkeleton.Joints.size()))
        {
            return;
        }

        const float delta{std::max(0.0F, InInput.DeltaSeconds)};
        const float skin{std::max(0.0F, InConfig.Skin)};
        const float liftAlpha{1.0F - std::exp(-0.6931472F * delta / std::max(0.001F, InConfig.LiftHalfLife))};
        const float alignAlpha{1.0F - std::exp(-0.6931472F * delta / std::max(0.001F, InConfig.AlignHalfLife))};
        const float speed{
            std::sqrt((InInput.Velocity.X * InInput.Velocity.X) + (InInput.Velocity.Z * InInput.Velocity.Z))};
        const bool idleLike{!InInput.HasMoveInput && (speed < 0.50F)};
        // 奔跑速度下支撑脚可能落在下一级踏面/台阶棱上；0.30 m 的抬脚会把膝盖
        // 折成锐角。高速时把竖直修正压到 0.10 m（宁可保留少量穿透），保留腿型。
        const bool highSpeed{speed > InConfig.HighSpeedThresholdMps};
        const bool unevenSupport{InInput.SupportHeightSpreadMeters > InConfig.UnevenSupportThresholdMeters};
        // 平地移动时不做支撑脚绝对贴地：UAL 行走/奔跑的脚底在支撑相会自然压到
        // 根下方几厘米，逐脚抬到地面会让膝/踝在每次支撑切换时抖一下。台阶/坡面
        // 仍按 unevenSupport / 法线处理。
        const bool flatMoving{!idleLike && (speed > 0.50F) && !unevenSupport};
        float maxLift{InConfig.MaxLift};
        float maxSupportLower{InConfig.MaxSupportLower};
        if (highSpeed)
        {
            maxLift = std::min(maxLift, InConfig.HighSpeedMaxLift);
            maxSupportLower = std::min(maxSupportLower, InConfig.HighSpeedMaxSupportLower);
        }
        if (unevenSupport)
        {
            // 台阶/楼梯：支撑脚可能正跨在下一级踏面/棱上，0.26 m 的抬脚会把膝盖
            // 折成锐角。限制为 8 cm，宁可保留少量鞋底穿透，也不让腿型破坏。
            maxLift = std::min(maxLift, InConfig.UnevenMaxLift);
            maxSupportLower = std::min(maxSupportLower, InConfig.UnevenMaxSupportLower);
        }
        Anim::Vec3 moveDirection{std::sin(InInput.Yaw), 0.0F, std::cos(InInput.Yaw)};
        if (speed > 0.05F)
        {
            moveDirection = Anim::Normalize(Anim::Vec3{InInput.Velocity.X, 0.0F, InInput.Velocity.Z});
        }

        // Idle/慢速时，胶囊中心可能在台阶边缘先踩到高面；显示根只允许**向下**压到
        // 最低一只脚的实际支撑高度，绝不向上抬。平地两只脚同高时目标为 0。
        if (InConfig.EnableRootLower && idleLike)
        {
            // 只有胶囊中心脚下的地面明显高于最低一只脚的地面时，才把显示根向下压到
            // 低脚高度；平地 Idle 的一只脚相位抬高不触发，避免把身体压低。
            Scene::SurfaceHit centerSurface{};
            const bool hasCenter{QuerySurface(*InInput.Collision, InInput.Position, centerSurface)};
            float lowestFootGround{0.0F};
            bool hasFootGap{false};
            for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
            {
                const Anim::FootDefinition& foot{InSkeleton.Feet[footIndex]};
                if (!InSkeleton.IsFootValid(foot))
                {
                    continue;
                }
                const Anim::Vec3 soleWorld{ToWorld(FootReference(InOutPose, foot), InInput.Position, InInput.Yaw)};
                Scene::SurfaceHit surface{};
                if (!QuerySurface(*InInput.Collision, soleWorld, surface))
                {
                    continue;
                }
                lowestFootGround = hasFootGap ? std::min(lowestFootGround, surface.Point.y) : surface.Point.y;
                hasFootGap = true;
            }
            float targetRoot{0.0F};
            if (hasCenter && hasFootGap && ((centerSurface.Point.y - lowestFootGround) > 0.03F))
            {
                targetRoot = std::max(lowestFootGround - centerSurface.Point.y, -InConfig.MaxRootLower);
            }
            const float alpha{1.0F - std::exp(-0.6931472F * delta / std::max(0.001F, InConfig.RootHalfLife))};
            float nextRoot{InOutState.RootOffset + ((targetRoot - InOutState.RootOffset) * alpha)};
            const float rate{InConfig.RootRateMps * delta};
            nextRoot = std::clamp(nextRoot, InOutState.RootOffset - rate, InOutState.RootOffset + rate);
            InOutState.RootOffset = std::clamp(nextRoot, -InConfig.MaxRootLower, 0.0F);
            if (InSkeleton.RootJoint >= 0)
            {
                InOutPose.Local[static_cast<std::size_t>(InSkeleton.RootJoint)].Translation +=
                    Anim::Vec3{0.0F, InOutState.RootOffset, 0.0F};
                InOutPose.ComputeGlobals(InSkeleton);
            }
        }
        else
        {
            InOutState.RootOffset = 0.0F;
        }
        OutDebug.RootOffset = InOutState.RootOffset;

        for (std::uint32_t footIndex{0U}; footIndex < footCount; ++footIndex)
        {
            const Anim::FootDefinition& foot{InSkeleton.Feet[footIndex]};
            if (!InSkeleton.IsFootValid(foot))
            {
                continue;
            }
            FootGroundingFootState& footState{InOutState.Feet[footIndex]};
            FootMeasurement measurement{
                MeasureFoot(*InInput.Collision, InOutPose, foot, InInput.Position, InInput.Yaw)};
            const bool flatMovingFoot{flatMoving && (measurement.SurfaceNormal.Y >= 0.99F)};
            const bool reportSupport{(footIndex < InInput.Report->FootCount) &&
                                     (InInput.Report->Feet[footIndex].Phase == Anim::FootPhase::Support)};
            // Idle 也修：无移动输入时两只脚都以脚底射线为准，近距离的脚按支撑处理；
            // 不移动根，只让每只脚各自落到自己的地面。
            const bool effectiveStance{reportSupport || idleLike};
            const FootGroundingPhase phase{effectiveStance ? FootGroundingPhase::Stance : FootGroundingPhase::Swing};
            footState.Phase = phase;
            std::uint32_t flags{0U};
            if (measurement.HasSurface)
            {
                flags |= ToMask(FootGroundingFlag::HasSurface);
            }

            // 1. 坡面脚掌朝向：只转踝/脚，不做 IK。脚离坡面很近或已穿透时才转。
            float desiredPitch{0.0F};
            if (InConfig.AlignFeet && measurement.HasSole && (measurement.SurfaceNormal.Y < 0.995F))
            {
                // 脚掌跨在屋脊/台阶棱上时趾和跟命中不同法线；旋转脚掌会把一半脚抬离
                // 地面，看起来就是“凭空抬脚”。只有趾/跟/脚底同一支撑面才转。
                const bool samePlane{measurement.HasToe && measurement.HasHeel &&
                                     (Anim::Dot(measurement.ToeNormal, measurement.HeelNormal) > 0.98F) &&
                                     (Anim::Dot(measurement.ToeNormal, measurement.SurfaceNormal) > 0.98F) &&
                                     (Anim::Dot(measurement.HeelNormal, measurement.SurfaceNormal) > 0.98F)};
                const float contactRange{(phase == FootGroundingPhase::Stance) ? 0.20F : 0.12F};
                if (samePlane && ((measurement.MaxPenetration > InConfig.PenetrationTolerance) ||
                                  (measurement.MinHover < contactRange)))
                {
                    desiredPitch =
                        (phase == FootGroundingPhase::Stance) ? InConfig.StanceAlignWeight : InConfig.SwingAlignWeight;
                }
            }
            footState.PitchWeight += (desiredPitch - footState.PitchWeight) * alignAlpha;
            if ((desiredPitch <= 0.0F) && (footState.PitchWeight < 0.005F))
            {
                footState.PitchWeight = 0.0F;
            }
            if (footState.PitchWeight > 0.005F)
            {
                const Anim::Vec3 normalModel{Anim::Rotate(
                    Anim::FromAxisAngle(Anim::UpAxis, -InInput.Yaw),
                    Anim::Vec3{measurement.SurfaceNormal.X, measurement.SurfaceNormal.Y, measurement.SurfaceNormal.Z})};
                AlignFootToNormal(InOutPose,
                                  InSkeleton,
                                  foot,
                                  Anim::Normalize(normalModel, Anim::UpAxis),
                                  footState.PitchWeight,
                                  std::max(0.0F, InConfig.MaxAlignRadians));
                InOutPose.ComputeGlobals(InSkeleton);
                measurement = MeasureFoot(*InInput.Collision, InOutPose, foot, InInput.Position, InInput.Yaw);
                flags |= ToMask(FootGroundingFlag::Adjusted);
            }

            // 2. 穿透抬脚：只向上修，立即抬起、回落低通；不碰根/水平位置。
            const Anim::Vec3 soleAfterPitch{FootReference(InOutPose, foot)};
            const Anim::Vec3 soleWorldAfterPitch{ToWorld(soleAfterPitch, InInput.Position, InInput.Yaw)};
            float desiredLift{0.0F};
            if (!flatMovingFoot && (phase == FootGroundingPhase::Stance) && measurement.HasSole)
            {
                const float supportError{measurement.SurfacePoint.Y + skin - soleWorldAfterPitch.Y};
                if (std::fabs(supportError) > InConfig.SupportTolerance)
                {
                    desiredLift = std::clamp(supportError, -maxSupportLower, maxLift);
                    flags |= ToMask(FootGroundingFlag::Adjusted);
                }
            }
            else if (!flatMovingFoot && (measurement.SolePenetration > InConfig.PenetrationTolerance))
            {
                desiredLift = std::min(measurement.SolePenetration + skin, maxLift);
                flags |= ToMask(FootGroundingFlag::Adjusted);
            }
            else if (!flatMovingFoot && !idleLike && (phase == FootGroundingPhase::Swing) &&
                     (measurement.MaxPenetration > InConfig.PenetrationTolerance))
            {
                // Idle/Walk 的支撑脚不因趾/跟标定误差抬脚；只有摆动脚跨台阶时趾/跟
                // 进入踏步面才按最大穿透抬。
                desiredLift = std::min(measurement.MaxPenetration + skin, maxLift);
                flags |= ToMask(FootGroundingFlag::Adjusted);
            }
            else if (!flatMovingFoot && (phase == FootGroundingPhase::Stance) &&
                     (measurement.SurfaceNormal.Y < 0.99F) &&
                     (measurement.MaxPenetration > InConfig.PenetrationTolerance))
            {
                // 坡面上脚底参考点可能还没穿透，但趾/跟先碰到坡面；只给坡面一个
                // 小抬脚，平地 normal≈+Y 不走这里，避免 Idle 被鞋底标定噪声抬起。
                desiredLift = std::min(measurement.MaxPenetration + skin, maxLift * 0.5F);
                flags |= ToMask(FootGroundingFlag::Adjusted);
            }
            else if (!flatMovingFoot && !idleLike && (phase == FootGroundingPhase::Swing) &&
                     InConfig.EnableSwingClearance && measurement.HasSole)
            {
                const Anim::Vec3 aheadWorld{soleWorldAfterPitch.X + (moveDirection.X * InConfig.SwingLookahead),
                                            soleWorldAfterPitch.Y,
                                            soleWorldAfterPitch.Z + (moveDirection.Z * InConfig.SwingLookahead)};
                Scene::SurfaceHit aheadSurface{};
                if (QuerySurface(*InInput.Collision, aheadWorld, aheadSurface) &&
                    (aheadSurface.Point.y > (soleWorldAfterPitch.Y + InConfig.SwingMinRise)) &&
                    (soleWorldAfterPitch.Y < (aheadSurface.Point.y + 0.05F)))
                {
                    desiredLift = std::min(aheadSurface.Point.y - soleWorldAfterPitch.Y + InConfig.SwingClearance,
                                           std::min(InConfig.MaxSwingLift, maxLift));
                    flags |= ToMask(FootGroundingFlag::StepClearance) | ToMask(FootGroundingFlag::Adjusted);
                }
            }
            if (desiredLift > footState.Lift)
            {
                footState.Lift = desiredLift;
            }
            else
            {
                footState.Lift += (desiredLift - footState.Lift) * liftAlpha;
            }
            if ((desiredLift <= 0.0F) && (footState.Lift < 0.001F))
            {
                footState.Lift = 0.0F;
            }

            Anim::Vec3 targetModel{soleAfterPitch + Anim::Vec3{0.0F, footState.Lift, 0.0F}};
            if (footState.Lift > 0.001F)
            {
                Anim::FootLockConfig ikConfig{};
                ikConfig.MaxReachScale = 0.995F;
                bool clamped{false};
                if (!Anim::SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, ikConfig, &clamped))
                {
                    flags |= ToMask(FootGroundingFlag::Unreachable);
                }
                else if (clamped)
                {
                    flags |= ToMask(FootGroundingFlag::IkClamped);
                }
                InOutPose.ComputeGlobals(InSkeleton);

                const FootMeasurement post{
                    MeasureFoot(*InInput.Collision, InOutPose, foot, InInput.Position, InInput.Yaw)};
                if (post.SolePenetration > InConfig.PenetrationTolerance)
                {
                    const float extra{std::min(post.SolePenetration + skin, std::max(0.0F, maxLift - footState.Lift))};
                    if (extra > 0.001F)
                    {
                        footState.Lift += extra;
                        targetModel.Y += extra;
                        Anim::FootLockConfig extraConfig{};
                        extraConfig.MaxReachScale = 0.995F;
                        bool extraClamped{false};
                        if (!Anim::SolveTwoBoneIk(InOutPose, InSkeleton, foot, targetModel, extraConfig, &extraClamped))
                        {
                            flags |= ToMask(FootGroundingFlag::Unreachable);
                        }
                        else if (extraClamped)
                        {
                            flags |= ToMask(FootGroundingFlag::IkClamped);
                        }
                        InOutPose.ComputeGlobals(InSkeleton);
                    }
                }
            }

            const Anim::Vec3 finalSole{FootReference(InOutPose, foot)};
            OutDebug.SoleWorld[footIndex] = ToWorld(finalSole, InInput.Position, InInput.Yaw);
            OutDebug.TargetWorld[footIndex] = ToWorld(targetModel, InInput.Position, InInput.Yaw);
            if (measurement.HasSurface)
            {
                OutDebug.SurfacePoint[footIndex] = measurement.SurfacePoint;
                OutDebug.SurfaceNormal[footIndex] = measurement.SurfaceNormal;
                OutDebug.SurfaceHeight[footIndex] = measurement.SurfacePoint.Y;
            }
            OutDebug.Phase[footIndex] = phase;
            OutDebug.Flags[footIndex] = flags;
            OutDebug.Lift[footIndex] = footState.Lift;
            OutDebug.PitchWeight[footIndex] = footState.PitchWeight;
        }
    }
}  // namespace Cbl::Demo::AnimationLab
