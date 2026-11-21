// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Skeleton.cpp
 * @brief Reference skeleton, pose math, FK, and contract pose encoding.
 */

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] std::int16_t QuantizeFraction(float InValue) noexcept
        {
            const float clamped{Clamp(InValue, -1.0F, 1.0F)};
            return static_cast<std::int16_t>(std::lround(clamped * 32767.0F));
        }

        [[nodiscard]] Coupling::MotionPosition QuantizePosition(float InMeters) noexcept
        {
            const float clamped{Clamp(InMeters,
                                      static_cast<float>(Coupling::MotionPositionMin) / 4096.0F,
                                      static_cast<float>(Coupling::MotionPositionMax) / 4096.0F)};
            return static_cast<Coupling::MotionPosition>(std::lround(clamped * 4096.0F));
        }

        [[nodiscard]] float DequantizePosition(Coupling::MotionPosition InRaw) noexcept
        {
            return static_cast<float>(InRaw) / 4096.0F;
        }
    }  // namespace

    Vector3 Add(const Vector3& InA, const Vector3& InB) noexcept
    {
        return Vector3{InA.X + InB.X, InA.Y + InB.Y, InA.Z + InB.Z};
    }

    Vector3 Subtract(const Vector3& InA, const Vector3& InB) noexcept
    {
        return Vector3{InA.X - InB.X, InA.Y - InB.Y, InA.Z - InB.Z};
    }

    Vector3 Scale(const Vector3& InValue, float InScale) noexcept
    {
        return Vector3{InValue.X * InScale, InValue.Y * InScale, InValue.Z * InScale};
    }

    float Dot(const Vector3& InA, const Vector3& InB) noexcept
    {
        return (InA.X * InB.X) + (InA.Y * InB.Y) + (InA.Z * InB.Z);
    }

    Vector3 Cross(const Vector3& InA, const Vector3& InB) noexcept
    {
        return Vector3{
            (InA.Y * InB.Z) - (InA.Z * InB.Y), (InA.Z * InB.X) - (InA.X * InB.Z), (InA.X * InB.Y) - (InA.Y * InB.X)};
    }

    float Length(const Vector3& InValue) noexcept
    {
        return std::sqrt(Dot(InValue, InValue));
    }

    Vector3 Normalize(const Vector3& InValue) noexcept
    {
        const float length{Length(InValue)};
        if (length <= 1.0e-8F)
        {
            return Vector3{};
        }
        return Scale(InValue, 1.0F / length);
    }

    Quaternion Normalize(const Quaternion& InValue) noexcept
    {
        const float length{std::sqrt((InValue.X * InValue.X) + (InValue.Y * InValue.Y) + (InValue.Z * InValue.Z) +
                                     (InValue.W * InValue.W))};
        if (length <= 1.0e-8F)
        {
            return Quaternion{};
        }
        const float inverse{1.0F / length};
        return Quaternion{InValue.X * inverse, InValue.Y * inverse, InValue.Z * inverse, InValue.W * inverse};
    }

    Quaternion Multiply(const Quaternion& InA, const Quaternion& InB) noexcept
    {
        return Quaternion{InA.W * InB.X + InA.X * InB.W + InA.Y * InB.Z - InA.Z * InB.Y,
                          InA.W * InB.Y - InA.X * InB.Z + InA.Y * InB.W + InA.Z * InB.X,
                          InA.W * InB.Z + InA.X * InB.Y - InA.Y * InB.X + InA.Z * InB.W,
                          InA.W * InB.W - InA.X * InB.X - InA.Y * InB.Y - InA.Z * InB.Z};
    }

    Quaternion FromAxisAngle(const Vector3& InAxis, float InRadians) noexcept
    {
        const Vector3 axis{Normalize(InAxis)};
        if ((axis.X == 0.0F) && (axis.Y == 0.0F) && (axis.Z == 0.0F))
        {
            return Quaternion{};
        }
        const float half{InRadians * 0.5F};
        const float sine{std::sin(half)};
        return Quaternion{axis.X * sine, axis.Y * sine, axis.Z * sine, std::cos(half)};
    }

    Quaternion FromYaw(float InRadians) noexcept
    {
        const float half{InRadians * 0.5F};
        return Quaternion{0.0F, 0.0F, std::sin(half), std::cos(half)};
    }

    Vector3 Rotate(const Quaternion& InRotation, const Vector3& InValue) noexcept
    {
        const Quaternion q{Normalize(InRotation)};
        const Quaternion v{InValue.X, InValue.Y, InValue.Z, 0.0F};
        const Quaternion conjugate{-q.X, -q.Y, -q.Z, q.W};
        const Quaternion result{Multiply(Multiply(q, v), conjugate)};
        return Vector3{result.X, result.Y, result.Z};
    }

    float YawOf(const Quaternion& InRotation) noexcept
    {
        const Vector3 forward{Rotate(InRotation, Vector3{0.0F, 1.0F, 0.0F})};
        return std::atan2(forward.X, forward.Y);
    }

    Transform Compose(const Transform& InParent, const Transform& InLocal) noexcept
    {
        Transform result{};
        result.Rotation = Normalize(Multiply(InParent.Rotation, InLocal.Rotation));
        result.Translation = Add(InParent.Translation, Rotate(InParent.Rotation, InLocal.Translation));
        return result;
    }

    Transform LocalOf(const Transform& InParent, const Transform& InChild) noexcept
    {
        const Quaternion inverse{-InParent.Rotation.X, -InParent.Rotation.Y, -InParent.Rotation.Z, InParent.Rotation.W};
        Transform result{};
        result.Rotation = Normalize(Multiply(inverse, InChild.Rotation));
        result.Translation = Rotate(inverse, Subtract(InChild.Translation, InParent.Translation));
        return result;
    }

    Skeleton MakeReferenceSkeleton() noexcept
    {
        Skeleton skeleton{};
        skeleton.Id = 1U;
        skeleton.RootJoint = 0U;
        skeleton.JointCount = 18U;
        skeleton.LimbCount = 2U;

        const auto setJoint =
            [&skeleton](std::uint32_t InIndex, std::uint32_t InParent, float InX, float InY, float InZ)
        {
            skeleton.Joints[InIndex].Parent = InParent;
            skeleton.Joints[InIndex].Bind.Translation = Vector3{InX, InY, InZ};
        };

        setJoint(0U, 0xFFFFFFFFU, 0.0F, 0.0F, 0.0F);  // pelvis
        setJoint(1U, 0U, 0.0F, 0.0F, 0.12F);          // spine
        setJoint(2U, 1U, 0.0F, 0.0F, 0.18F);          // chest
        setJoint(3U, 2U, 0.0F, 0.0F, 0.18F);          // neck
        setJoint(4U, 3U, 0.0F, 0.0F, 0.10F);          // head

        setJoint(5U, 0U, -0.12F, 0.0F, 0.02F);  // left hip
        setJoint(6U, 5U, 0.0F, 0.0F, -0.45F);   // left knee
        setJoint(7U, 6U, 0.0F, 0.0F, -0.45F);   // left ankle
        setJoint(8U, 7U, 0.0F, 0.18F, -0.08F);  // left toe

        setJoint(9U, 0U, 0.12F, 0.0F, 0.02F);     // right hip
        setJoint(10U, 9U, 0.0F, 0.0F, -0.45F);    // right knee
        setJoint(11U, 10U, 0.0F, 0.0F, -0.45F);   // right ankle
        setJoint(12U, 11U, 0.0F, 0.18F, -0.08F);  // right toe

        setJoint(13U, 2U, -0.18F, 0.0F, 0.06F);  // left shoulder
        setJoint(14U, 13U, 0.0F, 0.0F, -0.28F);  // left elbow
        setJoint(15U, 14U, 0.0F, 0.0F, -0.24F);  // left hand

        setJoint(16U, 2U, 0.18F, 0.0F, 0.06F);   // right shoulder
        setJoint(17U, 16U, 0.0F, 0.0F, -0.28F);  // right elbow

        for (std::uint32_t index{0U}; index < skeleton.JointCount; ++index)
        {
            skeleton.Joints[index].Bind.Rotation = Quaternion{};
        }

        const auto setupLimb = [&skeleton](std::uint32_t InLimb,
                                           std::uint32_t InHip,
                                           std::uint32_t InKnee,
                                           std::uint32_t InAnkle,
                                           std::uint32_t InToe)
        {
            LimbChain& limb{skeleton.Limbs[InLimb]};
            limb.HipJoint = InHip;
            limb.KneeJoint = InKnee;
            limb.AnkleJoint = InAnkle;
            limb.ToeJoint = InToe;
            limb.ThighLength = 0.45F;
            limb.ShinLength = 0.45F;
            limb.FootLength = 0.22F;
            limb.SolePoints[0] = Vector3{0.0F, 0.06F, -0.08F};
            limb.SolePoints[1] = Vector3{0.0F, 0.16F, -0.08F};
            limb.SolePoints[2] = Vector3{-0.05F, 0.10F, -0.08F};
            limb.SolePoints[3] = Vector3{0.05F, 0.10F, -0.08F};
        };
        setupLimb(0U, 5U, 6U, 7U, 8U);
        setupLimb(1U, 9U, 10U, 11U, 12U);
        return skeleton;
    }

    void EvaluateFk(const Skeleton& InSkeleton,
                    const Pose& InPose,
                    const Vector3& InRootPosition,
                    float InRootYaw,
                    WorldPose& OutWorld) noexcept
    {
        OutWorld = WorldPose{};
        OutWorld.JointCount = std::min(InSkeleton.JointCount, InPose.JointCount);
        if (OutWorld.JointCount == 0U)
        {
            return;
        }
        const Transform rootWorld{InRootPosition, FromYaw(InRootYaw)};
        for (std::uint32_t index{0U}; index < OutWorld.JointCount; ++index)
        {
            const Joint& joint{InSkeleton.Joints[index]};
            const JointPose& localPose{InPose.Joints[index]};
            const Transform local{localPose.Translation, localPose.Rotation};
            if (joint.Parent == 0xFFFFFFFFU)
            {
                OutWorld.Joints[index] = Compose(rootWorld, local);
            }
            else if (joint.Parent < index)
            {
                OutWorld.Joints[index] = Compose(OutWorld.Joints[joint.Parent], local);
            }
            else
            {
                OutWorld.Joints[index] = local;
            }
        }
    }

    Pose MakeBindPose(const Skeleton& InSkeleton) noexcept
    {
        Pose pose{};
        pose.JointCount = InSkeleton.JointCount;
        for (std::uint32_t index{0U}; index < InSkeleton.JointCount; ++index)
        {
            pose.Joints[index].Translation = InSkeleton.Joints[index].Bind.Translation;
            pose.Joints[index].Rotation = InSkeleton.Joints[index].Bind.Rotation;
        }
        pose.RootPosition = Vector3{0.0F, 0.0F, 0.95F};
        pose.RootYaw = 0.0F;
        return pose;
    }

    void BlendPoses(const Pose& InA, const Pose& InB, float InWeight, Pose& OutPose) noexcept
    {
        const float weight{Clamp(InWeight, 0.0F, 1.0F)};
        const std::uint32_t count{std::min(InA.JointCount, InB.JointCount)};
        OutPose = InA;
        OutPose.JointCount = count;
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const JointPose& a{InA.Joints[index]};
            const JointPose& b{InB.Joints[index]};
            JointPose& out{OutPose.Joints[index]};
            out.Translation = Add(a.Translation, Scale(Subtract(b.Translation, a.Translation), weight));
            const Quaternion blended{a.Rotation.X + ((b.Rotation.X - a.Rotation.X) * weight),
                                     a.Rotation.Y + ((b.Rotation.Y - a.Rotation.Y) * weight),
                                     a.Rotation.Z + ((b.Rotation.Z - a.Rotation.Z) * weight),
                                     a.Rotation.W + ((b.Rotation.W - a.Rotation.W) * weight)};
            out.Rotation = Normalize(blended);
        }
        OutPose.RootPosition = Add(InA.RootPosition, Scale(Subtract(InB.RootPosition, InA.RootPosition), weight));
        OutPose.RootYaw = InA.RootYaw + ((InB.RootYaw - InA.RootYaw) * weight);
    }

    void EncodePose(const Pose& InPose, Coupling::MotionPoseBuffer& OutBuffer) noexcept
    {
        OutBuffer.JointCount = std::min(InPose.JointCount, OutBuffer.Capacity);
        for (std::uint32_t index{0U}; index < OutBuffer.JointCount; ++index)
        {
            Coupling::MotionPoseJoint& encoded{OutBuffer.Joints[index]};
            encoded = Coupling::MotionPoseJoint{};
            encoded.Translation.X = QuantizePosition(InPose.Joints[index].Translation.X);
            encoded.Translation.Y = QuantizePosition(InPose.Joints[index].Translation.Y);
            encoded.Translation.Z = QuantizePosition(InPose.Joints[index].Translation.Z);
            encoded.RotationX = QuantizeFraction(InPose.Joints[index].Rotation.X);
            encoded.RotationY = QuantizeFraction(InPose.Joints[index].Rotation.Y);
            encoded.RotationZ = QuantizeFraction(InPose.Joints[index].Rotation.Z);
            encoded.RotationW = QuantizeFraction(InPose.Joints[index].Rotation.W);
        }
    }

    void DecodePose(const Coupling::MotionPoseBuffer& InBuffer, Pose& OutPose) noexcept
    {
        OutPose = Pose{};
        OutPose.JointCount = std::min(InBuffer.JointCount, MaxSkeletonJoints);
        for (std::uint32_t index{0U}; index < OutPose.JointCount; ++index)
        {
            const Coupling::MotionPoseJoint& encoded{InBuffer.Joints[index]};
            OutPose.Joints[index].Translation = Vector3{DequantizePosition(encoded.Translation.X),
                                                        DequantizePosition(encoded.Translation.Y),
                                                        DequantizePosition(encoded.Translation.Z)};
            OutPose.Joints[index].Rotation = Normalize(Quaternion{static_cast<float>(encoded.RotationX) / 32767.0F,
                                                                  static_cast<float>(encoded.RotationY) / 32767.0F,
                                                                  static_cast<float>(encoded.RotationZ) / 32767.0F,
                                                                  static_cast<float>(encoded.RotationW) / 32767.0F});
        }
        OutPose.RootPosition = Vector3{};
        OutPose.RootYaw = 0.0F;
    }
}  // namespace Cbl::Pcmf
