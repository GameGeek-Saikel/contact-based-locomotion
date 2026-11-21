// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Skeleton.h
 * @brief Reference skeleton and pose math for the PCMF layer.
 *
 * The skeleton is bind data, not a body-state owner. Local poses are computed by the
 * solver and written through the motion contract; the kernel never reads this type.
 * Coordinates are the kernel frame: X/Y horizontal, Z up.
 */

#pragma once

#include <Cbl/Coupling/MotionData.h>

#include <cstdint>

namespace Cbl::Pcmf
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /** Maximum joints in one reference skeleton. */
    inline constexpr std::uint32_t MaxSkeletonJoints{Coupling::MaxPoseJoints};

    /** Maximum per-limb chains. */
    inline constexpr std::uint32_t MaxSkeletonLimbs{Coupling::MaxMotionLimbs};

    /** Maximum sole points per foot. */
    inline constexpr std::uint32_t MaxSolePoints{4U};

    /** Three-component float vector in the kernel frame. */
    struct Vector3
    {
        float X{0.0F};

        float Y{0.0F};

        float Z{0.0F};
    };

    /** Unit quaternion. */
    struct Quaternion
    {
        float X{0.0F};

        float Y{0.0F};

        float Z{0.0F};

        float W{1.0F};
    };

    /** Local rigid transform. */
    struct Transform
    {
        Vector3 Translation{};

        Quaternion Rotation{};
    };

    /** One skeleton joint. */
    struct Joint
    {
        std::uint32_t Parent{0xFFFFFFFFU};

        Transform Bind{};

        std::uint32_t Flags{0U};
    };

    /** One leg chain: hip, knee, ankle, and toe. */
    struct LimbChain
    {
        std::uint32_t HipJoint{0U};

        std::uint32_t KneeJoint{0U};

        std::uint32_t AnkleJoint{0U};

        std::uint32_t ToeJoint{0U};

        /** Bind lengths, metres. */
        float ThighLength{0.45F};

        float ShinLength{0.45F};

        float FootLength{0.22F};

        /** Sole points in the foot local frame. */
        Vector3 SolePoints[MaxSolePoints]{};

        std::uint32_t Flags{0U};
    };

    /** Reference skeleton. */
    struct Skeleton
    {
        std::uint32_t Id{0U};

        std::uint32_t JointCount{0U};

        std::uint32_t LimbCount{0U};

        std::uint32_t RootJoint{0U};

        Joint Joints[MaxSkeletonJoints]{};

        LimbChain Limbs[MaxSkeletonLimbs]{};
    };

    /** A local joint pose; the runtime pose representation. */
    struct JointPose
    {
        Vector3 Translation{};

        Quaternion Rotation{};
    };

    /** A full local pose plus the root transform. */
    struct Pose
    {
        std::uint32_t JointCount{0U};

        JointPose Joints[MaxSkeletonJoints]{};

        Vector3 RootPosition{};

        float RootYaw{0.0F};
    };

    /** World-space joint transforms computed by one FK pass. */
    struct WorldPose
    {
        std::uint32_t JointCount{0U};

        Transform Joints[MaxSkeletonJoints]{};
    };

    [[nodiscard]] Vector3 Add(const Vector3& InA, const Vector3& InB) noexcept;

    [[nodiscard]] Vector3 Subtract(const Vector3& InA, const Vector3& InB) noexcept;

    [[nodiscard]] Vector3 Scale(const Vector3& InValue, float InScale) noexcept;

    [[nodiscard]] float Dot(const Vector3& InA, const Vector3& InB) noexcept;

    [[nodiscard]] Vector3 Cross(const Vector3& InA, const Vector3& InB) noexcept;

    [[nodiscard]] float Length(const Vector3& InValue) noexcept;

    [[nodiscard]] Vector3 Normalize(const Vector3& InValue) noexcept;

    [[nodiscard]] Quaternion Normalize(const Quaternion& InValue) noexcept;

    [[nodiscard]] Quaternion Multiply(const Quaternion& InA, const Quaternion& InB) noexcept;

    [[nodiscard]] Quaternion FromAxisAngle(const Vector3& InAxis, float InRadians) noexcept;

    [[nodiscard]] Quaternion FromYaw(float InRadians) noexcept;

    [[nodiscard]] Vector3 Rotate(const Quaternion& InRotation, const Vector3& InValue) noexcept;

    [[nodiscard]] float YawOf(const Quaternion& InRotation) noexcept;

    [[nodiscard]] Transform Compose(const Transform& InParent, const Transform& InLocal) noexcept;

    [[nodiscard]] Transform LocalOf(const Transform& InParent, const Transform& InChild) noexcept;

    /** @return A neutral humanoid reference skeleton (18 joints, 2 limbs). */
    [[nodiscard]] Skeleton MakeReferenceSkeleton() noexcept;

    /** Evaluate one full FK pass into \p OutWorld. */
    void EvaluateFk(const Skeleton& InSkeleton,
                    const Pose& InPose,
                    const Vector3& InRootPosition,
                    float InRootYaw,
                    WorldPose& OutWorld) noexcept;

    /** @return A neutral local pose matching \p InSkeleton. */
    [[nodiscard]] Pose MakeBindPose(const Skeleton& InSkeleton) noexcept;

    /** Blend two local poses; \p InWeight is in [0,1]. */
    void BlendPoses(const Pose& InA, const Pose& InB, float InWeight, Pose& OutPose) noexcept;

    /** Convert a local pose to the contract's fixed-point pose buffer. */
    void EncodePose(const Pose& InPose, Coupling::MotionPoseBuffer& OutBuffer) noexcept;

    /** Decode a contract pose buffer into a local pose (for tests and diagnostics). */
    void DecodePose(const Coupling::MotionPoseBuffer& InBuffer, Pose& OutPose) noexcept;
}  // namespace Cbl::Pcmf
