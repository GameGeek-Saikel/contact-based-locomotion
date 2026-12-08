// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Skeleton.h
 * @brief Skeleton and pose math for the PCMF layer.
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

    /** Maximum joints in one skeleton. */
    inline constexpr std::uint32_t MaxSkeletonJoints{Coupling::MaxPoseJoints};

    /** Maximum per-limb chains. */
    inline constexpr std::uint32_t MaxSkeletonLimbs{Coupling::MaxMotionLimbs};

    /** Maximum sole points per foot. */
    inline constexpr std::uint32_t MaxSolePoints{4U};

    /** Phase-1 contact probes per foot: heel, ball, and toe. */
    inline constexpr std::uint32_t ContactProbeCount{3U};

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

    /**
     * @brief One phase-1 contact probe calibrated against the skinned foot.
     *
     * The probe point follows @c Bone. @c Joint names the anatomical joint the probe
     * represents (the ankle, ball, or ball-leaf joint) and is used for contact identity and
     * debug drawing, not for the transform.
     */
    struct ContactProbeAnchor
    {
        /** Bone that carries the probe point. */
        std::uint32_t Bone{0U};

        /** Anatomical joint the probe represents. */
        std::uint32_t Joint{0U};

        /** Probe point in @c Bone local space, metres. */
        Vector3 Local{};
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

        /** Full visible-foot AABB in the ankle local frame, metres. */
        Vector3 FootBoxCenter{};

        Vector3 FootBoxHalfExtents{};

        /** One when @ref FootBoxCenter and @ref FootBoxHalfExtents carry the skinned foot volume. */
        std::uint8_t FootBoxValid{0U};

        /** Calibrated heel, ball, and toe probes in the PCMF bind frame. */
        ContactProbeAnchor ContactProbes[ContactProbeCount]{};

        /** One when @c ContactProbes were calibrated from the skinned mesh. */
        std::uint8_t ContactProbesValid{0U};

        std::uint32_t Flags{0U};
    };

    /** Skeleton bind data. */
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

    /**
     * @brief Build the rotation whose local X, Y, and Z map to the given world axes.
     *
     * The axes are normalized before use. A degenerate set returns the identity rotation.
     */
    [[nodiscard]] Quaternion FromBasis(const Vector3& InX, const Vector3& InY, const Vector3& InZ) noexcept;

    [[nodiscard]] Vector3 Rotate(const Quaternion& InRotation, const Vector3& InValue) noexcept;

    [[nodiscard]] float YawOf(const Quaternion& InRotation) noexcept;

    [[nodiscard]] Transform Compose(const Transform& InParent, const Transform& InLocal) noexcept;

    [[nodiscard]] Transform LocalOf(const Transform& InParent, const Transform& InChild) noexcept;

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
