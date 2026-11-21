// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.h
 * @brief UAL-sampled PCMF field and the visible UAL character.
 *
 * This adapter samples real UAL clips into PCMF field primitives, builds a retargeted
 * PCMF skeleton from the UAL skin hierarchy, and renders the same retargeted pose back
 * onto the UAL skinned model. The PCMF pose and the skin therefore share one joint
 * mapping: no separate Motion Matching clip playback is used for the visible avatar.
 *
 * Retarget convention. Every joint frame is the joint's bind **world** frame rotated by
 * the body yaw, so bind local rotations are identity and bone offsets point down (-Z)
 * for legs and forward (+Y) for feet. The UAL root bone is folded into the pelvis, which
 * becomes the PCMF body-root joint; the UAL root node keeps its bind frame while the
 * pelvis removes that bind root rotation from the composed world delta. Local transforms convert with
 * `q_pcmf = F * A_parent * q_ual * A_joint^-1 * F^-1`, where `A` is the kernel-frame bind
 * world rotation and `F` is a 180 degree yaw that turns the UAL facing (-Y) into the
 * kernel facing (+Y).
 */

#pragma once

#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Asset/GltfAsset.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/SkinnedModel.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::PcmfLab
{
    class UalPreview
    {
    public:
        UalPreview() = default;

        /**
         * @brief Load UAL and sample the PCMF field without creating a GL model.
         *
         * @param InModelPath UAL model with the skinned mesh and primary animations.
         * @param InSupplementPath Optional animation-only asset (UAL2) merged by node name.
         */
        [[nodiscard]] bool InitializeField(const char* InModelPath, const char* InSupplementPath = nullptr) noexcept;

        /** Load UAL, sample the PCMF field, and create the skinned model. Needs GL. */
        [[nodiscard]] bool Initialize(const char* InModelPath, const char* InSupplementPath = nullptr) noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        [[nodiscard]] bool IsFieldReady() const noexcept;

        /** @return The retargeted PCMF skeleton rooted at the pelvis. */
        [[nodiscard]] const Pcmf::Skeleton& GetSkeleton() const noexcept;

        /**
         * @brief Move the UAL-sampled field into the PCMF backend.
         *
         * Returns an rvalue reference to the member instead of a value: the field is about 0.6 MB, and a
         * by-value return would materialise that copy on the caller's stack. Move it immediately.
         */
        [[nodiscard]] Pcmf::Field&& TakeField() noexcept;

        /** Apply one solved PCMF local pose to the UAL skeleton and resolve model matrices. */
        void Update(const Pcmf::Pose& InPose) noexcept;

        /** Draw the UAL character at the PCMF body root. */
        void Render(const Pcmf::Vector3& InBodyPosition, float InBodyYaw, const Math::Mat4& InViewProjection) noexcept;

        [[nodiscard]] const Asset::GltfAsset& GetAsset() const noexcept;

        /** @return Pelvis height above the sole plane in the retargeted bind pose, metres. */
        [[nodiscard]] float GetPelvisHeight() const noexcept;

        /** @return Ankle height above the sole plane, metres. */
        [[nodiscard]] float GetFootHeight() const noexcept;

        /**
         * @brief Model-space position of one retargeted joint in the demo's Y-up frame.
         *
         * Uses the same pelvis-anchored model transform as @ref Render, so the value can be
         * compared directly with `ToDemo(WorldPose.Joints[joint].Translation)`.
         *
         * @param InJoint PCMF joint index.
         * @param InBodyPosition Visible PCMF body root in the kernel frame.
         * @param InBodyYaw Visible body yaw in radians.
         * @param OutPosition Demo-space joint position.
         * @return false when the joint or the player is unavailable.
         */
        [[nodiscard]] bool GetJointDemoPosition(std::uint32_t InJoint,
                                                const Pcmf::Vector3& InBodyPosition,
                                                float InBodyYaw,
                                                Math::Vec3& OutPosition) const noexcept;

        /** @return The maximum per-joint distance between the UAL model and a PCMF world pose. */
        [[nodiscard]] float MeasureAlignment(const Pcmf::WorldPose& InWorld,
                                             const Pcmf::Vector3& InBodyPosition,
                                             float InBodyYaw,
                                             std::uint32_t& OutWorstJoint) const noexcept;

    private:
        /** One retargeted joint: UAL node, parent, and bind frames in the kernel Z-up frame. */
        struct RetargetJoint
        {
            std::int32_t Node{-1};

            std::int32_t Parent{-1};

            /** Bind world rotation of this joint, `A_joint`. */
            Pcmf::Quaternion BindWorld{};

            /** Bind world rotation of the parent; the pelvis uses the UAL root rotation. */
            Pcmf::Quaternion ParentWorld{};

            /** Bind local translation in the kernel frame. */
            Pcmf::Vector3 BindTranslation{};

            /** UAL bind local TRS; used when the node is not driven by the PCMF pose. */
            Asset::NodeTrs BindLocal{};
        };

        [[nodiscard]] bool LoadAssets(const char* InModelPath, const char* InSupplementPath) noexcept;

        [[nodiscard]] bool BuildRetargetSkeleton(std::int32_t InRootNode, std::int32_t InPelvisNode) noexcept;

        [[nodiscard]] bool BuildField() noexcept;

        Asset::GltfAsset Asset{};
        Animation::AnimationPlayer Player{};
        Render::SkinnedModel Model{};
        std::vector<Math::Mat4> JointMatrices{};
        std::vector<RetargetJoint> Retarget{};
        Pcmf::Skeleton SkeletonData{};
        Pcmf::Field FieldData{};
        std::int32_t PelvisNode{-1};
        std::int32_t RootBoneNode{-1};
        Math::Vec3 PelvisModelOffset{0.0F, 0.9F, 0.0F};
        float PelvisHeight{0.90F};
        float FootHeight{0.08F};
        bool Initialized{false};
        bool ModelReady{false};
    };
}  // namespace Cbl::Demo::PcmfLab
