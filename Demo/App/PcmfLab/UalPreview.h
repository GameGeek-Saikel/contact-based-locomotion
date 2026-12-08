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

#include <Demo/App/PcmfLab/ClipContacts.h>

#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Asset/GltfAsset.h>
#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/SkinnedModel.h>

#include <array>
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
         * @param InExpandedPath Optional animation-only asset (UAL_Expanded) merged by node name.
         */
        [[nodiscard]] bool InitializeField(const char* InModelPath,
                                           const char* InSupplementPath = nullptr,
                                           const char* InExpandedPath = nullptr) noexcept;

        /** Load UAL, sample the PCMF field, and create the skinned model. Needs GL. */
        [[nodiscard]] bool Initialize(const char* InModelPath,
                                      const char* InSupplementPath = nullptr,
                                      const char* InExpandedPath = nullptr) noexcept;

        /** Load UAL clips and create the skinned model without sampling the PCMF field. Needs GL. */
        [[nodiscard]] bool InitializeClipModel(const char* InModelPath,
                                               const char* InSupplementPath = nullptr,
                                               const char* InExpandedPath = nullptr) noexcept;

        /**
         * @brief Load UAL and build the clip/primitive table without sampling the PCMF field.
         *
         * The kernel-only showcase needs the clip player, the retarget skeleton, and the
         * primitive identity/timing, but not the field keys or the solve input.
         */
        [[nodiscard]] bool InitializeClips(const char* InModelPath,
                                           const char* InSupplementPath = nullptr,
                                           const char* InExpandedPath = nullptr) noexcept;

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

        /**
         * @brief Sample one asset clip into the retargeted PCMF skeleton at one phase.
         *
         * The pure-physics showcase plays the clip itself instead of the PCMF field: the host
         * samples the asset at its own clip time and hands the pose to the loop, so the visible
         * pose is the authored animation and the PCMF contacts never warp it.
         *
         * @param InClip Asset clip index.
         * @param InPhase Cycle phase in turns; wrapped into [0, 1).
         * @param OutPose Retargeted local pose with one joint per PCMF skeleton joint.
         * @param OutRootOffset Optional authored pelvis translation relative to the clip's bind
         *        pose, in the body-root frame. The host adds it to the pose root so the visible
         *        feet land where the clip authors them; a pinned pelvis turns the authored pelvis
         *        bob into foot float and sink.
         * @return false when the clip or the retarget data is unavailable.
         */
        [[nodiscard]] bool SampleClipPose(std::int32_t InClip,
                                          float InPhase,
                                          Pcmf::Pose& OutPose,
                                          Pcmf::Vector3* OutRootOffset = nullptr) noexcept;

        /** @return The asset clip behind one field primitive, or -1 when there is none. */
        [[nodiscard]] std::int32_t GetPrimitiveClip(std::uint32_t InPrimitiveIndex) const noexcept;

        /** @return The number of primitives the clip table exposes. */
        [[nodiscard]] std::uint32_t GetPrimitiveCount() const noexcept;

        /** @return The primitive identity and measures at one index; empty when out of range. */
        [[nodiscard]] const Pcmf::FieldPrimitiveInfo& GetPrimitiveInfo(std::uint32_t InPrimitiveIndex) const noexcept;

        /** @return The primitive table in field order. */
        [[nodiscard]] const std::vector<Pcmf::FieldPrimitiveInfo>& GetPrimitiveInfos() const noexcept;

        /** @return The asset clip behind one showcase animation, or -1 when there is none. */
        [[nodiscard]] std::int32_t GetShowcaseClip(std::uint32_t InShowcaseIndex) const noexcept;

        /** @return The number of animations the pure-physics showcase exposes. */
        [[nodiscard]] std::uint32_t GetShowcaseCount() const noexcept;

        /** @return The identity and measured speed of one showcase animation. */
        [[nodiscard]] const Pcmf::FieldPrimitiveInfo& GetShowcaseInfo(std::uint32_t InShowcaseIndex) const noexcept;

        /** @return The showcase table in Studio demo order. */
        [[nodiscard]] const std::vector<Pcmf::FieldPrimitiveInfo>& GetShowcaseInfos() const noexcept;

        /** @return The clip duration in seconds; zero when the index is out of range. */
        [[nodiscard]] float GetClipDuration(std::int32_t InClip) const noexcept;

        /**
         * @brief Detected contact windows of one clip and limb.
         *
         * Empty when the clip is out of range or the detection has not run. The windows are in
         * seconds from the clip start; a contact that crosses the loop seam is reported as two
         * windows, one ending at the clip end and one starting at zero.
         */
        [[nodiscard]] const std::vector<ClipContact>& GetClipContacts(std::int32_t InClip,
                                                                      std::uint32_t InLimb) const noexcept;

        /**
         * @brief Measured swing-foot clearance of one clip and limb, metres.
         *
         * The analysis samples the lowest sole point over the cycle; its peak is how high the
         * animation can lift that foot. A stepped surface whose riser exceeds this value cannot
         * be cleared by the clip.
         */
        [[nodiscard]] float GetClipFootLift(std::int32_t InClip, std::uint32_t InLimb) const noexcept;

        /**
         * @brief Authored stance reach of one clip, metres.
         *
         * The largest body-root-to-lowest-sole distance over the clip's contact frames: the body
         * height the animation expects when its stance boot is on the ground. The pure-physics
         * correction uses it as the body height above the support plane, so the authored leg
         * extension survives instead of being folded into a crouch calibrated for a walk.
         */
        [[nodiscard]] float GetClipStanceReach(std::int32_t InClip) const noexcept;

        /**
         * @brief Baked plantedness curve of one clip and limb.
         *
         * Entry `k` is the plantedness at the clip phase `k / ClipPlantWeightSamples`; see
         * @ref ClipContactSet::PlantWeight for the bake. The curve is all zero when the analysis has
         * not run for the clip; @ref HasClipPlantWeight reports whether it holds data.
         */
        [[nodiscard]] const std::array<float, ClipPlantWeightSamples>& GetClipPlantWeight(
            std::int32_t InClip, std::uint32_t InLimb) const noexcept;

        /** @return True when @ref GetClipPlantWeight holds a baked curve for that clip and limb. */
        [[nodiscard]] bool HasClipPlantWeight(std::int32_t InClip, std::uint32_t InLimb) const noexcept;

        /** @return How far the retarget sole plane sits above the skinned sole, metres. */
        [[nodiscard]] float GetMeshSoleOffset(std::uint32_t InLimb) const noexcept;

        /**
         * @brief Detect the contact windows of every primitive clip.
         *
         * Run it after the drive bank is loaded so the detection uses the project's analysis
         * settings; the drive opens its plants on the windows this produces.
         */
        [[nodiscard]] bool DetectClipContacts(const ContactDetectSettings& InSettings) noexcept;

        /** Store the detection settings without analyzing every clip. */
        void SetContactSettings(const ContactDetectSettings& InSettings) noexcept;

        /** Analyze one clip on first use; repeated calls return the cached result. */
        [[nodiscard]] bool EnsureClipContacts(std::int32_t InClip) noexcept;

        /** Draw the UAL character at the PCMF body root. */
        void Render(const Pcmf::Vector3& InBodyPosition, float InBodyYaw, const Math::Mat4& InViewProjection) noexcept;

        [[nodiscard]] const Asset::GltfAsset& GetAsset() const noexcept;

        /** @return Pelvis height above the sole plane in the retargeted bind pose, metres. */
        [[nodiscard]] float GetPelvisHeight() const noexcept;

        /** @return Ankle height above the sole plane, metres. */
        [[nodiscard]] float GetFootHeight() const noexcept;

        /**
         * @brief The retargeted sole plane above the asset root in the bind pose, metres.
         *
         * The retarget estimates the sole from the foot bones, so the plane sits one boot sole's
         * thickness above the mesh bottom. A host that grounds the model origin lifts the pose root
         * by this value so the visible mesh, not the bone plane, meets the floor.
         */
        [[nodiscard]] float GetSolePlaneHeight() const noexcept;

        /**
         * @brief World-space position of one retargeted joint in the kernel L frame.
         *
         * Uses the same pelvis-anchored model transform as @ref Render, so the value can be
         * compared directly with `WorldPose.Joints[joint].Translation`.
         *
         * @param InJoint PCMF joint index.
         * @param InBodyPosition Visible PCMF body root in the kernel frame.
         * @param InBodyYaw Visible body yaw in radians.
         * @param OutPosition Kernel-L joint position.
         * @return false when the joint or the player is unavailable.
         */
        [[nodiscard]] bool GetJointWorldPosition(std::uint32_t InJoint,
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

        [[nodiscard]] bool LoadAssets(const char* InModelPath,
                                      const char* InSupplementPath,
                                      const char* InExpandedPath) noexcept;

        [[nodiscard]] bool BuildRetargetSkeleton(std::int32_t InRootNode, std::int32_t InPelvisNode) noexcept;

        /**
         * @brief Recalibrate the phase-1 probe anchors at the A/T reference pose.
         *
         * The bind mesh can differ from the visible foot shape. When the asset carries an
         * c A_TPose clip, skin the foot at that pose and store the joint-relative sole offset;
         * without the clip the bind calibration from @ref BuildRetargetSkeleton remains.
         */
        [[nodiscard]] bool CalibrateContactProbes() noexcept;

        [[nodiscard]] bool BuildPrimitiveTable() noexcept;

        /** Analyze one showcase clip and write its contacts, lift, reach, and measured motion. */
        [[nodiscard]] bool AnalyzeShowcaseClip(std::uint32_t InShowcaseIndex) noexcept;

        /**
         * @brief Measure the visual swing-foot clearance of one clip.
         *
         * The analysis lift is relative to the authored root and omits the clip's pelvis bob
         * and the retarget sole plane. This samples the same pose the showcase plays, adds the
         * authored pelvis translation, and returns the highest mesh-sole point over the cycle.
         */
        [[nodiscard]] std::array<float, 2> MeasureClipFootLift(std::int32_t InClip) noexcept;

        /**
         * @brief Measure the body height a clip expects when its stance boot is on the ground.
         *
         * Samples the same pose the showcase plays and keeps the largest root-to-lowest-sole
         * depth over the frames inside a detected contact window. The result is the clip's own
         * stance reach, independent of the global stand calibration.
         */
        [[nodiscard]] float MeasureClipStanceReach(std::int32_t InClip) noexcept;

        [[nodiscard]] bool BuildField() noexcept;

        Asset::GltfAsset Asset{};
        Animation::AnimationPlayer Player{};
        Render::SkinnedModel Model{};
        std::vector<Math::Mat4> JointMatrices{};
        std::vector<RetargetJoint> Retarget{};

        /** Asset clip of each field primitive, in primitive order. */
        std::vector<std::int32_t> PrimitiveClips{};

        /** Identity and measures of each primitive, in primitive order. */
        std::vector<Pcmf::FieldPrimitiveInfo> PrimitiveInfos{};

        /** Asset clip of each pure-physics showcase animation, in Studio demo order. */
        std::vector<std::int32_t> ShowcaseClips{};

        /** Identity and measured speed of each showcase animation, in Studio demo order. */
        std::vector<Pcmf::FieldPrimitiveInfo> ShowcaseInfos{};

        /** Detected contact windows per asset clip and limb. */
        std::vector<std::array<std::vector<ClipContact>, 2>> ClipContacts{};

        /** Detection settings captured by \ref SetContactSettings. */
        ContactDetectSettings DetectSettings{};

        /** One after the detection settings are stored. */
        std::uint8_t DetectActive{0U};

        /** Measured swing-foot clearance per asset clip and limb, metres. */
        std::vector<std::array<float, 2>> ClipFootLift{};

        /** Authored stance reach per asset clip, metres. */
        std::vector<float> ClipStanceReach{};

        /** Baked plantedness curve per asset clip, limb, and phase sample. */
        std::vector<std::array<std::array<float, ClipPlantWeightSamples>, 2>> ClipPlantWeight{};

        /** True when the baked plantedness curve of one asset clip and limb holds data. */
        std::vector<std::array<std::uint8_t, 2>> ClipPlantWeightValid{};

        /** Retarget sole plane above the skinned sole, metres, per limb. */
        float MeshSoleOffset[2]{0.0F, 0.0F};

        /**
         * @brief Calibrated heel, toe, and toe-tip probes in the bone bind frames.
         *
         * The Studio analysis decides contact on the lower of the heel and toe probes; the local
         * points come from the lowest skinned sole vertices, the same selection rule.
         */
        struct SoleProbe
        {
            Pcmf::Vector3 Heel{};

            Pcmf::Vector3 Toe{};

            Pcmf::Vector3 Tip{};

            bool Valid{false};
        };

        SoleProbe Probes[2]{};

        Pcmf::Skeleton SkeletonData{};
        Pcmf::Field FieldData{};
        std::int32_t PelvisNode{-1};
        std::int32_t RootBoneNode{-1};
        /** Pelvis bind position in the kernel L frame. */
        Math::Vec3 PelvisModelOffset{0.0F, 0.0F, 0.9F};
        float PelvisHeight{0.90F};
        float FootHeight{0.08F};
        bool Initialized{false};
        bool ModelReady{false};
    };
}  // namespace Cbl::Demo::PcmfLab
