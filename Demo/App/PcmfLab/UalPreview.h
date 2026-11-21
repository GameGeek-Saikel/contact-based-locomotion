// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.h
 * @brief UAL-sampled PCMF field and visible UAL character.
 *
 * This adapter samples real UAL clips into PCMF field primitives, builds a PCMF
 * skeleton from the UAL skin hierarchy, and renders the same skeleton back onto the
 * UAL skinned model. The PCMF pose and the model therefore share one joint mapping:
 * no separate Motion Matching clip playback is used for the visible avatar.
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

        /** Load UAL and sample the PCMF field without creating a GL model. */
        [[nodiscard]] bool InitializeField(const char* InModelPath) noexcept;

        /** Load UAL, sample the PCMF field, and create the skinned model. Needs GL. */
        [[nodiscard]] bool Initialize(const char* InModelPath) noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        [[nodiscard]] bool IsFieldReady() const noexcept;

        /** @return The PCMF skeleton built from the UAL skin hierarchy. */
        [[nodiscard]] const Pcmf::Skeleton& GetSkeleton() const noexcept;

        /** Move the UAL-sampled field into the PCMF backend. */
        [[nodiscard]] Pcmf::Field TakeField() noexcept;

        /** Apply one PCMF local pose to the UAL skeleton and resolve model matrices. */
        void Update(const Pcmf::Pose& InPose) noexcept;

        /** Draw the UAL character at the PCMF body root. */
        void Render(const Pcmf::Vector3& InBodyPosition, float InBodyYaw, const Math::Mat4& InViewProjection) noexcept;

        [[nodiscard]] const Asset::GltfAsset& GetAsset() const noexcept;

    private:
        Asset::GltfAsset Asset{};
        Animation::AnimationPlayer Player{};
        Render::SkinnedModel Model{};
        std::vector<Math::Mat4> JointMatrices{};
        std::vector<std::int32_t> JointToNode{};
        Pcmf::Skeleton SkeletonData{};
        Pcmf::Field FieldData{};
        float PelvisHeight{0.0F};
        bool Initialized{false};
        bool ModelReady{false};
    };
}  // namespace Cbl::Demo::PcmfLab
