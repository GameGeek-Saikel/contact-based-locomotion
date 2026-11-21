// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.h
 * @brief Real UAL character rendering for the PCMF showcase layers.
 *
 * The host loads the UAL model and its animation clips, selects Idle/Walk/Run by
 * PCMF body speed, and advances the existing AnimationPlayer. The rendered avatar
 * is real UAL data; the PCMF still owns the query, plan, pose report, and coupling
 * correction shown by the debug HUD. This is a display adapter only.
 */

#pragma once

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

        /** Load UAL glTF and create the skinned model. Requires an active GL context. */
        [[nodiscard]] bool Initialize(const char* InModelPath) noexcept;

        /** @return Whether asset, player, and model are ready. */
        [[nodiscard]] bool IsInitialized() const noexcept;

        /** Select Idle/Walk/Run by speed and advance the UAL animation by one tick. */
        void Update(float InSpeedMetersPerSecond, float InDeltaSeconds) noexcept;

        /** Draw the skinned character at the PCMF body root. */
        void Render(const Pcmf::Vector3& InBodyPosition, float InBodyYaw, const Math::Mat4& InViewProjection) noexcept;

        /** @return The loaded asset, for diagnostics. */
        [[nodiscard]] const Asset::GltfAsset& GetAsset() const noexcept;

    private:
        Asset::GltfAsset Asset{};
        Animation::AnimationPlayer Player{};
        Render::SkinnedModel Model{};
        std::vector<Math::Mat4> JointMatrices{};
        std::int32_t IdleClip{-1};
        std::int32_t WalkClip{-1};
        std::int32_t RunClip{-1};
        std::int32_t CurrentClip{-1};
        float PelvisHeight{0.0F};
        bool Initialized{false};
    };
}  // namespace Cbl::Demo::PcmfLab
