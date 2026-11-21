// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.cpp
 * @brief UAL animation playback for the PCMF showcase layers.
 */

#include <Demo/App/PcmfLab/UalPreview.h>

#include <Demo/Asset/GltfLoader.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>

namespace Cbl::Demo::PcmfLab
{
    bool UalPreview::Initialize(const char* InModelPath) noexcept
    {
        if (!Asset::LoadGltf(InModelPath, Asset))
        {
            return false;
        }
        Player.Initialize(Asset);
        if (!Model.Initialize(Asset))
        {
            return false;
        }
        IdleClip = Asset.FindAnimation("Idle_Loop");
        if (IdleClip < 0)
        {
            IdleClip = Asset.FindAnimation("Idle");
        }
        WalkClip = Asset.FindAnimation("Walk_Fwd_Loop");
        RunClip = Asset.FindAnimation("Jog_Fwd_Loop");
        if (RunClip < 0)
        {
            RunClip = Asset.FindAnimation("Run_Fwd_Loop");
        }
        CurrentClip = IdleClip;
        Player.SetClip(CurrentClip);
        Player.SetTime(0.0F);
        Player.Evaluate(JointMatrices);
        Model.SetJointMatrices(JointMatrices);

        PelvisHeight = 0.0F;
        const std::int32_t root{Player.GetRootJointNode()};
        const std::vector<Math::Mat4>& globals{Player.GetNodeGlobals()};
        if ((root >= 0) && (static_cast<std::size_t>(root) < globals.size()))
        {
            PelvisHeight = std::max(0.0F, glm::vec3(globals[static_cast<std::size_t>(root)][3]).y);
        }
        Initialized = true;
        return true;
    }

    bool UalPreview::IsInitialized() const noexcept
    {
        return Initialized;
    }

    void UalPreview::Update(float InSpeedMetersPerSecond, float InDeltaSeconds) noexcept
    {
        if (!Initialized)
        {
            return;
        }
        std::int32_t desired{IdleClip};
        if (InSpeedMetersPerSecond > 2.6F)
        {
            desired = (RunClip >= 0) ? RunClip : WalkClip;
        }
        else if (InSpeedMetersPerSecond > 0.20F)
        {
            desired = (WalkClip >= 0) ? WalkClip : IdleClip;
        }
        if (desired != CurrentClip)
        {
            CurrentClip = desired;
            Player.SetClip(CurrentClip);
            Player.SetTime(0.0F);
        }
        Player.Advance(InDeltaSeconds);
        Player.Evaluate(JointMatrices);
        Model.SetJointMatrices(JointMatrices);
    }

    void UalPreview::Render(const Pcmf::Vector3& InBodyPosition,
                            float InBodyYaw,
                            const Math::Mat4& InViewProjection) noexcept
    {
        if (!Initialized)
        {
            return;
        }
        const Math::Vec3 origin{InBodyPosition.X, InBodyPosition.Z - PelvisHeight, InBodyPosition.Y};
        const Math::Mat4 model{glm::translate(Math::Mat4{1.0F}, origin) *
                               glm::rotate(Math::Mat4{1.0F}, InBodyYaw, Math::Vec3{0.0F, 1.0F, 0.0F})};
        Model.Render(model, InViewProjection);
    }

    const Asset::GltfAsset& UalPreview::GetAsset() const noexcept
    {
        return Asset;
    }
}  // namespace Cbl::Demo::PcmfLab
