// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundModel.h
 * @brief Demo scene preset to physics ground-model mapping.
 *
 * The physics loop consumes GroundModelConfig, not a terrain label. This mapping belongs to
 * the demo's procedural scene layer; a production host fills the same fields from collision
 * or navmesh queries.
 */

#pragma once

#include <Demo/App/PcmfLab/Pcml.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    /** @return The ground model of one demo scene preset. */
    [[nodiscard]] inline GroundModelConfig MakeGroundModel(std::uint8_t InPreset) noexcept
    {
        GroundModelConfig ground{};
        if (InPreset == 2U)
        {
            // Steep, continuous slope: the ground-follow window has to cover one tick of a fast
            // descent, and the support plane carries the climb.
            ground.ProbeUpM = 1.20F;
            ground.ProbeDownM = 1.80F;
            ground.LandToleranceM = 1.00F;
            return ground;
        }
        if (InPreset != 3U)
        {
            return ground;
        }
        // Discrete staircase: a tread plane, a discrete climb step, and a body height that keeps
        // the tread instead of the clip's root bob.
        constexpr float tread{0.35F};
        constexpr float rise{0.18F};
        const float grade{rise / tread};
        const float length{std::sqrt((grade * grade) + 1.0F)};
        ground.MinClimbStepM = rise + 0.02F;
        ground.TreadPitchM = tread;
        ground.TreadRiseM = rise;
        ground.SupportHoldTicks = 12U;
        ground.StairHeightFollow = 1U;
        ground.UseArbiterLoad = 0U;
        ground.ProjectDriveRow = 1U;
        ground.UseBodyColumnHeight = 0U;
        ground.StanceHeightFilterSeconds = 0.0F;
        ground.UseReferencePlane = 1U;
        ground.ReferenceNormal = Pcmf::Vector3{-grade / length, 0.0F, 1.0F / length};
        ground.ReferenceOffset = 0.0F;
        ground.LimitHostHeightRate = 1U;
        ground.ApplyGradePowerLimit = 1U;
        return ground;
    }
}  // namespace Cbl::Demo::PcmfLab
