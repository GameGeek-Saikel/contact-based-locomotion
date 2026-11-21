// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ProceduralTerrain.h
 * @brief Infinite flat, slope, and stair profiles shared by the kernel world and render scene.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace Cbl::Demo::Scene
{
    /** Infinite terrain profiles used by the sliding showcase window. */
    enum class InfiniteProfile : std::uint8_t
    {
        Flat = 0U,

        Slope = 1U,

        Stairs = 2U,
    };

    /** Steps kept in the sliding window; the window is recycled as the body advances. */
    inline constexpr std::uint32_t InfiniteStepCount{24U};

    /** Half-width of the walkable trail, in meters. */
    inline constexpr float InfiniteHalfWidth{4.0F};

    /** Tread, slope, and riser of one profile. */
    struct InfiniteProfileConfig
    {
        float Tread{1.0F};

        float Slope{0.0F};

        float Rise{0.0F};
    };

    /** @return Tread/slope/riser for \p InProfile. */
    [[nodiscard]] inline InfiniteProfileConfig GetInfiniteProfile(InfiniteProfile InProfile) noexcept
    {
        switch (InProfile)
        {
            case InfiniteProfile::Slope:
                return InfiniteProfileConfig{1.0F, 0.0524078F, 0.0F};  // 3 degrees
            case InfiniteProfile::Stairs:
                return InfiniteProfileConfig{0.35F, 0.0F, 0.18F};
            case InfiniteProfile::Flat:
            default:
                return InfiniteProfileConfig{};
        }
    }

    /** @return The profile height at \p InY (step tops for slope/stairs). */
    [[nodiscard]] inline float InfiniteHeight(InfiniteProfile InProfile, float InY) noexcept
    {
        const InfiniteProfileConfig config{GetInfiniteProfile(InProfile)};
        switch (InProfile)
        {
            case InfiniteProfile::Slope:
                return config.Slope * InY;
            case InfiniteProfile::Stairs:
                return config.Rise * std::floor(InY / config.Tread);
            case InfiniteProfile::Flat:
            default:
                return 0.0F;
        }
    }
}  // namespace Cbl::Demo::Scene
