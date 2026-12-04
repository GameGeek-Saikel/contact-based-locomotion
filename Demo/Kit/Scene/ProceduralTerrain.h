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

    /** Inclination of the infinite slope, in degrees. */
    inline constexpr float InfiniteSlopeDegrees{30.0F};

    /** Tangent of @ref InfiniteSlopeDegrees: 1 / sqrt(3). */
    inline constexpr float InfiniteSlopeTangent{0.57735027F};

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
                return InfiniteProfileConfig{1.0F, InfiniteSlopeTangent, 0.0F};
            case InfiniteProfile::Stairs:
                return InfiniteProfileConfig{0.35F, 0.0F, 0.18F};
            case InfiniteProfile::Flat:
            default:
                return InfiniteProfileConfig{};
        }
    }

    /** @return The profile height at \p InY: a smooth incline for slope, step tops for stairs. */
    [[nodiscard]] inline float InfiniteHeight(InfiniteProfile InProfile, float InY) noexcept
    {
        const InfiniteProfileConfig config{GetInfiniteProfile(InProfile)};
        switch (InProfile)
        {
            case InfiniteProfile::Slope:
                return config.Slope * InY;
            case InfiniteProfile::Stairs:
            {
                // A float y derived from a tread multiple can land a few ULPs below the
                // boundary, which would snap a whole riser down. The guard is far below
                // any authored riser and only absorbs that quantization noise.
                constexpr float BoundaryEpsilon{1.0F / 65536.0F};
                return config.Rise * std::floor((InY / config.Tread) + BoundaryEpsilon);
            }
            case InfiniteProfile::Flat:
            default:
                return 0.0F;
        }
    }
}  // namespace Cbl::Demo::Scene
