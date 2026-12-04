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

    /**
     * Half-width of the walkable trail, in meters.
     *
     * The height profile depends only on the forward coordinate. A wide lateral half-space
     * therefore makes eight-way movement possible without a second streaming axis; the
     * value leaves several kilometres of lateral room in the showcase.
     */
    inline constexpr float InfiniteHalfWidth{4096.0F};

    /** Inclination of the infinite slope, in degrees (33 percent grade). */
    inline constexpr float InfiniteSlopeDegrees{18.26F};

    /** Tangent of @ref InfiniteSlopeDegrees: 0.33, a 33 percent grade. */
    inline constexpr float InfiniteSlopeTangent{0.33F};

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
