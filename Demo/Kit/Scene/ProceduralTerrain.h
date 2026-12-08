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
     * Render-scene margins, in meters.
     *
     * The kernel window is only 24 steps long and streams on every tread. The render scene is much
     * more expensive to rebuild, so it keeps a wider window and refreshes only after the body has
     * moved a coarse distance. The behind margin must exceed the backward refresh distance, or the
     * body can walk past the generated edge before the scene is rebuilt (which reads as stairs that
     * have not been generated yet).
     */
    inline constexpr float InfiniteRenderBehindMeters{24.0F};

    inline constexpr float InfiniteRenderAheadMeters{64.0F};

    /** Rebuild once the body has moved this far from the scene anchor. */
    inline constexpr float InfiniteRenderForwardRebuildMeters{16.0F};

    inline constexpr float InfiniteRenderBackwardRebuildMeters{8.0F};

    static_assert(InfiniteRenderBehindMeters > InfiniteRenderBackwardRebuildMeters,
                  "the render window must stay behind the body until the next rebuild");
    static_assert(InfiniteRenderAheadMeters > InfiniteRenderForwardRebuildMeters,
                  "the render window must stay ahead of the body until the next rebuild");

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

    /** @return The first render-window step for a body at \p InBodyX. */
    [[nodiscard]] inline std::int64_t InfiniteRenderStartStep(InfiniteProfile InProfile, float InBodyX) noexcept
    {
        const float tread{GetInfiniteProfile(InProfile).Tread};
        return static_cast<std::int64_t>(std::floor((InBodyX - InfiniteRenderBehindMeters) / tread));
    }

    /**
     * @return The number of render-window steps that covers both margins.
     *
     * The extra step absorbs the floor at the rear edge: the start is snapped down to a whole
     * tread, so without it the far edge can land up to one tread short of the forward margin.
     */
    [[nodiscard]] inline std::uint32_t InfiniteRenderStepCount(InfiniteProfile InProfile) noexcept
    {
        const float tread{GetInfiniteProfile(InProfile).Tread};
        return static_cast<std::uint32_t>(std::ceil((InfiniteRenderBehindMeters + InfiniteRenderAheadMeters) / tread)) +
               1U;
    }

    /**
     * @return true when a render scene anchored at \p InAnchorX needs to be rebuilt for \p InBodyX.
     *
     * Rebuilding is asymmetric: the scene extends far ahead, so a forward walk can run through the
     * whole forward budget, while the rear margin is smaller and must be refreshed sooner.
     */
    [[nodiscard]] inline bool InfiniteRenderNeedsRebuild(float InAnchorX, float InBodyX) noexcept
    {
        const float delta{InBodyX - InAnchorX};
        return (delta >= InfiniteRenderForwardRebuildMeters) || (delta <= -InfiniteRenderBackwardRebuildMeters);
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

    /**
     * @return The continuous macro height at @p InY.
     *
     * The stair height is a step function: following it moves the camera one riser per tread.
     * The macro line through the tread tops spreads the same climb over the tread run, so a
     * camera can follow the staircase without a vertical jump at every edge. Flat and slope
     * profiles return their exact height.
     */
    [[nodiscard]] inline float InfiniteMacroHeight(InfiniteProfile InProfile, float InY) noexcept
    {
        const InfiniteProfileConfig config{GetInfiniteProfile(InProfile)};
        if ((InProfile == InfiniteProfile::Stairs) && (config.Tread > 0.0F))
        {
            return (config.Rise / config.Tread) * InY;
        }
        return InfiniteHeight(InProfile, InY);
    }
}  // namespace Cbl::Demo::Scene
