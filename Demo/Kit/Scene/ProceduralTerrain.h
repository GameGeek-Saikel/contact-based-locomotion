// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ProceduralTerrain.h
 * @brief Deterministic height function shared by the kernel world and the render scene.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace Cbl::Demo::Scene
{
    /** Steps kept in the sliding procedural window. */
    inline constexpr std::uint32_t ProceduralStepCount{24U};

    /** Step tread and half-width, in meters. */
    inline constexpr float ProceduralTread{1.0F};

    inline constexpr float ProceduralHalfWidth{4.0F};

    /**
     * @return The procedural world height at \p InY.
     *
     * A gentle upward trend plus two low-frequency undulations keeps every 1 m step
     * walkable while the trail changes shape as the body advances.
     */
    [[nodiscard]] inline float ProceduralHeight(float InY) noexcept
    {
        const double y{static_cast<double>(InY)};
        return static_cast<float>((0.05 * y) + (0.22 * std::sin(0.10 * y)) + (0.08 * std::sin(0.27 * y)));
    }
}  // namespace Cbl::Demo::Scene
