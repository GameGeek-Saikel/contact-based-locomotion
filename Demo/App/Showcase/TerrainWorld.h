// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TerrainWorld.h
 * @brief Showcase terrain presets and their kernel reference world.
 *
 * This is a host-side demo utility. It builds deterministic flat, stair, and slope
 * geometry without depending on the render kit or a window, so the same world can be
 * used by headless tests and by the visual showcase. Nothing here belongs to the
 * kernel or the PCMF library.
 */

#pragma once

#include <Demo/Kit/Scene/ProceduralTerrain.h>
#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <array>
#include <cstdint>

namespace Cbl::Demo::Showcase
{
    namespace HostGeometry = Cbl::Host::Geometry;

    /** Selectable terrain presets for the three showcase layers. */
    enum class TerrainPreset : std::uint8_t
    {
        Flat = 0U,

        /** Stairs and a ramp on an otherwise flat course. */
        Course = 1U,

        /** Infinite 18.26 degree slope along +X (L forward), a 33 percent grade. */
        Slope = 2U,

        /** Infinite 0.18 m / 0.35 m stairs along +X (L forward). */
        Stairs = 3U,
    };

    /** The immutable reference world plus the material table used by the kernel. */
    struct TerrainWorld
    {
        HostGeometry::ReferenceWorld World{};

        std::array<float, HostGeometry::MaxMaterialEntries> MaterialFriction{};

        std::uint32_t GroundCount{0U};
    };

    /** @return A human-readable preset name. */
    [[nodiscard]] const char* TerrainName(TerrainPreset InPreset) noexcept;

    /** Sliding window state for one infinite profile. */
    struct InfiniteTrail
    {
        TerrainWorld World{};

        Scene::InfiniteProfile Profile{Scene::InfiniteProfile::Flat};

        Scene::InfiniteProfileConfig Config{};

        /** First tread of the window. The slope uses this as the mesh's lower edge. */
        std::int64_t StartStep{0};

        std::uint32_t NextIndex{0U};
    };

    /** @brief Build the initial infinite window for \p InPreset around the forward coordinate \p InBodyX. */
    void BuildInfiniteTrail(TerrainPreset InPreset, float InBodyX, InfiniteTrail& OutTrail) noexcept;

    /**
     * @brief Stream new steps ahead when the body advances.
     *
     * Existing steps keep their box index and primitive id; only the oldest box is
     * recycled, so contact state for the rest of the window stays addressable.
     *
     * @return true when the window moved.
     */
    [[nodiscard]] bool AdvanceInfiniteTrail(float InBodyX, InfiniteTrail& InOutTrail) noexcept;

    /** @brief Build the reference world for one preset. */
    void BuildTerrainWorld(TerrainPreset InPreset, TerrainWorld& OutWorld) noexcept;
}  // namespace Cbl::Demo::Showcase
