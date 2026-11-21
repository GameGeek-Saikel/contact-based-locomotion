// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TerrainWorld.cpp
 * @brief Deterministic showcase terrain without a render-kit dependency.
 */

#include <Demo/App/Showcase/TerrainWorld.h>

#include <array>

namespace Cbl::Demo::Showcase
{
    namespace
    {
        [[nodiscard]] std::int64_t RawFromMeters(double InMeters) noexcept
        {
            return static_cast<std::int64_t>(InMeters * 16777216.0);
        }

        void AddGround(HostGeometry::ReferenceWorld& InOutWorld,
                       std::int64_t InMinX,
                       std::int64_t InMaxX,
                       std::int64_t InMinY,
                       std::int64_t InMaxY,
                       std::int64_t InHeight,
                       std::uint32_t InPrimitive) noexcept
        {
            (void)HostGeometry::AddBox(InOutWorld,
                                       HostGeometry::KernelRaw3{InMinX, InMinY, InHeight - RawFromMeters(0.2)},
                                       HostGeometry::KernelRaw3{InMaxX, InMaxY, InHeight},
                                       InPrimitive,
                                       0U,
                                       static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable));
        }

        void BuildFlat(TerrainWorld& OutWorld) noexcept
        {
            AddGround(OutWorld.World,
                      RawFromMeters(-50.0),
                      RawFromMeters(50.0),
                      RawFromMeters(-50.0),
                      RawFromMeters(50.0),
                      0,
                      0U);
            OutWorld.GroundCount = 1U;
        }

        void BuildCourse(TerrainWorld& OutWorld) noexcept
        {
            BuildFlat(OutWorld);
            // A 12-step stair run on the right side; 0.18 m rise and 0.35 m tread.
            for (std::uint32_t step{0U}; step < 12U; ++step)
            {
                const std::int64_t x0{RawFromMeters(2.0 + (static_cast<double>(step) * 0.35))};
                const std::int64_t x1{RawFromMeters(2.0 + (static_cast<double>(step + 1U) * 0.35))};
                const std::int64_t top{RawFromMeters(0.18 * static_cast<double>(step + 1U))};
                (void)HostGeometry::AddBox(OutWorld.World,
                                           HostGeometry::KernelRaw3{x0, RawFromMeters(-1.5), top - RawFromMeters(0.18)},
                                           HostGeometry::KernelRaw3{x1, RawFromMeters(1.5), top},
                                           10U + step,
                                           0U,
                                           static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable));
            }
            // A ramp on the left side, built as one triangle pair.
            const std::uint32_t mesh{HostGeometry::AddMesh(
                OutWorld.World, 40U, 0U, static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable))};
            if ((mesh < HostGeometry::MaxGeometryMeshes) && (OutWorld.World.MeshCount > 0U))
            {
                const HostGeometry::KernelRaw3 a{RawFromMeters(-8.0), RawFromMeters(-4.0), 0};
                const HostGeometry::KernelRaw3 b{RawFromMeters(-2.0), RawFromMeters(-4.0), 0};
                const HostGeometry::KernelRaw3 c{RawFromMeters(-8.0), RawFromMeters(4.0), 0};
                const HostGeometry::KernelRaw3 d{RawFromMeters(-2.0), RawFromMeters(4.0), 0};
                const HostGeometry::KernelRaw3 e{RawFromMeters(-2.0), RawFromMeters(-4.0), RawFromMeters(1.2)};
                const HostGeometry::KernelRaw3 f{RawFromMeters(-2.0), RawFromMeters(4.0), RawFromMeters(1.2)};
                (void)HostGeometry::AddMeshTriangle(OutWorld.World, mesh, a, b, e);
                (void)HostGeometry::AddMeshTriangle(OutWorld.World, mesh, a, e, c);
                (void)HostGeometry::AddMeshTriangle(OutWorld.World, mesh, c, e, f);
                (void)HostGeometry::AddMeshTriangle(OutWorld.World, mesh, b, d, f);
                (void)HostGeometry::AddMeshTriangle(OutWorld.World, mesh, b, f, e);
            }
        }
    }  // namespace

    const char* TerrainName(TerrainPreset InPreset) noexcept
    {
        return (InPreset == TerrainPreset::Course) ? "course" : "flat";
    }

    void BuildTerrainWorld(TerrainPreset InPreset, TerrainWorld& OutWorld) noexcept
    {
        OutWorld = TerrainWorld{};
        OutWorld.MaterialFriction.fill(0.9F);
        if (InPreset == TerrainPreset::Course)
        {
            BuildCourse(OutWorld);
        }
        else
        {
            BuildFlat(OutWorld);
        }
        for (std::uint32_t material{0U}; material < OutWorld.MaterialFriction.size(); ++material)
        {
            (void)HostGeometry::SetMaterialFriction(
                OutWorld.World,
                material,
                static_cast<std::uint16_t>(Kernel::Math::QuantizeToRawBits(
                    static_cast<double>(OutWorld.MaterialFriction[material]), 32768.0, 0, 32767)));
        }
    }
}  // namespace Cbl::Demo::Showcase
