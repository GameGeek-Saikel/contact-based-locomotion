// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TerrainWorld.cpp
 * @brief Deterministic showcase terrain without a render-kit dependency.
 *
 * Flat and stairs are endless sliding box windows; the slope is a continuous
 * 18.26 degree triangle mesh clipped to the same window, so it is a real incline rather
 * than a finely stepped staircase. The course preset is the finite test course used
 * by the fused demo.
 */

#include <Demo/App/Showcase/TerrainWorld.h>

#include <array>
#include <cmath>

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

        /** Finite base plane for the test course. */
        void BuildFlatBase(TerrainWorld& OutWorld) noexcept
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

        [[nodiscard]] Scene::InfiniteProfile ProfileOf(TerrainPreset InPreset) noexcept
        {
            switch (InPreset)
            {
                case TerrainPreset::Slope:
                    return Scene::InfiniteProfile::Slope;
                case TerrainPreset::Stairs:
                    return Scene::InfiniteProfile::Stairs;
                case TerrainPreset::Flat:
                default:
                    return Scene::InfiniteProfile::Flat;
            }
        }

        void SetStepBox(InfiniteTrail& InOutTrail, std::uint32_t InIndex, std::int64_t InStep) noexcept
        {
            // Quantize the tread once and derive every boundary from that integer. Adding
            // the meter-space tread instead leaves one-raw-unit slivers between neighbours,
            // which read as cracks along the procedural staircase.
            const auto treadRaw{
                static_cast<std::int64_t>(std::llround(static_cast<double>(InOutTrail.Config.Tread) * 16777216.0))};
            // L 帧：前向是 +X，横向是 +Y。
            const std::int64_t x0Raw{InStep * treadRaw};
            const std::int64_t x1Raw{x0Raw + treadRaw};
            const double top{
                (InOutTrail.Profile == Scene::InfiniteProfile::Stairs)
                    ? (static_cast<double>(InOutTrail.Config.Rise) * static_cast<double>(InStep))
                    : static_cast<double>(Scene::InfiniteHeight(
                          InOutTrail.Profile, static_cast<float>(static_cast<double>(x0Raw) / 16777216.0)))};
            HostGeometry::RefBox& box{InOutTrail.World.World.Boxes[InIndex]};
            box = HostGeometry::RefBox{};
            box.Header.PrimitiveId = static_cast<std::uint32_t>(InStep & 0x7FFFFFFF);
            box.Header.Material = 0U;
            box.Header.Flags = static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable);
            box.Min = HostGeometry::KernelRaw3{
                x0Raw, RawFromMeters(-static_cast<double>(Scene::InfiniteHalfWidth)), RawFromMeters(top - 0.2)};
            box.Max = HostGeometry::KernelRaw3{
                x1Raw, RawFromMeters(static_cast<double>(Scene::InfiniteHalfWidth)), RawFromMeters(top)};
        }

        /**
         * @brief Replace the slope window with one continuous inclined triangle mesh.
         *
         * A box window can only approximate an incline with treads, which is what made the
         * old "slope" look and behave like a shallow staircase. The kernel reference world
         * supports triangle meshes, and the whole plane is one primitive, so rebuilding the
         * window keeps the contact key stable while the body advances.
         */
        void BuildSlopeWindow(InfiniteTrail& InOutTrail) noexcept
        {
            constexpr std::uint32_t SlopePrimitiveId{1U};

            HostGeometry::ReferenceWorld& world{InOutTrail.World.World};
            world.BoxCount = 0U;
            world.MeshCount = 0U;
            world.TriangleCount = 0U;
            InOutTrail.World.GroundCount = 1U;

            const std::uint32_t mesh{
                HostGeometry::AddMesh(world,
                                      SlopePrimitiveId,
                                      0U,
                                      static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable))};
            if (mesh >= HostGeometry::MaxGeometryMeshes)
            {
                return;
            }

            const auto treadRaw{
                static_cast<std::int64_t>(std::llround(static_cast<double>(InOutTrail.Config.Tread) * 16777216.0))};
            const double halfWidth{static_cast<double>(Scene::InfiniteHalfWidth)};
            for (std::uint32_t index{0U}; index < Scene::InfiniteStepCount; ++index)
            {
                const std::int64_t x0Raw{(InOutTrail.StartStep + static_cast<std::int64_t>(index)) * treadRaw};
                const std::int64_t x1Raw{x0Raw + treadRaw};
                const double x0{static_cast<double>(x0Raw) / 16777216.0};
                const double x1{static_cast<double>(x1Raw) / 16777216.0};
                const double z0{
                    static_cast<double>(Scene::InfiniteHeight(Scene::InfiniteProfile::Slope, static_cast<float>(x0)))};
                const double z1{
                    static_cast<double>(Scene::InfiniteHeight(Scene::InfiniteProfile::Slope, static_cast<float>(x1)))};

                // Winding is chosen so both triangles face up and toward -X, matching the
                // surface normal the contact solver derives from the same vertices.
                const HostGeometry::KernelRaw3 a{x0Raw, RawFromMeters(-halfWidth), RawFromMeters(z0)};
                const HostGeometry::KernelRaw3 b{x0Raw, RawFromMeters(halfWidth), RawFromMeters(z0)};
                const HostGeometry::KernelRaw3 c{x1Raw, RawFromMeters(halfWidth), RawFromMeters(z1)};
                const HostGeometry::KernelRaw3 d{x1Raw, RawFromMeters(-halfWidth), RawFromMeters(z1)};
                // Counter-clockwise from above after the +X-forward axis swap.
                (void)HostGeometry::AddMeshTriangle(world, mesh, a, d, b);
                (void)HostGeometry::AddMeshTriangle(world, mesh, b, d, c);
            }
        }

        void FinishMaterials(TerrainWorld& OutWorld) noexcept
        {
            for (std::uint32_t material{0U}; material < OutWorld.MaterialFriction.size(); ++material)
            {
                (void)HostGeometry::SetMaterialFriction(
                    OutWorld.World,
                    material,
                    static_cast<std::uint16_t>(Kernel::Math::QuantizeToRawBits(
                        static_cast<double>(OutWorld.MaterialFriction[material]), 32768.0, 0, 32767)));
            }
        }

        void BuildCourse(TerrainWorld& OutWorld) noexcept
        {
            BuildFlatBase(OutWorld);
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

    void BuildInfiniteTrail(TerrainPreset InPreset, float InBodyX, InfiniteTrail& OutTrail) noexcept
    {
        OutTrail = InfiniteTrail{};
        OutTrail.Profile = ProfileOf(InPreset);
        OutTrail.Config = Scene::GetInfiniteProfile(OutTrail.Profile);
        OutTrail.World.MaterialFriction.fill(0.9F);
        const double tread{static_cast<double>(OutTrail.Config.Tread)};
        OutTrail.StartStep = static_cast<std::int64_t>(std::floor(static_cast<double>(InBodyX) / tread)) - 8;
        if (OutTrail.Profile == Scene::InfiniteProfile::Slope)
        {
            BuildSlopeWindow(OutTrail);
        }
        else
        {
            OutTrail.World.World.BoxCount = Scene::InfiniteStepCount;
            OutTrail.World.GroundCount = Scene::InfiniteStepCount;
            for (std::uint32_t index{0U}; index < Scene::InfiniteStepCount; ++index)
            {
                SetStepBox(OutTrail, index, OutTrail.StartStep + static_cast<std::int64_t>(index));
            }
        }
        FinishMaterials(OutTrail.World);
        OutTrail.NextIndex = 0U;
    }

    bool AdvanceInfiniteTrail(float InBodyX, InfiniteTrail& InOutTrail) noexcept
    {
        const double tread{static_cast<double>(InOutTrail.Config.Tread)};
        const std::int64_t target{static_cast<std::int64_t>(std::floor(static_cast<double>(InBodyX) / tread)) - 8};
        if (target < InOutTrail.StartStep)
        {
            // The body can descend the slope backwards. The window is anchored at the body,
            // so a backward move rebuilds it at the new anchor instead of leaving the body
            // outside the geometry (which reads as a takeoff: no contact, no ground follow).
            InOutTrail.StartStep = target;
            if (InOutTrail.Profile == Scene::InfiniteProfile::Slope)
            {
                BuildSlopeWindow(InOutTrail);
            }
            else
            {
                InOutTrail.World.World.BoxCount = Scene::InfiniteStepCount;
                InOutTrail.World.GroundCount = Scene::InfiniteStepCount;
                for (std::uint32_t index{0U}; index < Scene::InfiniteStepCount; ++index)
                {
                    SetStepBox(InOutTrail, index, target + static_cast<std::int64_t>(index));
                }
                InOutTrail.NextIndex = 0U;
            }
            return true;
        }
        if (target <= InOutTrail.StartStep)
        {
            return false;
        }
        if (InOutTrail.Profile == Scene::InfiniteProfile::Slope)
        {
            // The slope is one continuous plane, so moving the window only changes which
            // tread the mesh is clipped to; the surface itself stays bit-identical.
            InOutTrail.StartStep = target;
            BuildSlopeWindow(InOutTrail);
            return true;
        }
        while (InOutTrail.StartStep < target)
        {
            const std::int64_t front{InOutTrail.StartStep + static_cast<std::int64_t>(Scene::InfiniteStepCount)};
            SetStepBox(InOutTrail, InOutTrail.NextIndex, front);
            ++InOutTrail.StartStep;
            InOutTrail.NextIndex = (InOutTrail.NextIndex + 1U) % Scene::InfiniteStepCount;
        }
        return true;
    }

    const char* TerrainName(TerrainPreset InPreset) noexcept
    {
        switch (InPreset)
        {
            case TerrainPreset::Course:
                return "course";
            case TerrainPreset::Slope:
                return "slope";
            case TerrainPreset::Stairs:
                return "stairs";
            case TerrainPreset::Flat:
            default:
                return "flat";
        }
    }

    void BuildTerrainWorld(TerrainPreset InPreset, TerrainWorld& OutWorld) noexcept
    {
        OutWorld = TerrainWorld{};
        OutWorld.MaterialFriction.fill(0.9F);
        switch (InPreset)
        {
            case TerrainPreset::Course:
                BuildCourse(OutWorld);
                break;
            case TerrainPreset::Slope:
            case TerrainPreset::Stairs:
            case TerrainPreset::Flat:
            default:
            {
                InfiniteTrail trail{};
                BuildInfiniteTrail(InPreset, 0.0F, trail);
                OutWorld = trail.World;
                break;
            }
        }
        FinishMaterials(OutWorld);
    }
}  // namespace Cbl::Demo::Showcase
