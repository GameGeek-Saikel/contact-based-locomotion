// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TerrainWorld.cpp
 * @brief Deterministic showcase terrain without a render-kit dependency.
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

        void BuildEndlessSlope(TerrainWorld& OutWorld) noexcept
        {
            AddGround(OutWorld.World,
                      RawFromMeters(-50.0),
                      RawFromMeters(50.0),
                      RawFromMeters(-50.0),
                      RawFromMeters(50.0),
                      0,
                      0U);
            OutWorld.GroundCount = 1U;
            // A gentle endless ramp along +Y. The kernel contact and ground-follow paths
            // support AABB supports; triangle meshes do not sustain foot contact in the
            // host backend, so the ramp is built as 24 shallow 1 m steps (2.9 degrees)
            // while the render scene shows the equivalent smooth incline.
            constexpr std::uint32_t stepCount{24U};
            constexpr double startY{2.0};
            constexpr double tread{1.0};
            constexpr double rise{0.05};
            constexpr double halfWidth{4.0};
            for (std::uint32_t step{0U}; step < stepCount; ++step)
            {
                const double y0{startY + (static_cast<double>(step) * tread)};
                const double y1{y0 + tread};
                const double top{rise * static_cast<double>(step + 1U)};
                (void)HostGeometry::AddBox(
                    OutWorld.World,
                    HostGeometry::KernelRaw3{RawFromMeters(-halfWidth), RawFromMeters(y0), 0},
                    HostGeometry::KernelRaw3{RawFromMeters(halfWidth), RawFromMeters(y1), RawFromMeters(top)},
                    41U + step,
                    0U,
                    static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable));
            }
        }

        void BuildStairs(TerrainWorld& OutWorld) noexcept
        {
            BuildFlat(OutWorld);
            // 20 steps along +Y: 0.18 m rise, 0.35 m tread. The first riser is at y = 1 m.
            constexpr std::uint32_t stepCount{20U};
            constexpr double startY{1.0};
            constexpr double tread{0.35};
            constexpr double rise{0.18};
            constexpr double halfWidth{1.6};
            for (std::uint32_t step{0U}; step < stepCount; ++step)
            {
                const double y0{startY + (static_cast<double>(step) * tread)};
                const double y1{y0 + tread};
                const double top{rise * static_cast<double>(step + 1U)};
                (void)HostGeometry::AddBox(
                    OutWorld.World,
                    HostGeometry::KernelRaw3{RawFromMeters(-halfWidth), RawFromMeters(y0), 0},
                    HostGeometry::KernelRaw3{RawFromMeters(halfWidth), RawFromMeters(y1), RawFromMeters(top)},
                    10U + step,
                    0U,
                    static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable));
            }
        }

        void SetStepBox(TerrainWorld& OutWorld, std::uint32_t InIndex, std::int64_t InStep) noexcept
        {
            const double y0{static_cast<double>(InStep) * static_cast<double>(Scene::ProceduralTread)};
            const double y1{y0 + static_cast<double>(Scene::ProceduralTread)};
            const double top{static_cast<double>(Scene::ProceduralHeight(static_cast<float>(y0)))};
            HostGeometry::RefBox& box{OutWorld.World.Boxes[InIndex]};
            box = HostGeometry::RefBox{};
            box.Header.PrimitiveId = static_cast<std::uint32_t>(InStep & 0x7FFFFFFF);
            box.Header.Material = 0U;
            box.Header.Flags = static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable);
            box.Min = HostGeometry::KernelRaw3{RawFromMeters(-static_cast<double>(Scene::ProceduralHalfWidth)),
                                               RawFromMeters(y0),
                                               RawFromMeters(top - 0.2)};
            box.Max = HostGeometry::KernelRaw3{
                RawFromMeters(static_cast<double>(Scene::ProceduralHalfWidth)), RawFromMeters(y1), RawFromMeters(top)};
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

    void BuildProceduralTrail(float InBodyY, ProceduralTrail& OutTrail) noexcept
    {
        OutTrail = ProceduralTrail{};
        OutTrail.World.MaterialFriction.fill(0.9F);
        OutTrail.StartStep = static_cast<std::int64_t>(std::floor(static_cast<double>(InBodyY))) - 8;
        OutTrail.World.World.BoxCount = Scene::ProceduralStepCount;
        OutTrail.World.GroundCount = Scene::ProceduralStepCount;
        for (std::uint32_t index{0U}; index < Scene::ProceduralStepCount; ++index)
        {
            SetStepBox(OutTrail.World, index, OutTrail.StartStep + static_cast<std::int64_t>(index));
        }
        FinishMaterials(OutTrail.World);
        OutTrail.NextIndex = 0U;
    }

    bool AdvanceProceduralTrail(float InBodyY, ProceduralTrail& InOutTrail) noexcept
    {
        const std::int64_t target{static_cast<std::int64_t>(std::floor(static_cast<double>(InBodyY))) - 8};
        if (target <= InOutTrail.StartStep)
        {
            return false;
        }
        while (InOutTrail.StartStep < target)
        {
            const std::int64_t front{InOutTrail.StartStep + static_cast<std::int64_t>(Scene::ProceduralStepCount)};
            SetStepBox(InOutTrail.World, InOutTrail.NextIndex, front);
            ++InOutTrail.StartStep;
            InOutTrail.NextIndex = (InOutTrail.NextIndex + 1U) % Scene::ProceduralStepCount;
        }
        return true;
    }

    const char* TerrainName(TerrainPreset InPreset) noexcept
    {
        switch (InPreset)
        {
            case TerrainPreset::Course:
                return "course";
            case TerrainPreset::EndlessSlope:
                return "endless-slope";
            case TerrainPreset::Stairs:
                return "stairs";
            case TerrainPreset::Procedural:
                return "procedural";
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
            case TerrainPreset::EndlessSlope:
                BuildEndlessSlope(OutWorld);
                break;
            case TerrainPreset::Stairs:
                BuildStairs(OutWorld);
                break;
            case TerrainPreset::Procedural:
            {
                ProceduralTrail trail{};
                BuildProceduralTrail(0.0F, trail);
                OutWorld = trail.World;
                break;
            }
            case TerrainPreset::Flat:
            default:
                BuildFlat(OutWorld);
                break;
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
