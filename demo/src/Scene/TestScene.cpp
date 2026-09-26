// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestScene.cpp
 * @brief 测试场景几何与碰撞的构建。
 */

#include <Scene/TestScene.h>

#include <Render/MeshBuilder.h>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;

    using Cbl::Demo::Render::AddBox;
    using Cbl::Demo::Scene::ESurfaceMaterial;
    using Cbl::Demo::Scene::SceneCollision;

    // 地面材质分区配色，对应规范 §6.3 的材质响应表。
    constexpr Math::Vec3 ColorAsphalt{0.54F, 0.55F, 0.57F};
    constexpr Math::Vec3 ColorWetGrass{0.17F, 0.34F, 0.19F};
    constexpr Math::Vec3 ColorSand{0.74F, 0.66F, 0.43F};
    constexpr Math::Vec3 ColorIce{0.70F, 0.83F, 0.90F};

    constexpr Math::Vec3 ColorStructure{0.62F, 0.60F, 0.56F};
    constexpr Math::Vec3 ColorObstacle{0.45F, 0.40F, 0.38F};
    constexpr Math::Vec3 ColorGrid{0.30F, 0.32F, 0.34F};

    constexpr float GroundHalfSize{20.0F};
    constexpr float ZoneHalfDepth{5.0F};
    constexpr float GroundLineHeight{0.012F};

    /** 一个同时进入渲染几何与碰撞表示的盒体。 */
    struct BoxSpec
    {
        Math::Vec3 Center{};
        Math::Vec3 HalfExtents{};
        Math::Vec3 Color{};
        ESurfaceMaterial Material{ESurfaceMaterial::Obstacle};
    };

    /** 按规格写入渲染几何与碰撞表示。 */
    void AddCollidableBox(Render::MeshData& InOutMesh, SceneCollision& InOutCollision, const BoxSpec& InSpec)
    {
        Render::AddBox(InOutMesh, InSpec.Center, InSpec.HalfExtents, InSpec.Color);
        InOutCollision.AddBox(InSpec.Center - InSpec.HalfExtents, InSpec.Center + InSpec.HalfExtents, InSpec.Material);
    }
}  // namespace

namespace Cbl::Demo::Scene
{

    void TestScene::BuildGround()
    {
        // 地面沿 Z 分为四种材质带，供牵引混合与材质响应测试使用。
        struct ZoneDefinition
        {
            float CenterZ{0.0F};
            ESurfaceMaterial Material{ESurfaceMaterial::Asphalt};
            Math::Vec3 Color{};
        };

        const ZoneDefinition Zones[4]{{-15.0F, ESurfaceMaterial::Asphalt, ColorAsphalt},
                                      {-5.0F, ESurfaceMaterial::WetGrass, ColorWetGrass},
                                      {5.0F, ESurfaceMaterial::Sand, ColorSand},
                                      {15.0F, ESurfaceMaterial::Ice, ColorIce}};

        for (const ZoneDefinition& Zone : Zones)
        {
            Render::AddGroundPatch(
                SolidGeometry, {0.0F, 0.0F, Zone.CenterZ}, GroundHalfSize, ZoneHalfDepth, Zone.Color);
            Collision.AddGroundRegion(-GroundHalfSize,
                                      GroundHalfSize,
                                      Zone.CenterZ - ZoneHalfDepth,
                                      Zone.CenterZ + ZoneHalfDepth,
                                      0.0F,
                                      Zone.Material);
        }

        Render::AddGridLines(LineGeometry, GroundHalfSize, 1.0F, GroundLineHeight, ColorGrid);
    }

    void TestScene::BuildStairs()
    {
        // 6 级台阶，每级进深 0.45 m、抬升 0.18 m。
        constexpr int32_t StepCount{6};
        constexpr float StepDepth{0.45F};
        constexpr float Rise{0.18F};

        Render::AddStairs(SolidGeometry, -14.0F, 4.0F, StepCount, StepDepth, Rise, 2.4F, ColorStructure);

        for (int32_t Step{0}; Step < StepCount; ++Step)
        {
            const float Height{static_cast<float>(Step + 1) * Rise};
            const float CenterX{-14.0F + (static_cast<float>(Step) * StepDepth) + (StepDepth * 0.5F)};
            Collision.AddBox(Math::Vec3{CenterX - (StepDepth * 0.5F), 0.0F, 4.0F - 2.4F},
                             Math::Vec3{CenterX + (StepDepth * 0.5F), Height, 4.0F + 2.4F},
                             ESurfaceMaterial::Structure);
        }
    }

    void TestScene::BuildRamp()
    {
        // 以若干分段盒体近似斜坡，便于探针查询。
        constexpr int32_t RampSegments{8};
        constexpr float StartX{6.0F};
        constexpr float EndX{14.0F};
        constexpr float EndHeight{1.4F};
        constexpr float HalfWidth{2.4F};

        Render::AddRamp(SolidGeometry, StartX, EndX, HalfWidth, 0.0F, EndHeight, ColorStructure);

        const float SegmentDepth{(EndX - StartX) / static_cast<float>(RampSegments)};
        for (int32_t Segment{0}; Segment < RampSegments; ++Segment)
        {
            const float SegmentStartX{StartX + (static_cast<float>(Segment) * SegmentDepth)};
            const float Height{EndHeight * static_cast<float>(Segment + 1) / static_cast<float>(RampSegments)};
            Collision.AddBox(Math::Vec3{SegmentStartX, 0.0F, -HalfWidth},
                             Math::Vec3{SegmentStartX + SegmentDepth, Height, HalfWidth},
                             ESurfaceMaterial::Structure);
        }
    }

    void TestScene::BuildObstacles()
    {
        const BoxSpec Obstacles[]{
            // 矮墙：跨越测试
            {{-4.0F, 0.25F, -3.0F}, {2.5F, 0.25F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle},
            // 立柱群
            {{0.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle},
            {{2.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle},
            {{4.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle},
            // 高台：落地吸收与落差测试
            {{-9.0F, 0.60F, 12.0F}, {3.0F, 0.60F, 3.0F}, ColorStructure, ESurfaceMaterial::Structure},
            // 窄梁：平衡约束测试
            {{9.5F, 0.25F, -6.0F}, {0.3F, 0.25F, 5.0F}, ColorObstacle, ESurfaceMaterial::Obstacle},
        };

        for (const BoxSpec& Obstacle : Obstacles)
        {
            AddCollidableBox(SolidGeometry, Collision, Obstacle);
        }
    }

    void TestScene::Build()
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};

        BuildGround();
        BuildStairs();
        BuildRamp();
        BuildObstacles();
    }

    const Render::MeshData& TestScene::GetSolidGeometry() const noexcept
    {
        return SolidGeometry;
    }

    const Render::MeshData& TestScene::GetLineGeometry() const noexcept
    {
        return LineGeometry;
    }

    const SceneCollision& TestScene::GetCollision() const noexcept
    {
        return Collision;
    }
}  // namespace Cbl::Demo::Scene
