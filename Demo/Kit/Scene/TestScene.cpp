// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestScene.cpp
 * @brief 测试场景几何与碰撞的构建。
 */

#include <Demo/Kit/Scene/TestScene.h>

#include <Demo/Kit/Render/MeshBuilder.h>
#include <Demo/Kit/Scene/ProceduralTerrain.h>
#include <Demo/Kit/Scene/TestCourse.h>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;

    using SurfaceMaterial = Cbl::Demo::Scene::SurfaceMaterial;
    using SceneCollision = Cbl::Demo::Scene::SceneCollision;

    constexpr Math::Vec3 ColorAsphalt{0.54F, 0.55F, 0.57F};
    constexpr Math::Vec3 ColorWetGrass{0.17F, 0.34F, 0.19F};
    constexpr Math::Vec3 ColorSand{0.74F, 0.66F, 0.43F};
    constexpr Math::Vec3 ColorIce{0.70F, 0.83F, 0.90F};

    constexpr Math::Vec3 ColorStructure{0.62F, 0.60F, 0.56F};
    constexpr Math::Vec3 ColorObstacle{0.45F, 0.40F, 0.38F};
    constexpr Math::Vec3 ColorGrid{0.30F, 0.32F, 0.34F};

    // 地面在 X 上与 Z 上都留出足够活动空间：任意方向键按住 5 s（约 16 m）都留在界内。
    // 四段材质带的**顺序不变**；中间两段（湿滑草地 / 沙地）保持原来的 10 m 宽，
    // 两端（沥青 / 冰面）向外加长，避免把出生点推到空场里、也避免改动障碍布局。
    constexpr float GroundHalfSize{90.0F};
    constexpr float InnerZoneHalfDepth{5.0F};
    constexpr float OuterZoneHalfDepth{40.0F};
    constexpr float GroundLineHeight{0.012F};

    /** 一个同时进入渲染几何与碰撞表示的盒体。 */
    struct BoxSpec
    {
        Math::Vec3 Center{};
        Math::Vec3 HalfExtents{};
        Math::Vec3 Color{};
        SurfaceMaterial Material{SurfaceMaterial::Obstacle};
    };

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
        // 带序与相对宽度不变：湿滑草地 / 沙地仍是 10 m；沥青向 −Z、冰面向 +Z 各加长到 80 m。
        struct ZoneDefinition
        {
            float CenterZ{0.0F};
            float HalfDepth{InnerZoneHalfDepth};
            SurfaceMaterial Material{SurfaceMaterial::Asphalt};
            Math::Vec3 Color{};
        };

        const ZoneDefinition Zones[4]{{-50.0F, OuterZoneHalfDepth, SurfaceMaterial::Asphalt, ColorAsphalt},
                                      {-5.0F, InnerZoneHalfDepth, SurfaceMaterial::WetGrass, ColorWetGrass},
                                      {5.0F, InnerZoneHalfDepth, SurfaceMaterial::Sand, ColorSand},
                                      {50.0F, OuterZoneHalfDepth, SurfaceMaterial::Ice, ColorIce}};

        for (const ZoneDefinition& Zone : Zones)
        {
            Render::AddGroundPatch(
                SolidGeometry, {0.0F, 0.0F, Zone.CenterZ}, GroundHalfSize, Zone.HalfDepth, Zone.Color);
            Collision.AddGroundRegion(-GroundHalfSize,
                                      GroundHalfSize,
                                      Zone.CenterZ - Zone.HalfDepth,
                                      Zone.CenterZ + Zone.HalfDepth,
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
                             SurfaceMaterial::Structure);
        }
    }

    void TestScene::BuildRamp()
    {
        // ===== 真正的斜坡：**三角面**，不再是 8 段盒体阶梯近似 =====
        // 阶梯近似的顶面法线恒 +Y，§9.7 的支撑面法线 / proxy.up 倾斜都测不出来，而且下位脚会悬在台阶
        // 棱上。渲染（@c AddRamp）与碰撞（两个三角面）用**同一组顶点**，两者进同一个参考世界（§9.1：
        // 几何是宿主的 @c ContainmentProxy 义务）。
        constexpr float StartX{6.0F};
        constexpr float EndX{14.0F};
        constexpr float EndHeight{1.4F};
        constexpr float HalfWidth{2.4F};

        Render::AddRamp(SolidGeometry, StartX, EndX, HalfWidth, 0.0F, EndHeight, ColorStructure);
        const Math::Vec3 rampA0{StartX, 0.0F, -HalfWidth};
        const Math::Vec3 rampA1{StartX, 0.0F, HalfWidth};
        const Math::Vec3 rampB0{EndX, EndHeight, -HalfWidth};
        const Math::Vec3 rampB1{EndX, EndHeight, HalfWidth};
        Collision.AddTriangle(rampA0, rampB1, rampB0, SurfaceMaterial::Structure);
        Collision.AddTriangle(rampA0, rampA1, rampB1, SurfaceMaterial::Structure);

        // ===== 第二个坡：更陡的楔形盒（26.57°），验证 tiltMax / tiltRate 的边界 =====
        constexpr float WedgeStartX{18.0F};
        constexpr float WedgeEndX{22.0F};
        constexpr float WedgeHalfZ{3.0F};
        constexpr float WedgeHeight{2.0F};
        Render::AddRamp(SolidGeometry, WedgeStartX, WedgeEndX, WedgeHalfZ, 0.0F, WedgeHeight, ColorStructure);
        const Math::Vec3 wedgeA0{WedgeStartX, 0.0F, -WedgeHalfZ};
        const Math::Vec3 wedgeA1{WedgeStartX, 0.0F, WedgeHalfZ};
        const Math::Vec3 wedgeB0{WedgeEndX, WedgeHeight, -WedgeHalfZ};
        const Math::Vec3 wedgeB1{WedgeEndX, WedgeHeight, WedgeHalfZ};
        Collision.AddTriangle(wedgeA0, wedgeB1, wedgeB0, SurfaceMaterial::Structure);
        Collision.AddTriangle(wedgeA0, wedgeA1, wedgeB1, SurfaceMaterial::Structure);
    }

    void TestScene::BuildObstacles()
    {
        const BoxSpec Obstacles[]{
            // 矮墙：跨越测试
            {{-4.0F, 0.25F, -3.0F}, {2.5F, 0.25F, 0.35F}, ColorObstacle, SurfaceMaterial::Obstacle},
            // 立柱群
            {{0.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, SurfaceMaterial::Obstacle},
            {{2.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, SurfaceMaterial::Obstacle},
            {{4.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, SurfaceMaterial::Obstacle},
            // 高台：落地吸收与落差测试
            {{-9.0F, 0.60F, 12.0F}, {3.0F, 0.60F, 3.0F}, ColorStructure, SurfaceMaterial::Structure},
            // 窄梁：平衡约束测试
            {{9.5F, 0.25F, -6.0F}, {0.3F, 0.25F, 5.0F}, ColorObstacle, SurfaceMaterial::Obstacle},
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

    void TestScene::BuildFlat()
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};
        Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, 0.0F}, 40.0F, 40.0F, {0.34F, 0.37F, 0.40F});
        Render::AddGridLines(LineGeometry, 40.0F, 1.0F, GroundLineHeight, {0.22F, 0.25F, 0.30F});
        Collision.AddGroundRegion(-40.0F, 40.0F, -40.0F, 40.0F, 0.0F, SurfaceMaterial::Asphalt);
    }

    void TestScene::BuildCourse()
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};
        BuildCourseGeometry(SolidGeometry, LineGeometry, Collision);
    }

    void TestScene::BuildEndlessSlope()
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};

        constexpr float HalfWidth{4.0F};
        constexpr float FlatLength{20.0F};
        constexpr float SlopeLength{24.0F};
        constexpr float SlopeStart{2.0F};
        constexpr float Rise{0.05F};  // 2.9 degrees: 1 m tread, 5 cm rise
        constexpr float TopHeight{Rise * SlopeLength};

        Render::AddGroundPatch(
            SolidGeometry, {0.0F, 0.0F, FlatLength * 0.5F}, HalfWidth, FlatLength * 0.5F, {0.34F, 0.37F, 0.40F});
        Render::AddGridLines(LineGeometry, 40.0F, 1.0F, GroundLineHeight, {0.22F, 0.25F, 0.30F});
        Collision.AddGroundRegion(-40.0F, 40.0F, 0.0F, 40.0F, 0.0F, SurfaceMaterial::Asphalt);

        // Kernel +Y maps to demo -Z: the ramp and its collision triangles share the same
        // corners, ascending toward -Z.
        const Math::Vec3 a{-HalfWidth, 0.0F, -SlopeStart};
        const Math::Vec3 b{HalfWidth, 0.0F, -SlopeStart};
        const Math::Vec3 c{HalfWidth, TopHeight, -(SlopeStart + SlopeLength)};
        const Math::Vec3 d{-HalfWidth, TopHeight, -(SlopeStart + SlopeLength)};
        constexpr Math::Vec3 slopeNormal{0.0F, 0.99875F, 0.0500F};
        Render::AddQuad(SolidGeometry, a, d, c, b, slopeNormal, {0.62F, 0.60F, 0.56F});
        Collision.AddTriangle(a, d, c, SurfaceMaterial::Structure);
        Collision.AddTriangle(a, c, b, SurfaceMaterial::Structure);
    }

    void TestScene::BuildInfinite(InfiniteProfile InProfile, float InCenterY)
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};

        const InfiniteProfileConfig config{GetInfiniteProfile(InProfile)};
        const std::int64_t start{static_cast<std::int64_t>(std::floor(InCenterY / config.Tread)) - 8};
        const float base{InfiniteHeight(InProfile, InCenterY) - 0.5F};
        Render::AddGroundPatch(SolidGeometry, {0.0F, base, -InCenterY}, 20.0F, 30.0F, {0.18F, 0.20F, 0.23F});
        Render::AddGridLines(LineGeometry, 20.0F, 1.0F, base + 0.01F, {0.22F, 0.25F, 0.30F});
        for (std::uint32_t index{0U}; index < InfiniteStepCount; ++index)
        {
            const std::int64_t step{start + static_cast<std::int64_t>(index)};
            const float y0{static_cast<float>(step) * config.Tread};
            const float y1{y0 + config.Tread};
            const float top{InfiniteHeight(InProfile, y0)};
            const float z0{-y1};
            const float z1{-y0};
            const Math::Vec3 color{(index % 2U) == 0U ? Math::Vec3{0.34F, 0.42F, 0.40F}
                                                      : Math::Vec3{0.30F, 0.37F, 0.36F}};
            Render::AddBox(SolidGeometry,
                           {0.0F, top - 0.1F, (z0 + z1) * 0.5F},
                           {InfiniteHalfWidth, 0.1F, config.Tread * 0.5F},
                           color);
            Collision.AddBox(
                {-InfiniteHalfWidth, top - 0.2F, z0}, {InfiniteHalfWidth, top, z1}, SurfaceMaterial::Structure);
        }
    }

    void TestScene::BuildStairRun()
    {
        SolidGeometry.Reset();
        LineGeometry.Reset();
        Collision = SceneCollision{};

        constexpr int32_t StepCount{20};
        constexpr float StartZ{1.0F};
        constexpr float Tread{0.35F};
        constexpr float Rise{0.18F};
        constexpr float HalfWidth{1.6F};

        Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, 5.0F}, 8.0F, 10.0F, {0.34F, 0.37F, 0.40F});
        Render::AddGridLines(LineGeometry, 20.0F, 1.0F, GroundLineHeight, {0.22F, 0.25F, 0.30F});
        Collision.AddGroundRegion(-8.0F, 8.0F, 0.0F, 20.0F, 0.0F, SurfaceMaterial::Asphalt);
        for (int32_t step{0}; step < StepCount; ++step)
        {
            const float z0{-(StartZ + (static_cast<float>(step) * Tread))};
            const float top{static_cast<float>(step + 1) * Rise};
            Render::AddBox(SolidGeometry,
                           {0.0F, top * 0.5F, z0 - (Tread * 0.5F)},
                           {HalfWidth, top * 0.5F, Tread * 0.5F},
                           ColorStructure);
            Collision.AddBox(
                Math::Vec3{-HalfWidth, 0.0F, z0 - Tread}, Math::Vec3{HalfWidth, top, z0}, SurfaceMaterial::Structure);
        }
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
