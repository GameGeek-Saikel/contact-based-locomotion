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
    namespace Scene = Cbl::Demo::Scene;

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

    // Infinite showcase palette: flat ground is blue, the slope green, and the stairs
    // warm red. The three presets therefore never read as the same surface.
    constexpr Math::Vec3 ColorInfiniteFlat{0.24F, 0.40F, 0.62F};
    constexpr Math::Vec3 ColorInfiniteSlope{0.25F, 0.58F, 0.34F};
    constexpr Math::Vec3 ColorInfiniteStairs{0.74F, 0.34F, 0.22F};
    constexpr Math::Vec3 ColorInfiniteGrid{0.16F, 0.21F, 0.29F};

    /**
     * @brief Append the infinite slope as one watertight inclined wedge.
     *
     * The top face uses the same height function as the kernel mesh. Side and end faces
     * close the wedge so the render never shows the hollow, stepped approximation that
     * a stack of thin boxes produced. Lines drawn on the incline make the 18.26 degree
     * surface readable from the orbit camera.
     */
    void AddInfiniteSlope(
        Render::MeshData& InOutMesh, Render::MeshData& InOutLines, float InYStart, float InYEnd, float InBaseY) noexcept
    {
        const Scene::InfiniteProfileConfig config{Scene::GetInfiniteProfile(Scene::InfiniteProfile::Slope)};
        const float halfWidth{Scene::InfiniteHalfWidth};
        const float nearZ{-InYStart};
        const float farZ{-InYEnd};
        const float nearTop{config.Slope * InYStart};
        const float farTop{config.Slope * InYEnd};
        const Math::Vec3 topNormal{Math::SafeNormalize(Math::Vec3{0.0F, 1.0F, config.Slope})};
        const Math::Vec3 sideColor{ColorInfiniteSlope * 0.72F};

        // Alternate the top face in 1 m bands. Geometry stays one exact plane; the bands
        // only give the orbit camera a readable sense of the incline and its direction.
        const int32_t bandCount{static_cast<int32_t>(std::lround(InYEnd - InYStart))};
        const Math::Vec3 darkerBand{ColorInfiniteSlope * 0.80F};
        for (int32_t index{0}; index < bandCount; ++index)
        {
            const float y0{InYStart + static_cast<float>(index)};
            const float y1{InYStart + static_cast<float>(index + 1)};
            // Absolute band parity keeps the stripe pattern fixed to the world when a rebuild
            // moves the window by a non-even number of metres.
            const std::int64_t band{static_cast<std::int64_t>(std::floor(y0))};
            Render::AddQuad(InOutMesh,
                            {-halfWidth, config.Slope * y0, -y0},
                            {halfWidth, config.Slope * y0, -y0},
                            {halfWidth, config.Slope * y1, -y1},
                            {-halfWidth, config.Slope * y1, -y1},
                            topNormal,
                            ((band % 2) == 0) ? ColorInfiniteSlope : darkerBand);
        }
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, nearZ},
                        {-halfWidth, InBaseY, farZ},
                        {halfWidth, InBaseY, farZ},
                        {halfWidth, InBaseY, nearZ},
                        {0.0F, -1.0F, 0.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {halfWidth, InBaseY, nearZ},
                        {halfWidth, InBaseY, farZ},
                        {halfWidth, farTop, farZ},
                        {halfWidth, nearTop, nearZ},
                        {1.0F, 0.0F, 0.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, nearZ},
                        {-halfWidth, nearTop, nearZ},
                        {-halfWidth, farTop, farZ},
                        {-halfWidth, InBaseY, farZ},
                        {-1.0F, 0.0F, 0.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, nearZ},
                        {halfWidth, InBaseY, nearZ},
                        {halfWidth, nearTop, nearZ},
                        {-halfWidth, nearTop, nearZ},
                        {0.0F, 0.0F, 1.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, farZ},
                        {-halfWidth, farTop, farZ},
                        {halfWidth, farTop, farZ},
                        {halfWidth, InBaseY, farZ},
                        {0.0F, 0.0F, -1.0F},
                        sideColor);

        constexpr float GridLift{0.005F};
        constexpr float LaneSpacing{1.0F};
        const Math::Vec3 gridColor{ColorInfiniteSlope * 0.22F};
        const int32_t laneCount{static_cast<int32_t>(halfWidth / LaneSpacing)};
        for (int32_t lane{-laneCount}; lane <= laneCount; ++lane)
        {
            const float x{static_cast<float>(lane) * LaneSpacing};
            Render::AddLine(InOutLines, {x, nearTop + GridLift, nearZ}, {x, farTop + GridLift, farZ}, gridColor);
        }
        const int32_t crossLines{static_cast<int32_t>(std::lround(InYEnd - InYStart))};
        for (int32_t index{0}; index <= crossLines; ++index)
        {
            const float y{InYStart + static_cast<float>(index)};
            const float height{(config.Slope * y) + GridLift};
            Render::AddLine(InOutLines, {-halfWidth, height, -y}, {halfWidth, height, -y}, gridColor);
        }
    }

    /**
     * @brief Append a seamless stair run as one closed triangle mesh.
     *
     * Adjacent steps share the exact tread boundary and the side profile is continuous
     * from the first step to the last. This removes the hairline cracks and the visible
     * slots that independent thin boxes left between treads.
     */
    void AddInfiniteStairs(Render::MeshData& InOutMesh,
                           std::int64_t InStartStep,
                           std::uint32_t InStepCount,
                           float InBaseY) noexcept
    {
        const Scene::InfiniteProfileConfig config{Scene::GetInfiniteProfile(Scene::InfiniteProfile::Stairs)};
        const float halfWidth{Scene::InfiniteHalfWidth};
        const float tread{config.Tread};
        const float rise{config.Rise};
        const Math::Vec3 upNormal{0.0F, 1.0F, 0.0F};
        const Math::Vec3 riserNormal{0.0F, 0.0F, 1.0F};
        const Math::Vec3 sideColor{ColorInfiniteStairs * 0.76F};
        const Math::Vec3 riserColor{ColorInfiniteStairs * 0.62F};

        for (std::uint32_t index{0U}; index < InStepCount; ++index)
        {
            // Both boundaries come from the same global step index as the neighbour, so
            // adjacent quads share bit-identical coordinates instead of nearly equal ones.
            const float step{static_cast<float>(InStartStep + static_cast<std::int64_t>(index))};
            const float nextStep{static_cast<float>(InStartStep + static_cast<std::int64_t>(index) + 1)};
            const float z0{-(nextStep * tread)};
            const float z1{-(step * tread)};
            const float top{rise * step};
            // Colour by the absolute step, not by the window index: a rebuild can shift the
            // window by an odd number of treads, and a window-relative parity would then swap
            // every tread colour in one frame.
            const std::int64_t absoluteStep{InStartStep + static_cast<std::int64_t>(index)};
            const bool alternate{(absoluteStep % 2) != 0};
            const Math::Vec3 treadColor{alternate ? (ColorInfiniteStairs * 0.86F) : ColorInfiniteStairs};

            Render::AddQuad(InOutMesh,
                            {-halfWidth, top, z0},
                            {-halfWidth, top, z1},
                            {halfWidth, top, z1},
                            {halfWidth, top, z0},
                            upNormal,
                            treadColor);
            if ((index + 1U) < InStepCount)
            {
                const float nextTop{rise * nextStep};
                Render::AddQuad(InOutMesh,
                                {-halfWidth, top, z0},
                                {halfWidth, top, z0},
                                {halfWidth, nextTop, z0},
                                {-halfWidth, nextTop, z0},
                                riserNormal,
                                riserColor);
            }
            Render::AddQuad(InOutMesh,
                            {halfWidth, InBaseY, z1},
                            {halfWidth, InBaseY, z0},
                            {halfWidth, top, z0},
                            {halfWidth, top, z1},
                            {1.0F, 0.0F, 0.0F},
                            sideColor);
            Render::AddQuad(InOutMesh,
                            {-halfWidth, InBaseY, z1},
                            {-halfWidth, top, z1},
                            {-halfWidth, top, z0},
                            {-halfWidth, InBaseY, z0},
                            {-1.0F, 0.0F, 0.0F},
                            sideColor);
        }

        const float firstTop{rise * static_cast<float>(InStartStep)};
        const float lastTop{rise * static_cast<float>(InStartStep + static_cast<std::int64_t>(InStepCount) - 1)};
        const float nearZ{-(static_cast<float>(InStartStep) * tread)};
        const float farZ{-((static_cast<float>(InStartStep + static_cast<std::int64_t>(InStepCount))) * tread)};
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, nearZ},
                        {halfWidth, InBaseY, nearZ},
                        {halfWidth, firstTop, nearZ},
                        {-halfWidth, firstTop, nearZ},
                        {0.0F, 0.0F, 1.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, farZ},
                        {-halfWidth, lastTop, farZ},
                        {halfWidth, lastTop, farZ},
                        {halfWidth, InBaseY, farZ},
                        {0.0F, 0.0F, -1.0F},
                        sideColor);
        Render::AddQuad(InOutMesh,
                        {-halfWidth, InBaseY, nearZ},
                        {-halfWidth, InBaseY, farZ},
                        {halfWidth, InBaseY, farZ},
                        {halfWidth, InBaseY, nearZ},
                        {0.0F, -1.0F, 0.0F},
                        sideColor);
    }

    /**
     * @brief Draw the longitudinal one-metre grid lines on the infinite stair surface.
     *
     * A flat grid has two axes. On stairs the transverse lines are already the tread and riser
     * edges, so only the longitudinal lines are needed: they run forward along the stairs at
     * every metre across the width, following the tread and climbing each riser.
     */
    void AddInfiniteStairGrid(Render::MeshData& InOutLines,
                              std::int64_t InStartStep,
                              std::uint32_t InStepCount) noexcept
    {
        const Scene::InfiniteProfileConfig config{Scene::GetInfiniteProfile(Scene::InfiniteProfile::Stairs)};
        const float tread{config.Tread};
        const float rise{config.Rise};
        constexpr float SpacingMeters{1.0F};
        constexpr float GridHalfSpan{128.0F};
        constexpr float MarkerLift{0.00001F};
        constexpr float RiserOffset{0.00001F};
        const Math::Vec3 color{0.02F, 0.02F, 0.02F};
        const std::int64_t firstRun{static_cast<std::int64_t>(std::ceil(-GridHalfSpan / SpacingMeters))};
        const std::int64_t lastRun{static_cast<std::int64_t>(std::floor(GridHalfSpan / SpacingMeters))};
        for (std::int64_t meter{firstRun}; meter <= lastRun; ++meter)
        {
            const float x{static_cast<float>(meter) * SpacingMeters};
            for (std::uint32_t index{0U}; index < InStepCount; ++index)
            {
                const std::int64_t step{InStartStep + static_cast<std::int64_t>(index)};
                const float zNear{-(static_cast<float>(step) * tread)};
                const float zFar{-(static_cast<float>(step + 1) * tread)};
                const float top{rise * static_cast<float>(step)};
                const float nextTop{rise * static_cast<float>(step + 1)};
                Render::AddLine(InOutLines, {x, top + MarkerLift, zNear}, {x, top + MarkerLift, zFar}, color);
                Render::AddLine(InOutLines,
                                {x, top + MarkerLift, zFar + RiserOffset},
                                {x, nextTop + MarkerLift, zFar + RiserOffset},
                                color);
            }
        }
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
        const std::int64_t start{InfiniteRenderStartStep(InProfile, InCenterY)};
        const float yStart{static_cast<float>(start) * config.Tread};
        // Flat ground is the visible surface for the flat preset, but only a backdrop
        // below the first tread for the slope and stair presets.
        float base{0.0F};
        if (InProfile == InfiniteProfile::Slope)
        {
            base = (config.Slope * yStart) - 0.2F;
        }
        else if (InProfile == InfiniteProfile::Stairs)
        {
            base = (config.Rise * static_cast<float>(start)) - 0.2F;
        }
        // The flat base must outrun the free orbit and the zoom-out. At 20 m the patch edge
        // reads as a horizon; 128 m keeps it outside the view at the maximum showcase zoom.
        constexpr float InfiniteRenderGroundHalfSize{Scene::InfiniteHalfWidth};
        Render::AddGroundPatch(SolidGeometry,
                               {0.0F, base, -InCenterY},
                               InfiniteRenderGroundHalfSize,
                               InfiniteRenderGroundHalfSize,
                               ColorInfiniteFlat);
        // Snap the grid to whole meters so a rebuild at a new anchor leaves every overlapping
        // line at the same world coordinate. An unsnapped grid slides with the body and reads as
        // the ground lagging behind the character.
        const float gridCenter{std::floor(InCenterY)};
        Render::AddGridLinesAt(
            LineGeometry, 0.0F, -gridCenter, InfiniteRenderGroundHalfSize, 1.0F, base + 0.01F, ColorInfiniteGrid);

        switch (InProfile)
        {
            case InfiniteProfile::Slope:
                AddInfiniteSlope(SolidGeometry,
                                 LineGeometry,
                                 yStart,
                                 yStart + InfiniteRenderBehindMeters + InfiniteRenderAheadMeters,
                                 base);
                break;
            case InfiniteProfile::Stairs:
                AddInfiniteStairs(SolidGeometry, start, InfiniteRenderStepCount(InProfile), base);
                AddInfiniteStairGrid(LineGeometry, start, InfiniteRenderStepCount(InProfile));
                break;
            case InfiniteProfile::Flat:
            default:
                // The flat preset is the ground patch itself; collision is a single plane.
                break;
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

    void TestScene::TransformToLeftHandedZUp(bool InCourseXForward) noexcept
    {
        const auto transform = [InCourseXForward](Render::MeshData& InOutMesh)
        {
            for (Render::Vertex& vertex : InOutMesh.Vertices)
            {
                const Math::Vec3 position{vertex.Position};
                vertex.Position = InCourseXForward ? Math::Vec3{position.x, position.z, position.y}
                                                   : Math::Vec3{-position.z, position.x, position.y};
                const Math::Vec3 normal{vertex.Normal};
                vertex.Normal = InCourseXForward ? Math::Vec3{normal.x, normal.z, normal.y}
                                                 : Math::Vec3{-normal.z, normal.x, normal.y};
            }
        };
        transform(SolidGeometry);
        transform(LineGeometry);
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
