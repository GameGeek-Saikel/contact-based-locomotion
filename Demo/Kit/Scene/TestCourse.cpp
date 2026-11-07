// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestCourse.cpp
 * @brief 动画 Lab 测试地形的布局与几何构建。
 */

#include <Demo/Kit/Scene/TestCourse.h>

#include <Demo/Kit/Render/MeshBuilder.h>

#include <cmath>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;

    using Cbl::Demo::Scene::CourseLayout;
    using Cbl::Demo::Scene::CourseSlope;
    using Cbl::Demo::Scene::CourseZone;
    using Cbl::Demo::Scene::SceneCollision;
    using Cbl::Demo::Scene::SurfaceMaterial;

    constexpr float HalfPi{1.5707963F};
    constexpr float DegreesToRadians{0.017453292F};
    /** 入口标记与地面的间距；高于地面避免 z-fighting，又低于脚踝避免切进脚掌。 */
    constexpr float PadHeight{0.006F};
    constexpr float GridHeight{0.012F};

    constexpr Math::Vec3 ColorGround{0.29F, 0.31F, 0.34F};
    constexpr Math::Vec3 ColorGrid{0.20F, 0.22F, 0.26F};
    constexpr Math::Vec3 ColorStartPad{0.62F, 0.66F, 0.72F};
    constexpr Math::Vec3 ColorWall{0.55F, 0.33F, 0.30F};
    constexpr Math::Vec3 ColorSteps{0.68F, 0.47F, 0.26F};
    constexpr Math::Vec3 ColorStairs{0.60F, 0.66F, 0.72F};
    constexpr Math::Vec3 ColorSlopeWalkable{0.34F, 0.58F, 0.37F};
    constexpr Math::Vec3 ColorSlopeUnwalkable{0.65F, 0.25F, 0.24F};
    constexpr Math::Vec3 ColorPlatform{0.32F, 0.48F, 0.70F};
    constexpr Math::Vec3 ColorBeam{0.72F, 0.55F, 0.22F};

    /** @return 分区主色；入口标记与几何共用，便于在地形里认出分区。 */
    [[nodiscard]] Math::Vec3 ColorOfZone(CourseZone InZone) noexcept
    {
        switch (InZone)
        {
            case CourseZone::Wall:
                return ColorWall;
            case CourseZone::StepOver:
                return ColorSteps;
            case CourseZone::Stairs:
                return ColorStairs;
            case CourseZone::SlopeGentle:
            case CourseZone::SlopeMedium:
            case CourseZone::SlopeSteep:
                return ColorSlopeWalkable;
            case CourseZone::SlopeUnwalkable:
                return ColorSlopeUnwalkable;
            case CourseZone::Platform:
                return ColorPlatform;
            case CourseZone::Beam:
                return ColorBeam;
        }
        return ColorGround;
    }

    /**
     * @brief 同时写入渲染盒体与碰撞盒体。
     *
     * 两者必须成对出现：只写渲染会让角色穿过看到的东西，只写碰撞会出现看不见的墙。
     */
    void AddSolidBox(Render::MeshData& InOutSolid,
                     SceneCollision& InOutCollision,
                     float InMinX,
                     float InMaxX,
                     float InMinY,
                     float InMaxY,
                     float InMinZ,
                     float InMaxZ,
                     const Math::Vec3& InColor,
                     SurfaceMaterial InMaterial)
    {
        if (!(InMaxX > InMinX) || !(InMaxY > InMinY) || !(InMaxZ > InMinZ))
        {
            return;
        }
        Render::AddBox(InOutSolid,
                       {(InMinX + InMaxX) * 0.5F, (InMinY + InMaxY) * 0.5F, (InMinZ + InMaxZ) * 0.5F},
                       {(InMaxX - InMinX) * 0.5F, (InMaxY - InMinY) * 0.5F, (InMaxZ - InMinZ) * 0.5F},
                       InColor);
        InOutCollision.AddBox({InMinX, InMinY, InMinZ}, {InMaxX, InMaxY, InMaxZ}, InMaterial);
    }

    /**
     * @brief 写入一段斜面碰撞：顶面 + 两张竖直侧墙（以及有高度的端墙）。
     *
     * 顶点顺序与 @c Render::AddRampAt 一致：顶面法线朝上，脚部射线才把它当成支撑面；
     * 侧墙法线朝坡外，移动壳的三角形 push-out 用它挡住“从侧面走进坡体”。
     */
    void AddRampCollision(SceneCollision& InOutCollision,
                          float InStartX,
                          float InEndX,
                          float InCenterZ,
                          float InHalfZ,
                          float InStartY,
                          float InEndY,
                          SurfaceMaterial InMaterial)
    {
        const float z0{InCenterZ - InHalfZ};
        const float z1{InCenterZ + InHalfZ};
        const Math::Vec3 a0{InStartX, InStartY, z0};
        const Math::Vec3 a1{InStartX, InStartY, z1};
        const Math::Vec3 b0{InEndX, InEndY, z0};
        const Math::Vec3 b1{InEndX, InEndY, z1};
        // 顶面。
        InOutCollision.AddTriangle(a0, b1, b0, InMaterial);
        InOutCollision.AddTriangle(a0, a1, b1, InMaterial);

        // 侧面墙：渲染的 AddRampAt 有这两块竖直四边形，旧碰撞只加了顶面，角色
        // 可以从侧面直接走进坡体。这里补上三角形，法线朝坡外（z0 为 -Z，z1 为 +Z）。
        const Math::Vec3 s00{InStartX, 0.0F, z0};
        const Math::Vec3 s10{InEndX, 0.0F, z0};
        InOutCollision.AddTriangle(s00, b0, s10, InMaterial);
        InOutCollision.AddTriangle(s00, a0, b0, InMaterial);
        const Math::Vec3 s01{InStartX, 0.0F, z1};
        const Math::Vec3 s11{InEndX, 0.0F, z1};
        InOutCollision.AddTriangle(s01, s11, b1, InMaterial);
        InOutCollision.AddTriangle(s01, b1, a1, InMaterial);

        // 端墙：只有该端有高度时才存在（渲染端帽同样条件）。
        if (InStartY > 0.0F)
        {
            InOutCollision.AddTriangle(s00, s01, a1, InMaterial);
            InOutCollision.AddTriangle(s00, a1, a0, InMaterial);
        }
        if (InEndY > 0.0F)
        {
            InOutCollision.AddTriangle(s10, b1, s11, InMaterial);
            InOutCollision.AddTriangle(s10, b0, b1, InMaterial);
        }
    }

    /** @return 布局与锚点一致的测试场参数。 */
    [[nodiscard]] CourseLayout MakeCourseLayout()
    {
        CourseLayout layout{};
        layout.Anchors[0U] = {"wall", {4.0F, 0.0F, -14.0F}, HalfPi};
        layout.Anchors[1U] = {"steps", {4.0F, 0.0F, layout.StepCenterZ}, HalfPi};
        layout.Anchors[2U] = {"stairs", {4.0F, 0.0F, layout.StairCenterZ}, HalfPi};
        layout.Anchors[3U] = {"slope12", {4.0F, 0.0F, layout.Slopes[0U].CenterZ}, HalfPi};
        layout.Anchors[4U] = {"slope22", {4.0F, 0.0F, layout.Slopes[1U].CenterZ}, HalfPi};
        layout.Anchors[5U] = {"slope32", {4.0F, 0.0F, layout.Slopes[2U].CenterZ}, HalfPi};
        layout.Anchors[6U] = {"slope50", {4.0F, 0.0F, layout.Slopes[3U].CenterZ}, HalfPi};
        layout.Anchors[7U] = {"platform", {3.0F, 0.0F, layout.PlatformStairCenterZ}, HalfPi};
        layout.Anchors[8U] = {"beam", {4.0F, 0.0F, layout.BeamCenterZ}, HalfPi};
        return layout;
    }
}  // namespace

namespace Cbl::Demo::Scene
{
    const CourseLayout& GetCourseLayout() noexcept
    {
        static const CourseLayout Layout{MakeCourseLayout()};
        return Layout;
    }

    float GetSlopePeakHeight(const CourseSlope& InSlope) noexcept
    {
        return InSlope.HalfLength * std::tan(InSlope.AngleDegrees * DegreesToRadians);
    }

    const CourseAnchor& CourseLayout::AnchorOf(CourseZone InZone) const noexcept
    {
        const std::size_t index{static_cast<std::size_t>(InZone)};
        return Anchors[(index < Anchors.size()) ? index : 0U];
    }

    void BuildCourseGeometry(Render::MeshData& InOutSolid, Render::MeshData& InOutLines, SceneCollision& InOutCollision)
    {
        const CourseLayout& layout{GetCourseLayout()};
        const float halfSize{layout.GroundHalfSize};

        // 地面与网格；地面分区就是碰撞里的唯一水平支撑面。
        Render::AddGroundPatch(InOutSolid, {0.0F, 0.0F, 0.0F}, halfSize, halfSize, ColorGround);
        Render::AddGridLines(InOutLines, halfSize, 2.0F, GridHeight, ColorGrid);
        InOutCollision.AddGroundRegion(-halfSize, halfSize, -halfSize, halfSize, 0.0F, SurfaceMaterial::Asphalt);
        Render::AddGroundPatch(InOutSolid, {layout.Spawn.x, PadHeight, layout.Spawn.z}, 1.8F, 1.8F, ColorStartPad);

        // 墙：正面撞击与贴墙滑动都由这一面完成。
        AddSolidBox(InOutSolid,
                    InOutCollision,
                    layout.WallMinX,
                    layout.WallMaxX,
                    0.0F,
                    layout.WallHeight,
                    layout.WallMinZ,
                    layout.WallMaxZ,
                    ColorWall,
                    SurfaceMaterial::Obstacle);

        // 低障碍：高度递增，第三块超过 0.30 m 台阶高，应像墙一样挡住。
        const float stepMinZ{layout.StepCenterZ - layout.StepHalfWidth};
        const float stepMaxZ{layout.StepCenterZ + layout.StepHalfWidth};
        const float stepHalfDepth{layout.StepDepth * 0.5F};
        for (std::size_t index{0U}; index < layout.StepCenterX.size(); ++index)
        {
            AddSolidBox(InOutSolid,
                        InOutCollision,
                        layout.StepCenterX[index] - stepHalfDepth,
                        layout.StepCenterX[index] + stepHalfDepth,
                        0.0F,
                        layout.StepHeight[index],
                        stepMinZ,
                        stepMaxZ,
                        ColorSteps,
                        SurfaceMaterial::Obstacle);
        }

        // 楼梯：上行 → 平台 → 下行；每一级都是从地面起的实心盒体，跨步时按台阶高抬脚。
        const float stairMinZ{layout.StairCenterZ - layout.StairHalfWidth};
        const float stairMaxZ{layout.StairCenterZ + layout.StairHalfWidth};
        float cursorX{layout.StairStartX};
        for (int32_t step{0}; step < layout.StairCount; ++step)
        {
            const float top{static_cast<float>(step + 1) * layout.StairRise};
            AddSolidBox(InOutSolid,
                        InOutCollision,
                        cursorX,
                        cursorX + layout.StairTread,
                        0.0F,
                        top,
                        stairMinZ,
                        stairMaxZ,
                        ColorStairs,
                        SurfaceMaterial::Structure);
            cursorX += layout.StairTread;
        }
        const float stairTop{static_cast<float>(layout.StairCount) * layout.StairRise};
        AddSolidBox(InOutSolid,
                    InOutCollision,
                    cursorX,
                    cursorX + layout.StairLanding,
                    0.0F,
                    stairTop,
                    stairMinZ,
                    stairMaxZ,
                    ColorStairs,
                    SurfaceMaterial::Structure);
        cursorX += layout.StairLanding;
        for (int32_t step{0}; step < layout.StairCount; ++step)
        {
            const float top{stairTop - (static_cast<float>(step + 1) * layout.StairRise)};
            if (!(top > 0.0F))
            {
                break;
            }
            AddSolidBox(InOutSolid,
                        InOutCollision,
                        cursorX,
                        cursorX + layout.StairTread,
                        0.0F,
                        top,
                        stairMinZ,
                        stairMaxZ,
                        ColorStairs,
                        SurfaceMaterial::Structure);
            cursorX += layout.StairTread;
        }

        // 坡：上升段 + 下降段构成屋脊；碰撞与渲染用同一组端点，射线命中的就是看到的坡面。
        for (const CourseSlope& slope : layout.Slopes)
        {
            const float peak{GetSlopePeakHeight(slope)};
            const float ridgeX{layout.SlopeStartX + slope.HalfLength};
            const float endX{ridgeX + slope.HalfLength};
            // 上行面与下行面差一档亮度：俯视时屋脊两侧否则几乎同色，坡看起来会像一块平板。
            const Math::Vec3 climbColor{ColorOfZone(slope.Zone)};
            const Math::Vec3 descendColor{climbColor * 0.80F};
            Render::AddRampAt(
                InOutSolid, layout.SlopeStartX, ridgeX, slope.CenterZ, slope.HalfWidth, 0.0F, peak, climbColor);
            Render::AddRampAt(InOutSolid, ridgeX, endX, slope.CenterZ, slope.HalfWidth, peak, 0.0F, descendColor);
            AddRampCollision(InOutCollision,
                             layout.SlopeStartX,
                             ridgeX,
                             slope.CenterZ,
                             slope.HalfWidth,
                             0.0F,
                             peak,
                             SurfaceMaterial::Structure);
            AddRampCollision(
                InOutCollision, ridgeX, endX, slope.CenterZ, slope.HalfWidth, peak, 0.0F, SurfaceMaterial::Structure);
        }

        // 高台与其上台台阶；末级台面与高台同高，走上去不会顶到高台的侧面。
        AddSolidBox(InOutSolid,
                    InOutCollision,
                    layout.PlatformMinX,
                    layout.PlatformMaxX,
                    0.0F,
                    layout.PlatformHeight,
                    layout.PlatformMinZ,
                    layout.PlatformMaxZ,
                    ColorPlatform,
                    SurfaceMaterial::Structure);
        {
            const float platformStairMinZ{layout.PlatformStairCenterZ - layout.PlatformStairHalfWidth};
            const float platformStairMaxZ{layout.PlatformStairCenterZ + layout.PlatformStairHalfWidth};
            float stairX{layout.PlatformStairStartX};
            for (int32_t step{0}; step < layout.PlatformStairCount; ++step)
            {
                const float top{static_cast<float>(step + 1) * layout.PlatformStairRise};
                AddSolidBox(InOutSolid,
                            InOutCollision,
                            stairX,
                            stairX + layout.PlatformStairTread,
                            0.0F,
                            top,
                            platformStairMinZ,
                            platformStairMaxZ,
                            ColorPlatform,
                            SurfaceMaterial::Structure);
                stairX += layout.PlatformStairTread;
            }
        }

        // 窄梁：宽度小于站姿，脚中心离开梁面即掉回地面。
        AddSolidBox(InOutSolid,
                    InOutCollision,
                    layout.BeamStartX,
                    layout.BeamEndX,
                    0.0F,
                    layout.BeamHeight,
                    layout.BeamCenterZ - layout.BeamHalfWidth,
                    layout.BeamCenterZ + layout.BeamHalfWidth,
                    ColorBeam,
                    SurfaceMaterial::Obstacle);

        // 入口标记：提示每个分区从哪里开始，同时把分区主色画在地面上。
        for (std::size_t index{0U}; index < layout.Anchors.size(); ++index)
        {
            const CourseAnchor& anchor{layout.Anchors[index]};
            Render::AddGroundPatch(InOutSolid,
                                   {anchor.Entry.x, PadHeight, anchor.Entry.z},
                                   0.9F,
                                   0.9F,
                                   ColorOfZone(static_cast<CourseZone>(index)));
        }
    }
}  // namespace Cbl::Demo::Scene
