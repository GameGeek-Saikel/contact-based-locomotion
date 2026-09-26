// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file TestScene.cpp
// @brief 测试场景几何的构建。

#include <Scene/TestScene.h>

#include <Render/MeshBuilder.h>

namespace Cbl::Demo::Scene
{
namespace
{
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
}  // namespace

void TestScene::Build()
{
    SolidGeometry.Reset();
    LineGeometry.Reset();

    // ===== 地面：沿 Z 分为四种材质带，供牵引混合与材质响应测试使用 =====
    Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, -15.0F}, GroundHalfSize, ZoneHalfDepth, ColorAsphalt);
    Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, -5.0F}, GroundHalfSize, ZoneHalfDepth, ColorWetGrass);
    Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, 5.0F}, GroundHalfSize, ZoneHalfDepth, ColorSand);
    Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, 15.0F}, GroundHalfSize, ZoneHalfDepth, ColorIce);

    Render::AddGridLines(LineGeometry, GroundHalfSize, 1.0F, GroundLineHeight, ColorGrid);

    // ===== 台阶：6 级、每级 0.18 m 抬升 =====
    Render::AddStairs(SolidGeometry, -14.0F, 4.0F, 6, 0.45F, 0.18F, 2.4F, ColorStructure);

    // ===== 斜坡：从 0 抬升到 1.4 m =====
    Render::AddRamp(SolidGeometry, 6.0F, 14.0F, 2.4F, 0.0F, 1.4F, ColorStructure);

    // ===== 低矮障碍：跨越测试用的矮墙与立柱 =====
    Render::AddBox(SolidGeometry, {-4.0F, 0.25F, -3.0F}, {2.5F, 0.25F, 0.35F}, ColorObstacle);
    Render::AddBox(SolidGeometry, {0.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle);
    Render::AddBox(SolidGeometry, {2.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle);
    Render::AddBox(SolidGeometry, {4.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle);

    // ===== 高台：落地吸收与落差测试 =====
    Render::AddBox(SolidGeometry, {-9.0F, 0.60F, 12.0F}, {3.0F, 0.60F, 3.0F}, ColorStructure);

    // ===== 窄梁：平衡约束测试 =====
    Render::AddBox(SolidGeometry, {9.5F, 0.25F, -6.0F}, {0.3F, 0.25F, 5.0F}, ColorObstacle);
}

const Render::MeshData& TestScene::GetSolidGeometry() const noexcept
{
    return SolidGeometry;
}

const Render::MeshData& TestScene::GetLineGeometry() const noexcept
{
    return LineGeometry;
}
}  // namespace Cbl::Demo::Scene
