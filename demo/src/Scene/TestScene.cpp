// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file TestScene.cpp
// @brief 测试场景几何与碰撞的构建。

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

/// 同时写入渲染几何与碰撞表示的盒体。
void AddCollidableBox(
    Render::MeshData& InOutMesh,
    SceneCollision& InOutCollision,
    const Math::Vec3& InCenter,
    const Math::Vec3& InHalfExtents,
    const Math::Vec3& InColor,
    ESurfaceMaterial InMaterial)
{
    Render::AddBox(InOutMesh, InCenter, InHalfExtents, InColor);
    InOutCollision.AddBox(
        Math::Vec3{InCenter.X - InHalfExtents.X, InCenter.Y - InHalfExtents.Y, InCenter.Z - InHalfExtents.Z},
        Math::Vec3{InCenter.X + InHalfExtents.X, InCenter.Y + InHalfExtents.Y, InCenter.Z + InHalfExtents.Z},
        InMaterial);
}
}  // namespace

void TestScene::Build()
{
    SolidGeometry.Reset();
    LineGeometry.Reset();
    Collision = SceneCollision{};

    // ===== 地面：沿 Z 分为四种材质带，供牵引混合与材质响应测试使用 =====
    struct ZoneDefinition
    {
        float CenterZ;
        ESurfaceMaterial Material;
        Math::Vec3 Color;
    };

    const ZoneDefinition Zones[4]{
        {-15.0F, ESurfaceMaterial::Asphalt, ColorAsphalt},
        {-5.0F, ESurfaceMaterial::WetGrass, ColorWetGrass},
        {5.0F, ESurfaceMaterial::Sand, ColorSand},
        {15.0F, ESurfaceMaterial::Ice, ColorIce}};

    for (const ZoneDefinition& Zone : Zones)
    {
        Render::AddGroundPatch(SolidGeometry, {0.0F, 0.0F, Zone.CenterZ}, GroundHalfSize, ZoneHalfDepth, Zone.Color);
        Collision.AddGroundRegion(
            -GroundHalfSize,
            GroundHalfSize,
            Zone.CenterZ - ZoneHalfDepth,
            Zone.CenterZ + ZoneHalfDepth,
            0.0F,
            Zone.Material);
    }

    Render::AddGridLines(LineGeometry, GroundHalfSize, 1.0F, GroundLineHeight, ColorGrid);

    // ===== 台阶：6 级、每级 0.18 m 抬升 =====
    Render::AddStairs(SolidGeometry, -14.0F, 4.0F, 6, 0.45F, 0.18F, 2.4F, ColorStructure);
    for (int32_t Step{0}; Step < 6; ++Step)
    {
        const float Height{static_cast<float>(Step + 1) * 0.18F};
        const float CenterX{-14.0F + (static_cast<float>(Step) * 0.45F) + 0.225F};
        Collision.AddBox(
            Math::Vec3{CenterX - 0.225F, 0.0F, 4.0F - 2.4F},
            Math::Vec3{CenterX + 0.225F, Height, 4.0F + 2.4F},
            ESurfaceMaterial::Structure);
    }

    // ===== 斜坡：以若干分段盒体近似，便于探针查询 =====
    Render::AddRamp(SolidGeometry, 6.0F, 14.0F, 2.4F, 0.0F, 1.4F, ColorStructure);
    constexpr int32_t RampSegments{8};
    for (int32_t Segment{0}; Segment < RampSegments; ++Segment)
    {
        const float StartX{6.0F + (static_cast<float>(Segment) * 1.0F)};
        const float Height{1.4F * static_cast<float>(Segment + 1) / static_cast<float>(RampSegments)};
        Collision.AddBox(
            Math::Vec3{StartX, 0.0F, -2.4F},
            Math::Vec3{StartX + 1.0F, Height, 2.4F},
            ESurfaceMaterial::Structure);
    }

    // ===== 低矮障碍：跨越测试用的矮墙与立柱 =====
    AddCollidableBox(SolidGeometry, Collision, {-4.0F, 0.25F, -3.0F}, {2.5F, 0.25F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle);
    AddCollidableBox(SolidGeometry, Collision, {0.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle);
    AddCollidableBox(SolidGeometry, Collision, {2.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle);
    AddCollidableBox(SolidGeometry, Collision, {4.0F, 0.80F, -9.0F}, {0.35F, 0.80F, 0.35F}, ColorObstacle, ESurfaceMaterial::Obstacle);

    // ===== 高台：落地吸收与落差测试 =====
    AddCollidableBox(SolidGeometry, Collision, {-9.0F, 0.60F, 12.0F}, {3.0F, 0.60F, 3.0F}, ColorStructure, ESurfaceMaterial::Structure);

    // ===== 窄梁：平衡约束测试 =====
    AddCollidableBox(SolidGeometry, Collision, {9.5F, 0.25F, -6.0F}, {0.3F, 0.25F, 5.0F}, ColorObstacle, ESurfaceMaterial::Obstacle);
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
