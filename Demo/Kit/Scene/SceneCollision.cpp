// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneCollision.cpp
 * @brief 测试场景最小碰撞表示的实现。
 */

#include <Demo/Kit/Scene/SceneCollision.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Demo::Scene
{
    const char* ToString(SurfaceMaterial InMaterial) noexcept
    {
        switch (InMaterial)
        {
            case SurfaceMaterial::Asphalt:
                return "混凝土/沥青";
            case SurfaceMaterial::WetGrass:
                return "湿滑草地";
            case SurfaceMaterial::Sand:
                return "沙地";
            case SurfaceMaterial::Ice:
                return "冰面";
            case SurfaceMaterial::Structure:
                return "结构体";
            case SurfaceMaterial::Obstacle:
                return "障碍";
        }
        return "未知";
    }

    void SceneCollision::AddGroundRegion(
        float InMinX, float InMaxX, float InMinZ, float InMaxZ, float InHeight, SurfaceMaterial InMaterial)
    {
        GroundRegions.push_back(GroundRegion{InMinX, InMaxX, InMinZ, InMaxZ, InHeight, InMaterial});
    }

    void SceneCollision::AddBox(const Math::Vec3& InMin, const Math::Vec3& InMax, SurfaceMaterial InMaterial)
    {
        Boxes.push_back(Box{InMin, InMax, InMaterial});
    }

    void SceneCollision::AddTriangle(const Math::Vec3& InA,
                                     const Math::Vec3& InB,
                                     const Math::Vec3& InC,
                                     SurfaceMaterial InMaterial)
    {
        Triangle triangle{};
        triangle.A = InA;
        triangle.B = InB;
        triangle.C = InC;
        triangle.Normal = glm::cross(InB - InA, InC - InA);
        triangle.Min = {
            std::min({InA.x, InB.x, InC.x}), std::min({InA.y, InB.y, InC.y}), std::min({InA.z, InB.z, InC.z})};
        triangle.Max = {
            std::max({InA.x, InB.x, InC.x}), std::max({InA.y, InB.y, InC.y}), std::max({InA.z, InB.z, InC.z})};
        triangle.Material = InMaterial;
        Triangles.push_back(triangle);
    }

    SurfaceHit SceneCollision::RaycastDown(const Math::Vec3& InOrigin, float InMaxDistance) const noexcept
    {
        SurfaceHit Best{};
        float BestDistance{InMaxDistance};

        const auto Consider = [&Best, &BestDistance, &InOrigin](float InDistance,
                                                                float InHeight,
                                                                const Math::Vec3& InNormal,
                                                                SurfaceMaterial InMaterial,
                                                                SurfaceHitKind InKind)
        {
            if ((InDistance >= 0.0F) && (InDistance < BestDistance))
            {
                BestDistance = InDistance;
                Best.HasHit = true;
                Best.Distance = InDistance;
                Best.Point = Math::Vec3{InOrigin.x, InHeight, InOrigin.z};
                Best.Normal = InNormal;
                Best.Material = InMaterial;
                Best.Kind = InKind;
            }
        };
        const Math::Vec3 Up{0.0F, 1.0F, 0.0F};

        for (const GroundRegion& Region : GroundRegions)
        {
            if ((InOrigin.x >= Region.MinX) && (InOrigin.x <= Region.MaxX) && (InOrigin.z >= Region.MinZ) &&
                (InOrigin.z <= Region.MaxZ) && (InOrigin.y >= Region.Height))
            {
                Consider(InOrigin.y - Region.Height, Region.Height, Up, Region.Material, SurfaceHitKind::Ground);
            }
        }

        for (const Box& Candidate : Boxes)
        {
            if ((InOrigin.x >= Candidate.Min.x) && (InOrigin.x <= Candidate.Max.x) && (InOrigin.z >= Candidate.Min.z) &&
                (InOrigin.z <= Candidate.Max.z) && (InOrigin.y >= Candidate.Max.y))
            {
                Consider(InOrigin.y - Candidate.Max.y, Candidate.Max.y, Up, Candidate.Material, SurfaceHitKind::Box);
            }
        }

        // 可承载三角面（真正倾斜的楔形盒）：只取朝上的面，命中点在其 XZ 投影内才算。
        // 场景里坡体的侧墙/端墙同样是三角形；先按缓存包围盒粗筛，课程地形每 tick 的
        // 数百次预测射线不会再把 60+ 个三角形全部送进重心坐标。
        for (const Triangle& Candidate : Triangles)
        {
            if (!(Candidate.Normal.y > 0.0F))
            {
                continue;
            }
            if ((InOrigin.x < Candidate.Min.x) || (InOrigin.x > Candidate.Max.x) || (InOrigin.z < Candidate.Min.z) ||
                (InOrigin.z > Candidate.Max.z) || (InOrigin.y < Candidate.Min.y))
            {
                continue;
            }
            const float denominator{-Candidate.Normal.y};
            if (!(std::fabs(denominator) > 1.0e-9F))
            {
                continue;
            }
            const float distance{glm::dot(Candidate.A - InOrigin, Candidate.Normal) / denominator};
            const float height{InOrigin.y - distance};
            const float px{InOrigin.x};
            const float pz{InOrigin.z};
            const float d1{(px - Candidate.B.x) * (Candidate.A.z - Candidate.B.z) -
                           (Candidate.A.x - Candidate.B.x) * (pz - Candidate.B.z)};
            const float d2{(px - Candidate.C.x) * (Candidate.B.z - Candidate.C.z) -
                           (Candidate.B.x - Candidate.C.x) * (pz - Candidate.C.z)};
            const float d3{(px - Candidate.A.x) * (Candidate.C.z - Candidate.A.z) -
                           (Candidate.C.x - Candidate.A.x) * (pz - Candidate.A.z)};
            const bool hasNegative{(d1 < 0.0F) || (d2 < 0.0F) || (d3 < 0.0F)};
            const bool hasPositive{(d1 > 0.0F) || (d2 > 0.0F) || (d3 > 0.0F)};
            if (hasNegative && hasPositive)
            {
                continue;
            }
            Consider(distance,
                     height,
                     Math::SafeNormalize(Candidate.Normal, Up),
                     Candidate.Material,
                     SurfaceHitKind::Triangle);
        }

        return Best;
    }

    float SceneCollision::FrictionOf(SurfaceMaterial InMaterial) noexcept
    {
        // 静摩擦 μ_s：全局表面表的一列。与规范 §9.6 的演示参数一致：
        // 沥青 0.90 / 湿滑草地 0.55 / 沙地 0.40 / 冰面 0.12。
        switch (InMaterial)
        {
            case SurfaceMaterial::Asphalt:
                return 0.90F;
            case SurfaceMaterial::WetGrass:
                return 0.55F;
            case SurfaceMaterial::Sand:
                return 0.40F;
            case SurfaceMaterial::Ice:
                return 0.12F;
            case SurfaceMaterial::Structure:
                return 0.90F;
            case SurfaceMaterial::Obstacle:
                return 0.90F;
        }
        return 0.90F;
    }

    float SceneCollision::KineticFrictionOf(SurfaceMaterial InMaterial) noexcept
    {
        // 动摩擦 μ_k = 0.8 · μ_s：一个全局常量，不占材质字段。冰面实测比值略高，单列。
        switch (InMaterial)
        {
            case SurfaceMaterial::Ice:
                return 0.10F;
            default:
                return 0.80F * FrictionOf(InMaterial);
        }
    }

    float SceneCollision::ResistanceOf(SurfaceMaterial InMaterial) noexcept
    {
        // 阻力比 ρ：单位体重中被地面“吃掉”的推进力（犁沟 + 粘着）。
        // 沥青/结构是刚性地面，ρ = 0；湿草有薄层草皮；沙地陷脚，阻力明显。
        switch (InMaterial)
        {
            case SurfaceMaterial::Asphalt:
            case SurfaceMaterial::Structure:
            case SurfaceMaterial::Obstacle:
            case SurfaceMaterial::Ice:
                return 0.00F;
            case SurfaceMaterial::WetGrass:
                return 0.03F;
            case SurfaceMaterial::Sand:
                return 0.15F;
        }
        return 0.00F;
    }

    size_t SceneCollision::GetBoxCount() const noexcept
    {
        return Boxes.size();
    }
}  // namespace Cbl::Demo::Scene
