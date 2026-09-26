// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneCollision.cpp
 * @brief 测试场景最小碰撞表示的实现。
 */

#include <Scene/SceneCollision.h>

namespace Cbl::Demo::Scene
{
    const char* ToString(ESurfaceMaterial InMaterial) noexcept
    {
        switch (InMaterial)
        {
            case ESurfaceMaterial::Asphalt:
                return "混凝土/沥青";
            case ESurfaceMaterial::WetGrass:
                return "湿滑草地";
            case ESurfaceMaterial::Sand:
                return "沙地";
            case ESurfaceMaterial::Ice:
                return "冰面";
            case ESurfaceMaterial::Structure:
                return "结构体";
            case ESurfaceMaterial::Obstacle:
                return "障碍";
        }
        return "未知";
    }

    void SceneCollision::AddGroundRegion(
        float InMinX, float InMaxX, float InMinZ, float InMaxZ, float InHeight, ESurfaceMaterial InMaterial)
    {
        GroundRegions.push_back(GroundRegion{InMinX, InMaxX, InMinZ, InMaxZ, InHeight, InMaterial});
    }

    void SceneCollision::AddBox(const Math::Vec3& InMin, const Math::Vec3& InMax, ESurfaceMaterial InMaterial)
    {
        Boxes.push_back(Box{InMin, InMax, InMaterial});
    }

    SurfaceHit SceneCollision::RaycastDown(const Math::Vec3& InOrigin, float InMaxDistance) const noexcept
    {
        SurfaceHit Best{};
        float BestDistance{InMaxDistance};

        const auto Consider =
            [&Best, &BestDistance, &InOrigin](float InDistance, float InHeight, ESurfaceMaterial InMaterial)
        {
            if ((InDistance >= 0.0F) && (InDistance < BestDistance))
            {
                BestDistance = InDistance;
                Best.bHit = true;
                Best.Distance = InDistance;
                Best.Point = Math::Vec3{InOrigin.x, InHeight, InOrigin.z};
                Best.Normal = Math::Vec3{0.0F, 1.0F, 0.0F};
                Best.Material = InMaterial;
            }
        };

        for (const GroundRegion& Region : GroundRegions)
        {
            if ((InOrigin.x >= Region.MinX) && (InOrigin.x <= Region.MaxX) && (InOrigin.z >= Region.MinZ) &&
                (InOrigin.z <= Region.MaxZ))
            {
                Consider(InOrigin.y - Region.Height, Region.Height, Region.Material);
            }
        }

        for (const Box& Candidate : Boxes)
        {
            if ((InOrigin.x >= Candidate.Min.x) && (InOrigin.x <= Candidate.Max.x) && (InOrigin.z >= Candidate.Min.z) &&
                (InOrigin.z <= Candidate.Max.z))
            {
                Consider(InOrigin.y - Candidate.Max.y, Candidate.Max.y, Candidate.Material);
            }
        }

        return Best;
    }

    size_t SceneCollision::GetBoxCount() const noexcept
    {
        return Boxes.size();
    }
}  // namespace Cbl::Demo::Scene
