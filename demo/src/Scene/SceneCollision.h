// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneCollision.h
 * @brief 测试场景的最小碰撞表示，供脚部探针等调试查询使用。
 */

#pragma once

#include <Math/Types.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Cbl::Demo::Scene
{
    /** 场景表面材质，对应规范 §6.3 材质响应表的条目。 */
    enum class ESurfaceMaterial : int32_t
    {
        Asphalt = 0,
        WetGrass = 1,
        Sand = 2,
        Ice = 3,
        Structure = 4,
        Obstacle = 5,
    };

    /**
     * @param InMaterial 材质枚举。
     * @return 材质名，用于日志与调试输出。
     */
    [[nodiscard]] const char* ToString(ESurfaceMaterial InMaterial) noexcept;

    /** 一次射线查询的结果。 */
    struct SurfaceHit
    {
        bool bHit{false};
        Math::Vec3 Point{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        ESurfaceMaterial Material{ESurfaceMaterial::Asphalt};

        // 命中点到射线起点的距离，单位 m。
        float Distance{0.0F};
    };

    /**
     * 由水平地面分区与轴对齐盒体构成的最小碰撞场景。
     *
     * 只服务于本 Demo 的探针可视化，不追求通用性；
     * 后续接入 CBL 的接触层时会替换为真正的空间查询结构。
     */
    class SceneCollision
    {
    public:
        /** 注册一块水平地面区域。 */
        void AddGroundRegion(
            float InMinX, float InMaxX, float InMinZ, float InMaxZ, float InHeight, ESurfaceMaterial InMaterial);

        /** 注册一个轴对齐盒体。 */
        void AddBox(const Math::Vec3& InMin, const Math::Vec3& InMax, ESurfaceMaterial InMaterial);

        /**
         * 自 InOrigin 沿 -Y 方向投射射线，取最近命中。
         *
         * @param InOrigin      射线起点。
         * @param InMaxDistance 最大距离，单位 m。
         * @return 命中信息；未命中时 SurfaceHit::bHit 为 false。
         */
        [[nodiscard]] SurfaceHit RaycastDown(const Math::Vec3& InOrigin, float InMaxDistance) const noexcept;

        /** @return 已注册的盒体数量。 */
        [[nodiscard]] size_t GetBoxCount() const noexcept;

    private:
        struct GroundRegion
        {
            float MinX{0.0F};
            float MaxX{0.0F};
            float MinZ{0.0F};
            float MaxZ{0.0F};
            float Height{0.0F};
            ESurfaceMaterial Material{ESurfaceMaterial::Asphalt};
        };

        struct Box
        {
            Math::Vec3 Min{};
            Math::Vec3 Max{};
            ESurfaceMaterial Material{ESurfaceMaterial::Obstacle};
        };

        std::vector<GroundRegion> GroundRegions;
        std::vector<Box> Boxes;
    };
}  // namespace Cbl::Demo::Scene
