// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneCollision.h
 * @brief 测试场景的最小碰撞表示，供脚部探针等调试查询使用。
 */

#pragma once

#include <Demo/Kit/Math/Types.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Cbl::Demo::Scene
{
    enum class SurfaceMaterial : int32_t
    {
        Asphalt = 0,
        WetGrass = 1,
        Sand = 2,
        Ice = 3,
        Structure = 4,
        Obstacle = 5,
    };

    /** @return 材质名，用于日志与调试输出。 */
    [[nodiscard]] const char* ToString(SurfaceMaterial InMaterial) noexcept;

    /** 射线命中的几何来源；宿主用它区分“盒体顶面”和“斜面/坡体”。 */
    enum class SurfaceHitKind : std::uint8_t
    {
        None = 0U,
        Ground = 1U,
        Box = 2U,
        Triangle = 3U,
    };

    /** 一次射线查询的结果。 */
    struct SurfaceHit
    {
        bool HasHit{false};
        Math::Vec3 Point{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        SurfaceMaterial Material{SurfaceMaterial::Asphalt};

        // 命中点到射线起点的距离，单位 m。
        float Distance{0.0F};
        SurfaceHitKind Kind{SurfaceHitKind::None};
    };

    /** 由水平地面分区与轴对齐盒体构成的最小碰撞场景。 */
    class SceneCollision
    {
    public:
        void AddGroundRegion(
            float InMinX, float InMaxX, float InMinZ, float InMaxZ, float InHeight, SurfaceMaterial InMaterial);

        void AddBox(const Math::Vec3& InMin, const Math::Vec3& InMax, SurfaceMaterial InMaterial);

        /**
         * @brief 追加一个**可承载的三角形**（Demo 系，Y 上）；顶点序决定法线朝向（逆时针为正面）。
         *
         * 用途：作者化一个**真正倾斜**的斜面 / 楔形盒。AABB 盒的顶面法线恒 +Y，无法检验 §9.7 的
         * @c proxy.up 倾斜；三角面能给出任意坡度的法线，且与盒体进同一个参考世界。
         */
        void AddTriangle(const Math::Vec3& InA,
                         const Math::Vec3& InB,
                         const Math::Vec3& InC,
                         SurfaceMaterial InMaterial);

        /**
         * 自 InOrigin 沿 -Y 方向投射射线，取最近命中。
         *
         * @param InMaxDistance 最大距离，单位 m。
         * @return 未命中时 SurfaceHit::HasHit 为 false。
         */
        [[nodiscard]] SurfaceHit RaycastDown(const Math::Vec3& InOrigin, float InMaxDistance) const noexcept;

        [[nodiscard]] size_t GetBoxCount() const noexcept;

        /** @return 该材质的静摩擦系数 μ_s（供内核的材质摩擦表使用）。 */
        [[nodiscard]] static float FrictionOf(SurfaceMaterial InMaterial) noexcept;

        /** @return 该材质的动摩擦系数 μ_k；打滑后按它承载。 */
        [[nodiscard]] static float KineticFrictionOf(SurfaceMaterial InMaterial) noexcept;

        /**
         * @return 该材质的地面阻力比 ρ：单位体重中用于犁沟/粘着、不能推进身体的部分。
         *
         * 来自全局表面表（SurfaceId → μ_s/μ_k/ρ），不是美术逐材质手填的第二个摩擦系数。
         */
        [[nodiscard]] static float ResistanceOf(SurfaceMaterial InMaterial) noexcept;

        /**
     * @brief 只读遍历所有地面分区；回调签名 @c void(float minX, float maxX, float minZ, float maxZ,
     *        float height, SurfaceMaterial)。
     *
     * 之所以给出遍历而不是公开容器：调用方（宿主后端的世界装配）只需要按顺序读一遍，
     * 公开容器会让"哪些字段是契约"变得含糊。
     */
        template<class CallbackType> void ForEachGroundRegion(CallbackType&& InCallback) const
        {
            for (const GroundRegion& region : GroundRegions)
            {
                InCallback(region.MinX, region.MaxX, region.MinZ, region.MaxZ, region.Height, region.Material);
            }
        }

        /** @brief 只读遍历所有盒体；回调签名 @c void(const Math::Vec3& min, const Math::Vec3& max, SurfaceMaterial)。 */
        template<class CallbackType> void ForEachBox(CallbackType&& InCallback) const
        {
            for (const Box& box : Boxes)
            {
                InCallback(box.Min, box.Max, box.Material);
            }
        }

        /** @brief 只读遍历所有可承载三角形；回调签名 @c void(const Math::Vec3& a, b, c, SurfaceMaterial)。 */
        template<class CallbackType> void ForEachTriangle(CallbackType&& InCallback) const
        {
            for (const Triangle& triangle : Triangles)
            {
                InCallback(triangle.A, triangle.B, triangle.C, triangle.Material);
            }
        }

        /** @return 三角形数量（供世界装配报告容量）。 */
        [[nodiscard]] std::size_t GetTriangleCount() const noexcept { return Triangles.size(); }

    private:
        struct GroundRegion
        {
            float MinX{0.0F};
            float MaxX{0.0F};
            float MinZ{0.0F};
            float MaxZ{0.0F};
            float Height{0.0F};
            SurfaceMaterial Material{SurfaceMaterial::Asphalt};
        };

        struct Box
        {
            Math::Vec3 Min{};
            Math::Vec3 Max{};
            SurfaceMaterial Material{SurfaceMaterial::Obstacle};
        };

        struct Triangle
        {
            Math::Vec3 A{};
            Math::Vec3 B{};
            Math::Vec3 C{};
            /** 未归一化叉积；朝向由顶点序决定，供向下射线与竖直侧墙判定复用。 */
            Math::Vec3 Normal{};
            /** XZ/Y 包围盒；向下射线先做粗筛，避免每次都对全库做重心坐标。 */
            Math::Vec3 Min{};
            Math::Vec3 Max{};
            SurfaceMaterial Material{SurfaceMaterial::Obstacle};
        };

        std::vector<GroundRegion> GroundRegions;
        std::vector<Box> Boxes;
        std::vector<Triangle> Triangles;
    };
}  // namespace Cbl::Demo::Scene
