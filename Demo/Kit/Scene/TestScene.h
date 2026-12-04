// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestScene.h
 * @brief 测试用 3D 场景：材质分区地面、台阶、斜坡与障碍。
 */

#pragma once

#include <Demo/Kit/Render/Mesh.h>
#include <Demo/Kit/Scene/ProceduralTerrain.h>
#include <Demo/Kit/Scene/SceneCollision.h>

namespace Cbl::Demo::Scene
{
    /** 程序化构建的测试场景。 */
    class TestScene
    {
    public:
        /** 构建全部场景几何与碰撞表示。 */
        void Build();

        /** 只构建一块中性平地；动画 Lab 不测试地形材质。 */
        void BuildFlat();

        /** 构建动画 Lab 的测试地形：墙、低障碍、楼梯、坡、高台与窄梁。 */
        void BuildCourse();

        /** 纯物理展示：沿 +Z 的 10 度长坡与平坦引道。 */
        void BuildEndlessSlope();

        /** 纯物理展示：沿 +Z 的 20 级台阶（0.18 m 抬升、0.35 m 进深）。 */
        void BuildStairRun();

        /** 纯物理展示：围绕 \p InCenterY 的无限平坦/斜坡/楼梯窗口。 */
        void BuildInfinite(InfiniteProfile InProfile, float InCenterY);

        /**
         * @brief 把渲染几何从 Demo Y-up 转到内核 L（+X 前、+Y 右、+Z 上）。
         *
         * p InCourseXForward 选择课程的轴序：课程在 Demo 里沿 +X 布置，所以映射为
         * (x, z, y)；无限坡/台阶在 Demo 里沿 -Z 布置，映射为 (-z, x, y)。
         *
         * 只变换网格位置与法线；@ref GetCollision 仍留在 Demo Y-up，因为 PCMF 渲染器不查询它。
         * 视图侧用 L 相机（镜像视图）与这次镜像导入组合，三角形 winding 不变。
         */
        void TransformToLeftHandedZUp(bool InCourseXForward = false) noexcept;

        /** @return 实心几何（GL_TRIANGLES）。 */
        [[nodiscard]] const Render::MeshData& GetSolidGeometry() const noexcept;

        /** @return 线几何（GL_LINES）。 */
        [[nodiscard]] const Render::MeshData& GetLineGeometry() const noexcept;

        /** @return 供探针查询使用的碰撞表示。 */
        [[nodiscard]] const SceneCollision& GetCollision() const noexcept;

    private:
        /** 构建四种材质分区的地面与网格线。 */
        void BuildGround();

        /** 构建 6 级台阶。 */
        void BuildStairs();

        void BuildRamp();

        /** 构建矮墙、立柱、高台与窄梁。 */
        void BuildObstacles();

        Render::MeshData SolidGeometry;
        Render::MeshData LineGeometry;
        SceneCollision Collision;
    };
}  // namespace Cbl::Demo::Scene
