// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TestScene.h
 * @brief 测试用 3D 场景：材质分区地面、台阶、斜坡与障碍。
 */

#pragma once

#include <Render/Mesh.h>
#include <Scene/SceneCollision.h>

namespace Cbl::Demo::Scene
{
    /**
     * 程序化构建的测试场景。
     *
     * 几何在世界空间一次性烘焙成形，分为实心面片与网格线两份；
     * 同时登记一份最小碰撞表示，供脚部探针等调试查询使用。
     */
    class TestScene
    {
    public:
        /** 构建全部场景几何与碰撞表示。 */
        void Build();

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

        /** 构建斜坡。 */
        void BuildRamp();

        /** 构建矮墙、立柱、高台与窄梁。 */
        void BuildObstacles();

        Render::MeshData SolidGeometry;
        Render::MeshData LineGeometry;
        SceneCollision Collision;
    };
}  // namespace Cbl::Demo::Scene
