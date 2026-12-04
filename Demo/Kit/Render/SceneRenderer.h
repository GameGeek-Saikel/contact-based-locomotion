// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneRenderer.h
 * @brief 把测试场景画到当前 OpenGL 上下文。
 */

#pragma once

#include <Demo/Kit/Render/Mesh.h>
#include <Demo/Kit/Render/Shader.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <cstdint>

namespace Cbl::Demo::Render
{
    /**
     * 由相机与绘制区域尺寸构造观察投影矩阵。
     *
     * @note 宽高非正时按 1 处理。
     */
    [[nodiscard]] Math::Mat4 MakeViewProjection(const Scene::Camera& InCamera,
                                                int32_t InWidth,
                                                int32_t InHeight) noexcept;

    class SceneRenderer
    {
    public:
        SceneRenderer() = default;
        ~SceneRenderer() = default;

        SceneRenderer(const SceneRenderer&) = delete;
        SceneRenderer& operator=(const SceneRenderer&) = delete;
        SceneRenderer(SceneRenderer&&) = delete;
        SceneRenderer& operator=(SceneRenderer&&) = delete;

        /** 编译着色器并上传场景几何。 */
        [[nodiscard]] bool Initialize(const Scene::TestScene& InScene) noexcept;

        /** 选择世界帧；ZUp 时方向光的方向按 +Z 为上翻转。默认 YUp。 */
        void SetFrame(bool InZUp) noexcept;

        void Render(const Scene::Camera& InCamera, int32_t InWidth, int32_t InHeight) noexcept;

    private:
        Shader SurfaceShader;
        Mesh SolidMesh;
        Mesh LineMesh;
        bool ZUp{false};
    };
}  // namespace Cbl::Demo::Render
