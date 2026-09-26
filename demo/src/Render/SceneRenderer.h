// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneRenderer.h
 * @brief 把测试场景画到当前 OpenGL 上下文。
 */

#pragma once

#include <Render/Mesh.h>
#include <Render/Shader.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <cstdint>

namespace Cbl::Demo::Render
{
    /**
     * 由相机与绘制区域尺寸构造观察投影矩阵。
     *
     * @param InCamera 观察相机。
     * @param InWidth  绘制区域宽度，单位像素。
     * @param InHeight 绘制区域高度，单位像素。
     */
    [[nodiscard]] Math::Mat4 MakeViewProjection(const Scene::Camera& InCamera,
                                                int32_t InWidth,
                                                int32_t InHeight) noexcept;

    /** 拥有场景着色器与 GPU 网格的渲染器。 */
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

        /** 绘制一帧。 */
        void Render(const Scene::Camera& InCamera, int32_t InWidth, int32_t InHeight) noexcept;

    private:
        Shader SurfaceShader;
        Mesh SolidMesh;
        Mesh LineMesh;
    };
}  // namespace Cbl::Demo::Render
