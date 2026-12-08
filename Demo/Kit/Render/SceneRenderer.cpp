// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneRenderer.cpp
 * @brief 测试场景渲染器的实现。
 */

#include <Demo/Kit/Render/SceneRenderer.h>

#include <glad/glad.h>
#include <Demo/Kit/Shaders/SceneShader.h>

namespace
{
    // 方向光方向，指向场景内部。
    constexpr float LightX{0.42F};
    constexpr float LightY{-0.78F};
    constexpr float LightZ{0.46F};

    constexpr float BackgroundRed{0.09F};
    constexpr float BackgroundGreen{0.10F};
    constexpr float BackgroundBlue{0.12F};
}  // namespace

namespace Cbl::Demo::Render
{

    Math::Mat4 MakeViewProjection(const Scene::Camera& InCamera, int32_t InWidth, int32_t InHeight) noexcept
    {
        const int32_t SafeWidth{InWidth > 0 ? InWidth : 1};
        const int32_t SafeHeight{InHeight > 0 ? InHeight : 1};
        const float AspectRatio{static_cast<float>(SafeWidth) / static_cast<float>(SafeHeight)};

        return InCamera.GetProjectionMatrix(AspectRatio) * InCamera.GetViewMatrix();
    }

    void SceneRenderer::SetFrame(bool InZUp) noexcept
    {
        ZUp = InZUp;
    }

    bool SceneRenderer::Initialize(const Scene::TestScene& InScene) noexcept
    {
        // The scene geometry is streamed and rebuilt every few metres; the shader source is
        // static. Build it once and only re-upload the meshes on a scene rebuild. Recompiling and
        // relinking the program in the render loop was a periodic multi-millisecond hitch.
        if (!SurfaceShader.IsValid() && !SurfaceShader.Build(Shaders::SceneVertexSource, Shaders::SceneFragmentSource))
        {
            return false;
        }

        if (!SolidMesh.Upload(InScene.GetSolidGeometry(), GL_TRIANGLES))
        {
            return false;
        }

        if (!LineMesh.Upload(InScene.GetLineGeometry(), GL_LINES))
        {
            return false;
        }

        return true;
    }

    void SceneRenderer::Render(const Scene::Camera& InCamera, int32_t InWidth, int32_t InHeight) noexcept
    {
        const int32_t SafeWidth{InWidth > 0 ? InWidth : 1};
        const int32_t SafeHeight{InHeight > 0 ? InHeight : 1};

        glViewport(0, 0, SafeWidth, SafeHeight);
        glClearColor(BackgroundRed, BackgroundGreen, BackgroundBlue, 1.0F);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        const Math::Mat4 ViewProjection{MakeViewProjection(InCamera, SafeWidth, SafeHeight)};

        SurfaceShader.Use();
        SurfaceShader.SetMatrix4("ViewProjection", ViewProjection);
        // Z-up 时同一盏“从上方照入场景”的灯：-Z 是向下，水平分量落在 +X/+Y。
        SurfaceShader.SetVector3("LightDirection", LightX, ZUp ? -LightZ : LightY, ZUp ? LightY : LightZ);

        SolidMesh.Draw();
        // Pull the debug lines one depth unit toward the camera. The stair grid sits 0.01 mm
        // above the tread, which is inside the depth-buffer resolution and flickers without a
        // bias; the geometric offset stays negligible instead of being inflated for z-fighting.
        glEnable(GL_POLYGON_OFFSET_LINE);
        glPolygonOffset(-1.0F, -1.0F);
        LineMesh.Draw();
        glDisable(GL_POLYGON_OFFSET_LINE);
    }
}  // namespace Cbl::Demo::Render
