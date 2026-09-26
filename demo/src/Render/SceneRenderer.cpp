// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file SceneRenderer.cpp
// @brief 测试场景渲染器的实现。

#include <Render/SceneRenderer.h>

#include <Gl/GlApi.h>
#include <Shaders/SceneShader.h>

namespace Cbl::Demo::Render
{
namespace
{
/// 方向光方向，指向场景内部。
constexpr float LightX{0.42F};
constexpr float LightY{-0.78F};
constexpr float LightZ{0.46F};

/// 背景色。
constexpr float BackgroundRed{0.09F};
constexpr float BackgroundGreen{0.10F};
constexpr float BackgroundBlue{0.12F};
}  // namespace

Math::Mat4 MakeViewProjection(const Scene::OrbitCamera& InCamera, int32_t InWidth, int32_t InHeight) noexcept
{
    const int32_t SafeWidth{InWidth > 0 ? InWidth : 1};
    const int32_t SafeHeight{InHeight > 0 ? InHeight : 1};
    const float AspectRatio{static_cast<float>(SafeWidth) / static_cast<float>(SafeHeight)};

    return Math::Multiply(InCamera.GetProjectionMatrix(AspectRatio), InCamera.GetViewMatrix());
}

bool SceneRenderer::Initialize(const Scene::TestScene& InScene) noexcept
{
    if (!SurfaceShader.Build(Shaders::SceneVertexSource, Shaders::SceneFragmentSource))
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

void SceneRenderer::Render(const Scene::OrbitCamera& InCamera, int32_t InWidth, int32_t InHeight) noexcept
{
    const int32_t SafeWidth{InWidth > 0 ? InWidth : 1};
    const int32_t SafeHeight{InHeight > 0 ? InHeight : 1};

    Gl::GlViewport(0, 0, SafeWidth, SafeHeight);
    Gl::GlClearColor(BackgroundRed, BackgroundGreen, BackgroundBlue, 1.0F);
    Gl::GlClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const Math::Mat4 ViewProjection{MakeViewProjection(InCamera, SafeWidth, SafeHeight)};

    SurfaceShader.Use();
    SurfaceShader.SetMatrix4("ViewProjection", ViewProjection);
    SurfaceShader.SetVector3("LightDirection", LightX, LightY, LightZ);

    SolidMesh.Draw();
    LineMesh.Draw();
}

bool SceneRenderer::IsReady() const noexcept
{
    return SurfaceShader.IsValid() && SolidMesh.IsValid() && LineMesh.IsValid();
}
}  // namespace Cbl::Demo::Render
