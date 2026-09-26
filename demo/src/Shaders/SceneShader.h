// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SceneShader.h
 * @brief 静态场景着色器的 GLSL 源码。
 */

#pragma once

namespace Cbl::Demo::Shaders
{
    /** 顶点着色器：位置、法线、颜色与观察投影矩阵。 */
    inline constexpr const char* SceneVertexSource = R"glsl(
#version 330 core

layout(location = 0) in vec3 Position;
layout(location = 1) in vec3 Normal;
layout(location = 2) in vec3 Color;

uniform mat4 ViewProjection;

out vec3 SurfaceNormal;
out vec3 SurfaceColor;

void main()
{
    SurfaceNormal = Normal;
    SurfaceColor = Color;
    gl_Position = ViewProjection * vec4(Position, 1.0);
}
)glsl";

    /** 片段着色器：单方向光漫反射加环境项。 */
    inline constexpr const char* SceneFragmentSource = R"glsl(
#version 330 core

in vec3 SurfaceNormal;
in vec3 SurfaceColor;

uniform vec3 LightDirection;

out vec4 FragColor;

void main()
{
    vec3 Normal = normalize(SurfaceNormal);
    float Diffuse = max(dot(Normal, -normalize(LightDirection)), 0.0);
    float Ambient = 0.38;
    FragColor = vec4(SurfaceColor * (Ambient + (0.62 * Diffuse)), 1.0);
}
)glsl";
}  // namespace Cbl::Demo::Shaders
