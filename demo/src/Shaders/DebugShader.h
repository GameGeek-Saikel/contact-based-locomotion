// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugShader.h
 * @brief 调试线绘制的 GLSL 源码。
 */

#pragma once

namespace Cbl::Demo::Shaders
{
    /** 顶点着色器：顶点自带颜色，只做观察投影。 */
    inline constexpr const char* DebugVertexSource = R"glsl(
#version 330 core

layout(location = 0) in vec3 Position;
layout(location = 1) in vec3 Color;

uniform mat4 ViewProjection;

out vec3 LineColor;

void main()
{
    LineColor = Color;
    gl_Position = ViewProjection * vec4(Position, 1.0);
}
)glsl";

    /** 片段着色器：直接输出顶点色。 */
    inline constexpr const char* DebugFragmentSource = R"glsl(
#version 330 core

in vec3 LineColor;

out vec4 FragColor;

void main()
{
    FragColor = vec4(LineColor, 1.0);
}
)glsl";
}  // namespace Cbl::Demo::Shaders
