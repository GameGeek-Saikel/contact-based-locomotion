// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SkinnedShader.h
 * @brief GPU 骨骼蒙皮着色器的 GLSL 源码。
 */

#pragma once

#include <cstdint>

namespace Cbl::Demo::Shaders
{
    // 允许的最大关节数，须与 SkinnedModel 的 uniform 数组长度一致。
    inline constexpr int32_t MaxSkinJoints = 128;

    /** 顶点着色器：最多 4 关节线性混合蒙皮。 */
    inline constexpr const char* SkinnedVertexSource = R"glsl(
#version 330 core

layout(location = 0) in vec3 Position;
layout(location = 1) in vec3 Normal;
layout(location = 2) in vec3 Color;
layout(location = 3) in vec4 JointIndices;
layout(location = 4) in vec4 JointWeights;

uniform mat4 ViewProjection;
uniform mat4 Model;
uniform mat4 JointMatrices[128];

out vec3 SurfaceNormal;
out vec3 SurfaceColor;

void main()
{
    mat4 Skin =
        (JointMatrices[int(JointIndices.x)] * JointWeights.x) +
        (JointMatrices[int(JointIndices.y)] * JointWeights.y) +
        (JointMatrices[int(JointIndices.z)] * JointWeights.z) +
        (JointMatrices[int(JointIndices.w)] * JointWeights.w);

    vec4 SkinnedPosition = Skin * vec4(Position, 1.0);

    SurfaceNormal = mat3(Skin) * Normal;
    SurfaceColor = Color;

    gl_Position = ViewProjection * Model * SkinnedPosition;
}
)glsl";

    /** 片段着色器：与静态场景一致的单方向光漫反射。 */
    inline constexpr const char* SkinnedFragmentSource = R"glsl(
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
