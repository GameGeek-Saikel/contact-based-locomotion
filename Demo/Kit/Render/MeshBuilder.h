// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MeshBuilder.h
 * @brief 程序化几何构建：把盒体、平面、斜坡、台阶与网格线写入 MeshData。
 */

#pragma once

#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/Mesh.h>

#include <cstdint>

namespace Cbl::Demo::Render
{
    /** 追加一个四边形，按 (P0,P1,P2,P3) 逆时针缠绕。 */
    void AddQuad(MeshData& InOutMesh,
                 const Math::Vec3& InP0,
                 const Math::Vec3& InP1,
                 const Math::Vec3& InP2,
                 const Math::Vec3& InP3,
                 const Math::Vec3& InNormal,
                 const Math::Vec3& InColor);

    /** 追加一个轴对齐盒体。 */
    void AddBox(MeshData& InOutMesh,
                const Math::Vec3& InCenter,
                const Math::Vec3& InHalfExtents,
                const Math::Vec3& InColor);

    /** 追加一条线（写入线网格，使用 GL_LINES）。 */
    void AddLine(MeshData& InOutLines, const Math::Vec3& InStart, const Math::Vec3& InEnd, const Math::Vec3& InColor);

    /** 追加一块水平地面（法线 +Y，从上方可见）。 */
    void AddGroundPatch(MeshData& InOutMesh,
                        const Math::Vec3& InCenter,
                        float InHalfSizeX,
                        float InHalfSizeZ,
                        const Math::Vec3& InColor);

    /** 追加一段沿 X 方向的斜坡楔体，底面位于 Y = 0。 */
    void AddRamp(MeshData& InOutMesh,
                 float InStartX,
                 float InEndX,
                 float InHalfZ,
                 float InStartY,
                 float InEndY,
                 const Math::Vec3& InColor);

    /** 追加一段沿 X 方向、可指定 Z 中心的斜坡楔体；@ref AddRamp 是其 Z 中心为 0 的特例。 */
    void AddRampAt(MeshData& InOutMesh,
                   float InStartX,
                   float InEndX,
                   float InCenterZ,
                   float InHalfZ,
                   float InStartY,
                   float InEndY,
                   const Math::Vec3& InColor);

    /** 追加一段朝向 +X 的台阶。 */
    void AddStairs(MeshData& InOutMesh,
                   float InOriginX,
                   float InOriginZ,
                   int32_t InStepCount,
                   float InStepDepth,
                   float InRise,
                   float InHalfWidth,
                   const Math::Vec3& InColor);

    /** 在水平面上追加网格线（写入线网格，使用 GL_LINES）。 */
    void AddGridLines(
        MeshData& InOutLines, float InHalfSize, float InCellSize, float InHeight, const Math::Vec3& InColor);

    /** 在以 (InCenterX, InCenterZ) 为中心的水平面上追加网格线。 */
    void AddGridLinesAt(MeshData& InOutLines,
                        float InCenterX,
                        float InCenterZ,
                        float InHalfSize,
                        float InCellSize,
                        float InHeight,
                        const Math::Vec3& InColor);
}  // namespace Cbl::Demo::Render
