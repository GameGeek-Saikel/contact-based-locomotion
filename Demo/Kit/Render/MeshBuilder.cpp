// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MeshBuilder.cpp
 * @brief 程序化几何构建的实现。
 */

#include <Demo/Kit/Render/MeshBuilder.h>

#include <cmath>

namespace Cbl::Demo::Render
{
    void AddQuad(MeshData& InOutMesh,
                 const Math::Vec3& InP0,
                 const Math::Vec3& InP1,
                 const Math::Vec3& InP2,
                 const Math::Vec3& InP3,
                 const Math::Vec3& InNormal,
                 const Math::Vec3& InColor)
    {
        const uint32_t Base{static_cast<uint32_t>(InOutMesh.Vertices.size())};

        InOutMesh.Vertices.push_back(Vertex{InP0, InNormal, InColor});
        InOutMesh.Vertices.push_back(Vertex{InP1, InNormal, InColor});
        InOutMesh.Vertices.push_back(Vertex{InP2, InNormal, InColor});
        InOutMesh.Vertices.push_back(Vertex{InP3, InNormal, InColor});

        InOutMesh.Indices.push_back(Base);
        InOutMesh.Indices.push_back(Base + 1U);
        InOutMesh.Indices.push_back(Base + 2U);

        InOutMesh.Indices.push_back(Base);
        InOutMesh.Indices.push_back(Base + 2U);
        InOutMesh.Indices.push_back(Base + 3U);
    }

    void AddBox(MeshData& InOutMesh,
                const Math::Vec3& InCenter,
                const Math::Vec3& InHalfExtents,
                const Math::Vec3& InColor)
    {
        const float MinX{InCenter.x - InHalfExtents.x};
        const float MaxX{InCenter.x + InHalfExtents.x};
        const float MinY{InCenter.y - InHalfExtents.y};
        const float MaxY{InCenter.y + InHalfExtents.y};
        const float MinZ{InCenter.z - InHalfExtents.z};
        const float MaxZ{InCenter.z + InHalfExtents.z};

        const Math::Vec3 Up{0.0F, 1.0F, 0.0F};
        const Math::Vec3 Down{0.0F, -1.0F, 0.0F};
        const Math::Vec3 Right{1.0F, 0.0F, 0.0F};
        const Math::Vec3 Left{-1.0F, 0.0F, 0.0F};
        const Math::Vec3 Front{0.0F, 0.0F, 1.0F};
        const Math::Vec3 Back{0.0F, 0.0F, -1.0F};

        AddQuad(InOutMesh, {MinX, MaxY, MinZ}, {MinX, MaxY, MaxZ}, {MaxX, MaxY, MaxZ}, {MaxX, MaxY, MinZ}, Up, InColor);
        AddQuad(
            InOutMesh, {MinX, MinY, MinZ}, {MaxX, MinY, MinZ}, {MaxX, MinY, MaxZ}, {MinX, MinY, MaxZ}, Down, InColor);
        AddQuad(
            InOutMesh, {MaxX, MinY, MaxZ}, {MaxX, MinY, MinZ}, {MaxX, MaxY, MinZ}, {MaxX, MaxY, MaxZ}, Right, InColor);
        AddQuad(
            InOutMesh, {MinX, MinY, MinZ}, {MinX, MinY, MaxZ}, {MinX, MaxY, MaxZ}, {MinX, MaxY, MinZ}, Left, InColor);
        AddQuad(
            InOutMesh, {MinX, MinY, MaxZ}, {MaxX, MinY, MaxZ}, {MaxX, MaxY, MaxZ}, {MinX, MaxY, MaxZ}, Front, InColor);
        AddQuad(
            InOutMesh, {MaxX, MinY, MinZ}, {MinX, MinY, MinZ}, {MinX, MaxY, MinZ}, {MaxX, MaxY, MinZ}, Back, InColor);
    }

    void AddGroundPatch(MeshData& InOutMesh,
                        const Math::Vec3& InCenter,
                        float InHalfSizeX,
                        float InHalfSizeZ,
                        const Math::Vec3& InColor)
    {
        const float MinX{InCenter.x - InHalfSizeX};
        const float MaxX{InCenter.x + InHalfSizeX};
        const float MinZ{InCenter.z - InHalfSizeZ};
        const float MaxZ{InCenter.z + InHalfSizeZ};
        const float Height{InCenter.y};

        AddQuad(InOutMesh,
                {MinX, Height, MinZ},
                {MinX, Height, MaxZ},
                {MaxX, Height, MaxZ},
                {MaxX, Height, MinZ},
                {0.0F, 1.0F, 0.0F},
                InColor);
    }

    void AddRamp(MeshData& InOutMesh,
                 float InStartX,
                 float InEndX,
                 float InHalfZ,
                 float InStartY,
                 float InEndY,
                 const Math::Vec3& InColor)
    {
        AddRampAt(InOutMesh, InStartX, InEndX, 0.0F, InHalfZ, InStartY, InEndY, InColor);
    }

    void AddRampAt(MeshData& InOutMesh,
                   float InStartX,
                   float InEndX,
                   float InCenterZ,
                   float InHalfZ,
                   float InStartY,
                   float InEndY,
                   const Math::Vec3& InColor)
    {
        const float Z0{InCenterZ - InHalfZ};
        const float Z1{InCenterZ + InHalfZ};

        const Math::Vec3 SlopeEdgeX{InEndX - InStartX, InEndY - InStartY, 0.0F};
        const Math::Vec3 SlopeEdgeZ{0.0F, 0.0F, Z1 - Z0};
        const Math::Vec3 SlopeNormal{Math::SafeNormalize(glm::cross(SlopeEdgeZ, SlopeEdgeX))};

        AddQuad(InOutMesh,
                {InStartX, InStartY, Z0},
                {InStartX, InStartY, Z1},
                {InEndX, InEndY, Z1},
                {InEndX, InEndY, Z0},
                SlopeNormal,
                InColor);

        AddQuad(InOutMesh,
                {InStartX, 0.0F, Z0},
                {InEndX, 0.0F, Z0},
                {InEndX, 0.0F, Z1},
                {InStartX, 0.0F, Z1},
                {0.0F, -1.0F, 0.0F},
                InColor);

        AddQuad(InOutMesh,
                {InStartX, 0.0F, Z0},
                {InStartX, InStartY, Z0},
                {InEndX, InEndY, Z0},
                {InEndX, 0.0F, Z0},
                {0.0F, 0.0F, -1.0F},
                InColor);

        AddQuad(InOutMesh,
                {InEndX, 0.0F, Z1},
                {InEndX, InEndY, Z1},
                {InStartX, InStartY, Z1},
                {InStartX, 0.0F, Z1},
                {0.0F, 0.0F, 1.0F},
                InColor);

        if (InStartY > 0.0F)
        {
            AddQuad(InOutMesh,
                    {InStartX, 0.0F, Z1},
                    {InStartX, 0.0F, Z0},
                    {InStartX, InStartY, Z0},
                    {InStartX, InStartY, Z1},
                    {-1.0F, 0.0F, 0.0F},
                    InColor);
        }

        if (InEndY > 0.0F)
        {
            AddQuad(InOutMesh,
                    {InEndX, 0.0F, Z0},
                    {InEndX, 0.0F, Z1},
                    {InEndX, InEndY, Z1},
                    {InEndX, InEndY, Z0},
                    {1.0F, 0.0F, 0.0F},
                    InColor);
        }
    }

    void AddStairs(MeshData& InOutMesh,
                   float InOriginX,
                   float InOriginZ,
                   int32_t InStepCount,
                   float InStepDepth,
                   float InRise,
                   float InHalfWidth,
                   const Math::Vec3& InColor)
    {
        for (int32_t Step{0}; Step < InStepCount; ++Step)
        {
            const float Height{static_cast<float>(Step + 1) * InRise};
            const float CenterX{InOriginX + (static_cast<float>(Step) * InStepDepth) + (InStepDepth * 0.5F)};

            AddBox(InOutMesh,
                   {CenterX, Height * 0.5F, InOriginZ},
                   {InStepDepth * 0.5F, Height * 0.5F, InHalfWidth},
                   InColor);
        }
    }

    void AddLine(MeshData& InOutLines, const Math::Vec3& InStart, const Math::Vec3& InEnd, const Math::Vec3& InColor)
    {
        const Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        const uint32_t Base{static_cast<uint32_t>(InOutLines.Vertices.size())};

        InOutLines.Vertices.push_back(Vertex{InStart, Normal, InColor});
        InOutLines.Vertices.push_back(Vertex{InEnd, Normal, InColor});

        InOutLines.Indices.push_back(Base);
        InOutLines.Indices.push_back(Base + 1U);
    }

    void AddGridLines(
        MeshData& InOutMesh, float InHalfSize, float InCellSize, float InHeight, const Math::Vec3& InColor)
    {
        AddGridLinesAt(InOutMesh, 0.0F, 0.0F, InHalfSize, InCellSize, InHeight, InColor);
    }

    void AddGridLinesAt(MeshData& InOutMesh,
                        float InCenterX,
                        float InCenterZ,
                        float InHalfSize,
                        float InCellSize,
                        float InHeight,
                        const Math::Vec3& InColor)
    {
        const auto AddLine =
            [&InOutMesh, InHeight, &InColor](float InStartX, float InStartZ, float InEndX, float InEndZ)
        {
            const Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
            const uint32_t Base{static_cast<uint32_t>(InOutMesh.Vertices.size())};

            InOutMesh.Vertices.push_back(Vertex{{InStartX, InHeight, InStartZ}, Normal, InColor});
            InOutMesh.Vertices.push_back(Vertex{{InEndX, InHeight, InEndZ}, Normal, InColor});

            InOutMesh.Indices.push_back(Base);
            InOutMesh.Indices.push_back(Base + 1U);
        };

        const int32_t LineCount{static_cast<int32_t>(std::floor(InHalfSize / InCellSize))};

        for (int32_t Index{-LineCount}; Index <= LineCount; ++Index)
        {
            const float Offset{static_cast<float>(Index) * InCellSize};
            AddLine(InCenterX + Offset, InCenterZ - InHalfSize, InCenterX + Offset, InCenterZ + InHalfSize);
            AddLine(InCenterX - InHalfSize, InCenterZ + Offset, InCenterX + InHalfSize, InCenterZ + Offset);
        }
    }
}  // namespace Cbl::Demo::Render
