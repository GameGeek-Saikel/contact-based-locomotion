// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file DebugDraw.cpp
// @brief 即时模式调试线绘制器的实现。

#include <Debug/DebugDraw.h>

#include <Gl/GlApi.h>
#include <Shaders/DebugShader.h>

#include <cmath>
#include <cstddef>

namespace Cbl::Demo::Debug
{
namespace
{
constexpr int32_t VertexStride{static_cast<int32_t>(sizeof(DebugVertex))};
constexpr uint32_t ColorOffset{static_cast<uint32_t>(offsetof(DebugVertex, Color))};

/// 由法线构造一组正交基。
void BuildBasis(const Math::Vec3& InNormal, Math::Vec3& OutTangent, Math::Vec3& OutBitangent) noexcept
{
    const Math::Vec3 Normal{Math::Normalize(InNormal)};
    const Math::Vec3 Reference{(std::fabs(Normal.Y) < 0.9F) ? Math::Vec3{0.0F, 1.0F, 0.0F} : Math::Vec3{1.0F, 0.0F, 0.0F}};

    OutTangent = Math::Normalize(Math::Cross(Reference, Normal));
    OutBitangent = Math::Cross(Normal, OutTangent);
}
}  // namespace

DebugDraw::~DebugDraw()
{
    if (VertexBuffer != 0)
    {
        Gl::GlDeleteBuffers(1, &VertexBuffer);
    }

    if (VertexArray != 0)
    {
        Gl::GlDeleteVertexArrays(1, &VertexArray);
    }
}

bool DebugDraw::Initialize() noexcept
{
    if (!Program.Build(Shaders::DebugVertexSource, Shaders::DebugFragmentSource))
    {
        return false;
    }

    Gl::GlGenVertexArrays(1, &VertexArray);
    Gl::GlBindVertexArray(VertexArray);

    Gl::GlGenBuffers(1, &VertexBuffer);
    Gl::GlBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);

    Gl::GlEnableVertexAttribArray(AttributePosition);
    Gl::GlVertexAttribPointer(AttributePosition, 3, GL_FLOAT, GL_FALSE, VertexStride, nullptr);

    Gl::GlEnableVertexAttribArray(AttributeColor);
    Gl::GlVertexAttribPointer(
        AttributeColor, 3, GL_FLOAT, GL_FALSE, VertexStride,
        reinterpret_cast<const void*>(static_cast<uintptr_t>(ColorOffset)));

    Gl::GlBindVertexArray(0);
    return true;
}

void DebugDraw::BeginFrame() noexcept
{
    Vertices.clear();
}

void DebugDraw::SetDepthTestEnabled(bool bInEnabled) noexcept
{
    bDepthTestEnabled = bInEnabled;
}

void DebugDraw::AddLine(const Math::Vec3& InFrom, const Math::Vec3& InTo, const Math::Vec3& InColor) noexcept
{
    Vertices.push_back(DebugVertex{InFrom, InColor});
    Vertices.push_back(DebugVertex{InTo, InColor});
}

void DebugDraw::AddCross(const Math::Vec3& InPosition, float InSize, const Math::Vec3& InColor) noexcept
{
    AddLine({InPosition.X - InSize, InPosition.Y, InPosition.Z}, {InPosition.X + InSize, InPosition.Y, InPosition.Z}, InColor);
    AddLine({InPosition.X, InPosition.Y - InSize, InPosition.Z}, {InPosition.X, InPosition.Y + InSize, InPosition.Z}, InColor);
    AddLine({InPosition.X, InPosition.Y, InPosition.Z - InSize}, {InPosition.X, InPosition.Y, InPosition.Z + InSize}, InColor);
}

void DebugDraw::AddAxes(const Math::Mat4& InTransform, float InLength) noexcept
{
    const Math::Vec3 Origin{InTransform.Data[12], InTransform.Data[13], InTransform.Data[14]};

    const Math::Vec3 AxisX{InTransform.Data[0], InTransform.Data[1], InTransform.Data[2]};
    const Math::Vec3 AxisY{InTransform.Data[4], InTransform.Data[5], InTransform.Data[6]};
    const Math::Vec3 AxisZ{InTransform.Data[8], InTransform.Data[9], InTransform.Data[10]};

    AddLine(Origin, Origin + (Math::Normalize(AxisX) * InLength), {0.90F, 0.25F, 0.25F});
    AddLine(Origin, Origin + (Math::Normalize(AxisY) * InLength), {0.25F, 0.90F, 0.25F});
    AddLine(Origin, Origin + (Math::Normalize(AxisZ) * InLength), {0.30F, 0.45F, 0.95F});
}

void DebugDraw::AddArrow(const Math::Vec3& InFrom, const Math::Vec3& InTo, const Math::Vec3& InColor, float InHeadSize) noexcept
{
    AddLine(InFrom, InTo, InColor);

    const Math::Vec3 Direction{Math::Normalize(InTo - InFrom)};
    Math::Vec3 Tangent{};
    Math::Vec3 Bitangent{};
    BuildBasis(Direction, Tangent, Bitangent);

    const Math::Vec3 Base{InTo - (Direction * InHeadSize)};
    AddLine(InTo, Base + (Tangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base - (Tangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base + (Bitangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base - (Bitangent * (InHeadSize * 0.5F)), InColor);
}

void DebugDraw::AddCircle(
    const Math::Vec3& InCenter,
    const Math::Vec3& InNormal,
    float InRadius,
    const Math::Vec3& InColor,
    int32_t InSegments) noexcept
{
    if (InSegments < 3)
    {
        return;
    }

    Math::Vec3 Tangent{};
    Math::Vec3 Bitangent{};
    BuildBasis(InNormal, Tangent, Bitangent);

    constexpr float TwoPi{6.2831853F};
    Math::Vec3 Previous{InCenter + (Tangent * InRadius)};

    for (int32_t Segment{1}; Segment <= InSegments; ++Segment)
    {
        const float Angle{TwoPi * static_cast<float>(Segment) / static_cast<float>(InSegments)};
        const Math::Vec3 Current{
            InCenter + (Tangent * (std::cos(Angle) * InRadius)) + (Bitangent * (std::sin(Angle) * InRadius))};
        AddLine(Previous, Current, InColor);
        Previous = Current;
    }
}

void DebugDraw::AddAabb(const Math::Vec3& InMin, const Math::Vec3& InMax, const Math::Vec3& InColor) noexcept
{
    const Math::Vec3 Corners[8]{
        {InMin.X, InMin.Y, InMin.Z},
        {InMax.X, InMin.Y, InMin.Z},
        {InMax.X, InMax.Y, InMin.Z},
        {InMin.X, InMax.Y, InMin.Z},
        {InMin.X, InMin.Y, InMax.Z},
        {InMax.X, InMin.Y, InMax.Z},
        {InMax.X, InMax.Y, InMax.Z},
        {InMin.X, InMax.Y, InMax.Z}};

    constexpr int32_t Edges[12][2]{
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    for (const auto& Edge : Edges)
    {
        AddLine(Corners[Edge[0]], Corners[Edge[1]], InColor);
    }
}

void DebugDraw::Submit(const Math::Mat4& InViewProjection) noexcept
{
    if (Vertices.empty() || (VertexArray == 0))
    {
        return;
    }

    const size_t RequiredBytes{Vertices.size() * sizeof(DebugVertex)};

    Gl::GlBindVertexArray(VertexArray);
    Gl::GlBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);

    // 缓冲增长时重新分配，否则原地覆盖以避免同步等待。
    if (RequiredBytes > BufferCapacity)
    {
        Gl::GlBufferData(GL_ARRAY_BUFFER, static_cast<Gl::Sizeiptr>(RequiredBytes), Vertices.data(), GL_DYNAMIC_DRAW);
        BufferCapacity = RequiredBytes;
    }
    else
    {
        Gl::GlBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<Gl::Sizeiptr>(RequiredBytes), Vertices.data());
    }

    if (bDepthTestEnabled)
    {
        Gl::GlEnable(GL_DEPTH_TEST);
    }
    else
    {
        Gl::GlDisable(GL_DEPTH_TEST);
    }

    Program.Use();
    Program.SetMatrix4("ViewProjection", InViewProjection);

    Gl::GlDrawArrays(GL_LINES, 0, static_cast<GLsizei>(Vertices.size()));

    Gl::GlBindVertexArray(0);
    Gl::GlEnable(GL_DEPTH_TEST);
}

size_t DebugDraw::GetVertexCount() const noexcept
{
    return Vertices.size();
}
}  // namespace Cbl::Demo::Debug
