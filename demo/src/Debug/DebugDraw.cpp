// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file DebugDraw.cpp
// @brief 即时模式调试线绘制器的实现。

#include <Debug/DebugDraw.h>

#include <Gl/GlApi.h>
#include <Shaders/DebugShader.h>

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
    const Math::Vec3 Normal{Math::SafeNormalize(InNormal)};
    const Math::Vec3 Reference{(std::fabs(Normal.y) < 0.9F) ? Math::Vec3{0.0F, 1.0F, 0.0F} : Math::Vec3{1.0F, 0.0F, 0.0F}};

    OutTangent = Math::SafeNormalize(glm::cross(Reference, Normal));
    OutBitangent = glm::cross(Normal, OutTangent);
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
    AddLine({InPosition.x - InSize, InPosition.y, InPosition.z}, {InPosition.x + InSize, InPosition.y, InPosition.z}, InColor);
    AddLine({InPosition.x, InPosition.y - InSize, InPosition.z}, {InPosition.x, InPosition.y + InSize, InPosition.z}, InColor);
    AddLine({InPosition.x, InPosition.y, InPosition.z - InSize}, {InPosition.x, InPosition.y, InPosition.z + InSize}, InColor);
}

void DebugDraw::AddAxes(const Math::Mat4& InTransform, float InLength) noexcept
{
    // glm 为列主序：第 3 列是平移，第 0/1/2 列是三个基向量。
    const Math::Vec3 Origin{InTransform[3]};

    const Math::Vec3 AxisX{InTransform[0]};
    const Math::Vec3 AxisY{InTransform[1]};
    const Math::Vec3 AxisZ{InTransform[2]};

    AddLine(Origin, Origin + (Math::SafeNormalize(AxisX) * InLength), {0.90F, 0.25F, 0.25F});
    AddLine(Origin, Origin + (Math::SafeNormalize(AxisY) * InLength), {0.25F, 0.90F, 0.25F});
    AddLine(Origin, Origin + (Math::SafeNormalize(AxisZ) * InLength), {0.30F, 0.45F, 0.95F});
}

void DebugDraw::AddArrow(const Math::Vec3& InFrom, const Math::Vec3& InTo, const Math::Vec3& InColor, float InHeadSize) noexcept
{
    AddLine(InFrom, InTo, InColor);

    const Math::Vec3 Direction{Math::SafeNormalize(InTo - InFrom)};
    Math::Vec3 Tangent{};
    Math::Vec3 Bitangent{};
    BuildBasis(Direction, Tangent, Bitangent);

    const Math::Vec3 Base{InTo - (Direction * InHeadSize)};
    AddLine(InTo, Base + (Tangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base - (Tangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base + (Bitangent * (InHeadSize * 0.5F)), InColor);
    AddLine(InTo, Base - (Bitangent * (InHeadSize * 0.5F)), InColor);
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
