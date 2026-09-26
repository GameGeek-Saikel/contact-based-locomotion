// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mesh.cpp
// @brief GPU 网格的实现。

#include <Render/Mesh.h>

#include <Gl/GlApi.h>

#include <cstdio>

namespace Cbl::Demo::Render
{
namespace
{
/// 顶点属性的位置索引，须与着色器中的 layout 限定符一致。
constexpr uint32_t AttributePosition{0};
constexpr uint32_t AttributeNormal{1};
constexpr uint32_t AttributeColor{2};
}  // namespace

void MeshData::Reset() noexcept
{
    Vertices.clear();
    Indices.clear();
}

Mesh::~Mesh()
{
    if (IndexBuffer != 0)
    {
        Gl::GlDeleteBuffers(1, &IndexBuffer);
    }

    if (VertexBuffer != 0)
    {
        Gl::GlDeleteBuffers(1, &VertexBuffer);
    }

    if (VertexArray != 0)
    {
        Gl::GlDeleteVertexArrays(1, &VertexArray);
    }
}

bool Mesh::Upload(const MeshData& InData, uint32_t InPrimitiveMode) noexcept
{
    if (InData.Vertices.empty() || InData.Indices.empty())
    {
        std::fprintf(stderr, "Mesh::Upload 收到空网格。\n");
        return false;
    }

    PrimitiveMode = InPrimitiveMode;
    IndexCount = static_cast<int32_t>(InData.Indices.size());

    Gl::GlGenVertexArrays(1, &VertexArray);
    Gl::GlBindVertexArray(VertexArray);

    Gl::GlGenBuffers(1, &VertexBuffer);
    Gl::GlBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);
    Gl::GlBufferData(
        GL_ARRAY_BUFFER,
        static_cast<Gl::Sizeiptr>(InData.Vertices.size() * sizeof(Vertex)),
        InData.Vertices.data(),
        GL_STATIC_DRAW);

    Gl::GlGenBuffers(1, &IndexBuffer);
    Gl::GlBindBuffer(GL_ELEMENT_ARRAY_BUFFER, IndexBuffer);
    Gl::GlBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<Gl::Sizeiptr>(InData.Indices.size() * sizeof(uint32_t)),
        InData.Indices.data(),
        GL_STATIC_DRAW);

    constexpr int32_t Stride{static_cast<int32_t>(sizeof(Vertex))};
    constexpr uint32_t NormalOffset{static_cast<uint32_t>(offsetof(Vertex, Normal))};
    constexpr uint32_t ColorOffset{static_cast<uint32_t>(offsetof(Vertex, Color))};

    Gl::GlEnableVertexAttribArray(AttributePosition);
    Gl::GlVertexAttribPointer(AttributePosition, 3, GL_FLOAT, GL_FALSE, Stride, nullptr);

    Gl::GlEnableVertexAttribArray(AttributeNormal);
    Gl::GlVertexAttribPointer(
        AttributeNormal, 3, GL_FLOAT, GL_FALSE, Stride, reinterpret_cast<const void*>(static_cast<uintptr_t>(NormalOffset)));

    Gl::GlEnableVertexAttribArray(AttributeColor);
    Gl::GlVertexAttribPointer(
        AttributeColor, 3, GL_FLOAT, GL_FALSE, Stride, reinterpret_cast<const void*>(static_cast<uintptr_t>(ColorOffset)));

    Gl::GlBindVertexArray(0);
    return true;
}

void Mesh::Draw() const noexcept
{
    if (VertexArray == 0)
    {
        return;
    }

    Gl::GlBindVertexArray(VertexArray);
    Gl::GlDrawElements(PrimitiveMode, IndexCount, GL_UNSIGNED_INT, nullptr);
    Gl::GlBindVertexArray(0);
}

bool Mesh::IsValid() const noexcept
{
    return VertexArray != 0;
}
}  // namespace Cbl::Demo::Render
