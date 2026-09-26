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
/// 把字节偏移转成 GL 需要的指针形式。
[[nodiscard]] const void* ToOffsetPointer(uint32_t InOffset) noexcept
{
    return reinterpret_cast<const void*>(static_cast<uintptr_t>(InOffset));
}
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

bool Mesh::Upload(const MeshUploadDesc& InDesc) noexcept
{
    if ((InDesc.Vertices == nullptr) || (InDesc.VertexBytes == 0U) || (InDesc.IndexCount == 0U) ||
        (InDesc.Layout.Attributes == nullptr))
    {
        std::fprintf(stderr, "Mesh::Upload 收到无效描述。\n");
        return false;
    }

    PrimitiveMode = InDesc.PrimitiveMode;
    IndexCount = static_cast<int32_t>(InDesc.IndexCount);

    Gl::GlGenVertexArrays(1, &VertexArray);
    Gl::GlBindVertexArray(VertexArray);

    Gl::GlGenBuffers(1, &VertexBuffer);
    Gl::GlBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);
    Gl::GlBufferData(GL_ARRAY_BUFFER, static_cast<Gl::Sizeiptr>(InDesc.VertexBytes), InDesc.Vertices, GL_STATIC_DRAW);

    // 属性设置只写一次，静态与蒙皮顶点共用这条路径。
    for (size_t Index{0}; Index < InDesc.Layout.AttributeCount; ++Index)
    {
        const VertexAttribute& Attribute{InDesc.Layout.Attributes[Index]};
        Gl::GlEnableVertexAttribArray(Attribute.Index);
        Gl::GlVertexAttribPointer(
            Attribute.Index,
            Attribute.ComponentCount,
            GL_FLOAT,
            GL_FALSE,
            InDesc.Layout.Stride,
            ToOffsetPointer(Attribute.ByteOffset));
    }

    if (InDesc.Indices != nullptr)
    {
        Gl::GlGenBuffers(1, &IndexBuffer);
        Gl::GlBindBuffer(GL_ELEMENT_ARRAY_BUFFER, IndexBuffer);
        Gl::GlBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            static_cast<Gl::Sizeiptr>(InDesc.IndexCount * sizeof(uint32_t)),
            InDesc.Indices,
            GL_STATIC_DRAW);
    }

    Gl::GlBindVertexArray(0);
    return true;
}

bool Mesh::Upload(const MeshData& InData, uint32_t InPrimitiveMode) noexcept
{
    if (InData.Vertices.empty() || InData.Indices.empty())
    {
        std::fprintf(stderr, "Mesh::Upload 收到空网格。\n");
        return false;
    }

    MeshUploadDesc Desc{};
    Desc.Vertices = InData.Vertices.data();
    Desc.VertexBytes = InData.Vertices.size() * sizeof(Vertex);
    Desc.Indices = InData.Indices.data();
    Desc.IndexCount = InData.Indices.size();
    Desc.Layout = GetStaticVertexLayout();
    Desc.PrimitiveMode = InPrimitiveMode;

    return Upload(Desc);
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

int32_t Mesh::GetIndexCount() const noexcept
{
    return IndexCount;
}
}  // namespace Cbl::Demo::Render
