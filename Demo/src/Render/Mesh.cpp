// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Mesh.cpp
 * @brief GPU 网格的实现。
 */

#include <Render/Mesh.h>

#include <glad/glad.h>

#include <cstdio>

namespace
{
    using VertexAttribute = Cbl::Demo::Render::VertexAttribute;
    using VertexLayout = Cbl::Demo::Render::VertexLayout;

    /** 把字节偏移转成 GL 需要的指针形式。 */
    [[nodiscard]] const void* ToOffsetPointer(uint32_t InOffset) noexcept
    {
        return reinterpret_cast<const void*>(static_cast<uintptr_t>(InOffset));
    }

    /** 按布局启用并配置顶点属性数组。 */
    void ConfigureVertexAttributes(const VertexLayout& InLayout) noexcept
    {
        for (size_t Index{0}; Index < InLayout.AttributeCount; ++Index)
        {
            const VertexAttribute& Attribute{InLayout.Attributes[Index]};
            glEnableVertexAttribArray(Attribute.Index);
            glVertexAttribPointer(Attribute.Index,
                                  Attribute.ComponentCount,
                                  GL_FLOAT,
                                  GL_FALSE,
                                  InLayout.Stride,
                                  ToOffsetPointer(Attribute.ByteOffset));
        }
    }
}  // namespace

namespace Cbl::Demo::Render
{

    void MeshData::Reset() noexcept
    {
        Vertices.clear();
        Indices.clear();
    }

    Mesh::~Mesh()
    {
        if (IndexBuffer != 0)
        {
            glDeleteBuffers(1, &IndexBuffer);
        }

        if (VertexBuffer != 0)
        {
            glDeleteBuffers(1, &VertexBuffer);
        }

        if (VertexArray != 0)
        {
            glDeleteVertexArrays(1, &VertexArray);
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

        glGenVertexArrays(1, &VertexArray);
        glBindVertexArray(VertexArray);

        glGenBuffers(1, &VertexBuffer);
        glBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(InDesc.VertexBytes), InDesc.Vertices, GL_STATIC_DRAW);

        // 属性设置只写一次，静态与蒙皮顶点共用这条路径。
        ConfigureVertexAttributes(InDesc.Layout);

        if (InDesc.Indices != nullptr)
        {
            glGenBuffers(1, &IndexBuffer);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, IndexBuffer);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(InDesc.IndexCount * sizeof(uint32_t)),
                         InDesc.Indices,
                         GL_STATIC_DRAW);
        }

        glBindVertexArray(0);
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

        glBindVertexArray(VertexArray);
        glDrawElements(PrimitiveMode, IndexCount, GL_UNSIGNED_INT, nullptr);
        glBindVertexArray(0);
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
