// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Mesh.cpp
 * @brief GPU 网格的实现。
 */

#include <Demo/Kit/Render/Mesh.h>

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
        if ((InDesc.Vertices == nullptr) || (InDesc.VertexBytes == 0U) || (InDesc.Indices == nullptr) ||
            (InDesc.IndexCount == 0U) || (InDesc.Layout.Attributes == nullptr))
        {
            std::fprintf(stderr, "Mesh::Upload received an invalid descriptor.\n");
            return false;
        }

        // Upload replaces the live buffers. Release the previous set first; the old code
        // created new GL objects over the handles and leaked one VAO/VBO/EBO per scene rebuild.
        if (IndexBuffer != 0)
        {
            glDeleteBuffers(1, &IndexBuffer);
            IndexBuffer = 0;
        }
        if (VertexBuffer != 0)
        {
            glDeleteBuffers(1, &VertexBuffer);
            VertexBuffer = 0;
        }
        if (VertexArray != 0)
        {
            glDeleteVertexArrays(1, &VertexArray);
            VertexArray = 0;
        }

        PrimitiveMode = InDesc.PrimitiveMode;
        IndexCount = static_cast<int32_t>(InDesc.IndexCount);

        glGenVertexArrays(1, &VertexArray);
        glBindVertexArray(VertexArray);

        glGenBuffers(1, &VertexBuffer);
        glBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(InDesc.VertexBytes), InDesc.Vertices, GL_STATIC_DRAW);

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
            std::fprintf(stderr, "Mesh::Upload received an empty mesh.\n");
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
