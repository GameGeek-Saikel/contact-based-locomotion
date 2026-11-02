// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Mesh.h
 * @brief 顶点缓冲与可选索引缓冲的 RAII 封装。
 */

#pragma once

#include <Demo/Kit/Render/Vertex.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
    /** 程序化几何在 CPU 侧的中间表示。 */
    struct MeshData
    {
        std::vector<Vertex> Vertices;
        std::vector<uint32_t> Indices;

        /** 清空但保留容量，供逐帧复用。 */
        void Reset() noexcept;
    };

    /** 一次网格上传的全部参数。 */
    struct MeshUploadDesc
    {
        const void* Vertices{nullptr};

        size_t VertexBytes{0};

        // 索引数据起始地址；为空时 Upload 直接拒绝：Draw 恒用 glDrawElements，没有索引缓冲会画错。
        const uint32_t* Indices{nullptr};

        size_t IndexCount{0};

        VertexLayout Layout{};

        uint32_t PrimitiveMode{0};
    };

    /**
     * GPU 侧的网格，拥有 VAO/VBO/EBO。
     *
     * @note 不可拷贝、不可移动，以保证 GL 对象句柄唯一。
     */
    class Mesh
    {
    public:
        Mesh() = default;
        ~Mesh();

        Mesh(const Mesh&) = delete;
        Mesh& operator=(const Mesh&) = delete;
        Mesh(Mesh&&) = delete;
        Mesh& operator=(Mesh&&) = delete;

        /**
         * 每次调用都会新建 GL 对象并覆盖成员句柄；重复上传会泄漏上一次的 VAO/VBO/EBO。
         */
        [[nodiscard]] bool Upload(const MeshUploadDesc& InDesc) noexcept;

        /** 使用静态顶点布局上传程序化几何。 */
        [[nodiscard]] bool Upload(const MeshData& InData, uint32_t InPrimitiveMode) noexcept;

        void Draw() const noexcept;

        [[nodiscard]] bool IsValid() const noexcept;

        [[nodiscard]] int32_t GetIndexCount() const noexcept;

    private:
        uint32_t VertexArray{0};
        uint32_t VertexBuffer{0};
        uint32_t IndexBuffer{0};
        uint32_t PrimitiveMode{0};
        int32_t IndexCount{0};
    };
}  // namespace Cbl::Demo::Render
