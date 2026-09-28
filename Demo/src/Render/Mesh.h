// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Mesh.h
 * @brief 顶点缓冲与可选索引缓冲的 RAII 封装。
 */

#pragma once

#include <Render/Vertex.h>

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

    /**
     * 一次网格上传所需的全部参数。
     *
     * 归组为结构体以满足手册 2.5「参数尽量少于 4 个」的设计约束，
     * 并让不同顶点格式共用同一套 VAO/VBO 设置逻辑。
     */
    struct MeshUploadDesc
    {
        // 顶点数据起始地址。
        const void* Vertices{nullptr};

        // 顶点数据总字节数。
        size_t VertexBytes{0};

        // 索引数据起始地址；为空时按顺序绘制。
        const uint32_t* Indices{nullptr};

        // 索引个数。
        size_t IndexCount{0};

        // 顶点属性布局。
        VertexLayout Layout{};

        // GL 图元模式，例如 GL_TRIANGLES 或 GL_LINES。
        uint32_t PrimitiveMode{0};
    };

    /**
     * GPU 侧的网格，拥有 VAO/VBO/EBO。
     *
     * @note 不可拷贝；移动语义已删除，以保持 VAO / VBO / EBO 的资源标识唯一。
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

        /** 按给定描述上传网格；成功返回 true。 */
        [[nodiscard]] bool Upload(const MeshUploadDesc& InDesc) noexcept;

        /** 上传程序化几何的便捷重载。 */
        [[nodiscard]] bool Upload(const MeshData& InData, uint32_t InPrimitiveMode) noexcept;

        /** 绘制全部索引。 */
        void Draw() const noexcept;

        /** @return 是否已成功上传。 */
        [[nodiscard]] bool IsValid() const noexcept;

        /** @return 索引个数。 */
        [[nodiscard]] int32_t GetIndexCount() const noexcept;

    private:
        uint32_t VertexArray{0};
        uint32_t VertexBuffer{0};
        uint32_t IndexBuffer{0};
        uint32_t PrimitiveMode{0};
        int32_t IndexCount{0};
    };
}  // namespace Cbl::Demo::Render
