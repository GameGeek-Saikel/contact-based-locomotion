// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Mesh.h
// @brief 顶点缓冲与可选索引缓冲的 RAII 封装。

#pragma once

#include <Render/Vertex.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
/// 立方体、地面、台阶等几何在 CPU 侧的中间表示。
struct MeshData
{
    std::vector<Vertex> Vertices;
    std::vector<uint32_t> Indices;

    /// 清空但保留容量，供逐帧复用。
    void Reset() noexcept;
};

/// GPU 侧的网格，拥有 VAO/VBO/EBO。
///
/// @note 不可拷贝；移动语义已删除以保持句柄唯一。
class Mesh
{
public:
    Mesh() = default;
    ~Mesh();

    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;
    Mesh(Mesh&&) = delete;
    Mesh& operator=(Mesh&&) = delete;

    /// 上传网格数据；成功返回 true。
    ///
    /// @param InData    CPU 侧网格数据。
    /// @param InPrimitiveMode GL 图元模式，例如 GL_TRIANGLES 或 GL_LINES。
    [[nodiscard]] bool Upload(const MeshData& InData, uint32_t InPrimitiveMode) noexcept;

    /// 绘制全部索引。
    void Draw() const noexcept;

    /// @return 是否已成功上传。
    [[nodiscard]] bool IsValid() const noexcept;

private:
    uint32_t VertexArray{0};
    uint32_t VertexBuffer{0};
    uint32_t IndexBuffer{0};
    uint32_t PrimitiveMode{0};
    int32_t IndexCount{0};
};
}  // namespace Cbl::Demo::Render
