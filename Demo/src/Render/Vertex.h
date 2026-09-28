// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Vertex.h
 * @brief 静态场景顶点格式。
 */

#pragma once

#include <Math/Types.h>
#include <Render/VertexLayout.h>

#include <cstddef>
#include <type_traits>

namespace Cbl::Demo::Render
{
    /**
     * 静态几何顶点：位置、法线、颜色。
     *
     * 该格式按数据导向要求保持紧凑，供按存储顺序连续遍历与整体上传。
     */
    struct Vertex
    {
        Math::Vec3 Position{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        Math::Vec3 Color{1.0F, 1.0F, 1.0F};
    };

    static_assert(std::is_trivially_copyable_v<Vertex>, "顶点必须可平凡复制以支持批量上传");
    static_assert(sizeof(Vertex) == 36U, "顶点必须紧凑，避免隐式填充");

    // 属性位置索引，须与着色器中的 layout 限定符一致。
    inline constexpr uint32_t StaticAttributePosition{0};
    inline constexpr uint32_t StaticAttributeNormal{1};
    inline constexpr uint32_t StaticAttributeColor{2};

    /** @return 静态顶点的属性布局。 */
    [[nodiscard]] inline VertexLayout GetStaticVertexLayout() noexcept
    {
        static constexpr VertexAttribute Attributes[]{
            {StaticAttributePosition, 3, static_cast<uint32_t>(offsetof(Vertex, Position))},
            {StaticAttributeNormal, 3, static_cast<uint32_t>(offsetof(Vertex, Normal))},
            {StaticAttributeColor, 3, static_cast<uint32_t>(offsetof(Vertex, Color))},
        };

        return VertexLayout{static_cast<int32_t>(sizeof(Vertex)), Attributes, 3U};
    }
}  // namespace Cbl::Demo::Render
