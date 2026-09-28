// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SkinnedVertex.h
 * @brief 骨骼蒙皮顶点格式。
 */

#pragma once

#include <Math/Types.h>
#include <Render/VertexLayout.h>

#include <cstddef>
#include <type_traits>

namespace Cbl::Demo::Asset
{
    /**
     * 蒙皮顶点：位置、法线、颜色，加最多 4 个关节索引与权重。
     *
     * 关节索引以 float 存储，便于用统一的浮点顶点属性上传；
     * 本资产只有 65 个关节，远在 float 精确表示范围内。
     */
    struct SkinnedVertex
    {
        Math::Vec3 Position{};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        Math::Vec3 Color{1.0F, 1.0F, 1.0F};

        // 影响该顶点的关节索引，见 GltfAsset::Skin。
        float JointIndices[4]{0.0F, 0.0F, 0.0F, 0.0F};

        // 对应关节的权重，四者之和为 1。
        float JointWeights[4]{1.0F, 0.0F, 0.0F, 0.0F};
    };

    static_assert(std::is_trivially_copyable_v<SkinnedVertex>, "蒙皮顶点必须可平凡复制以支持批量上传");
    static_assert(sizeof(SkinnedVertex) == 68U, "蒙皮顶点必须紧凑，避免隐式填充");

    // 属性位置索引，须与蒙皮着色器中的 layout 限定符一致。
    inline constexpr uint32_t SkinnedAttributePosition{0};
    inline constexpr uint32_t SkinnedAttributeNormal{1};
    inline constexpr uint32_t SkinnedAttributeColor{2};
    inline constexpr uint32_t SkinnedAttributeJointIndices{3};
    inline constexpr uint32_t SkinnedAttributeJointWeights{4};

    /** @return 蒙皮顶点的属性布局。 */
    [[nodiscard]] inline Render::VertexLayout GetSkinnedVertexLayout() noexcept
    {
        using Render::VertexAttribute;
        using Render::VertexLayout;

        static constexpr VertexAttribute Attributes[]{
            {SkinnedAttributePosition, 3, static_cast<uint32_t>(offsetof(SkinnedVertex, Position))},
            {SkinnedAttributeNormal, 3, static_cast<uint32_t>(offsetof(SkinnedVertex, Normal))},
            {SkinnedAttributeColor, 3, static_cast<uint32_t>(offsetof(SkinnedVertex, Color))},
            {SkinnedAttributeJointIndices, 4, static_cast<uint32_t>(offsetof(SkinnedVertex, JointIndices))},
            {SkinnedAttributeJointWeights, 4, static_cast<uint32_t>(offsetof(SkinnedVertex, JointWeights))},
        };

        return VertexLayout{static_cast<int32_t>(sizeof(SkinnedVertex)), Attributes, 5U};
    }
}  // namespace Cbl::Demo::Asset
