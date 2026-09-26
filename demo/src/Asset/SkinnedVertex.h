// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file SkinnedVertex.h
// @brief 骨骼蒙皮顶点格式。

#pragma once

#include <Math/Vec3.h>

#include <cstddef>
#include <type_traits>

namespace Cbl::Demo::Asset
{
/// 蒙皮顶点：位置、法线、颜色，加最多 4 个关节索引与权重。
///
/// 关节索引以 float 存储，便于用统一的浮点顶点属性上传；
/// 本资产只有 65 个关节，远在 float 精确表示范围内。
struct SkinnedVertex
{
    Math::Vec3 Position{};
    Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
    Math::Vec3 Color{1.0F, 1.0F, 1.0F};

    /// 影响该顶点的关节索引，见 GltfAsset::Skin。
    float JointIndices[4]{0.0F, 0.0F, 0.0F, 0.0F};

    /// 对应关节的权重，四者之和为 1。
    float JointWeights[4]{1.0F, 0.0F, 0.0F, 0.0F};
};

static_assert(std::is_trivially_copyable_v<SkinnedVertex>, "蒙皮顶点必须可平凡复制以支持批量上传");
static_assert(sizeof(SkinnedVertex) == 68U, "蒙皮顶点必须紧凑，避免隐式填充");
}  // namespace Cbl::Demo::Asset
