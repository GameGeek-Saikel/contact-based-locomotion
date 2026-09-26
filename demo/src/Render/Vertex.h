// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Vertex.h
// @brief 静态场景顶点格式。

#pragma once

#include <Math/Vec3.h>

#include <cstddef>
#include <type_traits>

namespace Cbl::Demo::Render
{
/// 静态几何顶点：位置、法线、颜色。
///
/// 该格式按数据导向要求保持紧凑，供按存储顺序连续遍历与整体上传。
struct Vertex
{
    Math::Vec3 Position{};
    Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
    Math::Vec3 Color{1.0F, 1.0F, 1.0F};
};

static_assert(std::is_trivially_copyable_v<Vertex>, "顶点必须可平凡复制以支持批量上传");
static_assert(sizeof(Vertex) == 36U, "顶点必须紧凑，避免隐式填充");
}  // namespace Cbl::Demo::Render
