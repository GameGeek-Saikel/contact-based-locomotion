// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file SkinnedModel.h
// @brief 骨骼蒙皮网格的 GPU 资源与绘制。

#pragma once

#include <Asset/GltfAsset.h>

#include <Math/Mat4.h>
#include <Render/Shader.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
/// 拥有蒙皮网格缓冲与蒙皮着色器的绘制对象。
class SkinnedModel
{
public:
    SkinnedModel() = default;
    ~SkinnedModel();

    SkinnedModel(const SkinnedModel&) = delete;
    SkinnedModel& operator=(const SkinnedModel&) = delete;
    SkinnedModel(SkinnedModel&&) = delete;
    SkinnedModel& operator=(SkinnedModel&&) = delete;

    /// 编译蒙皮着色器并上传顶点与索引。
    [[nodiscard]] bool Initialize(const Asset::GltfAsset& InAsset) noexcept;

    /// 上传当前帧的关节矩阵。
    void SetJointMatrices(const std::vector<Math::Mat4>& InJointMatrices) noexcept;

    /// 绘制。
    ///
    /// @param InModel            角色在世界空间的变换。
    /// @param InViewProjection   观察投影矩阵。
    void Render(const Math::Mat4& InModel, const Math::Mat4& InViewProjection) noexcept;

    /// @return 资源是否就绪。
    [[nodiscard]] bool IsReady() const noexcept;

private:
    /// 顶点属性位置索引，须与着色器中的 layout 限定符一致。
    static constexpr uint32_t AttributePosition{0};
    static constexpr uint32_t AttributeNormal{1};
    static constexpr uint32_t AttributeColor{2};
    static constexpr uint32_t AttributeJointIndices{3};
    static constexpr uint32_t AttributeJointWeights{4};

    Shader Program;
    uint32_t VertexArray{0};
    uint32_t VertexBuffer{0};
    uint32_t IndexBuffer{0};
    int32_t IndexCount{0};
};
}  // namespace Cbl::Demo::Render
