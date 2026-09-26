// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file SkinnedModel.cpp
// @brief 骨骼蒙皮网格的实现。

#include <Render/SkinnedModel.h>

#include <Gl/GlApi.h>
#include <Shaders/SkinnedShader.h>

#include <cstddef>
#include <cstdio>

namespace Cbl::Demo::Render
{
namespace
{
/// 方向光方向，与静态场景保持一致。
constexpr float LightX{0.42F};
constexpr float LightY{-0.78F};
constexpr float LightZ{0.46F};

/// 顶点属性在缓冲中的字节偏移。
constexpr int32_t VertexStride{static_cast<int32_t>(sizeof(Asset::SkinnedVertex))};
constexpr uint32_t NormalOffset{static_cast<uint32_t>(offsetof(Asset::SkinnedVertex, Normal))};
constexpr uint32_t ColorOffset{static_cast<uint32_t>(offsetof(Asset::SkinnedVertex, Color))};
constexpr uint32_t JointIndicesOffset{static_cast<uint32_t>(offsetof(Asset::SkinnedVertex, JointIndices))};
constexpr uint32_t JointWeightsOffset{static_cast<uint32_t>(offsetof(Asset::SkinnedVertex, JointWeights))};

/// 把字节偏移转成 GL 需要的指针形式。
[[nodiscard]] const void* ToOffsetPointer(uint32_t InOffset) noexcept
{
    return reinterpret_cast<const void*>(static_cast<uintptr_t>(InOffset));
}
}  // namespace

SkinnedModel::~SkinnedModel()
{
    if (IndexBuffer != 0)
    {
        Gl::GlDeleteBuffers(1, &IndexBuffer);
    }

    if (VertexBuffer != 0)
    {
        Gl::GlDeleteBuffers(1, &VertexBuffer);
    }

    if (VertexArray != 0)
    {
        Gl::GlDeleteVertexArrays(1, &VertexArray);
    }
}

bool SkinnedModel::Initialize(const Asset::GltfAsset& InAsset) noexcept
{
    if (InAsset.Vertices.empty() || InAsset.Indices.empty())
    {
        std::fprintf(stderr, "SkinnedModel: 资产没有可绘制的几何。\n");
        return false;
    }

    if (!Program.Build(Shaders::SkinnedVertexSource, Shaders::SkinnedFragmentSource))
    {
        return false;
    }

    IndexCount = static_cast<int32_t>(InAsset.Indices.size());

    Gl::GlGenVertexArrays(1, &VertexArray);
    Gl::GlBindVertexArray(VertexArray);

    Gl::GlGenBuffers(1, &VertexBuffer);
    Gl::GlBindBuffer(GL_ARRAY_BUFFER, VertexBuffer);
    Gl::GlBufferData(
        GL_ARRAY_BUFFER,
        static_cast<Gl::Sizeiptr>(InAsset.Vertices.size() * sizeof(Asset::SkinnedVertex)),
        InAsset.Vertices.data(),
        GL_STATIC_DRAW);

    Gl::GlGenBuffers(1, &IndexBuffer);
    Gl::GlBindBuffer(GL_ELEMENT_ARRAY_BUFFER, IndexBuffer);
    Gl::GlBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<Gl::Sizeiptr>(InAsset.Indices.size() * sizeof(uint32_t)),
        InAsset.Indices.data(),
        GL_STATIC_DRAW);

    Gl::GlEnableVertexAttribArray(AttributePosition);
    Gl::GlVertexAttribPointer(AttributePosition, 3, GL_FLOAT, GL_FALSE, VertexStride, nullptr);

    Gl::GlEnableVertexAttribArray(AttributeNormal);
    Gl::GlVertexAttribPointer(AttributeNormal, 3, GL_FLOAT, GL_FALSE, VertexStride, ToOffsetPointer(NormalOffset));

    Gl::GlEnableVertexAttribArray(AttributeColor);
    Gl::GlVertexAttribPointer(AttributeColor, 3, GL_FLOAT, GL_FALSE, VertexStride, ToOffsetPointer(ColorOffset));

    Gl::GlEnableVertexAttribArray(AttributeJointIndices);
    Gl::GlVertexAttribPointer(AttributeJointIndices, 4, GL_FLOAT, GL_FALSE, VertexStride, ToOffsetPointer(JointIndicesOffset));

    Gl::GlEnableVertexAttribArray(AttributeJointWeights);
    Gl::GlVertexAttribPointer(AttributeJointWeights, 4, GL_FLOAT, GL_FALSE, VertexStride, ToOffsetPointer(JointWeightsOffset));

    Gl::GlBindVertexArray(0);
    return true;
}

void SkinnedModel::SetJointMatrices(const std::vector<Math::Mat4>& InJointMatrices) noexcept
{
    if (!Program.IsValid() || InJointMatrices.empty())
    {
        return;
    }

    // glUniform* 要求目标程序处于 current 状态；本方法可能在 Render 之前被调用。
    Program.Use();

    const int32_t Count{
        (static_cast<int32_t>(InJointMatrices.size()) < Shaders::MaxSkinJoints)
            ? static_cast<int32_t>(InJointMatrices.size())
            : Shaders::MaxSkinJoints};

    Program.SetMatrix4Array("JointMatrices", Count, InJointMatrices[0].Data);
}

void SkinnedModel::Render(const Math::Mat4& InModel, const Math::Mat4& InViewProjection) noexcept
{
    if (VertexArray == 0)
    {
        return;
    }

    Program.Use();
    Program.SetMatrix4("ViewProjection", InViewProjection);
    Program.SetMatrix4("Model", InModel);
    Program.SetVector3("LightDirection", LightX, LightY, LightZ);

    Gl::GlBindVertexArray(VertexArray);
    Gl::GlDrawElements(GL_TRIANGLES, IndexCount, GL_UNSIGNED_INT, nullptr);
    Gl::GlBindVertexArray(0);
}

bool SkinnedModel::IsReady() const noexcept
{
    return Program.IsValid() && (VertexArray != 0);
}
}  // namespace Cbl::Demo::Render
