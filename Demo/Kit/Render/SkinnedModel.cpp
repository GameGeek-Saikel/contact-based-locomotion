// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SkinnedModel.cpp
 * @brief 骨骼蒙皮网格的实现。
 */

#include <Demo/Kit/Render/SkinnedModel.h>

#include <glad/glad.h>
#include <Demo/Kit/Shaders/SkinnedShader.h>

#include <cstdio>

namespace
{
    // 方向光方向，与静态场景保持一致。
    constexpr float LightX{0.42F};
    constexpr float LightY{-0.78F};
    constexpr float LightZ{0.46F};
}  // namespace

namespace Cbl::Demo::Render
{

    bool SkinnedModel::Initialize(const Asset::GltfAsset& InAsset) noexcept
    {
        if (InAsset.Vertices.empty() || InAsset.Indices.empty())
        {
            std::fprintf(stderr, "SkinnedModel: asset has no drawable geometry.\n");
            return false;
        }

        if (!Program.Build(Shaders::SkinnedVertexSource, Shaders::SkinnedFragmentSource))
        {
            return false;
        }

        MeshUploadDesc Desc{};
        Desc.Vertices = InAsset.Vertices.data();
        Desc.VertexBytes = InAsset.Vertices.size() * sizeof(Asset::SkinnedVertex);
        Desc.Indices = InAsset.Indices.data();
        Desc.IndexCount = InAsset.Indices.size();
        Desc.Layout = Asset::GetSkinnedVertexLayout();
        Desc.PrimitiveMode = GL_TRIANGLES;

        return SkinMesh.Upload(Desc);
    }

    void SkinnedModel::SetJointMatrices(const std::vector<Math::Mat4>& InJointMatrices) noexcept
    {
        if (!Program.IsValid() || InJointMatrices.empty())
        {
            return;
        }

        // glUniform* 要求目标程序处于 current 状态；本方法可能在 Render 之前被调用。
        Program.Use();

        const int32_t Count{(static_cast<int32_t>(InJointMatrices.size()) < Shaders::MaxSkinJoints)
                                ? static_cast<int32_t>(InJointMatrices.size())
                                : Shaders::MaxSkinJoints};

        Program.SetMatrix4Array("JointMatrices", Count, glm::value_ptr(InJointMatrices[0]));
    }

    void SkinnedModel::Render(const Math::Mat4& InModel, const Math::Mat4& InViewProjection) noexcept
    {
        if (!SkinMesh.IsValid())
        {
            return;
        }

        Program.Use();
        Program.SetMatrix4("ViewProjection", InViewProjection);
        Program.SetMatrix4("Model", InModel);
        Program.SetVector3("LightDirection", LightX, LightY, LightZ);

        SkinMesh.Draw();
    }

    bool SkinnedModel::IsReady() const noexcept
    {
        return Program.IsValid() && SkinMesh.IsValid();
    }
}  // namespace Cbl::Demo::Render
