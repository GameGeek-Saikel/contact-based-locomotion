// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SkinnedModel.h
 * @brief 骨骼蒙皮网格的 GPU 资源与绘制。
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>

#include <Demo/Kit/Math/Types.h>
#include <Demo/Kit/Render/Mesh.h>
#include <Demo/Kit/Render/Shader.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
    /**
     * 拥有蒙皮网格缓冲与蒙皮着色器的绘制对象。
     *
     * 缓冲与属性设置复用 Mesh，本类只负责蒙皮着色器与关节矩阵上传。
     */
    class SkinnedModel
    {
    public:
        SkinnedModel() = default;
        ~SkinnedModel() = default;

        SkinnedModel(const SkinnedModel&) = delete;
        SkinnedModel& operator=(const SkinnedModel&) = delete;
        SkinnedModel(SkinnedModel&&) = delete;
        SkinnedModel& operator=(SkinnedModel&&) = delete;

        /** 编译蒙皮着色器并上传顶点与索引。 */
        [[nodiscard]] bool Initialize(const Asset::GltfAsset& InAsset) noexcept;

        /** 上传当前帧的关节矩阵；超出上限的关节被忽略。 */
        void SetJointMatrices(const std::vector<Math::Mat4>& InJointMatrices) noexcept;

        /** 用角色在世界空间的变换与观察投影矩阵绘制。 */
        void Render(const Math::Mat4& InModel, const Math::Mat4& InViewProjection) noexcept;

        [[nodiscard]] bool IsReady() const noexcept;

    private:
        Shader Program;
        Mesh SkinMesh;
    };
}  // namespace Cbl::Demo::Render
