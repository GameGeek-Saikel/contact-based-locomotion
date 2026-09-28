// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SkinnedModel.h
 * @brief 骨骼蒙皮网格的 GPU 资源与绘制。
 */

#pragma once

#include <Asset/GltfAsset.h>

#include <Math/Types.h>
#include <Render/Mesh.h>
#include <Render/Shader.h>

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

        /** 上传当前帧的关节矩阵。 */
        void SetJointMatrices(const std::vector<Math::Mat4>& InJointMatrices) noexcept;

        /**
         * 绘制。
         *
         * @param InModel          角色在世界空间的变换。
         * @param InViewProjection 观察投影矩阵。
         */
        void Render(const Math::Mat4& InModel, const Math::Mat4& InViewProjection) noexcept;

        /** @return 资源是否就绪。 */
        [[nodiscard]] bool IsReady() const noexcept;

    private:
        Shader Program;
        Mesh SkinMesh;
    };
}  // namespace Cbl::Demo::Render
