// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootProbeFit.cpp
 * @brief 足部子碰撞盒拟合实现。
 */

#include <Demo/Animation/FootProbeFit.h>

#include <algorithm>

namespace Cbl::Demo::Animation
{
    FootProbeFit FitFootProbeBox(const Asset::GltfAsset& InAsset, std::int32_t InBoneNode) noexcept
    {
        FootProbeFit fit{};
        fit.BoneNode = InBoneNode;
        if (InBoneNode < 0)
        {
            return fit;
        }

        const auto found = std::find(InAsset.Skin.JointNodes.begin(), InAsset.Skin.JointNodes.end(), InBoneNode);
        if ((found == InAsset.Skin.JointNodes.end()) ||
            (static_cast<std::size_t>(std::distance(InAsset.Skin.JointNodes.begin(), found)) >=
             InAsset.Skin.InverseBindMatrices.size()))
        {
            return fit;
        }
        const std::size_t joint{static_cast<std::size_t>(std::distance(InAsset.Skin.JointNodes.begin(), found))};
        const Math::Mat4 toLocal{InAsset.Skin.InverseBindMatrices[joint]};

        Math::Vec3 lower{1.0e9F, 1.0e9F, 1.0e9F};
        Math::Vec3 upper{-1.0e9F, -1.0e9F, -1.0e9F};
        bool any{false};
        for (const Asset::SkinnedVertex& vertex : InAsset.Vertices)
        {
            float weight{0.0F};
            for (int32_t channel = 0; channel < 4; ++channel)
            {
                if (static_cast<std::int32_t>(vertex.JointIndices[channel]) == static_cast<std::int32_t>(joint))
                {
                    weight = vertex.JointWeights[channel];
                }
            }
            if (weight < 0.5F)
            {
                continue;
            }
            lower = glm::min(lower, vertex.Position);
            upper = glm::max(upper, vertex.Position);
            any = true;
        }
        if (!any)
        {
            return fit;
        }

        fit.HalfExtents = (upper - lower) * 0.5F;
        fit.ModelCenter = (lower + upper) * 0.5F;
        const Math::Vec4 local{toLocal * Math::Vec4{fit.ModelCenter, 1.0F}};
        fit.LocalCenter = Math::Vec3{local.x, local.y, local.z};

        // 盒局部轴 → 骨骼局部空间的姿态 = 逆绑定矩阵的旋转部分；列归一化吸收蒙皮里的微小缩放。
        glm::mat3 rotation{toLocal};
        rotation[0] = Math::SafeNormalize(rotation[0], Math::Vec3{1.0F, 0.0F, 0.0F});
        rotation[1] = Math::SafeNormalize(rotation[1], Math::Vec3{0.0F, 1.0F, 0.0F});
        rotation[2] = Math::SafeNormalize(rotation[2], Math::Vec3{0.0F, 0.0F, 1.0F});
        fit.LocalRotation = Math::SafeNormalize(glm::quat_cast(rotation));

        fit.Valid = (fit.HalfExtents.x > 0.0F) && (fit.HalfExtents.y > 0.0F) && (fit.HalfExtents.z > 0.0F);
        return fit;
    }
}  // namespace Cbl::Demo::Animation
