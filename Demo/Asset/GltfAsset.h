// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfAsset.h
 * @brief 从 glTF 2.0 加载后的 CPU 侧资产表示。
 */

#pragma once

#include <Demo/Asset/SkinnedVertex.h>

#include <Demo/Kit/Math/Types.h>

#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::Asset
{
    struct NodeTrs
    {
        Math::Vec3 Translation{0.0F, 0.0F, 0.0F};
        Math::Quat Rotation{};
        Math::Vec3 Scale{1.0F, 1.0F, 1.0F};
    };

    enum class AnimationPath : uint8_t
    {
        Translation = 0,
        Rotation = 1,
        Scale = 2,
    };

    struct AnimationChannel
    {
        int32_t TargetNode{-1};
        AnimationPath Path{AnimationPath::Translation};

        // 关键帧时间，单位秒，单调递增。
        std::vector<float> Times;

        // 关键帧取值，按分量交错存放。
        std::vector<float> Values;

        // 每个关键帧的分量数：平移与缩放为 3，旋转为 4。
        int32_t ComponentCount{0};
    };

    struct AnimationClip
    {
        std::string Name;
        float Duration{0.0F};
        std::vector<AnimationChannel> Channels;
    };

    struct Skeleton
    {
        std::vector<int32_t> JointNodes;

        // 与 JointNodes 一一对应。
        std::vector<Math::Mat4> InverseBindMatrices;
    };

    struct GltfAsset
    {
        // 蒙皮网格顶点，已把材质基色烘焙进顶点色。
        std::vector<SkinnedVertex> Vertices;

        std::vector<uint32_t> Indices;

        std::vector<Math::Mat4> NodeLocalTransforms;

        // 动画求值在此之上覆盖。
        std::vector<NodeTrs> NodeTransforms;

        // 每个节点的父节点索引，根节点为 -1。
        std::vector<int32_t> NodeParents;

        // 每个节点的名字，可能为空串。
        std::vector<std::string> NodeNames;

        // 挂载蒙皮网格的节点索引，用于剔除网格自身的世界变换。
        int32_t MeshNodeIndex{-1};

        Skeleton Skin;

        std::vector<AnimationClip> Animations;

        Math::Vec3 BoundsMin{};
        Math::Vec3 BoundsMax{};

        /** @return 匹配的动画索引；找不到返回 -1。 */
        [[nodiscard]] int32_t FindAnimation(const char* InName) const noexcept;

        /** @return 匹配的节点索引；找不到返回 -1。 */
        [[nodiscard]] int32_t FindNode(const char* InName) const noexcept;
    };
}  // namespace Cbl::Demo::Asset
