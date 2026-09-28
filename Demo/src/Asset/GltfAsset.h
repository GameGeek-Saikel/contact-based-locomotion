// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfAsset.h
 * @brief 从 glTF 2.0 加载后的 CPU 侧资产表示。
 */

#pragma once

#include <Asset/SkinnedVertex.h>

#include <Math/Types.h>

#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::Asset
{
    /** 一个节点的绑定姿势 TRS 分量。 */
    struct NodeTrs
    {
        Math::Vec3 Translation{0.0F, 0.0F, 0.0F};
        Math::Quat Rotation{};
        Math::Vec3 Scale{1.0F, 1.0F, 1.0F};
    };

    /** 动画通道作用的变换分量。 */
    enum class EAnimationPath : uint8_t
    {
        Translation = 0,
        Rotation = 1,
        Scale = 2,
    };

    /** 单个节点上单条分量的关键帧序列。 */
    struct AnimationChannel
    {
        int32_t TargetNode{-1};
        EAnimationPath Path{EAnimationPath::Translation};

        // 关键帧时间，单位秒，单调递增。
        std::vector<float> Times;

        // 关键帧取值，按分量交错存放。
        std::vector<float> Values;

        // 每个关键帧的分量数：平移与缩放为 3，旋转为 4。
        int32_t ComponentCount{0};
    };

    /** 一段动画。 */
    struct AnimationClip
    {
        std::string Name;
        float Duration{0.0F};
        std::vector<AnimationChannel> Channels;
    };

    /** 蒙皮骨架。 */
    struct Skeleton
    {
        // 关节对应的节点索引。
        std::vector<int32_t> JointNodes;

        // 绑定姿势下的逆矩阵，与 JointNodes 一一对应。
        std::vector<Math::Mat4> InverseBindMatrices;
    };

    /** 单个 glTF 文件解析后的全部数据。 */
    struct GltfAsset
    {
        // 蒙皮网格顶点，已把材质基色烘焙进顶点色。
        std::vector<SkinnedVertex> Vertices;

        // 三角形索引。
        std::vector<uint32_t> Indices;

        // 每个节点的绑定姿势局部变换。
        std::vector<Math::Mat4> NodeLocalTransforms;

        // 每个节点的绑定姿势 TRS 分解；动画求值在此之上覆盖。
        std::vector<NodeTrs> NodeTransforms;

        // 每个节点的父节点索引，根节点为 -1。
        std::vector<int32_t> NodeParents;

        // 每个节点的名字，可能为空串。
        std::vector<std::string> NodeNames;

        // 挂载蒙皮网格的节点索引，用于剔除网格自身的世界变换。
        int32_t MeshNodeIndex{-1};

        // 骨架。
        Skeleton Skin;

        // 全部动画。
        std::vector<AnimationClip> Animations;

        // 顶点位置的轴对齐包围盒。
        Math::Vec3 BoundsMin{};
        Math::Vec3 BoundsMax{};

        /**
         * @param InName 动画名。
         * @return 匹配的动画索引；找不到返回 -1。
         */
        [[nodiscard]] int32_t FindAnimation(const char* InName) const noexcept;

        /**
         * @param InName 节点名。
         * @return 匹配的节点索引；找不到返回 -1。
         */
        [[nodiscard]] int32_t FindNode(const char* InName) const noexcept;
    };
}  // namespace Cbl::Demo::Asset
