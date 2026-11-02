// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionAdapter.h
 * @brief glTF 资产 ↔ 动画运行时：骨架/片段构建、最终姿态写回。
 *
 * 本文件是 Demo 参考宿主的一部分；动画运行时本身不识别 glTF、Kernel 或渲染。
 */

#pragma once

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Asset/GltfAsset.h>

#include <Animation/Animation.h>

#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::Animation
{
    /** 运行时骨架与采样后的片段；同时保存 DB clip → glTF clip 的映射。 */
    struct MotionAssets
    {
        Anim::Skeleton Skeleton{};
        std::vector<int32_t> JointNodes{};
        std::vector<int32_t> AssetClipIndices{};
        std::vector<std::string> ClipNames{};
        std::vector<Anim::ClipData> Clips{};
    };

    /**
     * @brief 从 glTF 资产构建 Anim 骨架与采样片段。
     *
     * @param InOutPlayer 用于采样；函数返回前恢复其片段/时间。
     * @param InAsset 资产。
     * @param OutAssets 输出。
     * @param OutError 失败原因。
     * @return 成功时为 true；至少需要 Idle/Walk 之一的片段。
     */
    [[nodiscard]] bool BuildMotionAssets(AnimationPlayer& InOutPlayer,
                                         const Asset::GltfAsset& InAsset,
                                         MotionAssets& OutAssets,
                                         std::string& OutError);

    /** 用默认参数构建数据库；失败时 OutDatabase 为空。 */
    [[nodiscard]] Anim::DatabaseBuildResult BuildMotionDatabase(const MotionAssets& InAssets,
                                                                Anim::MotionDatabase& OutDatabase);

    /**
     * @brief 用 RM 资产中的 Turn90/180 替换现有 turn 片段：采样、剥离 root yaw、记录 authored yaw。
     *
     * @param InPrimaryAsset 当前主资产，用于把 clip 映射回播放器下标。
     * @param InRootMotionAsset 含 root yaw 的 RM 资产。
     */
    [[nodiscard]] bool AppendRootMotionTurnClips(MotionAssets& InOutAssets,
                                                 const Asset::GltfAsset& InPrimaryAsset,
                                                 const Asset::GltfAsset& InRootMotionAsset,
                                                 std::string& OutError);

    /** 把运行时最终 local pose 写回 AnimationPlayer（一次 resolve + joint matrices）。 */
    [[nodiscard]] bool ApplyMotionPose(AnimationPlayer& InOutPlayer,
                                       const Asset::GltfAsset& InAsset,
                                       const MotionAssets& InAssets,
                                       const Anim::Pose& InPose,
                                       std::vector<Math::Mat4>& OutJointMatrices);

    /** @return 该 DB clip 对应的 glTF clip 下标；越界返回 -1。 */
    [[nodiscard]] int32_t GetAssetClipIndex(const MotionAssets& InAssets, std::uint32_t InDatabaseClip) noexcept;
}  // namespace Cbl::Demo::Animation
