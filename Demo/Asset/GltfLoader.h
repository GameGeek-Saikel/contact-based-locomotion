// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfLoader.h
 * @brief 用 cgltf 把 .gltf / .glb 读成 GltfAsset。
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>

namespace Cbl::Demo::Asset
{
    /**
     * 从 .gltf / .glb 加载 glTF 2.0 资产。
     *
     * 仅支持最小子集：单个蒙皮网格、三角图元、LINEAR 插值动画、无贴图
     * （材质基色直接烘焙进顶点色）。
     *
     * @note 失败时把原因写入 stderr，且 OutAsset 内容未定义。
     */
    [[nodiscard]] bool LoadGltf(const char* InFilePath, GltfAsset& OutAsset) noexcept;

    /**
     * 把独立的补充动画资产合并进已有 GltfAsset。
     *
     * 补充资产只需要节点层级与动画，不需要网格/蒙皮；节点按名字映射到目标骨架，
     * 这样 UAL1 原始资产可以保持只读，方向补丁可以单独替换。同名动画会被补充资产覆盖。
     */
    [[nodiscard]] bool LoadAnimationSupplement(const char* InFilePath, GltfAsset& InOutAsset) noexcept;
}  // namespace Cbl::Demo::Asset
