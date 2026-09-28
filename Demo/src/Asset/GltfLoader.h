// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GltfLoader.h
 * @brief 用 cgltf 把 .gltf / .glb 读成 GltfAsset。
 */

#pragma once

#include <Asset/GltfAsset.h>

namespace Cbl::Demo::Asset
{
    /**
     * 加载 glTF 2.0 资产。
     *
     * 仅支持本项目需要的最小子集：单个蒙皮网格、三角图元、LINEAR 插值动画、
     * 无贴图（材质基色直接烘焙进顶点色）。
     *
     * @param InFilePath 文件路径，支持 .gltf 与 .glb。
     * @param OutAsset   解析结果；失败时内容未定义。
     * @return 成功返回 true；失败时把原因写入 stderr。
     */
    [[nodiscard]] bool LoadGltf(const char* InFilePath, GltfAsset& OutAsset) noexcept;
}  // namespace Cbl::Demo::Asset
