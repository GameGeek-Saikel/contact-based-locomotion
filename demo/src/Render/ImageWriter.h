// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file ImageWriter.h
// @brief 无第三方依赖的 PNG 写出器，用于离屏验证渲染结果。

#pragma once

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
/// 把 8 位 RGB 像素写成 PNG 文件。
///
/// 采用 deflate 的 stored（未压缩）块，因此不依赖 zlib；文件较大但实现简单，
/// 仅用于开发期截图核对，不进入运行时渲染路径。
///
/// @param InFilePath 目标路径。
/// @param InWidth    图像宽度，单位像素。
/// @param InHeight   图像高度，单位像素。
/// @param InPixels   像素数据，按行优先、每像素 3 字节（R,G,B），自上而下。
/// @return 写入成功返回 true。
[[nodiscard]] bool WritePngRgb(
    const char* InFilePath,
    int32_t InWidth,
    int32_t InHeight,
    const std::vector<uint8_t>& InPixels) noexcept;
}  // namespace Cbl::Demo::Render
