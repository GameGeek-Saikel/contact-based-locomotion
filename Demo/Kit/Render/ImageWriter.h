// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImageWriter.h
 * @brief 把帧缓冲内容写成 PNG。
 */

#pragma once

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
    /**
     * 把 8 位 RGB 像素写成 PNG 文件。
     *
     * 输入行序与 OpenGL 一致（自下而上），写出时翻转为 PNG 的自上而下顺序。
     *
     * @param InPixels 行优先、每像素 3 字节（R,G,B），自下而上。
     * @return 参数非法、像素不足或写入失败返回 false。
     */
    [[nodiscard]] bool WritePngRgb(const char* InFilePath,
                                   int32_t InWidth,
                                   int32_t InHeight,
                                   const std::vector<uint8_t>& InPixels) noexcept;
}  // namespace Cbl::Demo::Render
