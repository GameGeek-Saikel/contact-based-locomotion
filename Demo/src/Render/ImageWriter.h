// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImageWriter.h
 * @brief 把帧缓冲内容写成 PNG。
 *
 * PNG 编码使用 stb_image_write（MIT / 公有领域双许可），按手册 415–438 行的
 * 「第三方库封装」要求包在本命名空间之后。
 */

#pragma once

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Render
{
    /**
     * 把 8 位 RGB 像素写成 PNG 文件。
     *
     * 输入行序与 OpenGL 一致（自下而上）；写出时会翻转为 PNG 的自上而下顺序，
     * 因此调用方无需自行处理。
     *
     * @param InFilePath 目标路径。
     * @param InWidth    图像宽度，单位像素。
     * @param InHeight   图像高度，单位像素。
     * @param InPixels   像素数据，按行优先、每像素 3 字节（R,G,B），自下而上。
     * @return 写入成功返回 true。
     */
    [[nodiscard]] bool WritePngRgb(const char* InFilePath,
                                   int32_t InWidth,
                                   int32_t InHeight,
                                   const std::vector<uint8_t>& InPixels) noexcept;
}  // namespace Cbl::Demo::Render
