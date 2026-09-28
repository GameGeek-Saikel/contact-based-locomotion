// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Screenshot.h
 * @brief 从当前帧缓冲读回像素并写成 PNG。
 */

#pragma once

#include <cstdint>

namespace Cbl::Demo::Core
{
    /**
     * 从当前帧缓冲读回像素并写成 PNG；行序会翻转以匹配图片自上而下的存储约定。
     *
     * @note 必须在 SwapBuffers 之前调用：交换之后后台缓冲的内容不再有定义。
     *
     * @param InPath   目标文件路径。
     * @param InWidth  宽度，单位像素。
     * @param InHeight 高度，单位像素。
     * @return 写入成功返回 true。
     */
    [[nodiscard]] bool CaptureScreenshot(const char* InPath, int32_t InWidth, int32_t InHeight);
}  // namespace Cbl::Demo::Core
