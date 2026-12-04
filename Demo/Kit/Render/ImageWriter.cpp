// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImageWriter.cpp
 * @brief PNG 写出的实现。
 */

#include <Demo/Kit/Render/ImageWriter.h>

#include <cstdio>

// stb 是第三方单头库：整体屏蔽其告警，避免污染本项目的 /W4 /WX 警告门禁。
// clang-cl 同样定义 _MSC_VER，但 MSVC 的 warning(push, 0) 关不掉 GNU 风格的告警，因此必须再压一层。
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wmissing-field-initializers"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#elif defined(_MSC_VER)
#pragma warning(push, 0)
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#elif defined(_MSC_VER)
#pragma warning(pop)
#endif

namespace Cbl::Demo::Render
{
    bool WritePngRgb(const char* InFilePath,
                     int32_t InWidth,
                     int32_t InHeight,
                     const std::vector<uint8_t>& InPixels) noexcept
    {
        if ((InFilePath == nullptr) || (InWidth <= 0) || (InHeight <= 0))
        {
            std::fprintf(stderr, "WritePngRgb received invalid arguments.\n");
            return false;
        }

        const size_t ExpectedBytes{static_cast<size_t>(InWidth) * static_cast<size_t>(InHeight) * 3U};
        if (InPixels.size() < ExpectedBytes)
        {
            std::fprintf(
                stderr, "WritePngRgb 像素数据不足：需要 %zu 字节，实际 %zu 字节。\n", ExpectedBytes, InPixels.size());
            return false;
        }

        // OpenGL 的帧缓冲自下而上，PNG 自上而下；交由 stb 翻转。
        stbi_flip_vertically_on_write(1);
        const int32_t Result{stbi_write_png(InFilePath, InWidth, InHeight, 3, InPixels.data(), InWidth * 3)};
        stbi_flip_vertically_on_write(0);

        if (Result == 0)
        {
            std::fprintf(stderr, "PNG write failed: %s\n", InFilePath);
            return false;
        }

        std::printf("Screenshot written: %s (%dx%d)\n", InFilePath, InWidth, InHeight);
        return true;
    }
}  // namespace Cbl::Demo::Render
