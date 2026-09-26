// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Screenshot.cpp
// @brief 截图的实现。

#include <Core/Screenshot.h>

#include <glad/glad.h>
#include <Render/ImageWriter.h>

#include <cstdio>
#include <vector>

namespace Cbl::Demo::Core
{
bool CaptureScreenshot(const char* InPath, int32_t InWidth, int32_t InHeight)
{
    if ((InWidth <= 0) || (InHeight <= 0))
    {
        return false;
    }

    // 行序保持 OpenGL 的自下而上，翻转交给 ImageWriter。
    std::vector<uint8_t> Pixels(static_cast<size_t>(InWidth) * static_cast<size_t>(InHeight) * 3U);

    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, InWidth, InHeight, GL_RGB, GL_UNSIGNED_BYTE, Pixels.data());

    return Render::WritePngRgb(InPath, InWidth, InHeight, Pixels);
}
}  // namespace Cbl::Demo::Core
