// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Screenshot.cpp
// @brief 截图实现的实现。

#include <Core/Screenshot.h>

#include <Gl/GlApi.h>
#include <Render/ImageWriter.h>

#include <cstdio>
#include <cstring>
#include <vector>

namespace Cbl::Demo::Core
{
/// 从当前帧缓冲读回像素并写成 PNG；行序翻转以匹配图片自上而下的存储约定。
bool CaptureScreenshot(const char* InPath, int32_t InWidth, int32_t InHeight)
{
    if ((InWidth <= 0) || (InHeight <= 0))
    {
        return false;
    }

    const size_t RowBytes{static_cast<size_t>(InWidth) * 3U};
    std::vector<uint8_t> Flipped(static_cast<size_t>(InHeight) * RowBytes);

    Gl::GlPixelStorei(GL_PACK_ALIGNMENT, 1);
    Gl::GlReadPixels(0, 0, InWidth, InHeight, GL_RGB, GL_UNSIGNED_BYTE, Flipped.data());

    std::vector<uint8_t> TopDown(Flipped.size());
    for (int32_t Row{0}; Row < InHeight; ++Row)
    {
        const size_t SourceOffset{static_cast<size_t>(InHeight - 1 - Row) * RowBytes};
        const size_t TargetOffset{static_cast<size_t>(Row) * RowBytes};
        std::memcpy(TopDown.data() + TargetOffset, Flipped.data() + SourceOffset, RowBytes);
    }

    return Render::WritePngRgb(InPath, InWidth, InHeight, TopDown);
}
}  // namespace Cbl::Demo::Core
