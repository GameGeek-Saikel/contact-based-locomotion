// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file main.cpp
// @brief 3D 测试场景 Demo 的入口。
//
// 当前阶段只搭建窗口、OpenGL 上下文与入口点加载层，用于验证渲染管线可用；
// 场景内容、glTF 资产加载与骨骼蒙皮随后接入。

#include <Core/Window.h>
#include <Gl/GlApi.h>

#include <SDL3/SDL.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>

// 头文件把窗口与 GL 入口点分别放在 Cbl::Demo 的子命名空间下，此处取短别名便于调用点阅读。
namespace Core = Cbl::Demo::Core;
namespace Gl = Cbl::Demo::Gl;

namespace
{
/// 命令行参数。
struct CommandLine
{
    int32_t Width{1280};
    int32_t Height{720};

    /// 大于 0 时渲染指定帧数后退出，用于无人值守冒烟验证。
    int32_t FrameLimit{0};

    /// 以隐藏窗口运行。
    bool bHidden{false};

    /// 关闭垂直同步。
    bool bNoVSync{false};
};

void PrintUsage()
{
    std::printf(
        "CBLDemo - CBL 3D test scene\n"
        "用法: CBLDemo [选项]\n"
        "  --width <n>    窗口宽度，默认 1280\n"
        "  --height <n>   窗口高度，默认 720\n"
        "  --frames <n>   渲染 n 帧后退出，0 表示持续运行\n"
        "  --hidden       以隐藏窗口运行（无窗口界面）\n"
        "  --no-vsync     关闭垂直同步\n"
        "  --help         显示本帮助\n");
}

/// 解析命令行；遇到 --help 返回 false。
bool ParseCommandLine(int InArgc, char** InArgv, CommandLine& OutCommandLine)
{
    for (int32_t Index{1}; Index < InArgc; ++Index)
    {
        const char* Argument{InArgv[Index]};

        if (std::strcmp(Argument, "--help") == 0)
        {
            PrintUsage();
            return false;
        }

        if (std::strcmp(Argument, "--hidden") == 0)
        {
            OutCommandLine.bHidden = true;
            continue;
        }

        if (std::strcmp(Argument, "--no-vsync") == 0)
        {
            OutCommandLine.bNoVSync = true;
            continue;
        }

        const bool bIsWidth{std::strcmp(Argument, "--width") == 0};
        const bool bIsHeight{std::strcmp(Argument, "--height") == 0};
        const bool bIsFrames{std::strcmp(Argument, "--frames") == 0};

        if ((bIsWidth || bIsHeight || bIsFrames) && ((Index + 1) < InArgc))
        {
            const int32_t Value{static_cast<int32_t>(std::strtol(InArgv[Index + 1], nullptr, 10))};
            ++Index;

            if (bIsWidth)
            {
                OutCommandLine.Width = Value;
            }
            else if (bIsHeight)
            {
                OutCommandLine.Height = Value;
            }
            else
            {
                OutCommandLine.FrameLimit = Value;
            }
            continue;
        }

        std::fprintf(stderr, "未知参数: %s\n", Argument);
        PrintUsage();
        return false;
    }
    return true;
}

/// 处理一帧事件；请求退出时返回 false。
bool PumpEvents()
{
    SDL_Event Event{};
    while (SDL_PollEvent(&Event))
    {
        if (Event.type == SDL_EVENT_QUIT)
        {
            return false;
        }

        if (Event.type == SDL_EVENT_KEY_DOWN && Event.key.key == SDLK_ESCAPE)
        {
            return false;
        }
    }
    return true;
}
}  // namespace

int main(int argc, char** argv)
{
    CommandLine Options{};
    if (!ParseCommandLine(argc, argv, Options))
    {
        return 0;
    }

    Core::WindowConfig WindowOptions{};
    WindowOptions.Width = Options.Width;
    WindowOptions.Height = Options.Height;
    WindowOptions.bHidden = Options.bHidden;
    WindowOptions.bVSync = !Options.bNoVSync;

    Core::Window Window{WindowOptions};
    if (!Window.IsValid())
    {
        std::fprintf(stderr, "窗口或 OpenGL 上下文创建失败。\n");
        return 1;
    }

    if (!Gl::LoadGlFunctions())
    {
        std::fprintf(stderr, "OpenGL 3.3 core 入口点加载失败，请确认驱动支持该版本。\n");
        return 1;
    }

    const GLubyte* Version{Gl::GlGetString(GL_VERSION)};
    const GLubyte* Renderer{Gl::GlGetString(GL_RENDERER)};
    std::printf("OpenGL: %s\n", Version != nullptr ? reinterpret_cast<const char*>(Version) : "<未知>");
    std::printf("Renderer: %s\n", Renderer != nullptr ? reinterpret_cast<const char*>(Renderer) : "<未知>");

    Gl::GlEnable(GL_DEPTH_TEST);
    Gl::GlDepthFunc(GL_LESS);
    Gl::GlEnable(GL_CULL_FACE);
    Gl::GlCullFace(GL_BACK);
    Gl::GlFrontFace(GL_CCW);

    int32_t RenderedFrames{0};
    bool bRunning{true};
    while (bRunning)
    {
        bRunning = PumpEvents();

        int32_t DrawableWidth{Window.GetWidth()};
        int32_t DrawableHeight{Window.GetHeight()};
        SDL_GetWindowSizeInPixels(Window.GetHandle(), &DrawableWidth, &DrawableHeight);

        Gl::GlViewport(0, 0, DrawableWidth, DrawableHeight);
        Gl::GlClearColor(0.09F, 0.10F, 0.12F, 1.0F);
        Gl::GlClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        Window.SwapBuffers();
        ++RenderedFrames;

        if ((Options.FrameLimit > 0) && (RenderedFrames >= Options.FrameLimit))
        {
            break;
        }
    }

    const GLenum Error{Gl::GlGetError()};
    if (Error != GL_NO_ERROR)
    {
        std::fprintf(stderr, "存在未清除的 OpenGL 错误码: 0x%04X\n", static_cast<unsigned int>(Error));
        return 1;
    }

    std::printf("已渲染 %d 帧，OpenGL 错误检查通过。\n", RenderedFrames);
    return 0;
}
