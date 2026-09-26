// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file main.cpp
// @brief 3D 测试场景 Demo 的入口。

#include <Core/Window.h>
#include <Gl/GlApi.h>
#include <Render/ImageWriter.h>
#include <Render/SceneRenderer.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <SDL3/SDL.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

// 头文件把各模块放在 Cbl::Demo 的子命名空间下，此处取短别名便于调用点阅读。
namespace Core = Cbl::Demo::Core;
namespace Gl = Cbl::Demo::Gl;
namespace Math = Cbl::Demo::Math;
namespace Render = Cbl::Demo::Render;
namespace Scene = Cbl::Demo::Scene;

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

    /// 非空时在退出前把最后一帧写成 PNG。
    const char* ScreenshotPath{nullptr};
};

void PrintUsage()
{
    std::printf(
        "CBLDemo - CBL 3D test scene\n"
        "用法: CBLDemo [选项]\n"
        "  --width <n>        窗口宽度，默认 1280\n"
        "  --height <n>       窗口高度，默认 720\n"
        "  --frames <n>       渲染 n 帧后退出，0 表示持续运行\n"
        "  --hidden           以隐藏窗口运行\n"
        "  --no-vsync         关闭垂直同步\n"
        "  --screenshot <路径> 退出前把最后一帧写成 PNG\n"
        "  --help             显示本帮助\n"
        "\n"
        "交互: 按住鼠标左键拖动旋转视角，滚轮缩放，Esc 退出。\n");
}

/// 解析命令行；遇到 --help 或非法参数返回 false。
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

        if (std::strcmp(Argument, "--screenshot") == 0)
        {
            if ((Index + 1) < InArgc)
            {
                OutCommandLine.ScreenshotPath = InArgv[Index + 1];
                ++Index;
                continue;
            }
            std::fprintf(stderr, "--screenshot 需要一个路径参数。\n");
            return false;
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

/// 处理一帧事件；请求退出时返回 false，并回填相机交互。
bool PumpEvents(Scene::OrbitCamera& InOutCamera, bool& InOutOrbiting)
{
    SDL_Event Event{};
    while (SDL_PollEvent(&Event))
    {
        switch (Event.type)
        {
            case SDL_EVENT_QUIT:
                return false;

            case SDL_EVENT_KEY_DOWN:
                if (Event.key.key == SDLK_ESCAPE)
                {
                    return false;
                }
                break;

            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (Event.button.button == SDL_BUTTON_LEFT)
                {
                    InOutOrbiting = true;
                }
                break;

            case SDL_EVENT_MOUSE_BUTTON_UP:
                if (Event.button.button == SDL_BUTTON_LEFT)
                {
                    InOutOrbiting = false;
                }
                break;

            case SDL_EVENT_MOUSE_MOTION:
                if (InOutOrbiting)
                {
                    constexpr float OrbitSensitivity{0.006F};
                    InOutCamera.Orbit(
                        -Event.motion.xrel * OrbitSensitivity,
                        -Event.motion.yrel * OrbitSensitivity);
                }
                break;

            case SDL_EVENT_MOUSE_WHEEL:
            {
                constexpr float ZoomBase{1.12F};
                const float Scale{Event.wheel.y > 0.0F ? (1.0F / ZoomBase) : ZoomBase};
                InOutCamera.Zoom(Scale);
                break;
            }

            default:
                break;
        }
    }
    return true;
}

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
    const GLubyte* RendererName{Gl::GlGetString(GL_RENDERER)};
    std::printf("OpenGL: %s\n", Version != nullptr ? reinterpret_cast<const char*>(Version) : "<未知>");
    std::printf("Renderer: %s\n", RendererName != nullptr ? reinterpret_cast<const char*>(RendererName) : "<未知>");

    Gl::GlEnable(GL_DEPTH_TEST);
    Gl::GlDepthFunc(GL_LESS);
    Gl::GlEnable(GL_CULL_FACE);
    Gl::GlCullFace(GL_BACK);
    Gl::GlFrontFace(GL_CCW);

    Scene::TestScene TestScene{};
    TestScene.Build();
    std::printf(
        "场景几何: %zu 顶点 / %zu 三角索引；网格线: %zu 顶点\n",
        TestScene.GetSolidGeometry().Vertices.size(),
        TestScene.GetSolidGeometry().Indices.size(),
        TestScene.GetLineGeometry().Vertices.size());

    Render::SceneRenderer Renderer{};
    if (!Renderer.Initialize(TestScene))
    {
        std::fprintf(stderr, "渲染器初始化失败。\n");
        return 1;
    }

    Scene::OrbitCamera Camera{};
    bool bOrbiting{false};
    int32_t RenderedFrames{0};
    int32_t DrawableWidth{Options.Width};
    int32_t DrawableHeight{Options.Height};

    bool bRunning{true};
    while (bRunning)
    {
        bRunning = PumpEvents(Camera, bOrbiting);

        SDL_GetWindowSizeInPixels(Window.GetHandle(), &DrawableWidth, &DrawableHeight);
        Renderer.Render(Camera, DrawableWidth, DrawableHeight);
        ++RenderedFrames;

        const bool bIsFinalFrame{((Options.FrameLimit > 0) && (RenderedFrames >= Options.FrameLimit)) || !bRunning};

        // 必须在 SwapBuffers 之前读回：交换之后后台缓冲的内容不再有定义。
        if (bIsFinalFrame && (Options.ScreenshotPath != nullptr))
        {
            if (!CaptureScreenshot(Options.ScreenshotPath, DrawableWidth, DrawableHeight))
            {
                std::fprintf(stderr, "截图失败。\n");
                return 1;
            }
        }

        Window.SwapBuffers();

        if (bIsFinalFrame)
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
