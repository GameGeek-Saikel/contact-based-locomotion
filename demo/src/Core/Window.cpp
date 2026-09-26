// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Window.cpp
// @brief SDL3 窗口与 OpenGL 上下文的实现。

#include <Core/Window.h>

#include <cstdio>

namespace Cbl::Demo::Core
{
namespace
{
constexpr int32_t GlMajorVersion{3};
constexpr int32_t GlMinorVersion{3};

/// 申请 OpenGL 3.3 core 上下文属性。
bool ConfigureGlAttributes()
{
    const bool bMajorOk{SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, GlMajorVersion)};
    const bool bMinorOk{SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, GlMinorVersion)};
    const bool bProfileOk{
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE)};
    const bool bDepthOk{SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24)};
    const bool bDoubleBufferOk{SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1)};

    return bMajorOk && bMinorOk && bProfileOk && bDepthOk && bDoubleBufferOk;
}
}  // namespace

Window::Window(const WindowConfig& InConfig)
{
    if (!SDL_Init(SDL_INIT_VIDEO))
    {
        std::fprintf(stderr, "SDL_Init 失败: %s\n", SDL_GetError());
        return;
    }

    if (!ConfigureGlAttributes())
    {
        std::fprintf(stderr, "设置 OpenGL 上下文属性失败: %s\n", SDL_GetError());
        return;
    }

    SDL_WindowFlags Flags{SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE};
    if (InConfig.bHidden)
    {
        Flags |= SDL_WINDOW_HIDDEN;
    }

    Handle = SDL_CreateWindow(InConfig.Title, InConfig.Width, InConfig.Height, Flags);
    if (Handle == nullptr)
    {
        std::fprintf(stderr, "SDL_CreateWindow 失败: %s\n", SDL_GetError());
        return;
    }

    Context = SDL_GL_CreateContext(Handle);
    if (Context == nullptr)
    {
        std::fprintf(stderr, "SDL_GL_CreateContext 失败: %s\n", SDL_GetError());
        return;
    }

    if (!SDL_GL_MakeCurrent(Handle, Context))
    {
        std::fprintf(stderr, "SDL_GL_MakeCurrent 失败: %s\n", SDL_GetError());
        return;
    }

    SDL_GL_SetSwapInterval(InConfig.bVSync ? 1 : 0);

    Width = InConfig.Width;
    Height = InConfig.Height;
}

Window::~Window()
{
    if (Context != nullptr)
    {
        SDL_GL_DestroyContext(Context);
        Context = nullptr;
    }

    if (Handle != nullptr)
    {
        SDL_DestroyWindow(Handle);
        Handle = nullptr;
    }

    SDL_Quit();
}

bool Window::IsValid() const noexcept
{
    return (Handle != nullptr) && (Context != nullptr);
}

SDL_Window* Window::GetHandle() const noexcept
{
    return Handle;
}

int32_t Window::GetWidth() const noexcept
{
    return Width;
}

int32_t Window::GetHeight() const noexcept
{
    return Height;
}

void Window::SwapBuffers() noexcept
{
    if (Handle != nullptr)
    {
        SDL_GL_SwapWindow(Handle);
    }
}
}  // namespace Cbl::Demo::Core
