// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Window.cpp
 * @brief SDL3 窗口与 OpenGL 上下文的实现。
 */

#include <Demo/Kit/Core/Window.h>

#include <glad/glad.h>

#include <cstdio>

namespace
{
    /** 从高到低尝试，取第一个创建成功的组合；3.3 为跨平台保底。 */
    struct GlVersionCandidate
    {
        int32_t Major;
        int32_t Minor;
    };

    constexpr GlVersionCandidate FallbackVersions[]{
        {4, 6},
        {4, 5},
        {4, 3},
        {4, 1},
        {3, 3},
    };
}  // namespace

namespace Cbl::Demo::Core
{

    bool Window::TryCreateWithVersion(int32_t InMajor, int32_t InMinor, const WindowConfig& InConfig) noexcept
    {
        const bool MajorOk{SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, InMajor)};
        const bool MinorOk{SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, InMinor)};
        const bool ProfileOk{SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE)};
        const bool DepthOk{SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24)};
        const bool DoubleBufferOk{SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1)};

        if (!(MajorOk && MinorOk && ProfileOk && DepthOk && DoubleBufferOk))
        {
            return false;
        }

        SDL_WindowFlags Flags{SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE};
        if (InConfig.Hidden)
        {
            Flags |= SDL_WINDOW_HIDDEN;
        }

        SDL_Window* CandidateWindow{SDL_CreateWindow(InConfig.Title, InConfig.Width, InConfig.Height, Flags)};
        if (CandidateWindow == nullptr)
        {
            return false;
        }

        SDL_GLContext CandidateContext{SDL_GL_CreateContext(CandidateWindow)};
        if (CandidateContext == nullptr)
        {
            SDL_DestroyWindow(CandidateWindow);
            return false;
        }

        Handle = CandidateWindow;
        Context = CandidateContext;
        GlMajor = InMajor;
        GlMinor = InMinor;
        return true;
    }

    bool Window::CreateContextWithFallback(const WindowConfig& InConfig) noexcept
    {
        if (InConfig.GlMajor > 0)
        {
            return TryCreateWithVersion(InConfig.GlMajor, InConfig.GlMinor, InConfig);
        }

        for (const GlVersionCandidate& Candidate : FallbackVersions)
        {
            if (TryCreateWithVersion(Candidate.Major, Candidate.Minor, InConfig))
            {
                return true;
            }
        }

        return false;
    }

    void Window::FinalizeContext(const WindowConfig& InConfig) noexcept
    {
        if (!SDL_GL_MakeCurrent(Handle, Context))
        {
            std::fprintf(stderr, "SDL_GL_MakeCurrent failed: %s\n", SDL_GetError());
            return;
        }

        // 加载 OpenGL 入口点：Windows 的 opengl32 只导出 1.1 符号，其余须运行时取得。
        GlLoaded = gladLoadGLLoader(reinterpret_cast<GLADloadproc>(SDL_GL_GetProcAddress)) != 0;
        if (!GlLoaded)
        {
            std::fprintf(stderr, "gladLoadGLLoader failed; required OpenGL entry points are unavailable.\n");
        }

        SDL_GL_SetSwapInterval(InConfig.VSync ? 1 : 0);
    }

    Window::Window(const WindowConfig& InConfig)
    {
        if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD))
        {
            std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
            return;
        }

        if (!CreateContextWithFallback(InConfig))
        {
            std::fprintf(stderr, "Cannot create an OpenGL core context: %s\n", SDL_GetError());
            return;
        }

        FinalizeContext(InConfig);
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
        return (Handle != nullptr) && (Context != nullptr) && GlLoaded;
    }

    SDL_Window* Window::GetHandle() const noexcept
    {
        return Handle;
    }

    int32_t Window::GetGlMajor() const noexcept
    {
        return GlMajor;
    }

    int32_t Window::GetGlMinor() const noexcept
    {
        return GlMinor;
    }

    void Window::SwapBuffers() noexcept
    {
        if (Handle != nullptr)
        {
            SDL_GL_SwapWindow(Handle);
        }
    }
}  // namespace Cbl::Demo::Core
