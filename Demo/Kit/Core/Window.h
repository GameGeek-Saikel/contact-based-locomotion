// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Window.h
 * @brief SDL3 窗口与 OpenGL 上下文的 RAII 封装。
 */

#pragma once

#include <cstdint>

#include <SDL3/SDL.h>

namespace Cbl::Demo::Core
{
    struct WindowConfig
    {
        const char* Title{"CBL Test Scene"};
        int32_t Width{1280};
        int32_t Height{720};

        // 用于无人值守的冒烟验证。
        bool Hidden{false};

        bool VSync{true};

        // 为 0 时按由高到低的候选表自动回退。
        int32_t GlMajor{3};

        // 仅在 GlMajor 非 0 时有意义。
        int32_t GlMinor{3};
    };

    /**
     * 构造失败时对象仍可存在，用 IsValid() 判断；不抛异常。
     */
    class Window
    {
    public:
        explicit Window(const WindowConfig& InConfig);
        ~Window();

        Window(const Window&) = delete;
        Window& operator=(const Window&) = delete;
        Window(Window&&) = delete;
        Window& operator=(Window&&) = delete;

        /** @return 窗口、上下文与 OpenGL 入口点均已就绪时返回 true。 */
        [[nodiscard]] bool IsValid() const noexcept;

        /** @return 底层 SDL 窗口的 Handle，可能为空。 */
        [[nodiscard]] SDL_Window* GetHandle() const noexcept;

        /** @return 实际取得的 OpenGL 主版本。 */
        [[nodiscard]] int32_t GetGlMajor() const noexcept;

        /** @return 实际取得的 OpenGL 次版本。 */
        [[nodiscard]] int32_t GetGlMinor() const noexcept;

        void SwapBuffers() noexcept;

    private:
        [[nodiscard]] bool TryCreateWithVersion(int32_t InMajor,
                                                int32_t InMinor,
                                                const WindowConfig& InConfig) noexcept;

        [[nodiscard]] bool CreateContextWithFallback(const WindowConfig& InConfig) noexcept;

        /** 切换上下文、加载 OpenGL 入口点并设置交换间隔。 */
        void FinalizeContext(const WindowConfig& InConfig) noexcept;

        SDL_Window* Handle{nullptr};
        SDL_GLContext Context{nullptr};
        int32_t GlMajor{0};
        int32_t GlMinor{0};
        bool GlLoaded{false};
    };
}  // namespace Cbl::Demo::Core
