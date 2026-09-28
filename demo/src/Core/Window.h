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
    /** 窗口创建参数。 */
    struct WindowConfig
    {
        const char* Title{"CBL Test Scene"};
        int32_t Width{1280};
        int32_t Height{720};

        // 以隐藏窗口创建，用于无人值守的冒烟验证。
        bool bHidden{false};

        // 垂直同步。
        bool bVSync{true};

        // 请求的 OpenGL 主版本；为 0 时按由高到低的候选表自动回退。
        //
        // 默认锁定 3.3 core：这是跨平台最稳的基线（macOS 的 OpenGL 上限是 4.1），
        // 而本测试场景所需的 VAO/VBO、GLSL 与 GPU 蒙皮在 3.3 上已全部具备。
        int32_t GlMajor{3};

        // 请求的 OpenGL 次版本，仅在 GlMajor 非 0 时有意义。
        int32_t GlMinor{3};
    };

    /**
     * 拥有 SDL 窗口与 OpenGL 上下文的不可拷贝对象。
     *
     * 构造失败时对象仍可存在，用 IsValid() 判断；不抛异常（手册 5.1）。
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

        /** 提交后台缓冲。 */
        void SwapBuffers() noexcept;

    private:
        /** 用指定版本尝试创建窗口与上下文；成功返回 true。 */
        [[nodiscard]] bool TryCreateWithVersion(int32_t InMajor,
                                                int32_t InMinor,
                                                const WindowConfig& InConfig) noexcept;

        /** 按命令行版本或候选表创建上下文；成功返回 true。 */
        [[nodiscard]] bool CreateContextWithFallback(const WindowConfig& InConfig) noexcept;

        /** 切换上下文、加载 OpenGL 入口点并设置交换间隔。 */
        void FinalizeContext(const WindowConfig& InConfig) noexcept;

        SDL_Window* Handle{nullptr};
        SDL_GLContext Context{nullptr};
        int32_t GlMajor{0};
        int32_t GlMinor{0};
        bool bGlLoaded{false};
    };
}  // namespace Cbl::Demo::Core
