// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file Window.h
// @brief SDL3 窗口与 OpenGL 上下文的 RAII 封装。

#pragma once

#include <cstdint>

#include <SDL3/SDL.h>

namespace Cbl::Demo::Core
{
/// 窗口创建参数。
struct WindowConfig
{
    const char* Title{"CBL Test Scene"};
    int32_t Width{1280};
    int32_t Height{720};

    /// 以隐藏窗口创建，用于无人值守的冒烟验证。
    bool bHidden{false};

    /// 垂直同步。
    bool bVSync{true};
};

/// 拥有 SDL 窗口与 OpenGL 上下文的不可拷贝对象。
///
/// @note 构造失败时对象仍可存在，用 IsValid() 判断；不抛异常（手册 5.1）。
class Window
{
public:
    explicit Window(const WindowConfig& InConfig);
    ~Window();

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;
    Window(Window&&) = delete;
    Window& operator=(Window&&) = delete;

    /// @return 窗口与上下文均已就绪时返回 true。
    [[nodiscard]] bool IsValid() const noexcept;

    /// @return 底层 SDL 窗口句柄，可能为空。
    [[nodiscard]] SDL_Window* GetHandle() const noexcept;

    /// @return 可绘制区域的宽度，单位像素。
    [[nodiscard]] int32_t GetWidth() const noexcept;

    /// @return 可绘制区域的高度，单位像素。
    [[nodiscard]] int32_t GetHeight() const noexcept;

    /// 提交后台缓冲。
    void SwapBuffers() noexcept;

private:
    SDL_Window* Handle{nullptr};
    SDL_GLContext Context{nullptr};
    int32_t Width{0};
    int32_t Height{0};
};
}  // namespace Cbl::Demo::Core
