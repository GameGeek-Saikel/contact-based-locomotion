// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugOverlay.h
 * @brief 基于 Dear ImGui 的调试 HUD。
 */

#pragma once

#include <SDL3/SDL.h>

#include <cstdint>

namespace Cbl::Demo::Debug
{
    /** 调试 HUD 每帧展示的数据。 */
    struct OverlayState
    {
        // 图形后端信息。
        const char* GlVersion{nullptr};
        const char* RendererName{nullptr};
        int32_t GlMajor{0};
        int32_t GlMinor{0};

        // 相机。
        const char* CameraModeName{nullptr};
        float CameraDistance{0.0F};
        float CameraMoveSpeed{0.0F};

        // 动画。
        const char* AnimationName{nullptr};
        float AnimationTime{0.0F};
        float AnimationDuration{0.0F};

        // 帧率。
        float FramesPerSecond{0.0F};
        float FrameMilliseconds{0.0F};

        // 足端探针。
        bool LeftFootContact{false};
        bool RightFootContact{false};
        const char* LeftSurface{nullptr};
        const char* RightSurface{nullptr};
        float LeftClearance{0.0F};
        float RightClearance{0.0F};

        // 已渲染帧数。
        int32_t RenderedFrames{0};
    };

    /** 调试 HUD 的显示开关，由 HUD 内部复选框写入。 */
    struct OverlayToggles
    {
        bool DrawWireframe{false};
    };

    /**
     * 拥有 ImGui 上下文与两个后端。
     *
     * @note 本类不是线程安全的，只在主线程使用。
     */
    class DebugOverlay
    {
    public:
        DebugOverlay() = default;
        ~DebugOverlay();

        DebugOverlay(const DebugOverlay&) = delete;
        DebugOverlay& operator=(const DebugOverlay&) = delete;
        DebugOverlay(DebugOverlay&&) = delete;
        DebugOverlay& operator=(DebugOverlay&&) = delete;

        /**
         * 初始化 ImGui 上下文与 SDL3 / OpenGL3 后端。
         *
         * @param InGlContext 已创建的 OpenGL 上下文，以不透明指针传入。
         */
        [[nodiscard]] bool Initialize(SDL_Window* InWindow, void* InGlContext) noexcept;

        void Shutdown() noexcept;

        /** 把 SDL 事件转交给 HUD，使面板可交互。 */
        void ProcessEvent(const SDL_Event& InEvent) noexcept;

        /** 开始新一帧并构建 HUD 内容。 */
        void BeginFrame(const OverlayState& InState) noexcept;

        /** 结束帧并提交绘制数据。 */
        void EndFrame(int32_t InWidth, int32_t InHeight) noexcept;

        [[nodiscard]] bool IsReady() const noexcept;

        /** @return 鼠标是否正被 HUD 占用；占用时不应把鼠标事件交给相机。 */
        [[nodiscard]] bool WantsMouseCapture() const noexcept;

        /** @return HUD 内的显示开关，供渲染层读取。 */
        [[nodiscard]] const OverlayToggles& GetToggles() const noexcept;

    private:
        bool Ready{false};
        OverlayToggles Toggles{};
    };
}  // namespace Cbl::Demo::Debug
