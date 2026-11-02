// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FrameInput.h
 * @brief 每帧输入处理：相机交互与按键状态。
 */

#pragma once

#include <Integrated/Debug/DebugOverlay.h>
#include <Demo/Kit/Scene/Camera.h>

#include <SDL3/SDL.h>

#include <cstdint>

namespace Cbl::Demo::Core
{
    /** 跨帧保持。 */
    struct InputContext
    {
        Scene::Camera* Camera{nullptr};
        SDL_Window* WindowHandle{nullptr};

        // 调试 HUD；为空时不分发事件。
        Debug::DebugOverlay* Overlay{nullptr};

        // 本帧鼠标是否被 HUD 占用；占用时不交给相机。
        bool UiCapturesMouse{false};

        // 旋转灵敏度，单位弧度/像素。
        float LookSensitivityRadians{0.0061F};

        // 平移灵敏度倍率。
        float PanSensitivity{1.0F};

        bool InvertY{false};

        bool Orbiting{false};
        bool Panning{false};

        /** 轨道相机是否跟随角色（角色模式下默认开启；自由模式下无意义）。 */
        bool FollowCharacter{true};

        bool MoveForward{false};
        bool MoveBackward{false};
        bool MoveLeft{false};
        bool MoveRight{false};
        bool MoveUp{false};
        bool MoveDown{false};
        bool Sprint{false};
    };

    /**
     * 处理一帧事件；请求退出时返回 false。
     *
     * 拖动期间会开启相对鼠标模式捕获光标，否则光标一旦碰到屏幕边缘旋转就会中断。
     *
     * @param InViewportHeight 当前绘制区域高度，用于把像素位移换算成世界位移。
     */
    [[nodiscard]] bool PumpEvents(InputContext& InOutContext, int32_t InViewportHeight);

    /**
     * 按当帧按键推进自由相机的飞行。
     *
     * 位移必须按帧步长施加，因此不能放在事件循环里。
     *
     * @param InDeltaSeconds 本帧步长，单位秒。
     */
    void UpdateFlyMovement(InputContext& InOutContext, float InDeltaSeconds);
}  // namespace Cbl::Demo::Core
