// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FrameInput.cpp
 * @brief 每帧输入处理的实现。
 */

#include <Integrated/Core/FrameInput.h>

#include <cstdint>
#include <cstdio>

namespace
{
    namespace Scene = Cbl::Demo::Scene;

    using InputContext = Cbl::Demo::Core::InputContext;
    using Camera = Cbl::Demo::Scene::Camera;

    void SetMouseCaptured(InputContext& InOutContext, bool InCaptured) noexcept
    {
        if (InOutContext.WindowHandle == nullptr)
        {
            return;
        }

        if (!SDL_SetWindowRelativeMouseMode(InOutContext.WindowHandle, InCaptured))
        {
            std::fprintf(stderr, "SDL_SetWindowRelativeMouseMode 失败: %s\n", SDL_GetError());
        }
    }
    enum class KeyOutcome : uint8_t
    {
        Handled = 0,

        QuitRequested = 1,
    };

    /** 取得某个按键对应的移动状态位；无对应时返回 nullptr。 */
    [[nodiscard]] bool* FindMoveState(InputContext& InOutContext, SDL_Keycode InKey) noexcept
    {
        struct Binding
        {
            SDL_Keycode Key{0};
            bool* State{nullptr};
        };

        const Binding Bindings[]{
            {SDLK_W, &InOutContext.MoveForward},
            {SDLK_S, &InOutContext.MoveBackward},
            {SDLK_A, &InOutContext.MoveLeft},
            {SDLK_D, &InOutContext.MoveRight},
            {SDLK_E, &InOutContext.MoveUp},
            {SDLK_Q, &InOutContext.MoveDown},
            {SDLK_LSHIFT, &InOutContext.Sprint},
            {SDLK_RSHIFT, &InOutContext.Sprint},
        };

        for (const Binding& Entry : Bindings)
        {
            if (Entry.Key == InKey)
            {
                return Entry.State;
            }
        }
        return nullptr;
    }

    [[nodiscard]] KeyOutcome HandleKeyEvent(InputContext& InOutContext, const SDL_KeyboardEvent& InEvent, bool Pressed)
    {
        if (InEvent.key == SDLK_ESCAPE)
        {
            return Pressed ? KeyOutcome::QuitRequested : KeyOutcome::Handled;
        }

        if (InEvent.key == SDLK_F)
        {
            // 长按 F 的自动重复也走到这里；不滤掉会让相机在三种模式之间高频跳转。
            if (Pressed && !InEvent.repeat)
            {
                if (InOutContext.Camera->GetMode() == Scene::CameraMode::Fly)
                {
                    // 自由 → 跟随轨道：回到角色附近，视线不再脱离角色。
                    (void)InOutContext.Camera->ToggleMode();
                    InOutContext.FollowCharacter = true;
                }
                else if (InOutContext.FollowCharacter)
                {
                    // 跟随轨道 → 固定轨道：只解除跟随，保留当前构图。
                    InOutContext.FollowCharacter = false;
                }
                else
                {
                    // 固定轨道 → 自由：文档写的是三态循环
                    // （跟随轨道 -> 固定轨道 -> 自由 -> 跟随轨道）。
                    // 旧实现在这里把 Follow 置回 true，自由模式因此永远进不去。
                    (void)InOutContext.Camera->ToggleMode();
                    InOutContext.FollowCharacter = false;
                }
                std::printf("相机模式: %s（跟随=%s）\n",
                            InOutContext.Camera->GetModeName(),
                            InOutContext.FollowCharacter ? "开" : "关");
            }
            return KeyOutcome::Handled;
        }

        if (bool* State{FindMoveState(InOutContext, InEvent.key)}; State != nullptr)
        {
            *State = Pressed;
        }

        return KeyOutcome::Handled;
    }

    void HandleMouseButton(InputContext& InOutContext, const SDL_MouseButtonEvent& InEvent, bool Pressed)
    {
        if ((InEvent.button == SDL_BUTTON_LEFT) || (InEvent.button == SDL_BUTTON_RIGHT))
        {
            InOutContext.Orbiting = Pressed;
        }
        else if (InEvent.button == SDL_BUTTON_MIDDLE)
        {
            InOutContext.Panning = Pressed;
        }

        // 只要还有键按着就保持捕获，全部松开才交还光标。
        SetMouseCaptured(InOutContext, InOutContext.Orbiting || InOutContext.Panning);
    }

    void HandleMouseMotion(InputContext& InOutContext, const SDL_MouseMotionEvent& InEvent, int32_t InViewportHeight)
    {
        Scene::Camera& Camera{*InOutContext.Camera};

        if (InOutContext.Orbiting)
        {
            // xrel 向右为正、yrel 向下为正（屏幕坐标惯例）。
            const float YawDelta{InEvent.xrel * InOutContext.LookSensitivityRadians};
            const float PitchSign{InOutContext.InvertY ? -1.0F : 1.0F};
            const float PitchDelta{PitchSign * InEvent.yrel * InOutContext.LookSensitivityRadians};

            if (Camera.GetMode() == Scene::CameraMode::Fly)
            {
                // 自由俯仰是视线自身的仰角（正为朝上）；鼠标向下（yrel > 0）
                // 应让视线朝下，因此取反号。
                Camera.Look(YawDelta, -PitchDelta);
            }
            else
            {
                // 轨道俯仰是眼睛相对注视点的高度角（正为眼高、视线朝下），
                // 与「鼠标向下为正」同向。
                Camera.Orbit(YawDelta, PitchDelta);
            }
            return;
        }

        if (InOutContext.Panning && (Camera.GetMode() == Scene::CameraMode::Orbit))
        {
            Camera.PanPixels(InEvent.xrel, InEvent.yrel, InViewportHeight, InOutContext.PanSensitivity);
        }
    }

    /** 轨道模式缩放，自由模式调速。 */
    void HandleMouseWheel(InputContext& InOutContext, const SDL_MouseWheelEvent& InEvent)
    {
        constexpr float ZoomBase{1.12F};
        const float Scale{InEvent.y > 0.0F ? (1.0F / ZoomBase) : ZoomBase};

        Scene::Camera& Camera{*InOutContext.Camera};
        Camera.Zoom(Scale);

        // 自由模式下滚轮调的是飞行速度，回报当前值便于判断快慢。
        if (Camera.GetMode() == Scene::CameraMode::Fly)
        {
            std::printf("飞行速度: %.1f m/s\n", static_cast<double>(Camera.GetMoveSpeed()));
        }
    }

    /** 处理一条鼠标事件；HUD 占用鼠标时忽略，避免拖到面板上时相机跟着动。 */
    void HandleMouseEvent(InputContext& InOutContext, const SDL_Event& InEvent, int32_t InViewportHeight)
    {
        if (InOutContext.UiCapturesMouse)
        {
            return;
        }

        switch (InEvent.type)
        {
            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                HandleMouseButton(InOutContext, InEvent.button, true);
                break;

            case SDL_EVENT_MOUSE_BUTTON_UP:
                HandleMouseButton(InOutContext, InEvent.button, false);
                break;

            case SDL_EVENT_MOUSE_MOTION:
                HandleMouseMotion(InOutContext, InEvent.motion, InViewportHeight);
                break;

            case SDL_EVENT_MOUSE_WHEEL:
                HandleMouseWheel(InOutContext, InEvent.wheel);
                break;

            default:
                break;
        }
    }
}  // namespace

namespace Cbl::Demo::Core
{

    bool PumpEvents(InputContext& InOutContext, int32_t InViewportHeight)
    {
        if (InOutContext.Camera == nullptr)
        {
            return true;
        }

        SDL_Event Event{};
        while (SDL_PollEvent(&Event))
        {
            if (InOutContext.Overlay != nullptr)
            {
                InOutContext.Overlay->ProcessEvent(Event);
            }

            if (Event.type == SDL_EVENT_QUIT)
            {
                return false;
            }

            // 键盘事件不受 HUD 占用影响，否则面板一开就没法退出。
            if ((Event.type == SDL_EVENT_KEY_DOWN) || (Event.type == SDL_EVENT_KEY_UP))
            {
                const bool Pressed{Event.type == SDL_EVENT_KEY_DOWN};
                if (HandleKeyEvent(InOutContext, Event.key, Pressed) == KeyOutcome::QuitRequested)
                {
                    return false;
                }
                continue;
            }

            HandleMouseEvent(InOutContext, Event, InViewportHeight);
        }

        return true;
    }

    void UpdateFlyMovement(InputContext& InOutContext, float InDeltaSeconds)
    {
        if ((InOutContext.Camera == nullptr) || (InOutContext.Camera->GetMode() != Scene::CameraMode::Fly))
        {
            return;
        }

        const float Forward{(InOutContext.MoveForward ? 1.0F : 0.0F) - (InOutContext.MoveBackward ? 1.0F : 0.0F)};
        const float Right{(InOutContext.MoveRight ? 1.0F : 0.0F) - (InOutContext.MoveLeft ? 1.0F : 0.0F)};
        const float Up{(InOutContext.MoveUp ? 1.0F : 0.0F) - (InOutContext.MoveDown ? 1.0F : 0.0F)};
        const float Sprint{InOutContext.Sprint ? 3.0F : 1.0F};

        InOutContext.Camera->Fly(Forward * Sprint, Right * Sprint, Up * Sprint, InDeltaSeconds);
    }
}  // namespace Cbl::Demo::Core
