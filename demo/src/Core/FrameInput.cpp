// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FrameInput.cpp
 * @brief 每帧输入处理的实现。
 */

#include <Core/FrameInput.h>

#include <cstdint>
#include <cstdio>

namespace Cbl::Demo::Core
{
    namespace
    {
        /**
 * 开启或关闭相对鼠标模式。
 *
 * 拖动期间必须捕获光标：否则光标一旦碰到窗口或屏幕边缘旋转就会中断，
 * 手感会退化成触摸屏式的有限拖动。
 */
        void SetMouseCaptured(InputContext& InOutContext, bool bInCaptured) noexcept
        {
            if (InOutContext.WindowHandle == nullptr)
            {
                return;
            }

            if (!SDL_SetWindowRelativeMouseMode(InOutContext.WindowHandle, bInCaptured))
            {
                std::fprintf(stderr, "SDL_SetWindowRelativeMouseMode 失败: %s\n", SDL_GetError());
            }
        }
    }  // namespace

    namespace
    {
        /** 键盘事件的解析结果。 */
        enum class EKeyOutcome : uint8_t
        {
            // 已处理，继续运行。
            Handled = 0,

            // 请求退出。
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
                {SDLK_W, &InOutContext.bMoveForward},
                {SDLK_S, &InOutContext.bMoveBackward},
                {SDLK_A, &InOutContext.bMoveLeft},
                {SDLK_D, &InOutContext.bMoveRight},
                {SDLK_E, &InOutContext.bMoveUp},
                {SDLK_Q, &InOutContext.bMoveDown},
                {SDLK_LSHIFT, &InOutContext.bSprint},
                {SDLK_RSHIFT, &InOutContext.bSprint},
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

        /** 处理键盘按下/抬起。 */
        [[nodiscard]] EKeyOutcome HandleKeyEvent(InputContext& InOutContext,
                                                 const SDL_KeyboardEvent& InEvent,
                                                 bool bPressed)
        {
            if (InEvent.key == SDLK_ESCAPE)
            {
                return bPressed ? EKeyOutcome::QuitRequested : EKeyOutcome::Handled;
            }

            if (InEvent.key == SDLK_F)
            {
                if (bPressed)
                {
                    (void)InOutContext.Camera->ToggleMode();
                    std::printf("相机模式: %s\n", InOutContext.Camera->GetModeName());
                }
                return EKeyOutcome::Handled;
            }

            if (bool* State{FindMoveState(InOutContext, InEvent.key)}; State != nullptr)
            {
                *State = bPressed;
            }

            return EKeyOutcome::Handled;
        }

        /** 处理鼠标按键按下/抬起。 */
        void HandleMouseButton(InputContext& InOutContext, const SDL_MouseButtonEvent& InEvent, bool bPressed)
        {
            if ((InEvent.button == SDL_BUTTON_LEFT) || (InEvent.button == SDL_BUTTON_RIGHT))
            {
                InOutContext.bOrbiting = bPressed;
            }
            else if (InEvent.button == SDL_BUTTON_MIDDLE)
            {
                InOutContext.bPanning = bPressed;
            }

            // 只要还有键按着就保持捕获，全部松开才交还光标。
            SetMouseCaptured(InOutContext, InOutContext.bOrbiting || InOutContext.bPanning);
        }

        /** 处理鼠标移动：拖动时旋转或平移。 */
        void HandleMouseMotion(InputContext& InOutContext,
                               const SDL_MouseMotionEvent& InEvent,
                               int32_t InViewportHeight)
        {
            Scene::Camera& Camera{*InOutContext.Camera};

            if (InOutContext.bOrbiting)
            {
                const float YawDelta{-InEvent.xrel * InOutContext.LookSensitivityRadians};
                const float PitchSign{InOutContext.bInvertY ? 1.0F : -1.0F};
                const float PitchDelta{PitchSign * InEvent.yrel * InOutContext.LookSensitivityRadians};

                if (Camera.GetMode() == Scene::ECameraMode::Fly)
                {
                    Camera.Look(YawDelta, PitchDelta);
                }
                else
                {
                    Camera.Orbit(YawDelta, PitchDelta);
                }
                return;
            }

            if (InOutContext.bPanning && (Camera.GetMode() == Scene::ECameraMode::Orbit))
            {
                Camera.PanPixels(InEvent.xrel, InEvent.yrel, InViewportHeight, InOutContext.PanSensitivity);
            }
        }

        /** 处理滚轮：轨道模式缩放，自由模式调速。 */
        void HandleMouseWheel(InputContext& InOutContext, const SDL_MouseWheelEvent& InEvent)
        {
            constexpr float ZoomBase{1.12F};
            const float Scale{InEvent.y > 0.0F ? (1.0F / ZoomBase) : ZoomBase};

            Scene::Camera& Camera{*InOutContext.Camera};
            Camera.Zoom(Scale);

            // 自由模式下滚轮调的是飞行速度，回报当前值便于判断快慢。
            if (Camera.GetMode() == Scene::ECameraMode::Fly)
            {
                std::printf("飞行速度: %.1f m/s\n", static_cast<double>(Camera.GetMoveSpeed()));
            }
        }

        /** 处理一条鼠标事件；HUD 占用鼠标时忽略，避免拖到面板上时相机跟着动。 */
        void HandleMouseEvent(InputContext& InOutContext, const SDL_Event& InEvent, int32_t InViewportHeight)
        {
            if (InOutContext.bUiCapturesMouse)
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

    /**
 * 处理一帧事件；请求退出时返回 false。
 *
 * @param InViewportHeight 当前绘制区域高度，用于把像素位移换算成世界位移。
 */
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
                const bool bPressed{Event.type == SDL_EVENT_KEY_DOWN};
                if (HandleKeyEvent(InOutContext, Event.key, bPressed) == EKeyOutcome::QuitRequested)
                {
                    return false;
                }
                continue;
            }

            HandleMouseEvent(InOutContext, Event, InViewportHeight);
        }

        return true;
    }

    /**
 * 按当帧按键推进自由相机的飞行。
 *
 * 位移必须按帧步长施加，因此不能放在事件循环里。
 *
 * @param InDeltaSeconds 本帧步长，单位秒。
 */
    void UpdateFlyMovement(InputContext& InOutContext, float InDeltaSeconds)
    {
        if ((InOutContext.Camera == nullptr) || (InOutContext.Camera->GetMode() != Scene::ECameraMode::Fly))
        {
            return;
        }

        const float Forward{(InOutContext.bMoveForward ? 1.0F : 0.0F) - (InOutContext.bMoveBackward ? 1.0F : 0.0F)};
        const float Right{(InOutContext.bMoveRight ? 1.0F : 0.0F) - (InOutContext.bMoveLeft ? 1.0F : 0.0F)};
        const float Up{(InOutContext.bMoveUp ? 1.0F : 0.0F) - (InOutContext.bMoveDown ? 1.0F : 0.0F)};
        const float Sprint{InOutContext.bSprint ? 3.0F : 1.0F};

        InOutContext.Camera->Fly(Forward * Sprint, Right * Sprint, Up * Sprint, InDeltaSeconds);
    }
}  // namespace Cbl::Demo::Core
