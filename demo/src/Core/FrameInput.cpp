// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file FrameInput.cpp
// @brief 每帧输入处理的实现。

#include <Core/FrameInput.h>

#include <cstdio>

namespace Cbl::Demo::Core
{
namespace
{
/// 开启或关闭相对鼠标模式。
///
/// 拖动期间必须捕获光标：否则光标一旦碰到窗口或屏幕边缘旋转就会中断，
/// 手感会退化成触摸屏式的有限拖动。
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

/// 处理一帧事件；请求退出时返回 false。
///
/// @param InViewportHeight 当前绘制区域高度，用于把像素位移换算成世界位移。
bool PumpEvents(InputContext& InOutContext, int32_t InViewportHeight)
{
    if (InOutContext.Camera == nullptr)
    {
        return true;
    }

    Scene::Camera& Camera{*InOutContext.Camera};

    SDL_Event Event{};
    while (SDL_PollEvent(&Event))
    {
        if (InOutContext.Overlay != nullptr)
        {
            InOutContext.Overlay->ProcessEvent(Event);
        }

        switch (Event.type)
        {
            case SDL_EVENT_QUIT:
                return false;

            case SDL_EVENT_KEY_DOWN:
            case SDL_EVENT_KEY_UP:
            {
                const bool bPressed{Event.type == SDL_EVENT_KEY_DOWN};

                switch (Event.key.key)
                {
                    case SDLK_ESCAPE:
                        if (bPressed)
                        {
                            return false;
                        }
                        break;

                    case SDLK_F:
                        if (bPressed)
                        {
                            (void)Camera.ToggleMode();
                            std::printf("相机模式: %s\n", Camera.GetModeName());
                        }
                        break;

                    case SDLK_W:
                        InOutContext.bMoveForward = bPressed;
                        break;
                    case SDLK_S:
                        InOutContext.bMoveBackward = bPressed;
                        break;
                    case SDLK_A:
                        InOutContext.bMoveLeft = bPressed;
                        break;
                    case SDLK_D:
                        InOutContext.bMoveRight = bPressed;
                        break;
                    case SDLK_E:
                        InOutContext.bMoveUp = bPressed;
                        break;
                    case SDLK_Q:
                        InOutContext.bMoveDown = bPressed;
                        break;
                    case SDLK_LSHIFT:
                    case SDLK_RSHIFT:
                        InOutContext.bSprint = bPressed;
                        break;

                    default:
                        break;
                }
                break;
            }

            case SDL_EVENT_MOUSE_BUTTON_DOWN:
                if (InOutContext.bUiCapturesMouse)
                {
                    break;
                }

                if ((Event.button.button == SDL_BUTTON_LEFT) || (Event.button.button == SDL_BUTTON_RIGHT))
                {
                    InOutContext.bOrbiting = true;
                }
                else if (Event.button.button == SDL_BUTTON_MIDDLE)
                {
                    InOutContext.bPanning = true;
                }
                SetMouseCaptured(InOutContext, true);
                break;

            case SDL_EVENT_MOUSE_BUTTON_UP:
                if ((Event.button.button == SDL_BUTTON_LEFT) || (Event.button.button == SDL_BUTTON_RIGHT))
                {
                    InOutContext.bOrbiting = false;
                }
                else if (Event.button.button == SDL_BUTTON_MIDDLE)
                {
                    InOutContext.bPanning = false;
                }

                if (!InOutContext.bOrbiting && !InOutContext.bPanning)
                {
                    SetMouseCaptured(InOutContext, false);
                }
                break;

            case SDL_EVENT_MOUSE_MOTION:
                if (InOutContext.bUiCapturesMouse)
                {
                    break;
                }

                if (InOutContext.bOrbiting)
                {
                    const float YawDelta{-Event.motion.xrel * InOutContext.LookSensitivityRadians};
                    const float PitchSign{InOutContext.bInvertY ? 1.0F : -1.0F};
                    const float PitchDelta{PitchSign * Event.motion.yrel * InOutContext.LookSensitivityRadians};

                    if (Camera.GetMode() == Scene::ECameraMode::Fly)
                    {
                        Camera.Look(YawDelta, PitchDelta);
                    }
                    else
                    {
                        Camera.Orbit(YawDelta, PitchDelta);
                    }
                }
                else if (InOutContext.bPanning && (Camera.GetMode() == Scene::ECameraMode::Orbit))
                {
                    Camera.PanPixels(
                        Event.motion.xrel, Event.motion.yrel, InViewportHeight, InOutContext.PanSensitivity);
                }
                break;

            case SDL_EVENT_MOUSE_WHEEL:
            {
                if (InOutContext.bUiCapturesMouse)
                {
                    break;
                }

                constexpr float ZoomBase{1.12F};
                const float Scale{Event.wheel.y > 0.0F ? (1.0F / ZoomBase) : ZoomBase};
                Camera.Zoom(Scale);

                // 自由模式下滚轮调的是飞行速度，回报当前值便于判断快慢。
                if (Camera.GetMode() == Scene::ECameraMode::Fly)
                {
                    std::printf("飞行速度: %.1f m/s\n", static_cast<double>(Camera.GetMoveSpeed()));
                }
                break;
            }

            default:
                break;
        }
    }
    return true;
}

/// 按当帧按键推进自由相机的飞行。
///
/// 位移必须按帧步长施加，因此不能放在事件循环里。
///
/// @param InDeltaSeconds 本帧步长，单位秒。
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
