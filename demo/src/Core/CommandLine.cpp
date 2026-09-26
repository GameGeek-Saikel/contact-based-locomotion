// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file CommandLine.cpp
// @brief 命令行解析的实现。

#include <Core/CommandLine.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace Cbl::Demo::Core
{
namespace
{
void PrintUsage()
{
    std::printf(
        "CBLDemo - CBL 3D test scene\n"
        "用法: CBLDemo [选项]\n"
        "  --width <n>         窗口宽度，默认 1280\n"
        "  --height <n>        窗口高度，默认 720\n"
        "  --frames <n>        渲染 n 帧后退出，0 表示持续运行\n"
        "  --hidden            以隐藏窗口运行\n"
        "  --no-vsync          关闭垂直同步\n"
        "  --screenshot <路径> 退出前把最后一帧写成 PNG\n"
        "  --gl <主>.<次>      指定 OpenGL 版本，默认 3.3；auto 表示自 4.6 向下回退\n"
        "  --model <路径>      指定 glTF/GLB 模型，默认用资产目录内的 UAL1_Standard.glb\n"
        "  --anim <名称>       指定初始动画，默认 Walk_Loop；none 表示绑定姿势\n"
        "  --anim-speed <倍数> 动画播放倍速，默认 1.0\n"
        "  --cam-distance <n>  观察距离，默认 9\n"
        "  --look-sensitivity <度/像素> 旋转灵敏度，默认 0.35\n"
        "  --pan-sensitivity <倍率>     中键平移灵敏度，默认 1.0\n"
        "  --invert-y          反转垂直旋转方向\n"
        "  --camera-mode <orbit|fly> 初始相机模式，默认 orbit\n"
        "  --debug <列表>      调试可视化开关，逗号分隔：skeleton,joints,axes,probes,trails,all\n"
        "  --no-debug          关闭全部调试可视化\n"
        "  --debug-depth-test  让调试图元参与深度测试（默认画在最上层）\n"
        "  --list-anims        列出模型中的全部动画后退出\n"
        "  --help              显示本帮助\n"
        "\n"
        "\n"
        "\n"
        "交互: 左键/右键拖动 = 旋转（拖动期间捕获光标，旋转无上限）\n"
        "      中键拖动 = 平移（轨道模式）；滚轮 = 缩放 / 调速\n"
        "      F = 切换轨道 / 自由相机\n"
        "      自由模式: W/A/S/D 平移，Q/E 升降，Shift 加速，滚轮调速\n"
        "      Esc = 退出\n");
}
}  // namespace

/// 解析命令行；遇到 --help 或非法参数返回 false。
bool ParseCommandLine(int InArgc, char** InArgv, CommandLine& OutCommandLine)
{
    for (int32_t Index{1}; Index < InArgc; ++Index)
    {
        const char* Argument{InArgv[Index]};

        if (std::strcmp(Argument, "--help") == 0)
        {
            PrintUsage();
            return false;
        }

        if (std::strcmp(Argument, "--hidden") == 0)
        {
            OutCommandLine.bHidden = true;
            continue;
        }

        if (std::strcmp(Argument, "--no-vsync") == 0)
        {
            OutCommandLine.bNoVSync = true;
            continue;
        }

        if (std::strcmp(Argument, "--list-anims") == 0)
        {
            OutCommandLine.bListAnimations = true;
            continue;
        }

        if (std::strcmp(Argument, "--invert-y") == 0)
        {
            OutCommandLine.bInvertY = true;
            continue;
        }

        if (std::strcmp(Argument, "--debug-depth-test") == 0)
        {
            OutCommandLine.bDebugDepthTest = true;
            continue;
        }

        if (std::strcmp(Argument, "--no-debug") == 0)
        {
            OutCommandLine.bDebugEnabled = false;
            continue;
        }

        if (std::strcmp(Argument, "--debug") == 0)
        {
            if ((Index + 1) >= InArgc)
            {
                std::fprintf(stderr, "--debug 需要一个逗号分隔的列表。\n");
                return false;
            }

            const std::string List{InArgv[Index + 1]};
            ++Index;

            OutCommandLine.bDebugEnabled = true;
            OutCommandLine.DebugOptions = Debug::DebugViewOptions{false, false, false, false, false};

            size_t Start{0};
            while (Start <= List.size())
            {
                const size_t Comma{List.find(',', Start)};
                const size_t Length{(Comma == std::string::npos) ? std::string::npos : (Comma - Start)};
                const std::string Token{List.substr(Start, Length)};

                if ((Token == "skeleton") || (Token == "all"))
                {
                    OutCommandLine.DebugOptions.bDrawSkeleton = true;
                }
                if ((Token == "joints") || (Token == "all"))
                {
                    OutCommandLine.DebugOptions.bDrawJoints = true;
                }
                if ((Token == "axes") || (Token == "all"))
                {
                    OutCommandLine.DebugOptions.bDrawAxes = true;
                }
                if ((Token == "probes") || (Token == "all"))
                {
                    OutCommandLine.DebugOptions.bDrawProbes = true;
                }
                if ((Token == "trails") || (Token == "all"))
                {
                    OutCommandLine.DebugOptions.bDrawTrails = true;
                }

                if (Comma == std::string::npos)
                {
                    break;
                }
                Start = Comma + 1;
            }
            continue;
        }

        if (std::strcmp(Argument, "--gl") == 0)
        {
            if ((Index + 1) < InArgc)
            {
                if (std::strcmp(InArgv[Index + 1], "auto") == 0)
                {
                    OutCommandLine.GlMajor = 0;
                    OutCommandLine.GlMinor = 0;
                    ++Index;
                    continue;
                }

                int32_t Major{0};
                int32_t Minor{0};
                if (std::sscanf(InArgv[Index + 1], "%d.%d", &Major, &Minor) == 2)
                {
                    OutCommandLine.GlMajor = Major;
                    OutCommandLine.GlMinor = Minor;
                    ++Index;
                    continue;
                }
            }
            std::fprintf(stderr, "--gl 需要形如 3.3 或 auto 的参数。\n");
            return false;
        }

        const bool bIsModel{std::strcmp(Argument, "--model") == 0};
        const bool bIsAnim{std::strcmp(Argument, "--anim") == 0};
        const bool bIsScreenshot{std::strcmp(Argument, "--screenshot") == 0};
        const bool bIsAnimSpeed{std::strcmp(Argument, "--anim-speed") == 0};
        const bool bIsCameraDistance{std::strcmp(Argument, "--cam-distance") == 0};
        const bool bIsLookSensitivity{std::strcmp(Argument, "--look-sensitivity") == 0};
        const bool bIsPanSensitivity{std::strcmp(Argument, "--pan-sensitivity") == 0};
        const bool bIsCameraMode{std::strcmp(Argument, "--camera-mode") == 0};

        if (bIsModel || bIsAnim || bIsScreenshot || bIsAnimSpeed || bIsCameraDistance || bIsLookSensitivity ||
            bIsPanSensitivity || bIsCameraMode)
        {
            if ((Index + 1) >= InArgc)
            {
                std::fprintf(stderr, "%s 缺少参数。\n", Argument);
                return false;
            }

            const char* Value{InArgv[Index + 1]};
            ++Index;

            if (bIsModel)
            {
                OutCommandLine.ModelPath = Value;
            }
            else if (bIsAnim)
            {
                OutCommandLine.AnimationName = (std::strcmp(Value, "none") == 0) ? nullptr : Value;
            }
            else if (bIsScreenshot)
            {
                OutCommandLine.ScreenshotPath = Value;
            }
            else if (bIsAnimSpeed)
            {
                OutCommandLine.AnimationSpeed = static_cast<float>(std::atof(Value));
            }
            else if (bIsCameraDistance)
            {
                OutCommandLine.CameraDistance = static_cast<float>(std::atof(Value));
            }
            else if (bIsLookSensitivity)
            {
                OutCommandLine.LookSensitivityDegrees = static_cast<float>(std::atof(Value));
            }
            else if (bIsPanSensitivity)
            {
                OutCommandLine.PanSensitivity = static_cast<float>(std::atof(Value));
            }
            else if (std::strcmp(Value, "fly") == 0)
            {
                OutCommandLine.CameraMode = Scene::ECameraMode::Fly;
            }
            else if (std::strcmp(Value, "orbit") != 0)
            {
                std::fprintf(stderr, "--camera-mode 只接受 orbit 或 fly。\n");
                return false;
            }
            continue;
        }

        const bool bIsWidth{std::strcmp(Argument, "--width") == 0};
        const bool bIsHeight{std::strcmp(Argument, "--height") == 0};
        const bool bIsFrames{std::strcmp(Argument, "--frames") == 0};

        if ((bIsWidth || bIsHeight || bIsFrames) && ((Index + 1) < InArgc))
        {
            const int32_t Value{static_cast<int32_t>(std::strtol(InArgv[Index + 1], nullptr, 10))};
            ++Index;

            if (bIsWidth)
            {
                OutCommandLine.Width = Value;
            }
            else if (bIsHeight)
            {
                OutCommandLine.Height = Value;
            }
            else
            {
                OutCommandLine.FrameLimit = Value;
            }
            continue;
        }

        std::fprintf(stderr, "未知参数: %s\n", Argument);
        PrintUsage();
        return false;
    }
    return true;
}
}  // namespace Cbl::Demo::Core
