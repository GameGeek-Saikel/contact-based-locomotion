// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CommandLine.cpp
 * @brief 命令行解析的实现。
 */

#include <Core/CommandLine.h>

#include <cstdint>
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
            std::printf("CBLDemo - CBL 3D test scene\n"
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

    namespace
    {
        /** 一个参数的解析结果。 */
        enum class EParseOutcome : uint8_t
        {
            // 本解析器不认得该参数，交给下一个。
            NotHandled = 0,

            // 已消费该参数。
            Handled = 1,

            // 参数非法，应中止解析。
            Failed = 2,
        };

        /** 解析游标：当前参数位置与上下文。 */
        struct ParseCursor
        {
            int32_t Index{1};
            int32_t Argc{0};
            char** Argv{nullptr};
            const char* Argument{nullptr};
        };

        /** 取下一个参数作为取值；缺失时打印错误并返回 nullptr。 */
        [[nodiscard]] const char* TakeValue(ParseCursor& InOutCursor)
        {
            if ((InOutCursor.Index + 1) >= InOutCursor.Argc)
            {
                std::fprintf(stderr, "%s 缺少参数。\n", InOutCursor.Argument);
                return nullptr;
            }

            ++InOutCursor.Index;
            return InOutCursor.Argv[InOutCursor.Index];
        }

        /** 解析 --debug 的逗号分隔列表。 */
        void ParseDebugList(const char* InList, Debug::DebugViewOptions& OutOptions)
        {
            const std::string List{InList};
            size_t Start{0};

            while (Start <= List.size())
            {
                const size_t Comma{List.find(',', Start)};
                const size_t Length{(Comma == std::string::npos) ? std::string::npos : (Comma - Start)};
                const std::string Token{List.substr(Start, Length)};
                const bool bAll{Token == "all"};

                OutOptions.bDrawSkeleton = OutOptions.bDrawSkeleton || bAll || (Token == "skeleton");
                OutOptions.bDrawJoints = OutOptions.bDrawJoints || bAll || (Token == "joints");
                OutOptions.bDrawAxes = OutOptions.bDrawAxes || bAll || (Token == "axes");
                OutOptions.bDrawProbes = OutOptions.bDrawProbes || bAll || (Token == "probes");
                OutOptions.bDrawTrails = OutOptions.bDrawTrails || bAll || (Token == "trails");

                if (Comma == std::string::npos)
                {
                    break;
                }
                Start = Comma + 1;
            }
        }

        /** 处理不带取值的开关。 */
        [[nodiscard]] EParseOutcome ParseFlag(const char* InArgument, CommandLine& OutCommandLine)
        {
            if (std::strcmp(InArgument, "--hidden") == 0)
            {
                OutCommandLine.bHidden = true;
                return EParseOutcome::Handled;
            }
            if (std::strcmp(InArgument, "--no-vsync") == 0)
            {
                OutCommandLine.bNoVSync = true;
                return EParseOutcome::Handled;
            }
            if (std::strcmp(InArgument, "--list-anims") == 0)
            {
                OutCommandLine.bListAnimations = true;
                return EParseOutcome::Handled;
            }
            if (std::strcmp(InArgument, "--invert-y") == 0)
            {
                OutCommandLine.bInvertY = true;
                return EParseOutcome::Handled;
            }
            if (std::strcmp(InArgument, "--debug-depth-test") == 0)
            {
                OutCommandLine.bDebugDepthTest = true;
                return EParseOutcome::Handled;
            }
            if (std::strcmp(InArgument, "--no-debug") == 0)
            {
                OutCommandLine.bDebugEnabled = false;
                return EParseOutcome::Handled;
            }

            return EParseOutcome::NotHandled;
        }

        /** 处理 --debug。 */
        [[nodiscard]] EParseOutcome ParseDebugOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            if (std::strcmp(InOutCursor.Argument, "--debug") != 0)
            {
                return EParseOutcome::NotHandled;
            }

            const char* Value{TakeValue(InOutCursor)};
            if (Value == nullptr)
            {
                return EParseOutcome::Failed;
            }

            OutCommandLine.bDebugEnabled = true;
            OutCommandLine.DebugOptions = Debug::DebugViewOptions{false, false, false, false, false};
            ParseDebugList(Value, OutCommandLine.DebugOptions);
            return EParseOutcome::Handled;
        }

        /** 处理 --gl。 */
        [[nodiscard]] EParseOutcome ParseGlVersion(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            if (std::strcmp(InOutCursor.Argument, "--gl") != 0)
            {
                return EParseOutcome::NotHandled;
            }

            const char* Value{TakeValue(InOutCursor)};
            if (Value == nullptr)
            {
                return EParseOutcome::Failed;
            }

            if (std::strcmp(Value, "auto") == 0)
            {
                OutCommandLine.GlMajor = 0;
                OutCommandLine.GlMinor = 0;
                return EParseOutcome::Handled;
            }

            int32_t Major{0};
            int32_t Minor{0};
            if (std::sscanf(Value, "%d.%d", &Major, &Minor) != 2)
            {
                std::fprintf(stderr, "--gl 需要形如 3.3 或 auto 的参数。\n");
                return EParseOutcome::Failed;
            }

            OutCommandLine.GlMajor = Major;
            OutCommandLine.GlMinor = Minor;
            return EParseOutcome::Handled;
        }

        /** 处理取字符串值的选项。 */
        [[nodiscard]] EParseOutcome ParseStringOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            const char* Argument{InOutCursor.Argument};

            const bool bIsModel{std::strcmp(Argument, "--model") == 0};
            const bool bIsAnim{std::strcmp(Argument, "--anim") == 0};
            const bool bIsScreenshot{std::strcmp(Argument, "--screenshot") == 0};
            const bool bIsCameraMode{std::strcmp(Argument, "--camera-mode") == 0};

            if (!(bIsModel || bIsAnim || bIsScreenshot || bIsCameraMode))
            {
                return EParseOutcome::NotHandled;
            }

            const char* Value{TakeValue(InOutCursor)};
            if (Value == nullptr)
            {
                return EParseOutcome::Failed;
            }

            if (bIsModel)
            {
                OutCommandLine.ModelPath = Value;
                return EParseOutcome::Handled;
            }

            if (bIsScreenshot)
            {
                OutCommandLine.ScreenshotPath = Value;
                return EParseOutcome::Handled;
            }

            if (bIsAnim)
            {
                OutCommandLine.AnimationName = (std::strcmp(Value, "none") == 0) ? nullptr : Value;
                return EParseOutcome::Handled;
            }

            if (std::strcmp(Value, "fly") == 0)
            {
                OutCommandLine.CameraMode = Scene::ECameraMode::Fly;
                return EParseOutcome::Handled;
            }

            if (std::strcmp(Value, "orbit") == 0)
            {
                OutCommandLine.CameraMode = Scene::ECameraMode::Orbit;
                return EParseOutcome::Handled;
            }

            std::fprintf(stderr, "--camera-mode 只接受 orbit 或 fly。\n");
            return EParseOutcome::Failed;
        }

        /** 处理取浮点值的选项。 */
        [[nodiscard]] EParseOutcome ParseFloatOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            const char* Argument{InOutCursor.Argument};

            float* Target{nullptr};
            if (std::strcmp(Argument, "--anim-speed") == 0)
            {
                Target = &OutCommandLine.AnimationSpeed;
            }
            else if (std::strcmp(Argument, "--cam-distance") == 0)
            {
                Target = &OutCommandLine.CameraDistance;
            }
            else if (std::strcmp(Argument, "--look-sensitivity") == 0)
            {
                Target = &OutCommandLine.LookSensitivityDegrees;
            }
            else if (std::strcmp(Argument, "--pan-sensitivity") == 0)
            {
                Target = &OutCommandLine.PanSensitivity;
            }
            else
            {
                return EParseOutcome::NotHandled;
            }

            const char* Value{TakeValue(InOutCursor)};
            if (Value == nullptr)
            {
                return EParseOutcome::Failed;
            }

            *Target = static_cast<float>(std::atof(Value));
            return EParseOutcome::Handled;
        }

        /** 处理取整数值的选项。 */
        [[nodiscard]] EParseOutcome ParseIntegerOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            const char* Argument{InOutCursor.Argument};

            int32_t* Target{nullptr};
            if (std::strcmp(Argument, "--width") == 0)
            {
                Target = &OutCommandLine.Width;
            }
            else if (std::strcmp(Argument, "--height") == 0)
            {
                Target = &OutCommandLine.Height;
            }
            else if (std::strcmp(Argument, "--frames") == 0)
            {
                Target = &OutCommandLine.FrameLimit;
            }
            else
            {
                return EParseOutcome::NotHandled;
            }

            const char* Value{TakeValue(InOutCursor)};
            if (Value == nullptr)
            {
                return EParseOutcome::Failed;
            }

            *Target = static_cast<int32_t>(std::strtol(Value, nullptr, 10));
            return EParseOutcome::Handled;
        }

        /** 依次尝试各个解析器。 */
        [[nodiscard]] EParseOutcome TryParseArgument(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
        {
            const EParseOutcome FlagOutcome{ParseFlag(InOutCursor.Argument, OutCommandLine)};
            if (FlagOutcome != EParseOutcome::NotHandled)
            {
                return FlagOutcome;
            }

            const EParseOutcome DebugOutcome{ParseDebugOption(InOutCursor, OutCommandLine)};
            if (DebugOutcome != EParseOutcome::NotHandled)
            {
                return DebugOutcome;
            }

            const EParseOutcome GlOutcome{ParseGlVersion(InOutCursor, OutCommandLine)};
            if (GlOutcome != EParseOutcome::NotHandled)
            {
                return GlOutcome;
            }

            const EParseOutcome StringOutcome{ParseStringOption(InOutCursor, OutCommandLine)};
            if (StringOutcome != EParseOutcome::NotHandled)
            {
                return StringOutcome;
            }

            const EParseOutcome FloatOutcome{ParseFloatOption(InOutCursor, OutCommandLine)};
            if (FloatOutcome != EParseOutcome::NotHandled)
            {
                return FloatOutcome;
            }

            return ParseIntegerOption(InOutCursor, OutCommandLine);
        }
    }  // namespace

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

            ParseCursor Cursor{};
            Cursor.Index = Index;
            Cursor.Argc = InArgc;
            Cursor.Argv = InArgv;
            Cursor.Argument = Argument;

            const EParseOutcome Outcome{TryParseArgument(Cursor, OutCommandLine)};
            if (Outcome == EParseOutcome::Failed)
            {
                return false;
            }

            if (Outcome == EParseOutcome::Handled)
            {
                Index = Cursor.Index;
                continue;
            }

            std::fprintf(stderr, "未知参数: %s\n", Argument);
            PrintUsage();
            return false;
        }

        return true;
    }
}  // namespace Cbl::Demo::Core
