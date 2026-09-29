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

namespace
{
    namespace Scene = Cbl::Demo::Scene;
    namespace Debug = Cbl::Demo::Debug;

    using CommandLine = Cbl::Demo::Core::CommandLine;

    void PrintUsage()
    {
        std::printf("CBLDemo - CBL 3D test scene\n"
                    "用法: CBLDemo [选项]\n"
                    "  --width <n>         窗口宽度，默认 1280\n"
                    "  --height <n>        窗口高度，默认 720\n"
                    "  --frames <n>        渲染 n 帧后退出，0 表示持续运行\n"
                    "  --auto-walk         每帧注入前行输入（配合 --frames 做无人值守验收）\n"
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
                    "  --debug <列表>      调试可视化开关，逗号分隔：skeleton,joints,axes,probes,trails,rays,\n"
                    "                      collision,support,state,all\n"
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
    enum class ParseOutcome : uint8_t
    {
        // 本解析器不认得该参数，交给下一个。
        NotHandled = 0,

        Handled = 1,

        // 参数非法，应中止解析。
        Failed = 2,
    };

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

    void ParseDebugList(const char* InList, Debug::DebugViewOptions& OutOptions)
    {
        const std::string List{InList};
        size_t Start{0};

        while (Start <= List.size())
        {
            const size_t Comma{List.find(',', Start)};
            const size_t Length{(Comma == std::string::npos) ? std::string::npos : (Comma - Start)};
            const std::string Token{List.substr(Start, Length)};
            const bool All{Token == "all"};

            OutOptions.DrawSkeleton = OutOptions.DrawSkeleton || All || (Token == "skeleton");
            OutOptions.DrawJoints = OutOptions.DrawJoints || All || (Token == "joints");
            OutOptions.DrawAxes = OutOptions.DrawAxes || All || (Token == "axes");
            OutOptions.DrawProbes = OutOptions.DrawProbes || All || (Token == "probes");
            OutOptions.DrawTrails = OutOptions.DrawTrails || All || (Token == "trails");
            // 物理可视化：内核探针球（查询半径 / 物理半径）、支撑与接触点、状态位置坐标系。
            OutOptions.DrawFootRays = OutOptions.DrawFootRays || All || (Token == "rays");
            OutOptions.DrawCollisionSpheres =
                OutOptions.DrawCollisionSpheres || All || (Token == "collision") || (Token == "spheres");
            OutOptions.DrawSupport = OutOptions.DrawSupport || All || (Token == "support");
            OutOptions.DrawStateFrame = OutOptions.DrawStateFrame || All || (Token == "state");

            if (Comma == std::string::npos)
            {
                break;
            }
            Start = Comma + 1;
        }
    }

    [[nodiscard]] ParseOutcome ParseFlag(const char* InArgument, CommandLine& OutCommandLine)
    {
        if (std::strcmp(InArgument, "--hidden") == 0)
        {
            OutCommandLine.Hidden = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--auto-walk") == 0)
        {
            // 无参数形式：此后所有帧都注入前行输入。
            OutCommandLine.AutoWalkFrames = 2147483647;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-vsync") == 0)
        {
            OutCommandLine.NoVSync = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--list-anims") == 0)
        {
            OutCommandLine.ListAnimationsRequested = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--invert-y") == 0)
        {
            OutCommandLine.InvertY = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--debug-depth-test") == 0)
        {
            OutCommandLine.DebugDepthTest = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-debug") == 0)
        {
            OutCommandLine.DebugEnabled = false;
            return ParseOutcome::Handled;
        }

        return ParseOutcome::NotHandled;
    }

    [[nodiscard]] ParseOutcome ParseDebugOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
    {
        if (std::strcmp(InOutCursor.Argument, "--debug") != 0)
        {
            return ParseOutcome::NotHandled;
        }

        const char* Value{TakeValue(InOutCursor)};
        if (Value == nullptr)
        {
            return ParseOutcome::Failed;
        }

        OutCommandLine.DebugEnabled = true;
        // 先全关，再由列表逐项打开：这样 `--debug skeleton` 的语义就是"只画骨架"，
        // 不会因为结构体新增字段而意外继承默认值。
        OutCommandLine.DebugOptions.DrawSkeleton = false;
        OutCommandLine.DebugOptions.DrawJoints = false;
        OutCommandLine.DebugOptions.DrawAxes = false;
        OutCommandLine.DebugOptions.DrawProbes = false;
        OutCommandLine.DebugOptions.DrawTrails = false;
        OutCommandLine.DebugOptions.DrawFootRays = false;
        OutCommandLine.DebugOptions.DrawCollisionSpheres = false;
        OutCommandLine.DebugOptions.DrawSupport = false;
        OutCommandLine.DebugOptions.DrawStateFrame = false;
        ParseDebugList(Value, OutCommandLine.DebugOptions);
        return ParseOutcome::Handled;
    }

    [[nodiscard]] ParseOutcome ParseGlVersion(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
    {
        if (std::strcmp(InOutCursor.Argument, "--gl") != 0)
        {
            return ParseOutcome::NotHandled;
        }

        const char* Value{TakeValue(InOutCursor)};
        if (Value == nullptr)
        {
            return ParseOutcome::Failed;
        }

        if (std::strcmp(Value, "auto") == 0)
        {
            OutCommandLine.GlMajor = 0;
            OutCommandLine.GlMinor = 0;
            return ParseOutcome::Handled;
        }

        int32_t Major{0};
        int32_t Minor{0};
        if (std::sscanf(Value, "%d.%d", &Major, &Minor) != 2)
        {
            std::fprintf(stderr, "--gl 需要形如 3.3 或 auto 的参数。\n");
            return ParseOutcome::Failed;
        }

        OutCommandLine.GlMajor = Major;
        OutCommandLine.GlMinor = Minor;
        return ParseOutcome::Handled;
    }

    [[nodiscard]] ParseOutcome ParseStringOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
    {
        const char* Argument{InOutCursor.Argument};

        const bool IsModel{std::strcmp(Argument, "--model") == 0};
        const bool IsAnim{std::strcmp(Argument, "--anim") == 0};
        const bool IsScreenshot{std::strcmp(Argument, "--screenshot") == 0};
        const bool IsCameraMode{std::strcmp(Argument, "--camera-mode") == 0};

        if (!(IsModel || IsAnim || IsScreenshot || IsCameraMode))
        {
            return ParseOutcome::NotHandled;
        }

        const char* Value{TakeValue(InOutCursor)};
        if (Value == nullptr)
        {
            return ParseOutcome::Failed;
        }

        if (IsModel)
        {
            OutCommandLine.ModelPath = Value;
            return ParseOutcome::Handled;
        }

        if (IsScreenshot)
        {
            OutCommandLine.ScreenshotPath = Value;
            return ParseOutcome::Handled;
        }

        if (IsAnim)
        {
            OutCommandLine.AnimationName = (std::strcmp(Value, "none") == 0) ? nullptr : Value;
            return ParseOutcome::Handled;
        }

        if (std::strcmp(Value, "fly") == 0)
        {
            OutCommandLine.CameraMode = Scene::CameraMode::Fly;
            return ParseOutcome::Handled;
        }

        if (std::strcmp(Value, "orbit") == 0)
        {
            OutCommandLine.CameraMode = Scene::CameraMode::Orbit;
            return ParseOutcome::Handled;
        }

        std::fprintf(stderr, "--camera-mode 只接受 orbit 或 fly。\n");
        return ParseOutcome::Failed;
    }

    [[nodiscard]] ParseOutcome ParseFloatOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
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
            return ParseOutcome::NotHandled;
        }

        const char* Value{TakeValue(InOutCursor)};
        if (Value == nullptr)
        {
            return ParseOutcome::Failed;
        }

        *Target = static_cast<float>(std::atof(Value));
        return ParseOutcome::Handled;
    }

    [[nodiscard]] ParseOutcome ParseIntegerOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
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
            return ParseOutcome::NotHandled;
        }

        const char* Value{TakeValue(InOutCursor)};
        if (Value == nullptr)
        {
            return ParseOutcome::Failed;
        }

        *Target = static_cast<int32_t>(std::strtol(Value, nullptr, 10));
        return ParseOutcome::Handled;
    }

    [[nodiscard]] ParseOutcome TryParseArgument(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
    {
        const ParseOutcome FlagOutcome{ParseFlag(InOutCursor.Argument, OutCommandLine)};
        if (FlagOutcome != ParseOutcome::NotHandled)
        {
            return FlagOutcome;
        }

        const ParseOutcome DebugOutcome{ParseDebugOption(InOutCursor, OutCommandLine)};
        if (DebugOutcome != ParseOutcome::NotHandled)
        {
            return DebugOutcome;
        }

        const ParseOutcome GlOutcome{ParseGlVersion(InOutCursor, OutCommandLine)};
        if (GlOutcome != ParseOutcome::NotHandled)
        {
            return GlOutcome;
        }

        const ParseOutcome StringOutcome{ParseStringOption(InOutCursor, OutCommandLine)};
        if (StringOutcome != ParseOutcome::NotHandled)
        {
            return StringOutcome;
        }

        const ParseOutcome FloatOutcome{ParseFloatOption(InOutCursor, OutCommandLine)};
        if (FloatOutcome != ParseOutcome::NotHandled)
        {
            return FloatOutcome;
        }

        return ParseIntegerOption(InOutCursor, OutCommandLine);
    }
}  // namespace

namespace Cbl::Demo::Core
{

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

            const ParseOutcome Outcome{TryParseArgument(Cursor, OutCommandLine)};
            if (Outcome == ParseOutcome::Failed)
            {
                return false;
            }

            if (Outcome == ParseOutcome::Handled)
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
