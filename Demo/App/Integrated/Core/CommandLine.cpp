// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CommandLine.cpp
 * @brief 命令行解析的实现。
 */

#include <Integrated/Core/CommandLine.h>

#include <Demo/Kit/Scene/SceneCollision.h>

#include <cctype>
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
                    "  --input <键列表>    注入脚本化输入，逗号分隔：W,S,A,D,Q,E,Shift,none\n"
                    "                      例如 --input W、--input W,D、--input W --input-seconds 4\n"
                    "  --input-seconds <s> 脚本化输入的按住时长；<= 0 或省略表示全程按住\n"
                    "  --auto-walk         --input W 的等价简写（配合 --frames 做无人值守验收）\n"
                    "  --ground <材质>     把全部地面材质统一成一种（验收用）：\n"
                    "                      asphalt,wetgrass,sand,ice,structure\n"
                    "  --hidden            以隐藏窗口运行\n"
                    "  --no-vsync          关闭垂直同步\n"
                    "  --screenshot <路径> 退出前把最后一帧写成 PNG\n"
                    "  --gl <主>.<次>      指定 OpenGL 版本，默认 3.3；auto 表示自 4.6 向下回退\n"
                    "  --model <路径>      指定 glTF/GLB 模型，默认用资产目录内的 UAL1.glb\n"
                    "  --anim <名称>       指定初始动画，默认 Idle_Loop；none 表示绑定姿势\n"
                    "  --anim-switch       按 |v| 切换 Idle/Walk（冲刺用 Sprint）片段并把播放率"
                    "设为 |v|/参考速度\n"
                    "                      （默认开启，本开关等价于默认）\n"
                    "  --no-anim-switch    关闭步态切换，退回固定片段 + 固定倍速（逃生口 / 对比用）\n"
                    "  --measure-gait      测量步态片段的 authoring 速度后退出（不需要窗口）\n"
                    "  --mm                启用动画运行时 Motion Matching（默认开启）\n"
                    "  --no-mm             关闭 Motion Matching（等价于 legacy 步态切换）\n"
                    "  --trace-mm          逐物理步打印 MM 片段/帧/代价/脚锁/根偏移/质量标记\n"
                    "  --strafe            锁定角色朝向，用 A/D/S 演示侧移/后退/转向数据库\n"
                    "  --camera-relative   WASD 相对角色/相机前向（默认），A/D/S 自然侧移/后退\n"
                    "  --world-relative    WASD 使用地图绝对轴（旧行为）\n"
                    "  --trace-height      逐帧打印状态高度与当前片段（验收切换时身高是否跳动）\n"
                    "  --both-feet         实验：脚部包含体切成 role=Both（默认关闭，实测不达验收）\n"
                    "  --trace-velocity    逐物理步打印 |v| / 意图 / 主动与被动冲量（验收松键减速）\n"
                    "  --trace-contacts    逐帧打印内核接触点与 debug 足端射线的高度（验收两个数据源一致）\n"
                    "  --spawn <x>,<z>     初始水平位置，Demo 系米坐标；高度由场景向下射线给出（验收用）\n"
                    "  --anim-speed <倍数> 动画播放倍速，默认 1.0\n"
                    "  --cam-distance <n>  观察距离，默认 9\n"
                    "  --cam-yaw <度>      轨道相机偏航角，默认 48.7\n"
                    "  --cam-pitch <度>    轨道相机俯仰角，默认 18.3；0 = 水平地平线\n"
                    "  --cam-target-height <m> 注视点相对模型原点（脚底）的高度，默认胸口\n"
                    "  --look-sensitivity <度/像素> 旋转灵敏度，默认 0.35\n"
                    "  --pan-sensitivity <倍率>     中键平移灵敏度，默认 1.0\n"
                    "  --invert-y          反转垂直旋转方向\n"
                    "  --camera-mode <orbit|fly> 初始相机模式，默认 orbit\n"
                    "  --debug <列表>      调试可视化开关，逗号分隔：skeleton,joints,axes,probes,trails,rays,\n"
                    "                      collision,support,state,mm,all；--mm 时青色=查询预测，琥珀=候选未来\n"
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
            OutOptions.DrawCollisionBoxes =
                OutOptions.DrawCollisionBoxes || All || (Token == "collision") || (Token == "boxes");
            OutOptions.DrawContainment =
                OutOptions.DrawContainment || All || (Token == "collision") || (Token == "containment");
            OutOptions.DrawSupport = OutOptions.DrawSupport || All || (Token == "support");
            OutOptions.DrawStateFrame = OutOptions.DrawStateFrame || All || (Token == "state");
            OutOptions.DrawMotionMatching =
                OutOptions.DrawMotionMatching || All || (Token == "mm") || (Token == "motion");

            if (Comma == std::string::npos)
            {
                break;
            }
            Start = Comma + 1;
        }
    }

    /**
     * @brief 解析 @c --input 的键列表，写进 @p InOutScripted 的按键位。
     *
     * 只重置按键位、不动 @c HoldSeconds：@c --input 与 @c --input-seconds 的先后顺序因此无关。
     * 大小写与空白都容忍（@c "w, d" 与 @c "W,D" 等价）。
     */
    void ParseInputList(const char* InList, CommandLine::ScriptedInput& InOutScripted)
    {
        InOutScripted.Active = true;
        InOutScripted.Keys = InList;
        InOutScripted.Forward = false;
        InOutScripted.Backward = false;
        InOutScripted.Left = false;
        InOutScripted.Right = false;
        InOutScripted.Up = false;
        InOutScripted.Down = false;
        InOutScripted.Sprint = false;

        const std::string List{InList};
        size_t Start{0};
        while (Start <= List.size())
        {
            const size_t Comma{List.find(',', Start)};
            const size_t Length{(Comma == std::string::npos) ? std::string::npos : (Comma - Start)};
            std::string Token;
            for (char Character : List.substr(Start, Length))
            {
                if ((Character == ' ') || (Character == '\t'))
                {
                    continue;
                }
                Token.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(Character))));
            }

            if (Token == "W")
            {
                InOutScripted.Forward = true;
            }
            else if (Token == "S")
            {
                InOutScripted.Backward = true;
            }
            else if (Token == "A")
            {
                InOutScripted.Left = true;
            }
            else if (Token == "D")
            {
                InOutScripted.Right = true;
            }
            else if (Token == "E")
            {
                InOutScripted.Up = true;
            }
            else if (Token == "Q")
            {
                InOutScripted.Down = true;
            }
            else if (Token == "SHIFT")
            {
                InOutScripted.Sprint = true;
            }
            else if (Token == "NONE")
            {
                // 显式清空：与"不给 --input"同义，便于脚本里条件性传参。
                InOutScripted.Active = false;
            }
            else if (!Token.empty())
            {
                std::fprintf(stderr, "--input 无法识别键 \"%s\"（支持 W/S/A/D/Q/E/Shift/none）。\n", Token.c_str());
            }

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
            // 等价简写：--input W（无 --input-seconds 时表示全程按住）。
            ParseInputList("W", OutCommandLine.Scripted);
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
        if (std::strcmp(InArgument, "--anim-switch") == 0)
        {
            // ★⑤ 步态片段切换：默认已开启，本开关是显式开启（等价于默认）。
            OutCommandLine.GaitSwitch = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-anim-switch") == 0)
        {
            // 逃生口：退回固定片段 + 固定倍速（旧行为），用于对比 / 回归。
            OutCommandLine.GaitSwitch = false;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--measure-gait") == 0)
        {
            OutCommandLine.MeasureGaitRequested = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--mm") == 0)
        {
            OutCommandLine.MotionMatching = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-mm") == 0)
        {
            OutCommandLine.MotionMatching = false;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-mm") == 0)
        {
            OutCommandLine.TraceMotionMatching = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--strafe") == 0)
        {
            OutCommandLine.StrafeMode = true;
            OutCommandLine.CameraRelative = false;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--world-relative") == 0)
        {
            OutCommandLine.CameraRelative = false;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--camera-relative") == 0)
        {
            OutCommandLine.CameraRelative = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--both-feet") == 0)
        {
            OutCommandLine.BothFeet = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--capsule-containment") == 0)
        {
            OutCommandLine.CapsuleContainment = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--capsule-both") == 0)
        {
            // E-A1：只把躯干胶囊从 Containment 改成 Both（其余不动）。
            OutCommandLine.CapsuleBoth = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--capsule-kind-knee") == 0)
        {
            // E-A2：把躯干胶囊的 contactKind 从 Hip 改成参与 §9.7 地面判定集合的 Knee。
            OutCommandLine.CapsuleKindKnee = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--both-no-trunk") == 0)
        {
            OutCommandLine.BothNoTrunk = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--both-trunk-attached") == 0)
        {
            OutCommandLine.BothTrunkAttached = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-height") == 0)
        {
            OutCommandLine.TraceHeight = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-velocity") == 0)
        {
            OutCommandLine.TraceVelocity = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--dynamic-capsule") == 0)
        {
            OutCommandLine.DynamicCapsule = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-snap-to-ground") == 0)
        {
            OutCommandLine.SnapToGround = false;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--normal-from-kinematics") == 0)
        {
            OutCommandLine.NormalFromKinematics = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--no-capsule") == 0)
        {
            OutCommandLine.NoCapsule = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--dynamic-capsule") == 0)
        {
            OutCommandLine.DynamicCapsule = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-coupling") == 0)
        {
            OutCommandLine.TraceCoupling = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-foot-slip") == 0)
        {
            OutCommandLine.TraceFootSlip = true;
            return ParseOutcome::Handled;
        }
        if (std::strcmp(InArgument, "--trace-contacts") == 0)
        {
            OutCommandLine.TraceContacts = true;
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
        OutCommandLine.DebugOptions.DrawMotionMatching = false;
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

    /** @return 把 @c --ground 的名字解析成材质；无法识别时返回 false。 */
    [[nodiscard]] bool ParseGroundMaterial(const char* InValue, Scene::SurfaceMaterial& OutMaterial) noexcept
    {
        if (std::strcmp(InValue, "asphalt") == 0)
        {
            OutMaterial = Scene::SurfaceMaterial::Asphalt;
            return true;
        }
        if ((std::strcmp(InValue, "wetgrass") == 0) || (std::strcmp(InValue, "wet-grass") == 0))
        {
            OutMaterial = Scene::SurfaceMaterial::WetGrass;
            return true;
        }
        if (std::strcmp(InValue, "sand") == 0)
        {
            OutMaterial = Scene::SurfaceMaterial::Sand;
            return true;
        }
        if (std::strcmp(InValue, "ice") == 0)
        {
            OutMaterial = Scene::SurfaceMaterial::Ice;
            return true;
        }
        if (std::strcmp(InValue, "structure") == 0)
        {
            OutMaterial = Scene::SurfaceMaterial::Structure;
            return true;
        }
        return false;
    }

    [[nodiscard]] ParseOutcome ParseStringOption(ParseCursor& InOutCursor, CommandLine& OutCommandLine)
    {
        const char* Argument{InOutCursor.Argument};

        const bool IsModel{std::strcmp(Argument, "--model") == 0};
        const bool IsAnim{std::strcmp(Argument, "--anim") == 0};
        const bool IsScreenshot{std::strcmp(Argument, "--screenshot") == 0};
        const bool IsCameraMode{std::strcmp(Argument, "--camera-mode") == 0};
        const bool IsInput{std::strcmp(Argument, "--input") == 0};
        const bool IsGround{std::strcmp(Argument, "--ground") == 0};
        const bool IsSpawn{std::strcmp(Argument, "--spawn") == 0};

        if (!(IsModel || IsAnim || IsScreenshot || IsCameraMode || IsInput || IsGround || IsSpawn))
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

        if (IsInput)
        {
            ParseInputList(Value, OutCommandLine.Scripted);
            return ParseOutcome::Handled;
        }

        if (IsGround)
        {
            Scene::SurfaceMaterial material{Scene::SurfaceMaterial::Asphalt};
            if (!ParseGroundMaterial(Value, material))
            {
                std::fprintf(stderr, "--ground 只接受 asphalt / wetgrass / sand / ice / structure。\n");
                return ParseOutcome::Failed;
            }
            OutCommandLine.GroundMaterialIndex = static_cast<int32_t>(material);
            return ParseOutcome::Handled;
        }

        if (IsSpawn)
        {
            float x{0.0F};
            float z{0.0F};
            if (std::sscanf(Value, "%f,%f", &x, &z) != 2)
            {
                std::fprintf(stderr, "--spawn 需要形如 x,z 的 Demo 系米坐标，例如 --spawn -14.6,4.0。\n");
                return ParseOutcome::Failed;
            }
            OutCommandLine.SpawnXMeters = x;
            OutCommandLine.SpawnZMeters = z;
            OutCommandLine.SpawnSet = true;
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
        else if (std::strcmp(Argument, "--cam-yaw") == 0)
        {
            Target = &OutCommandLine.CameraYawDegrees;
        }
        else if (std::strcmp(Argument, "--cam-pitch") == 0)
        {
            Target = &OutCommandLine.CameraPitchDegrees;
        }
        else if (std::strcmp(Argument, "--cam-target-height") == 0)
        {
            Target = &OutCommandLine.CameraTargetHeightMeters;
        }
        else if (std::strcmp(Argument, "--input-seconds") == 0)
        {
            Target = &OutCommandLine.Scripted.HoldSeconds;
        }
        else if (std::strcmp(Argument, "--fixed-dt") == 0)
        {
            Target = &OutCommandLine.FixedDeltaSeconds;
        }
        else if (std::strcmp(Argument, "--step-max") == 0)
        {
            Target = &OutCommandLine.StepMaxMeters;
        }
        else if (std::strcmp(Argument, "--step-over") == 0)
        {
            Target = &OutCommandLine.StepOverMeters;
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
        if ((std::strcmp(Argument, "--cam-yaw") == 0) || (std::strcmp(Argument, "--cam-pitch") == 0))
        {
            OutCommandLine.CameraAnglesSet = true;
        }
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
        else if (std::strcmp(Argument, "--trace-budget") == 0)
        {
            // E-A 只读诊断：按子体索引打印其在 ContactBudget 里的处境（GateOpen / N_k / 摩擦锥）。
            Target = &OutCommandLine.TraceBudgetProbe;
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
