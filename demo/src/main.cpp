// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file main.cpp
// @brief 3D 测试场景 Demo 的入口。

#include <Animation/AnimationPlayer.h>
#include <Asset/GltfLoader.h>
#include <Core/Window.h>
#include <Debug/CharacterDebugView.h>
#include <Debug/DebugDraw.h>
#include <Gl/GlApi.h>
#include <Render/ImageWriter.h>
#include <Render/SceneRenderer.h>
#include <Render/SkinnedModel.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <SDL3/SDL.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

// 资产目录由构建系统注入，保证不依赖进程工作目录。
#ifndef CBL_DEMO_ASSET_DIR
#  define CBL_DEMO_ASSET_DIR "assets"
#endif

// 头文件把各模块放在 Cbl::Demo 的子命名空间下，此处取短别名便于调用点阅读。
namespace Animation = Cbl::Demo::Animation;
namespace Asset = Cbl::Demo::Asset;
namespace Core = Cbl::Demo::Core;
namespace Debug = Cbl::Demo::Debug;
namespace Gl = Cbl::Demo::Gl;
namespace Math = Cbl::Demo::Math;
namespace Render = Cbl::Demo::Render;
namespace Scene = Cbl::Demo::Scene;

namespace
{
/// 默认模型与默认动画。
constexpr const char* DefaultModelRelativePath = "/UniversalAnimationLibrary/UAL1_Standard.glb";
constexpr const char* DefaultAnimationName = "Walk_Loop";

/// 单帧最大步长，避免窗口拖动后动画跳变。
constexpr float MaxFrameDeltaSeconds = 0.1F;

/// 命令行参数。
struct CommandLine
{
    int32_t Width{1280};
    int32_t Height{720};

    /// 大于 0 时渲染指定帧数后退出，用于无人值守冒烟验证。
    int32_t FrameLimit{0};

    /// 以隐藏窗口运行。
    bool bHidden{false};

    /// 关闭垂直同步。
    bool bNoVSync{false};

    /// 非空时在退出前把最后一帧写成 PNG。
    const char* ScreenshotPath{nullptr};

    /// 请求的 OpenGL 主/次版本；主版本为 0 表示按候选表自动回退。
    int32_t GlMajor{3};
    int32_t GlMinor{3};

    /// 模型路径；为空时使用资产目录下的默认模型。
    const char* ModelPath{nullptr};

    /// 初始动画名；为空表示绑定姿势。
    const char* AnimationName{DefaultAnimationName};

    /// 动画播放倍速。
    float AnimationSpeed{1.0F};

    /// 仅列出模型内的动画后退出。
    bool bListAnimations{false};

    /// 观察距离；<= 0 表示用默认值。
    float CameraDistance{-1.0F};

    /// 旋转灵敏度，单位度/像素。
    float LookSensitivityDegrees{0.35F};

    /// 平移灵敏度倍率。
    float PanSensitivity{1.0F};

    /// 是否反转垂直方向。
    bool bInvertY{false};

    /// 初始相机模式。
    Scene::ECameraMode CameraMode{Scene::ECameraMode::Orbit};

    /// 是否绘制调试可视化。
    bool bDebugEnabled{true};

    /// 调试可视化的显示项。
    Debug::DebugViewOptions DebugOptions{};

    /// 调试图元是否参与深度测试；默认关闭，使骨架与探针始终可见。
    bool bDebugDepthTest{false};
};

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
                const std::string Token{List.substr(Start, (Comma == std::string::npos) ? std::string::npos : (Comma - Start))};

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

/// 输入处理所需的上下文，跨帧保持。
struct InputContext
{
    Scene::Camera* Camera{nullptr};
    SDL_Window* WindowHandle{nullptr};

    /// 旋转灵敏度，单位弧度/像素。
    float LookSensitivityRadians{0.0061F};

    /// 平移灵敏度倍率。
    float PanSensitivity{1.0F};

    /// 是否反转垂直方向。
    bool bInvertY{false};

    /// 鼠标拖动状态。
    bool bOrbiting{false};
    bool bPanning{false};

    /// 自由模式的按键状态。
    bool bMoveForward{false};
    bool bMoveBackward{false};
    bool bMoveLeft{false};
    bool bMoveRight{false};
    bool bMoveUp{false};
    bool bMoveDown{false};
    bool bSprint{false};
};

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
                constexpr float ZoomBase{1.12F};
                const float Scale{Event.wheel.y > 0.0F ? (1.0F / ZoomBase) : ZoomBase};
                Camera.Zoom(Scale);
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

/// 从当前帧缓冲读回像素并写成 PNG；行序翻转以匹配图片自上而下的存储约定。
bool CaptureScreenshot(const char* InPath, int32_t InWidth, int32_t InHeight)
{
    if ((InWidth <= 0) || (InHeight <= 0))
    {
        return false;
    }

    const size_t RowBytes{static_cast<size_t>(InWidth) * 3U};
    std::vector<uint8_t> Flipped(static_cast<size_t>(InHeight) * RowBytes);

    Gl::GlPixelStorei(GL_PACK_ALIGNMENT, 1);
    Gl::GlReadPixels(0, 0, InWidth, InHeight, GL_RGB, GL_UNSIGNED_BYTE, Flipped.data());

    std::vector<uint8_t> TopDown(Flipped.size());
    for (int32_t Row{0}; Row < InHeight; ++Row)
    {
        const size_t SourceOffset{static_cast<size_t>(InHeight - 1 - Row) * RowBytes};
        const size_t TargetOffset{static_cast<size_t>(Row) * RowBytes};
        std::memcpy(TopDown.data() + TargetOffset, Flipped.data() + SourceOffset, RowBytes);
    }

    return Render::WritePngRgb(InPath, InWidth, InHeight, TopDown);
}
}  // namespace

int main(int argc, char** argv)
{
    CommandLine Options{};
    if (!ParseCommandLine(argc, argv, Options))
    {
        return 0;
    }

    Core::WindowConfig WindowOptions{};
    WindowOptions.Width = Options.Width;
    WindowOptions.Height = Options.Height;
    WindowOptions.bHidden = Options.bHidden;
    WindowOptions.bVSync = !Options.bNoVSync;
    WindowOptions.GlMajor = Options.GlMajor;
    WindowOptions.GlMinor = Options.GlMinor;

    Core::Window Window{WindowOptions};
    if (!Window.IsValid())
    {
        std::fprintf(stderr, "窗口或 OpenGL 上下文创建失败。\n");
        return 1;
    }

    if (!Gl::LoadGlFunctions())
    {
        std::fprintf(stderr, "OpenGL 入口点加载失败。\n");
        return 1;
    }

    std::printf("请求的上下文: %s\n", Options.GlMajor > 0 ? "指定版本" : "自动（自 4.6 向下回退）");
    std::printf("实际上下文版本: %d.%d core\n", Window.GetGlMajor(), Window.GetGlMinor());

    const GLubyte* Version{Gl::GlGetString(GL_VERSION)};
    const GLubyte* RendererName{Gl::GlGetString(GL_RENDERER)};
    std::printf("OpenGL: %s\n", Version != nullptr ? reinterpret_cast<const char*>(Version) : "<未知>");
    std::printf("Renderer: %s\n", RendererName != nullptr ? reinterpret_cast<const char*>(RendererName) : "<未知>");
    std::printf("操作: 左键/右键拖动 = 旋转（捕获光标）；中键拖动 = 平移；滚轮 = 缩放；F = 切换相机模式；Esc = 退出\n");

    Gl::GlEnable(GL_DEPTH_TEST);
    Gl::GlDepthFunc(GL_LESS);
    Gl::GlEnable(GL_CULL_FACE);
    Gl::GlCullFace(GL_BACK);
    Gl::GlFrontFace(GL_CCW);

    // ===== 静态场景 =====
    Scene::TestScene TestScene{};
    TestScene.Build();
    std::printf(
        "场景几何: %zu 顶点 / %zu 三角索引；网格线: %zu 顶点\n",
        TestScene.GetSolidGeometry().Vertices.size(),
        TestScene.GetSolidGeometry().Indices.size(),
        TestScene.GetLineGeometry().Vertices.size());

    Render::SceneRenderer Renderer{};
    if (!Renderer.Initialize(TestScene))
    {
        std::fprintf(stderr, "场景渲染器初始化失败。\n");
        return 1;
    }

    // ===== 骨骼动画角色 =====
    const std::string ModelPath{
        (Options.ModelPath != nullptr) ? Options.ModelPath : (std::string(CBL_DEMO_ASSET_DIR) + DefaultModelRelativePath)};

    Asset::GltfAsset Character{};
    Animation::AnimationPlayer Player{};
    Render::SkinnedModel SkinnedCharacter{};
    std::vector<Math::Mat4> JointMatrices;
    bool bCharacterReady{false};

    if (Asset::LoadGltf(ModelPath.c_str(), Character))
    {
        if (Options.bListAnimations)
        {
            std::printf("模型内 %zu 个动画:\n", Character.Animations.size());
            for (const Asset::AnimationClip& Clip : Character.Animations)
            {
                std::printf("  %-28s 时长 %.3f s，%zu 通道\n", Clip.Name.c_str(), static_cast<double>(Clip.Duration), Clip.Channels.size());
            }
            return 0;
        }

        Player.Initialize(Character);
        if (Options.AnimationName != nullptr)
        {
            const int32_t ClipIndex{Character.FindAnimation(Options.AnimationName)};
            if (ClipIndex >= 0)
            {
                Player.SetClip(ClipIndex);
                std::printf(
                    "动画: %s（时长 %.3f s）\n",
                    Options.AnimationName,
                    static_cast<double>(Player.GetDuration()));
            }
            else
            {
                std::fprintf(stderr, "警告: 找不到动画 \"%s\"，改用绑定姿势。可用 --list-anims 查看。\n", Options.AnimationName);
            }
        }

        if (SkinnedCharacter.Initialize(Character))
        {
            bCharacterReady = true;
        }
    }
    else
    {
        std::fprintf(stderr, "警告: 模型加载失败（%s），本次运行只渲染静态场景。\n", ModelPath.c_str());
    }

    Debug::DebugDraw DebugRenderer{};
    if (!DebugRenderer.Initialize())
    {
        std::fprintf(stderr, "调试绘制器初始化失败。\n");
        return 1;
    }

    // 调试图元默认不参与深度测试：骨架被角色网格包住，只有画在最上层才可读。
    DebugRenderer.SetDepthTestEnabled(Options.bDebugDepthTest);

    Debug::CharacterDebugView DebugView{};
    if (bCharacterReady)
    {
        DebugView.Initialize(Character);
        DebugView.SetOptions(Options.DebugOptions);
    }

    Scene::Camera Camera{};
    if (Options.CameraDistance > 0.0F)
    {
        Camera.SetDistance(Options.CameraDistance);
    }

    Camera.SetMode(Options.CameraMode);
    std::printf("相机模式: %s\n", Camera.GetModeName());

    InputContext Input{};
    Input.Camera = &Camera;
    Input.WindowHandle = Window.GetHandle();
    Input.LookSensitivityRadians = Options.LookSensitivityDegrees * 0.017453292F;
    Input.PanSensitivity = Options.PanSensitivity;
    Input.bInvertY = Options.bInvertY;

    int32_t RenderedFrames{0};
    int32_t DrawableWidth{Options.Width};
    int32_t DrawableHeight{Options.Height};

    const uint64_t CounterFrequency{SDL_GetPerformanceFrequency()};
    uint64_t PreviousCounter{SDL_GetPerformanceCounter()};

    bool bRunning{true};
    while (bRunning)
    {
        SDL_GetWindowSizeInPixels(Window.GetHandle(), &DrawableWidth, &DrawableHeight);
        bRunning = PumpEvents(Input, DrawableHeight);

        const uint64_t CurrentCounter{SDL_GetPerformanceCounter()};
        const float ElapsedSeconds{static_cast<float>(
            static_cast<double>(CurrentCounter - PreviousCounter) / static_cast<double>(CounterFrequency))};
        PreviousCounter = CurrentCounter;
        const float DeltaSeconds{ElapsedSeconds > MaxFrameDeltaSeconds ? MaxFrameDeltaSeconds : ElapsedSeconds};

        UpdateFlyMovement(Input, DeltaSeconds);

        if (bCharacterReady)
        {
            Player.Advance(DeltaSeconds * Options.AnimationSpeed);
            Player.Evaluate(JointMatrices);
            SkinnedCharacter.SetJointMatrices(JointMatrices);
        }

        Renderer.Render(Camera, DrawableWidth, DrawableHeight);

        const Math::Mat4 ViewProjection{Render::MakeViewProjection(Camera, DrawableWidth, DrawableHeight)};

        if (bCharacterReady)
        {
            SkinnedCharacter.Render(Math::Identity(), ViewProjection);
        }

        if (bCharacterReady && Options.bDebugEnabled)
        {
            Debug::EmitInput DebugInput{};
            DebugInput.NodeGlobals = &Player.GetNodeGlobals();
            DebugInput.Collision = &TestScene.GetCollision();
            DebugInput.DeltaSeconds = DeltaSeconds;

            DebugRenderer.BeginFrame();
            DebugView.Emit(DebugRenderer, DebugInput);
            DebugRenderer.Submit(ViewProjection);
        }

        ++RenderedFrames;

        const bool bIsFinalFrame{((Options.FrameLimit > 0) && (RenderedFrames >= Options.FrameLimit)) || !bRunning};

        // 必须在 SwapBuffers 之前读回：交换之后后台缓冲的内容不再有定义。
        if (bIsFinalFrame && (Options.ScreenshotPath != nullptr))
        {
            if (!CaptureScreenshot(Options.ScreenshotPath, DrawableWidth, DrawableHeight))
            {
                std::fprintf(stderr, "截图失败。\n");
                return 1;
            }
        }

        Window.SwapBuffers();

        if (bIsFinalFrame)
        {
            break;
        }
    }

    const GLenum Error{Gl::GlGetError()};
    if (Error != GL_NO_ERROR)
    {
        std::fprintf(stderr, "存在未清除的 OpenGL 错误码: 0x%04X\n", static_cast<unsigned int>(Error));
        return 1;
    }

    if (bCharacterReady && Options.bDebugEnabled)
    {
        const Debug::FootProbe& LeftProbe{DebugView.GetLeftProbe()};
        const Debug::FootProbe& RightProbe{DebugView.GetRightProbe()};

        const auto Describe = [](const Debug::FootProbe& InProbe, char* OutBuffer, size_t InSize)
        {
            if (InProbe.bHit)
            {
                std::snprintf(
                    OutBuffer, InSize, "命中 %s，离地 %.3f m", Scene::ToString(InProbe.Material), static_cast<double>(InProbe.Clearance));
            }
            else
            {
                std::snprintf(OutBuffer, InSize, "未命中");
            }
        };

        char LeftText[96]{};
        char RightText[96]{};
        Describe(LeftProbe, LeftText, sizeof(LeftText));
        Describe(RightProbe, RightText, sizeof(RightText));
        std::printf("足端探针: 左 %s；右 %s\n", LeftText, RightText);
        std::printf("调试图元: %zu 个顶点\n", DebugRenderer.GetVertexCount());
    }

    std::printf("已渲染 %d 帧，OpenGL 错误检查通过。\n", RenderedFrames);
    return 0;
}
