// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file main.cpp
// @brief 3D 测试场景 Demo 的入口：装配各子系统并驱动主循环。
//
// 具体职责已拆到 Core/ 下的子模块：
//   CommandLine  命令行解析
//   FrameInput   每帧输入处理与相机交互
//   Screenshot   帧缓冲读回与 PNG 写出

#include <Animation/AnimationPlayer.h>
#include <Asset/GltfLoader.h>
#include <Core/CommandLine.h>
#include <Core/FrameInput.h>
#include <Core/Screenshot.h>
#include <Core/Window.h>
#include <Debug/CharacterDebugView.h>
#include <Debug/DebugOverlay.h>
#include <Debug/DebugDraw.h>
#include <glad/glad.h>
#include <Render/SceneRenderer.h>
#include <Render/SkinnedModel.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <SDL3/SDL.h>

#include <cstdint>
#include <cstdio>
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
namespace Math = Cbl::Demo::Math;
namespace Render = Cbl::Demo::Render;
namespace Scene = Cbl::Demo::Scene;

namespace
{
/// 默认模型与默认动画。
constexpr const char* DefaultModelRelativePath = "/UniversalAnimationLibrary/UAL1_Standard.glb";

/// 单帧最大步长，避免窗口拖动后动画跳变。
constexpr float MaxFrameDeltaSeconds = 0.1F;

/// 度到弧度的换算系数。
constexpr float DegreesToRadians{0.017453292F};

/// 解析模型路径：命令行优先，否则用构建期注入的资产目录。
[[nodiscard]] std::string ResolveModelPath(const Core::CommandLine& InOptions)
{
    if (InOptions.ModelPath != nullptr)
    {
        return std::string{InOptions.ModelPath};
    }
    return std::string{CBL_DEMO_ASSET_DIR} + DefaultModelRelativePath;
}

/// 加载角色资产并绑定动画求值器。
///
/// 只读取文件，不触碰 OpenGL，因此可以在创建窗口之前完成。
///
/// @return 加载成功返回 true；失败时打印警告并返回 false。
bool LoadCharacterAsset(
    const Core::CommandLine& InOptions, Asset::GltfAsset& OutAsset, Animation::AnimationPlayer& OutPlayer)
{
    const std::string ModelPath{ResolveModelPath(InOptions)};

    if (!Asset::LoadGltf(ModelPath.c_str(), OutAsset))
    {
        std::fprintf(stderr, "警告: 模型加载失败（%s），本次运行只渲染静态场景。\n", ModelPath.c_str());
        return false;
    }

    OutPlayer.Initialize(OutAsset);
    return true;
}

/// 选择初始动画。
void SelectAnimation(Asset::GltfAsset& InAsset, Animation::AnimationPlayer& InOutPlayer, const char* InName)
{
    if (InName == nullptr)
    {
        return;
    }

    const int32_t ClipIndex{InAsset.FindAnimation(InName)};
    if (ClipIndex < 0)
    {
        std::fprintf(stderr, "警告: 找不到动画 \"%s\"，改用绑定姿势。可用 --list-anims 查看。\n", InName);
        return;
    }

    InOutPlayer.SetClip(ClipIndex);
    std::printf("动画: %s（时长 %.3f s）\n", InName, static_cast<double>(InOutPlayer.GetDuration()));
}

/// 列出资产内的全部动画。
void ListAnimations(const Asset::GltfAsset& InAsset)
{
    std::printf("模型内 %zu 个动画:\n", InAsset.Animations.size());
    for (const Asset::AnimationClip& Clip : InAsset.Animations)
    {
        std::printf(
            "  %-28s 时长 %.3f s，%zu 通道\n",
            Clip.Name.c_str(),
            static_cast<double>(Clip.Duration),
            Clip.Channels.size());
    }
}

/// 输出退出前的足端探针统计。
void ReportProbes(const Debug::CharacterDebugView& InView, const Debug::DebugDraw& InDraw)
{
    const auto Describe = [](const Debug::FootProbe& InProbe, char* OutBuffer, size_t InSize)
    {
        if (InProbe.bHit)
        {
            std::snprintf(
                OutBuffer,
                InSize,
                "命中 %s，离地 %.3f m",
                Scene::ToString(InProbe.Material),
                static_cast<double>(InProbe.Clearance));
            return;
        }
        std::snprintf(OutBuffer, InSize, "未命中");
    };

    char LeftText[96]{};
    char RightText[96]{};
    Describe(InView.GetLeftProbe(), LeftText, sizeof(LeftText));
    Describe(InView.GetRightProbe(), RightText, sizeof(RightText));

    std::printf("足端探针: 左 %s；右 %s\n", LeftText, RightText);
    std::printf("调试图元: %zu 个顶点\n", InDraw.GetVertexCount());
}
}  // namespace

int main(int argc, char** argv)
{
    Core::CommandLine Options{};
    if (!Core::ParseCommandLine(argc, argv, Options))
    {
        return 0;
    }

    // ===== 角色资产（无需 OpenGL，因此可以在建窗之前完成）=====
    Asset::GltfAsset Character{};
    Animation::AnimationPlayer Player{};
    const bool bAssetLoaded{LoadCharacterAsset(Options, Character, Player)};

    if (bAssetLoaded && Options.bListAnimations)
    {
        ListAnimations(Character);
        return 0;
    }

    if (bAssetLoaded)
    {
        SelectAnimation(Character, Player, Options.AnimationName);
    }

    // ===== 窗口与 OpenGL 上下文 =====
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
        std::fprintf(stderr, "窗口、OpenGL 上下文或入口点初始化失败。\n");
        return 1;
    }

    std::printf("请求的上下文: %s\n", Options.GlMajor > 0 ? "指定版本" : "自动（自 4.6 向下回退）");
    std::printf("实际上下文版本: %d.%d core\n", Window.GetGlMajor(), Window.GetGlMinor());

    const GLubyte* Version{glGetString(GL_VERSION)};
    const GLubyte* RendererName{glGetString(GL_RENDERER)};
    std::printf("OpenGL: %s\n", Version != nullptr ? reinterpret_cast<const char*>(Version) : "<未知>");
    std::printf(
        "Renderer: %s\n", RendererName != nullptr ? reinterpret_cast<const char*>(RendererName) : "<未知>");
    std::printf(
        "操作: 左键/右键拖动 = 旋转（捕获光标）；中键拖动 = 平移；滚轮 = 缩放；F = 切换相机模式；Esc = 退出\n");

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    // ===== 静态场景 =====
    Scene::TestScene TestScene{};
    TestScene.Build();
    std::printf(
        "场景几何: %zu 顶点 / %zu 三角索引；网格线: %zu 顶点；碰撞体: %zu 个\n",
        TestScene.GetSolidGeometry().Vertices.size(),
        TestScene.GetSolidGeometry().Indices.size(),
        TestScene.GetLineGeometry().Vertices.size(),
        TestScene.GetCollision().GetBoxCount());

    Render::SceneRenderer Renderer{};
    if (!Renderer.Initialize(TestScene))
    {
        std::fprintf(stderr, "场景渲染器初始化失败。\n");
        return 1;
    }

    // ===== 调试 HUD =====
    Debug::DebugOverlay Overlay{};
    if (!Overlay.Initialize(Window.GetHandle(), SDL_GL_GetCurrentContext()))
    {
        std::fprintf(stderr, "调试 HUD 初始化失败。\n");
        return 1;
    }

    // ===== 角色渲染与调试可视化 =====
    Render::SkinnedModel SkinnedCharacter{};
    if (bAssetLoaded)
    {
        (void)SkinnedCharacter.Initialize(Character);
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
    if (bAssetLoaded)
    {
        DebugView.Initialize(Character);
        DebugView.SetOptions(Options.DebugOptions);
    }

    // ===== 相机与输入 =====
    Scene::Camera Camera{};
    if (Options.CameraDistance > 0.0F)
    {
        Camera.SetDistance(Options.CameraDistance);
    }
    Camera.SetMode(Options.CameraMode);
    std::printf("相机模式: %s\n", Camera.GetModeName());

    Core::InputContext Input{};
    Input.Camera = &Camera;
    Input.WindowHandle = Window.GetHandle();
    Input.Overlay = &Overlay;
    Input.LookSensitivityRadians = Options.LookSensitivityDegrees * DegreesToRadians;
    Input.PanSensitivity = Options.PanSensitivity;
    Input.bInvertY = Options.bInvertY;

    // ===== 主循环 =====
    std::vector<Math::Mat4> JointMatrices;

    int32_t RenderedFrames{0};
    int32_t DrawableWidth{Options.Width};
    int32_t DrawableHeight{Options.Height};

    const uint64_t CounterFrequency{SDL_GetPerformanceFrequency()};
    uint64_t PreviousCounter{SDL_GetPerformanceCounter()};
    float SmoothedFrameMilliseconds{0.0F};

    bool bRunning{true};
    while (bRunning)
    {
        SDL_GetWindowSizeInPixels(Window.GetHandle(), &DrawableWidth, &DrawableHeight);

        // HUD 上一帧是否占用鼠标，决定本帧事件要不要交给相机。
        Input.bUiCapturesMouse = Overlay.WantsMouseCapture();
        bRunning = Core::PumpEvents(Input, DrawableHeight);

        const uint64_t CurrentCounter{SDL_GetPerformanceCounter()};
        const float ElapsedSeconds{static_cast<float>(
            static_cast<double>(CurrentCounter - PreviousCounter) / static_cast<double>(CounterFrequency))};
        PreviousCounter = CurrentCounter;

        const float DeltaSeconds{ElapsedSeconds > MaxFrameDeltaSeconds ? MaxFrameDeltaSeconds : ElapsedSeconds};
        Core::UpdateFlyMovement(Input, DeltaSeconds);

        SmoothedFrameMilliseconds = (SmoothedFrameMilliseconds * 0.9F) + ((ElapsedSeconds * 1000.0F) * 0.1F);

        // ===== HUD 内容（先构建，本帧的开关即可生效）=====
        Debug::OverlayState OverlayState{};
        OverlayState.GlVersion = Version != nullptr ? reinterpret_cast<const char*>(Version) : "?";
        OverlayState.RendererName = RendererName != nullptr ? reinterpret_cast<const char*>(RendererName) : "?";
        OverlayState.GlMajor = Window.GetGlMajor();
        OverlayState.GlMinor = Window.GetGlMinor();
        OverlayState.CameraModeName = Camera.GetModeName();
        OverlayState.CameraDistance = Camera.GetDistance();
        OverlayState.CameraMoveSpeed = Camera.GetMoveSpeed();
        OverlayState.AnimationName = Options.AnimationName;
        OverlayState.AnimationTime = Player.GetTime();
        OverlayState.AnimationDuration = Player.GetDuration();
        OverlayState.FramesPerSecond =
            (SmoothedFrameMilliseconds > 0.0F) ? (1000.0F / SmoothedFrameMilliseconds) : 0.0F;
        OverlayState.FrameMilliseconds = SmoothedFrameMilliseconds;
        OverlayState.RenderedFrames = RenderedFrames;
        OverlayState.bLeftFootContact = DebugView.GetLeftProbe().bHit;
        OverlayState.bRightFootContact = DebugView.GetRightProbe().bHit;
        OverlayState.LeftSurface = Scene::ToString(DebugView.GetLeftProbe().Material);
        OverlayState.RightSurface = Scene::ToString(DebugView.GetRightProbe().Material);
        OverlayState.LeftClearance = DebugView.GetLeftProbe().Clearance;
        OverlayState.RightClearance = DebugView.GetRightProbe().Clearance;
        Overlay.BeginFrame(OverlayState);

        glPolygonMode(GL_FRONT_AND_BACK, Overlay.GetToggles().bDrawWireframe ? GL_LINE : GL_FILL);

        if (bAssetLoaded)
        {
            Player.Advance(DeltaSeconds * Options.AnimationSpeed);
            Player.Evaluate(JointMatrices);

            if (SkinnedCharacter.IsReady())
            {
                SkinnedCharacter.SetJointMatrices(JointMatrices);
            }
        }

        Renderer.Render(Camera, DrawableWidth, DrawableHeight);

        const Math::Mat4 ViewProjection{Render::MakeViewProjection(Camera, DrawableWidth, DrawableHeight)};
        if (SkinnedCharacter.IsReady())
        {
            SkinnedCharacter.Render(Math::Identity(), ViewProjection);
        }

        if (bAssetLoaded && Options.bDebugEnabled)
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

        const bool bIsFinalFrame{
            ((Options.FrameLimit > 0) && (RenderedFrames >= Options.FrameLimit)) || !bRunning};

        // HUD 的绘制数据在这里才真正提交到后台缓冲，因此必须早于截图。
        Overlay.EndFrame(DrawableWidth, DrawableHeight);

        // 必须在 SwapBuffers 之前读回：交换之后后台缓冲的内容不再有定义。
        if (bIsFinalFrame && (Options.ScreenshotPath != nullptr))
        {
            if (!Core::CaptureScreenshot(Options.ScreenshotPath, DrawableWidth, DrawableHeight))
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

    Overlay.Shutdown();

    if (bAssetLoaded && Options.bDebugEnabled)
    {
        ReportProbes(DebugView, DebugRenderer);
    }

    const GLenum Error{glGetError()};
    if (Error != GL_NO_ERROR)
    {
        std::fprintf(stderr, "存在未清除的 OpenGL 错误码: 0x%04X\n", static_cast<unsigned int>(Error));
        return 1;
    }

    std::printf("已渲染 %d 帧，OpenGL 错误检查通过。\n", RenderedFrames);
    return 0;
}
