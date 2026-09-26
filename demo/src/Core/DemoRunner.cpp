// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoRunner.cpp
 * @brief 测试场景的装配、主循环与收尾。
 */

#include <Core/DemoRunner.h>

#include <Animation/AnimationPlayer.h>
#include <Asset/GltfLoader.h>
#include <Core/FrameInput.h>
#include <Core/Screenshot.h>
#include <Core/Window.h>
#include <Debug/CharacterDebugView.h>
#include <Debug/DebugDraw.h>
#include <Debug/DebugOverlay.h>
#include <Render/SceneRenderer.h>
#include <Render/SkinnedModel.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <glad/glad.h>
#include <SDL3/SDL.h>

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

// 资产目录由构建系统注入，保证不依赖进程工作目录。
#ifndef CBL_DEMO_ASSET_DIR
#define CBL_DEMO_ASSET_DIR "assets"
#endif

namespace Cbl::Demo::Core
{
    namespace
    {
        // 默认模型路径（相对资产目录）。
        constexpr const char* DefaultModelRelativePath = "/UniversalAnimationLibrary/UAL1_Standard.glb";

        // 单帧最大步长，避免窗口拖动后动画跳变。
        constexpr float MaxFrameDeltaSeconds = 0.1F;

        // 度到弧度的换算系数。
        constexpr float DegreesToRadians{0.017453292F};

        /** 一次运行所需的全部子系统与状态。 */
        struct DemoContext
        {
            // ===== 由装配阶段填入 =====
            std::optional<Window> WindowHandle;
            Scene::TestScene Scene;
            Render::SceneRenderer SceneRenderer;
            Render::SkinnedModel CharacterModel;
            Debug::DebugDraw DebugDrawer;
            Debug::CharacterDebugView DebugView;
            Debug::DebugOverlay Overlay;
            Scene::Camera Camera;
            InputContext Input;

            // ===== 角色资产 =====
            Asset::GltfAsset Asset;
            Animation::AnimationPlayer Player;
            std::vector<Math::Mat4> JointMatrices;
            bool bAssetLoaded{false};

            // ===== 帧状态 =====
            int32_t RenderedFrames{0};
            int32_t DrawableWidth{0};
            int32_t DrawableHeight{0};
            float SmoothedFrameMilliseconds{0.0F};
            uint64_t PreviousCounter{0};
            uint64_t CounterFrequency{1};

            // ===== 后端信息，供 HUD 显示 =====
            const char* GlVersion{"?"};
            const char* RendererName{"?"};
        };

        /** 解析模型路径：命令行优先，否则用构建期注入的资产目录。 */
        [[nodiscard]] std::string ResolveModelPath(const CommandLine& InOptions)
        {
            if (InOptions.ModelPath != nullptr)
            {
                return std::string{InOptions.ModelPath};
            }
            return std::string{CBL_DEMO_ASSET_DIR} + DefaultModelRelativePath;
        }

        /** 加载角色资产并绑定动画求值器。只读文件，不触碰 OpenGL。 */
        bool LoadCharacterAsset(const CommandLine& InOptions, DemoContext& InOutContext)
        {
            const std::string ModelPath{ResolveModelPath(InOptions)};

            if (!Asset::LoadGltf(ModelPath.c_str(), InOutContext.Asset))
            {
                std::fprintf(stderr, "警告: 模型加载失败（%s），本次运行只渲染静态场景。\n", ModelPath.c_str());
                return false;
            }

            InOutContext.Player.Initialize(InOutContext.Asset);
            return true;
        }

        /** 选择初始动画。 */
        void SelectAnimation(DemoContext& InOutContext, const char* InName)
        {
            if (InName == nullptr)
            {
                return;
            }

            const int32_t ClipIndex{InOutContext.Asset.FindAnimation(InName)};
            if (ClipIndex < 0)
            {
                std::fprintf(stderr, "警告: 找不到动画 \"%s\"，改用绑定姿势。可用 --list-anims 查看。\n", InName);
                return;
            }

            InOutContext.Player.SetClip(ClipIndex);
            std::printf("动画: %s（时长 %.3f s）\n", InName, static_cast<double>(InOutContext.Player.GetDuration()));
        }

        /** 列出资产内的全部动画。 */
        void ListAnimations(const Asset::GltfAsset& InAsset)
        {
            std::printf("模型内 %zu 个动画:\n", InAsset.Animations.size());
            for (const Asset::AnimationClip& Clip : InAsset.Animations)
            {
                std::printf("  %-28s 时长 %.3f s，%zu 通道\n",
                            Clip.Name.c_str(),
                            static_cast<double>(Clip.Duration),
                            Clip.Channels.size());
            }
        }

        /** 由命令行构造窗口参数。 */
        [[nodiscard]] WindowConfig MakeWindowConfig(const CommandLine& InOptions)
        {
            WindowConfig Result{};
            Result.Width = InOptions.Width;
            Result.Height = InOptions.Height;
            Result.bHidden = InOptions.bHidden;
            Result.bVSync = !InOptions.bNoVSync;
            Result.GlMajor = InOptions.GlMajor;
            Result.GlMinor = InOptions.GlMinor;
            return Result;
        }

        /** 打印后端与操作说明。 */
        void PrintBackendInfo(const DemoContext& InContext, const CommandLine& InOptions)
        {
            std::printf("请求的上下文: %s\n", InOptions.GlMajor > 0 ? "指定版本" : "自动（自 4.6 向下回退）");
            std::printf("实际上下文版本: %d.%d core\n",
                        InContext.WindowHandle->GetGlMajor(),
                        InContext.WindowHandle->GetGlMinor());
            std::printf("OpenGL: %s\n", InContext.GlVersion);
            std::printf("Renderer: %s\n", InContext.RendererName);
            std::printf(
                "操作: 左键/右键拖动 = 旋转（捕获光标）；中键拖动 = 平移；滚轮 = 缩放；F = 切换相机模式；Esc = 退出\n");
        }

        /** 建立窗口与 OpenGL 上下文，并加载入口点。 */
        bool CreateWindow(const CommandLine& InOptions, DemoContext& InOutContext)
        {
            InOutContext.WindowHandle.emplace(MakeWindowConfig(InOptions));
            if (!InOutContext.WindowHandle->IsValid())
            {
                std::fprintf(stderr, "窗口、OpenGL 上下文或入口点初始化失败。\n");
                return false;
            }

            const GLubyte* Version{glGetString(GL_VERSION)};
            const GLubyte* Renderer{glGetString(GL_RENDERER)};
            InOutContext.GlVersion = Version != nullptr ? reinterpret_cast<const char*>(Version) : "?";
            InOutContext.RendererName = Renderer != nullptr ? reinterpret_cast<const char*>(Renderer) : "?";

            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_LESS);
            glEnable(GL_CULL_FACE);
            glCullFace(GL_BACK);
            glFrontFace(GL_CCW);
            return true;
        }

        /** 建立静态场景、角色与调试图层。 */
        bool CreateRenderers(const CommandLine& InOptions, DemoContext& InOutContext)
        {
            InOutContext.Scene.Build();
            std::printf("场景几何: %zu 顶点 / %zu 三角索引；网格线: %zu 顶点；碰撞体: %zu 个\n",
                        InOutContext.Scene.GetSolidGeometry().Vertices.size(),
                        InOutContext.Scene.GetSolidGeometry().Indices.size(),
                        InOutContext.Scene.GetLineGeometry().Vertices.size(),
                        InOutContext.Scene.GetCollision().GetBoxCount());

            if (!InOutContext.SceneRenderer.Initialize(InOutContext.Scene))
            {
                std::fprintf(stderr, "场景渲染器初始化失败。\n");
                return false;
            }

            if (InOutContext.bAssetLoaded)
            {
                (void)InOutContext.CharacterModel.Initialize(InOutContext.Asset);
            }

            if (!InOutContext.DebugDrawer.Initialize())
            {
                std::fprintf(stderr, "调试绘制器初始化失败。\n");
                return false;
            }

            // 调试图元默认不参与深度测试：骨架被角色网格包住，只有画在最上层才可读。
            InOutContext.DebugDrawer.SetDepthTestEnabled(InOptions.bDebugDepthTest);

            if (InOutContext.bAssetLoaded)
            {
                InOutContext.DebugView.Initialize(InOutContext.Asset);
                InOutContext.DebugView.SetOptions(InOptions.DebugOptions);
            }

            return true;
        }

        /** 建立调试 HUD、相机与输入上下文。 */
        bool CreateOverlayAndInput(const CommandLine& InOptions, DemoContext& InOutContext)
        {
            if (!InOutContext.Overlay.Initialize(InOutContext.WindowHandle->GetHandle(), SDL_GL_GetCurrentContext()))
            {
                std::fprintf(stderr, "调试 HUD 初始化失败。\n");
                return false;
            }

            if (InOptions.CameraDistance > 0.0F)
            {
                InOutContext.Camera.SetDistance(InOptions.CameraDistance);
            }
            InOutContext.Camera.SetMode(InOptions.CameraMode);
            std::printf("相机模式: %s\n", InOutContext.Camera.GetModeName());

            InOutContext.Input.Camera = &InOutContext.Camera;
            InOutContext.Input.WindowHandle = InOutContext.WindowHandle->GetHandle();
            InOutContext.Input.Overlay = &InOutContext.Overlay;
            InOutContext.Input.LookSensitivityRadians = InOptions.LookSensitivityDegrees * DegreesToRadians;
            InOutContext.Input.PanSensitivity = InOptions.PanSensitivity;
            InOutContext.Input.bInvertY = InOptions.bInvertY;
            return true;
        }

        /** 汇总本帧 HUD 需要展示的数据。 */
        void BuildOverlayState(const DemoContext& InContext,
                               const CommandLine& InOptions,
                               Debug::OverlayState& OutState)
        {
            OutState.GlVersion = InContext.GlVersion;
            OutState.RendererName = InContext.RendererName;
            OutState.GlMajor = InContext.WindowHandle->GetGlMajor();
            OutState.GlMinor = InContext.WindowHandle->GetGlMinor();
            OutState.CameraModeName = InContext.Camera.GetModeName();
            OutState.CameraDistance = InContext.Camera.GetDistance();
            OutState.CameraMoveSpeed = InContext.Camera.GetMoveSpeed();
            OutState.AnimationName = InOptions.AnimationName;
            OutState.AnimationTime = InContext.Player.GetTime();
            OutState.AnimationDuration = InContext.Player.GetDuration();
            OutState.FramesPerSecond =
                (InContext.SmoothedFrameMilliseconds > 0.0F) ? (1000.0F / InContext.SmoothedFrameMilliseconds) : 0.0F;
            OutState.FrameMilliseconds = InContext.SmoothedFrameMilliseconds;
            OutState.RenderedFrames = InContext.RenderedFrames;
            OutState.bLeftFootContact = InContext.DebugView.GetLeftProbe().bHit;
            OutState.bRightFootContact = InContext.DebugView.GetRightProbe().bHit;
            OutState.LeftSurface = Scene::ToString(InContext.DebugView.GetLeftProbe().Material);
            OutState.RightSurface = Scene::ToString(InContext.DebugView.GetRightProbe().Material);
            OutState.LeftClearance = InContext.DebugView.GetLeftProbe().Clearance;
            OutState.RightClearance = InContext.DebugView.GetRightProbe().Clearance;
        }

        /** 绘制本帧的场景、角色、调试图元与 HUD。 */
        void DrawFrame(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds)
        {
            InOutContext.SceneRenderer.Render(
                InOutContext.Camera, InOutContext.DrawableWidth, InOutContext.DrawableHeight);

            const Math::Mat4 ViewProjection{Render::MakeViewProjection(
                InOutContext.Camera, InOutContext.DrawableWidth, InOutContext.DrawableHeight)};

            if (InOutContext.CharacterModel.IsReady())
            {
                InOutContext.CharacterModel.Render(Math::Identity(), ViewProjection);
            }

            if (InOutContext.bAssetLoaded && InOptions.bDebugEnabled)
            {
                Debug::EmitInput DebugInput{};
                DebugInput.NodeGlobals = &InOutContext.Player.GetNodeGlobals();
                DebugInput.Collision = &InOutContext.Scene.GetCollision();
                DebugInput.DeltaSeconds = InDeltaSeconds;

                InOutContext.DebugDrawer.BeginFrame();
                InOutContext.DebugView.Emit(InOutContext.DebugDrawer, DebugInput);
                InOutContext.DebugDrawer.Submit(ViewProjection);
            }
        }

        /** 推进计时并返回本帧步长；同时更新平滑帧时。 */
        [[nodiscard]] float AdvanceTiming(DemoContext& InOutContext) noexcept
        {
            const uint64_t CurrentCounter{SDL_GetPerformanceCounter()};
            const float ElapsedSeconds{
                static_cast<float>(static_cast<double>(CurrentCounter - InOutContext.PreviousCounter) /
                                   static_cast<double>(InOutContext.CounterFrequency))};
            InOutContext.PreviousCounter = CurrentCounter;

            InOutContext.SmoothedFrameMilliseconds =
                (InOutContext.SmoothedFrameMilliseconds * 0.9F) + ((ElapsedSeconds * 1000.0F) * 0.1F);

            return (ElapsedSeconds > MaxFrameDeltaSeconds) ? MaxFrameDeltaSeconds : ElapsedSeconds;
        }

        /** 推进动画求值并上传关节矩阵。 */
        void StepSimulation(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
        {
            if (!InOutContext.bAssetLoaded)
            {
                return;
            }

            InOutContext.Player.Advance(InDeltaSeconds * InOptions.AnimationSpeed);
            InOutContext.Player.Evaluate(InOutContext.JointMatrices);

            if (InOutContext.CharacterModel.IsReady())
            {
                InOutContext.CharacterModel.SetJointMatrices(InOutContext.JointMatrices);
            }
        }

        /**
 * 请求截图时把当前后台缓冲写成 PNG。
 *
 * @return 成功或无需截图返回 true。
 */
        [[nodiscard]] bool CaptureIfRequested(DemoContext& InOutContext,
                                              const CommandLine& InOptions,
                                              bool bIsFinalFrame)
        {
            if (!bIsFinalFrame || (InOptions.ScreenshotPath == nullptr))
            {
                return true;
            }

            // 必须在 SwapBuffers 之前读回：交换之后后台缓冲的内容不再有定义。
            if (!CaptureScreenshot(InOptions.ScreenshotPath, InOutContext.DrawableWidth, InOutContext.DrawableHeight))
            {
                std::fprintf(stderr, "截图失败。\n");
                return false;
            }

            return true;
        }

        /**
 * 处理一帧：事件、仿真、绘制、截图。
 *
 * @return 应继续运行返回 true。
 */
        bool RunFrame(DemoContext& InOutContext, const CommandLine& InOptions, bool bQuitRequested)
        {
            SDL_GetWindowSizeInPixels(
                InOutContext.WindowHandle->GetHandle(), &InOutContext.DrawableWidth, &InOutContext.DrawableHeight);

            // HUD 上一帧是否占用鼠标，决定本帧事件要不要交给相机。
            InOutContext.Input.bUiCapturesMouse = InOutContext.Overlay.WantsMouseCapture();
            const bool bRunning{!bQuitRequested && PumpEvents(InOutContext.Input, InOutContext.DrawableHeight)};

            const float DeltaSeconds{AdvanceTiming(InOutContext)};
            UpdateFlyMovement(InOutContext.Input, DeltaSeconds);

            Debug::OverlayState OverlayState{};
            BuildOverlayState(InOutContext, InOptions, OverlayState);
            InOutContext.Overlay.BeginFrame(OverlayState);

            glPolygonMode(GL_FRONT_AND_BACK, InOutContext.Overlay.GetToggles().bDrawWireframe ? GL_LINE : GL_FILL);

            StepSimulation(InOutContext, InOptions, DeltaSeconds);
            DrawFrame(InOutContext, InOptions, DeltaSeconds);
            ++InOutContext.RenderedFrames;

            const bool bIsFinalFrame{
                ((InOptions.FrameLimit > 0) && (InOutContext.RenderedFrames >= InOptions.FrameLimit)) || !bRunning};

            // HUD 的绘制数据在这里才真正提交到后台缓冲，因此必须早于截图。
            InOutContext.Overlay.EndFrame(InOutContext.DrawableWidth, InOutContext.DrawableHeight);

            if (!CaptureIfRequested(InOutContext, InOptions, bIsFinalFrame))
            {
                return false;
            }

            InOutContext.WindowHandle->SwapBuffers();
            return !bIsFinalFrame;
        }

        /**
 * 输出退出前统计，并校验 OpenGL 错误。
 *
 * @return 进程退出码。
 */
        int32_t FinishRun(DemoContext& InOutContext)
        {
            InOutContext.Overlay.Shutdown();

            const GLenum Error{glGetError()};
            if (Error != GL_NO_ERROR)
            {
                std::fprintf(stderr, "存在未清除的 OpenGL 错误码: 0x%04X\n", static_cast<unsigned int>(Error));
                return 1;
            }

            std::printf("已渲染 %d 帧，OpenGL 错误检查通过。\n", InOutContext.RenderedFrames);
            return 0;
        }
    }  // namespace

    /** 建立后端并跑完主循环。 */
    void RunMainLoop(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        InOutContext.CounterFrequency = SDL_GetPerformanceFrequency();
        InOutContext.PreviousCounter = SDL_GetPerformanceCounter();
        InOutContext.DrawableWidth = InOptions.Width;
        InOutContext.DrawableHeight = InOptions.Height;

        while (RunFrame(InOutContext, InOptions, false))
        {
        }
    }

    int32_t RunDemo(const CommandLine& InOptions)
    {
        DemoContext Context{};

        // ===== 角色资产（无需 OpenGL，因此可以在建窗之前完成）=====
        Context.bAssetLoaded = LoadCharacterAsset(InOptions, Context);

        if (Context.bAssetLoaded && InOptions.bListAnimations)
        {
            ListAnimations(Context.Asset);
            return 0;
        }

        if (Context.bAssetLoaded)
        {
            SelectAnimation(Context, InOptions.AnimationName);
        }

        // ===== 后端装配 =====
        if (!CreateWindow(InOptions, Context))
        {
            return 1;
        }

        PrintBackendInfo(Context, InOptions);

        if (!CreateRenderers(InOptions, Context))
        {
            return 1;
        }

        if (!CreateOverlayAndInput(InOptions, Context))
        {
            return 1;
        }

        RunMainLoop(InOptions, Context);
        return FinishRun(Context);
    }
}  // namespace Cbl::Demo::Core
