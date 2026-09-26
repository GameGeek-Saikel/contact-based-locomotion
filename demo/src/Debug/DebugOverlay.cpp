// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugOverlay.cpp
 * @brief 调试 HUD 的实现。
 */

#include <Debug/DebugOverlay.h>

#include <glad/glad.h>

#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_sdl3.h>

#include <cstdio>
#include <filesystem>

namespace Cbl::Demo::Debug
{
    namespace
    {
        // HUD 面板的初始位置与尺寸。
        constexpr float PanelWidth{340.0F};

        // 字号，单位像素。
        constexpr float FontSizePixels{16.0F};

        // 候选中文字体：ImGui 内置字体只有 ASCII 字形，中文需要显式加载。
        // ImGui 1.92 起字体按需加载字形，因此无需预设码点范围。
        constexpr const char* CjkFontCandidates[]{
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/simhei.ttf",
            "C:/Windows/Fonts/simsun.ttc",
        };

        /**
 * 尝试加载系统中文字体。
 *
 * @return 成功加载返回 true；全部候选都不存在时返回 false，此时 HUD 只能显示 ASCII。
 */
        bool LoadCjkFont() noexcept
        {
            ImGuiIO& Io{ImGui::GetIO()};

            for (const char* Candidate : CjkFontCandidates)
            {
                std::error_code ErrorCode;
                if (!std::filesystem::exists(Candidate, ErrorCode) || ErrorCode)
                {
                    continue;
                }

                ImFontConfig Config{};
                Config.FontNo = 0;  // .ttc 字体集合取第 0 个子字体

                if (Io.Fonts->AddFontFromFileTTF(Candidate, FontSizePixels, &Config) != nullptr)
                {
                    std::printf("调试 HUD 字体: %s\n", Candidate);
                    return true;
                }
            }

            std::fprintf(stderr,
                         "警告: 未找到可用的中文字体，HUD 中文将显示为方框。可把字体放到 C:/Windows/Fonts/ 后重试。\n");
            return false;
        }

        /** 把布尔值渲染成中文标签。 */
        void DrawContactRow(const char* InLabel, bool bInContact, const char* InSurface, float InClearance)
        {
            if (bInContact)
            {
                ImGui::Text("%s: 接触 %s，离地 %.3f m",
                            InLabel,
                            InSurface != nullptr ? InSurface : "?",
                            static_cast<double>(InClearance));
                return;
            }

            ImGui::Text("%s: 未接触", InLabel);
        }

        /** 画后端与帧率分区。 */
        void DrawBackendSection(const OverlayState& InState)
        {
            ImGui::Text("OpenGL %d.%d core", InState.GlMajor, InState.GlMinor);
            ImGui::Text("Renderer: %s", InState.RendererName != nullptr ? InState.RendererName : "?");
            ImGui::Text("驱动版本: %s", InState.GlVersion != nullptr ? InState.GlVersion : "?");
            ImGui::Text("帧: %d   %.1f FPS (%.2f ms)",
                        InState.RenderedFrames,
                        static_cast<double>(InState.FramesPerSecond),
                        static_cast<double>(InState.FrameMilliseconds));
        }

        /** 画相机分区。 */
        void DrawCameraSection(const OverlayState& InState)
        {
            ImGui::SeparatorText("相机");
            ImGui::Text("模式: %s（F 切换）", InState.CameraModeName != nullptr ? InState.CameraModeName : "?");
            ImGui::Text("观察距离: %.2f m", static_cast<double>(InState.CameraDistance));
            ImGui::Text("飞行速度: %.1f m/s", static_cast<double>(InState.CameraMoveSpeed));
        }

        /** 画动画分区。 */
        void DrawAnimationSection(const OverlayState& InState)
        {
            ImGui::SeparatorText("动画");
            ImGui::Text("片段: %s", InState.AnimationName != nullptr ? InState.AnimationName : "（绑定姿势）");

            if (InState.AnimationDuration > 0.0F)
            {
                ImGui::ProgressBar(InState.AnimationTime / InState.AnimationDuration, ImVec2(-1.0F, 0.0F));
            }
        }

        /** 画足端探针分区。 */
        void DrawProbeSection(const OverlayState& InState)
        {
            ImGui::SeparatorText("足端探针");
            DrawContactRow("左足", InState.bLeftFootContact, InState.LeftSurface, InState.LeftClearance);
            DrawContactRow("右足", InState.bRightFootContact, InState.RightSurface, InState.RightClearance);
        }
    }  // namespace

    DebugOverlay::~DebugOverlay()
    {
        Shutdown();
    }

    bool DebugOverlay::Initialize(SDL_Window* InWindow, void* InGlContext) noexcept
    {
        if ((InWindow == nullptr) || (InGlContext == nullptr))
        {
            std::fprintf(stderr, "DebugOverlay: 窗口或 GL 上下文为空。\n");
            return false;
        }

        IMGUI_CHECKVERSION();
        if (ImGui::CreateContext() == nullptr)
        {
            std::fprintf(stderr, "DebugOverlay: ImGui::CreateContext 失败。\n");
            return false;
        }

        // 关闭 imgui.ini 持久化：默认它会写到进程当前工作目录，落地位置随启动方式变化。
        // HUD 只有一个固定窗口，布局持久化的收益有限，因此直接关闭。
        ImGui::GetIO().IniFilename = nullptr;

        ImGui::StyleColorsDark();
        (void)LoadCjkFont();

        if (!ImGui_ImplSDL3_InitForOpenGL(InWindow, InGlContext))
        {
            std::fprintf(stderr, "DebugOverlay: SDL3 后端初始化失败。\n");
            ImGui::DestroyContext();
            return false;
        }

        if (!ImGui_ImplOpenGL3_Init())
        {
            std::fprintf(stderr, "DebugOverlay: OpenGL3 后端初始化失败。\n");
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            return false;
        }

        bReady = true;
        return true;
    }

    void DebugOverlay::Shutdown() noexcept
    {
        if (!bReady)
        {
            return;
        }

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        bReady = false;
    }

    void DebugOverlay::BeginFrame(const OverlayState& InState) noexcept
    {
        if (!bReady)
        {
            return;
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(12.0F, 12.0F), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(PanelWidth, 0.0F), ImGuiCond_FirstUseEver);

        if (ImGui::Begin("CBL 测试场景"))
        {
            DrawBackendSection(InState);
            DrawCameraSection(InState);
            DrawAnimationSection(InState);
            DrawProbeSection(InState);

            ImGui::SeparatorText("显示");
            ImGui::Checkbox("线框模式", &Toggles.bDrawWireframe);
        }
        ImGui::End();
    }

    void DebugOverlay::EndFrame(int32_t InWidth, int32_t InHeight) noexcept
    {
        if (!bReady)
        {
            return;
        }

        ImGui::Render();

        glViewport(0, 0, InWidth, InHeight);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    }

    void DebugOverlay::ProcessEvent(const SDL_Event& InEvent) noexcept
    {
        if (!bReady)
        {
            return;
        }

        ImGui_ImplSDL3_ProcessEvent(&InEvent);
    }

    bool DebugOverlay::IsReady() const noexcept
    {
        return bReady;
    }

    bool DebugOverlay::WantsMouseCapture() const noexcept
    {
        if (!bReady)
        {
            return false;
        }

        return ImGui::GetIO().WantCaptureMouse;
    }

    const OverlayToggles& DebugOverlay::GetToggles() const noexcept
    {
        return Toggles;
    }
}  // namespace Cbl::Demo::Debug
