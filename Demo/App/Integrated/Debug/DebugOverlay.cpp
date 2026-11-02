// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DebugOverlay.cpp
 * @brief 调试 HUD 的实现。
 */

#include <Integrated/Debug/DebugOverlay.h>

#include <glad/glad.h>

#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_sdl3.h>

#include <cstdio>
#include <filesystem>

namespace
{
    using OverlayState = Cbl::Demo::Debug::OverlayState;

    // HUD 面板初始宽度，单位像素。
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
            // .ttc 是字体集合：取第 0 个子字体。
            Config.FontNo = 0;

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

    /** 画一行逐子体支撑读数；数据全部来自宿主侧支撑表（规范 §9.7），HUD 不做几何查询。 */
    void DrawSubBodyRow(const OverlayState::SubBodyRow& InRow)
    {
        const char* label{InRow.Label != nullptr ? InRow.Label : "?"};
        if (!InRow.HasSupport)
        {
            ImGui::Text("%s: 无支撑", label);
            return;
        }

        ImGui::Text("%s: 支撑 %s 高度 %.3f m 离地 %.3f m %s%s",
                    label,
                    InRow.Surface != nullptr ? InRow.Surface : "?",
                    static_cast<double>(InRow.SupportZ),
                    static_cast<double>(InRow.Clearance),
                    InRow.Confirmed ? "已确认" : "未确认",
                    InRow.KernelContacted ? "（内核接触）" : "");
    }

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

    void DrawCameraSection(const OverlayState& InState)
    {
        ImGui::SeparatorText("相机");
        ImGui::Text("模式: %s（F 切换）", InState.CameraModeName != nullptr ? InState.CameraModeName : "?");
        ImGui::Text("观察距离: %.2f m", static_cast<double>(InState.CameraDistance));
        ImGui::Text("飞行速度: %.1f m/s", static_cast<double>(InState.CameraMoveSpeed));
    }

    void DrawAnimationSection(const OverlayState& InState)
    {
        ImGui::SeparatorText("动画");
        ImGui::Text("片段: %s", InState.AnimationName != nullptr ? InState.AnimationName : "（绑定姿势）");

        if (InState.AnimationDuration > 0.0F)
        {
            ImGui::ProgressBar(InState.AnimationTime / InState.AnimationDuration, ImVec2(-1.0F, 0.0F));
        }

        if (InState.MotionMatchingEnabled)
        {
            ImGui::SeparatorText("Motion Matching");
            ImGui::Text("状态: %s", InState.MotionMatchingStatus != nullptr ? InState.MotionMatchingStatus : "?");
            ImGui::Text("MM 片段: %s", InState.MotionClipName != nullptr ? InState.MotionClipName : "?");
            ImGui::Text("代价: %.3f   支撑面: %d   环境: %d",
                        static_cast<double>(InState.MotionCost),
                        InState.MotionSupportCount,
                        InState.MotionEnvironmentCount);
            ImGui::Text("过渡权重: %.2f   根偏移: %.4f m",
                        static_cast<double>(InState.MotionTransitionWeight),
                        static_cast<double>(InState.MotionRootOffset));
            ImGui::TextUnformatted("青色 = 查询预测，琥珀 = 选中候选未来");
        }
    }

    void DrawProbeSection(const OverlayState& InState)
    {
        ImGui::SeparatorText("足端探针（宿主逐子体支撑）");
        for (int32_t index = 0; index < InState.SubBodyCount; ++index)
        {
            DrawSubBodyRow(InState.SubBodies[index]);
        }
    }

    void DrawKernelSection(const OverlayState& InState)
    {
        ImGui::SeparatorText("内核（M1）");

        if (!InState.HasKernel)
        {
            ImGui::TextUnformatted("未启用");
            return;
        }

        ImGui::Text("位置: (%.3f, %.3f, %.3f) m",
                    static_cast<double>(InState.PositionX),
                    static_cast<double>(InState.PositionY),
                    static_cast<double>(InState.PositionZ));
        ImGui::Text("水平速率: %.3f m/s", static_cast<double>(InState.Speed));
        ImGui::Text("着地: %s   支撑质量: %s",
                    InState.Grounded ? "是" : "否",
                    InState.SupportQuality != nullptr ? InState.SupportQuality : "?");
        ImGui::Text("接触: %d 条   扫掠: %d 次", InState.ContactCount, InState.SweepCount);
        ImGui::Text("主动 / 被动冲量: %.2f / %.2f kg·m/s",
                    static_cast<double>(InState.ActiveImpulse),
                    static_cast<double>(InState.PassiveImpulse));
        ImGui::Text("牵引预算: %.0f N（混合后 %.0f N）",
                    static_cast<double>(InState.TractionActual),
                    static_cast<double>(InState.TractionEffective));
        ImGui::Text("物理步: %llu", static_cast<unsigned long long>(InState.StepIndex));

        // 朝向读数（★⑤）：模型朝向是渲染矩阵的朝向（纯平移 ⇒ 恒 0°），速度方向是位移方向，
        // 角速度是内核 @c CanonicalState::YawRate。三者分开显示，才能人工核对"朝向锁"。
        ImGui::SeparatorText("移动（v0）");
        ImGui::Text("朝向: 模型 %.1f°   速度方向 %.1f°   角速度 %.3f rad/s",
                    static_cast<double>(InState.FacingYawDegrees),
                    static_cast<double>(InState.VelocityYawDegrees),
                    static_cast<double>(InState.TurnRateRadPerSec));
        ImGui::Text("输入: %s   角色接收移动键: %s",
                    InState.InputName != nullptr ? InState.InputName : "设备",
                    InState.CharacterInputEnabled ? "是" : "否（自由相机）");
        ImGui::Text("档位: %s   目标 %.2f m/s   蓄力 %.2f",
                    InState.ActiveProfileName != nullptr ? InState.ActiveProfileName : "?",
                    static_cast<double>(InState.TargetSpeedMps),
                    static_cast<double>(InState.Charge));
        ImGui::Text("请求加速度: %.2f m/s²", static_cast<double>(InState.RequestedAccelerationMps2));
    }
}  // namespace

namespace Cbl::Demo::Debug
{
    /** 显示开关：改动即时生效，便于对照"模型 / 骨架 / 碰撞代理"三者。 */
    void DrawDisplayToggles(OverlayToggles& InOutToggles)
    {
        ImGui::SeparatorText("显示");
        ImGui::Checkbox("线框模式", &InOutToggles.DrawWireframe);
        ImGui::Checkbox("骨架", &InOutToggles.DrawSkeleton);
        ImGui::Checkbox("关节", &InOutToggles.DrawJoints);
        ImGui::Checkbox("足端射线", &InOutToggles.DrawFootRays);
        ImGui::Checkbox("足端探针（内核）", &InOutToggles.DrawProbes);
        ImGui::Checkbox("接触代理盒（内核）", &InOutToggles.DrawCollisionBoxes);
        ImGui::Checkbox("包含代理（内核）", &InOutToggles.DrawContainment);
        ImGui::Checkbox("支撑与接触点（内核）", &InOutToggles.DrawSupport);
        ImGui::Checkbox("状态位置坐标系（内核）", &InOutToggles.DrawStateFrame);
        ImGui::Checkbox("足端轨迹", &InOutToggles.DrawTrails);
        ImGui::Checkbox("调试图元参与深度测试", &InOutToggles.DebugDepthTest);
    }
}  // namespace Cbl::Demo::Debug

namespace Cbl::Demo::Debug
{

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

        // 关闭 imgui.ini 持久化：默认会写到进程当前工作目录，落地位置随启动方式变化。
        ImGui::GetIO().IniFilename = nullptr;

        ImGui::StyleColorsDark();
        (void)LoadCjkFont();

        // 物理可视化默认全开：不勾选也能看到内核的探针球、支撑与状态坐标系。
        Toggles.DrawSkeleton = true;
        Toggles.DrawJoints = true;
        Toggles.DrawTrails = true;
        Toggles.DrawFootRays = true;
        Toggles.DrawProbes = true;
        Toggles.DrawCollisionSpheres = true;
        Toggles.DrawCollisionBoxes = true;
        Toggles.DrawContainment = true;
        Toggles.DrawSupport = true;
        Toggles.DrawStateFrame = true;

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

        Ready = true;
        return true;
    }

    void DebugOverlay::Shutdown() noexcept
    {
        if (!Ready)
        {
            return;
        }

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        Ready = false;
    }

    void DebugOverlay::BeginFrame(const OverlayState& InState) noexcept
    {
        if (!Ready)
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
            DrawKernelSection(InState);
            DrawDisplayToggles(Toggles);
        }
        ImGui::End();
    }

    void DebugOverlay::EndFrame(int32_t InWidth, int32_t InHeight) noexcept
    {
        if (!Ready)
        {
            return;
        }

        ImGui::Render();

        glViewport(0, 0, InWidth, InHeight);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    }

    void DebugOverlay::ProcessEvent(const SDL_Event& InEvent) noexcept
    {
        if (!Ready)
        {
            return;
        }

        ImGui_ImplSDL3_ProcessEvent(&InEvent);
    }

    bool DebugOverlay::IsReady() const noexcept
    {
        return Ready;
    }

    bool DebugOverlay::WantsMouseCapture() const noexcept
    {
        if (!Ready)
        {
            return false;
        }

        return ImGui::GetIO().WantCaptureMouse;
    }

    void DebugOverlay::SetToggles(const OverlayToggles& InToggles) noexcept
    {
        Toggles = InToggles;
    }

    const OverlayToggles& DebugOverlay::GetToggles() const noexcept
    {
        return Toggles;
    }
}  // namespace Cbl::Demo::Debug
