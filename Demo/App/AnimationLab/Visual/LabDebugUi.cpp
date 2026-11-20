// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabDebugUi.cpp
 * @brief 调试面板的绘制实现：ImGui 初始化、样式、四页内容与快捷键提示。
 *
 * 面板刻意做成“测量仪器”而不是卡片式 HUD：石墨底、单一琥珀色强调、数值等宽、
 * 不画装饰性圆角。所有中文字符串都走 Tr()，缺 CJK 字体时自动退回英文。
 */

#include <AnimationLab/Lab/LabTuning.h>
#include <AnimationLab/Visual/LabDebugUi.h>

#include <Demo/Kit/Core/Window.h>

#include <SDL3/SDL.h>
#include <glm/glm.hpp>
#include <imgui.h>

#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        constexpr ImU32 AccentColor{IM_COL32(232, 162, 58, 255)};
        constexpr ImU32 TealColor{IM_COL32(98, 199, 192, 255)};
        constexpr ImU32 GreenColor{IM_COL32(116, 194, 118, 255)};
        constexpr ImU32 MutedColor{IM_COL32(125, 138, 148, 255)};
        constexpr ImU32 GridColor{IM_COL32(43, 52, 60, 255)};
        constexpr ImU32 PlotBackgroundColor{IM_COL32(14, 18, 22, 255)};

        constexpr ImVec4 AccentText{0.91F, 0.64F, 0.23F, 1.0F};
        constexpr ImVec4 TealText{0.38F, 0.78F, 0.75F, 1.0F};
        constexpr ImVec4 GreenText{0.45F, 0.76F, 0.46F, 1.0F};
        constexpr ImVec4 RedText{0.85F, 0.39F, 0.31F, 1.0F};
        constexpr ImVec4 MutedText{0.49F, 0.54F, 0.58F, 1.0F};
        constexpr ImVec4 BodyText{0.84F, 0.87F, 0.89F, 1.0F};

        constexpr float MonoFontSize{14.0F};
        constexpr float UiFontSize{17.0F};
        constexpr double NoticeSeconds{2.5};

        struct UiRuntime
        {
            ImFont* MonoFont{nullptr};
            bool HasCjkGlyphs{false};
            bool Initialized{false};
            /** 未缩放的样式；窗口尺寸变化时从它重新派生。 */
            ImGuiStyle BaseStyle{};
            /** 当前文字/控件的统一缩放，1 = 1280×720 基准。 */
            float Scale{1.0F};
            float AppliedScale{-1.0F};
        };

        [[nodiscard]] UiRuntime& Runtime() noexcept
        {
            static UiRuntime runtime{};
            return runtime;
        }

        /** @return 当前面板的统一缩放；1280×720 为 1，最小 0.72，最大 1.35。 */
        [[nodiscard]] float UiScale() noexcept
        {
            return Runtime().Scale;
        }

        /** @return 按窗口短边计算缩放并把字体/样式一起应用；只在比例变化时重建样式。 */
        void ApplyUiScale() noexcept
        {
            UiRuntime& runtime{Runtime()};
            if (!runtime.Initialized)
            {
                return;
            }
            const ImGuiIO& io{ImGui::GetIO()};
            if ((io.DisplaySize.x < 1.0F) || (io.DisplaySize.y < 1.0F))
            {
                return;
            }
            const float horizontal{io.DisplaySize.x / 1280.0F};
            const float vertical{io.DisplaySize.y / 720.0F};
            const float scale{std::clamp(std::min(horizontal, vertical), 0.72F, 1.35F)};
            if ((std::fabs(scale - runtime.AppliedScale) < 0.01F) && (io.FontGlobalScale == runtime.Scale))
            {
                return;
            }
            runtime.Scale = scale;
            runtime.AppliedScale = scale;
            ImGuiStyle style{runtime.BaseStyle};
            style.ScaleAllSizes(scale);
            ImGui::GetStyle() = style;
            ImGui::GetIO().FontGlobalScale = scale;
        }

        [[nodiscard]] bool FileExists(const char* InPath) noexcept
        {
            if (InPath == nullptr)
            {
                return false;
            }
            std::FILE* stream{std::fopen(InPath, "rb")};
            if (stream == nullptr)
            {
                return false;
            }
            (void)std::fclose(stream);
            return true;
        }

        [[nodiscard]] bool HasChineseGlyphs() noexcept
        {
            return Runtime().HasCjkGlyphs;
        }

        /** @return 中文或英文字符串；中文缺字形时退回英文。 */
        [[nodiscard]] const char* Tr(const LabDebugUiState& InState,
                                     const char* InChinese,
                                     const char* InEnglish) noexcept
        {
            return ((InState.Language == LabDebugLanguage::Chinese) && HasChineseGlyphs()) ? InChinese : InEnglish;
        }

        [[nodiscard]] const char* YesNo(const LabDebugUiState& InState, bool InValue) noexcept
        {
            if (InValue)
            {
                return Tr(InState, "是", "yes");
            }
            return Tr(InState, "否", "no");
        }

        void MonoTextV(const char* InFormat, va_list InArgs)
        {
            if (Runtime().MonoFont != nullptr)
            {
                ImGui::PushFont(Runtime().MonoFont, MonoFontSize);
                ImGui::TextV(InFormat, InArgs);
                ImGui::PopFont();
                return;
            }
            ImGui::TextV(InFormat, InArgs);
        }

        void MonoText(const char* InFormat, ...) IM_FMTARGS(1);
        void MonoText(const char* InFormat, ...)
        {
            va_list args;
            va_start(args, InFormat);
            MonoTextV(InFormat, args);
            va_end(args);
        }

        void MutedLabel(const char* InText)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, MutedText);
            ImGui::TextUnformatted(InText);
            ImGui::PopStyleColor();
        }

        /** 长说明按面板宽度换行；英文比中文长一倍，不能靠 TextUnformatted 截断。 */
        void MutedWrapped(const char* InText)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, MutedText);
            ImGui::PushTextWrapPos(0.0F);
            ImGui::TextWrapped("%s", InText);
            ImGui::PopTextWrapPos();
            ImGui::PopStyleColor();
        }

        void ColoredWrapped(const ImVec4& InColor, const char* InText)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, InColor);
            ImGui::PushTextWrapPos(0.0F);
            ImGui::TextWrapped("%s", InText);
            ImGui::PopTextWrapPos();
            ImGui::PopStyleColor();
        }

        void HelpMarker(const char* InText)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("(?)");
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26.0F);
                ImGui::TextUnformatted(InText);
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }

        void SectionHeader(const char* InTitle)
        {
            const float scale{UiScale()};
            ImGui::Dummy(ImVec2(0.0F, 3.0F * scale));
            const ImVec2 origin{ImGui::GetCursorScreenPos()};
            const float lineHeight{ImGui::GetTextLineHeight()};
            ImGui::GetWindowDrawList()->AddRectFilled(
                origin, ImVec2(origin.x + (3.0F * scale), origin.y + lineHeight), AccentColor);
            ImGui::SetCursorScreenPos(ImVec2(origin.x + (11.0F * scale), origin.y));
            ImGui::PushStyleColor(ImGuiCol_Text, AccentText);
            ImGui::TextUnformatted(InTitle);
            ImGui::PopStyleColor();
            ImGui::Separator();
        }

        void RuleLine()
        {
            const ImVec2 origin{ImGui::GetCursorScreenPos()};
            ImGui::GetWindowDrawList()->AddLine(
                origin, ImVec2(origin.x + ImGui::GetContentRegionAvail().x, origin.y), GridColor, 1.0F);
            ImGui::Dummy(ImVec2(0.0F, 5.0F * UiScale()));
        }

        void LabelText(const char* InText)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, MutedText);
            ImGui::TextUnformatted(InText);
            ImGui::PopStyleColor();
        }

        void StatusText(const char* InText, bool InOk, bool InWarn = false)
        {
            ImGui::TextColored(InOk ? GreenText : (InWarn ? AccentText : RedText), "%s", InText);
        }

        /** 一行“标签 / 等宽数值”。 */
        void Row(const char* InLabel, const char* InFormat, ...) IM_FMTARGS(2);
        void Row(const char* InLabel, const char* InFormat, ...)
        {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            LabelText(InLabel);
            ImGui::TableSetColumnIndex(1);
            va_list args;
            va_start(args, InFormat);
            MonoTextV(InFormat, args);
            va_end(args);
        }

        /** 一行“标签 / 界面字体文本”，用于会随语言变化的取值（是/否、滑移状态）。 */
        void RowText(const char* InLabel, const char* InValue)
        {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            LabelText(InLabel);
            ImGui::TableSetColumnIndex(1);
            ImGui::TextUnformatted(InValue);
        }

        /**
         * @brief 标签在上、滑条占满一行的紧凑控件。
         *
         * 右栏较窄时，ImGui 默认把标签画在滑条右侧会被窗口裁掉；标签单独一行既不会
         * 挤压滑条，也能挂帮助标记。
         */
        [[nodiscard]] bool LabeledSlider(const char* InLabel,
                                         const char* InId,
                                         float* InOutValue,
                                         float InMin,
                                         float InMax,
                                         const char* InFormat,
                                         const char* InTooltip = nullptr)
        {
            LabelText(InLabel);
            if (InTooltip != nullptr)
            {
                HelpMarker(InTooltip);
            }
            ImGui::PushID(InId);
            ImGui::SetNextItemWidth(-1.0F);
            const bool changed{ImGui::SliderFloat("##value", InOutValue, InMin, InMax, InFormat)};
            ImGui::PopID();
            return changed;
        }

        [[nodiscard]] bool BeginRows(const char* InId)
        {
            if (!ImGui::BeginTable(InId, 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoPadOuterX))
            {
                return false;
            }
            ImGui::TableSetupColumn("##label", ImGuiTableColumnFlags_WidthStretch, 0.46F);
            ImGui::TableSetupColumn("##value", ImGuiTableColumnFlags_WidthStretch, 0.54F);
            return true;
        }

        void EndRows()
        {
            ImGui::EndTable();
        }

        [[nodiscard]] bool ToggleButton(const char* InLabel, bool InActive)
        {
            if (InActive)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.35F, 0.24F, 0.09F, 1.0F));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.45F, 0.31F, 0.12F, 1.0F));
                ImGui::PushStyleColor(ImGuiCol_Text, AccentText);
            }
            const bool pressed{ImGui::SmallButton(InLabel)};
            if (InActive)
            {
                ImGui::PopStyleColor(3);
            }
            return pressed;
        }

        void AddNotice(LabDebugUiState& InOutState, const char* InChinese, const char* InEnglish)
        {
            InOutState.NoticeChinese = InChinese;
            InOutState.NoticeEnglish = InEnglish;
            InOutState.NoticeUntilSeconds = ImGui::GetTime() + NoticeSeconds;
        }

        /** 把 Lab 调试开关同步到内核；开关本身已由调用方写入 app.Settings。 */
        void CommitSettings(LabApp& InOutApp, LabDebugUiState& InOutState)
        {
            ApplyLabDebugSettings(InOutApp);
            InOutState.SettingsDirty = true;
        }

        [[nodiscard]] float HorizontalSpeed(const LabMoveState& InState) noexcept
        {
            return std::sqrt((InState.Velocity.x * InState.Velocity.x) + (InState.Velocity.z * InState.Velocity.z));
        }

        [[nodiscard]] const char* SlipStateText(const LabDebugUiState& InState, double InRatio) noexcept
        {
            if ((InRatio >= 0.95) && (InRatio <= 1.05))
            {
                return Tr(InState, "在门限内", "within gate");
            }
            return (InRatio < 0.95) ? Tr(InState, "推进不足", "under-travel") : Tr(InState, "滑移超限", "over-slip");
        }

        [[nodiscard]] const char* ModeText(const LabDebugUiState& InState, bool InPhysical) noexcept
        {
            return InPhysical ? Tr(InState, "接触驱动（CBL）", "contact-driven (CBL)")
                              : Tr(InState, "输入积分（非物理）", "kinematic (non-physical)");
        }
    }  // namespace

    // ===== 历史缓冲 =====

    void LabDebugHistory::Push(const LabDebugSample& InSample) noexcept
    {
        Samples[static_cast<std::size_t>(Head)] = InSample;
        Head = (Head + 1) % Capacity;
        if (Size < Capacity)
        {
            ++Size;
        }
    }

    void LabDebugHistory::Clear() noexcept
    {
        Head = 0;
        Size = 0;
    }

    [[nodiscard]] const LabDebugSample& LabDebugHistory::At(int InIndex) const noexcept
    {
        static const LabDebugSample empty{};
        if ((InIndex < 0) || (InIndex >= Size))
        {
            return empty;
        }
        const int index{(Head - Size + InIndex + Capacity) % Capacity};
        return Samples[static_cast<std::size_t>(index)];
    }

    void ResetLabDebugUiLayers(LabDebugUiState& InOutState) noexcept
    {
        InOutState.Layers = InOutState.DefaultLayers;
    }

    void NotifyLabDebugUi(LabDebugUiState& InOutState, const char* InChinese, const char* InEnglish) noexcept
    {
        if (!Runtime().Initialized)
        {
            return;
        }
        AddNotice(InOutState, InChinese, InEnglish);
    }

    // ===== ImGui 生命周期 =====

    [[nodiscard]] bool InitializeLabDebugUi(Core::Window& InWindow) noexcept
    {
        UiRuntime& runtime{Runtime()};
        if (runtime.Initialized)
        {
            return true;
        }
        IMGUI_CHECKVERSION();
        if (ImGui::CreateContext() == nullptr)
        {
            std::fprintf(stderr, "ImGui context creation failed\n");
            return false;
        }
        ImGuiIO& io{ImGui::GetIO()};
        io.IniFilename = nullptr;
        io.LogFilename = nullptr;
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        io.ConfigWindowsMoveFromTitleBarOnly = true;
        ImGui::StyleColorsDark();

        ImGuiStyle& style{ImGui::GetStyle()};
        style.WindowPadding = ImVec2(14.0F, 10.0F);
        style.FramePadding = ImVec2(8.0F, 5.0F);
        style.ItemSpacing = ImVec2(8.0F, 6.0F);
        style.ItemInnerSpacing = ImVec2(6.0F, 4.0F);
        style.CellPadding = ImVec2(6.0F, 3.0F);
        style.GrabMinSize = 12.0F;
        style.WindowRounding = 2.0F;
        style.ChildRounding = 2.0F;
        style.FrameRounding = 2.0F;
        style.PopupRounding = 2.0F;
        style.ScrollbarRounding = 2.0F;
        style.GrabRounding = 2.0F;
        style.TabRounding = 2.0F;
        style.WindowBorderSize = 1.0F;
        style.FrameBorderSize = 0.0F;
        style.TabBorderSize = 0.0F;

        ImVec4* colors{style.Colors};
        colors[ImGuiCol_Text] = BodyText;
        colors[ImGuiCol_TextDisabled] = MutedText;
        colors[ImGuiCol_WindowBg] = ImVec4(0.086F, 0.110F, 0.129F, 0.97F);
        colors[ImGuiCol_ChildBg] = ImVec4(0.067F, 0.086F, 0.102F, 1.0F);
        colors[ImGuiCol_PopupBg] = ImVec4(0.067F, 0.086F, 0.102F, 0.98F);
        colors[ImGuiCol_Border] = ImVec4(0.17F, 0.20F, 0.24F, 1.0F);
        colors[ImGuiCol_BorderShadow] = ImVec4(0.0F, 0.0F, 0.0F, 0.0F);
        colors[ImGuiCol_FrameBg] = ImVec4(0.15F, 0.18F, 0.21F, 1.0F);
        colors[ImGuiCol_FrameBgHovered] = ImVec4(0.20F, 0.23F, 0.26F, 1.0F);
        colors[ImGuiCol_FrameBgActive] = ImVec4(0.25F, 0.27F, 0.28F, 1.0F);
        colors[ImGuiCol_TitleBg] = ImVec4(0.055F, 0.071F, 0.086F, 1.0F);
        colors[ImGuiCol_TitleBgActive] = ImVec4(0.075F, 0.098F, 0.118F, 1.0F);
        colors[ImGuiCol_TitleBgCollapsed] = ImVec4(0.055F, 0.071F, 0.086F, 1.0F);
        colors[ImGuiCol_MenuBarBg] = ImVec4(0.075F, 0.098F, 0.118F, 1.0F);
        colors[ImGuiCol_ScrollbarBg] = ImVec4(0.055F, 0.071F, 0.086F, 1.0F);
        colors[ImGuiCol_ScrollbarGrab] = ImVec4(0.20F, 0.24F, 0.27F, 1.0F);
        colors[ImGuiCol_CheckMark] = AccentText;
        colors[ImGuiCol_SliderGrab] = ImVec4(0.91F, 0.64F, 0.23F, 1.0F);
        colors[ImGuiCol_SliderGrabActive] = ImVec4(1.0F, 0.78F, 0.38F, 1.0F);
        colors[ImGuiCol_Button] = ImVec4(0.14F, 0.18F, 0.21F, 1.0F);
        colors[ImGuiCol_ButtonHovered] = ImVec4(0.20F, 0.25F, 0.29F, 1.0F);
        colors[ImGuiCol_ButtonActive] = ImVec4(0.28F, 0.30F, 0.30F, 1.0F);
        colors[ImGuiCol_Header] = ImVec4(0.18F, 0.22F, 0.25F, 1.0F);
        colors[ImGuiCol_HeaderHovered] = ImVec4(0.24F, 0.28F, 0.30F, 1.0F);
        colors[ImGuiCol_HeaderActive] = ImVec4(0.30F, 0.33F, 0.33F, 1.0F);
        colors[ImGuiCol_Separator] = ImVec4(0.17F, 0.20F, 0.24F, 1.0F);
        colors[ImGuiCol_SeparatorHovered] = AccentText;
        colors[ImGuiCol_SeparatorActive] = AccentText;
        colors[ImGuiCol_Tab] = ImVec4(0.10F, 0.13F, 0.15F, 1.0F);
        colors[ImGuiCol_TabHovered] = ImVec4(0.22F, 0.24F, 0.23F, 1.0F);
        colors[ImGuiCol_TabSelected] = ImVec4(0.30F, 0.23F, 0.12F, 1.0F);
        colors[ImGuiCol_TabDimmed] = ImVec4(0.10F, 0.13F, 0.15F, 1.0F);
        colors[ImGuiCol_TabDimmedSelected] = ImVec4(0.18F, 0.17F, 0.14F, 1.0F);
        colors[ImGuiCol_PlotLines] = TealText;
        colors[ImGuiCol_PlotLinesHovered] = AccentText;
        colors[ImGuiCol_PlotHistogram] = AccentText;
        colors[ImGuiCol_TextSelectedBg] = ImVec4(0.30F, 0.23F, 0.12F, 1.0F);
        runtime.BaseStyle = style;

        // 中文字形：Windows 自带雅黑/黑体；其它平台按常见 Noto/PingFang 路径探测。
        const char* cjkCandidates[]{
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/msyh.ttf",
            "C:/Windows/Fonts/simhei.ttf",
            "C:/Windows/Fonts/simsun.ttc",
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/System/Library/Fonts/PingFang.ttc",
        };
        ImFontConfig cjkConfig;
        cjkConfig.OversampleH = 2;
        cjkConfig.OversampleV = 2;
        cjkConfig.PixelSnapH = true;
        for (const char* path : cjkCandidates)
        {
            if (!FileExists(path))
            {
                continue;
            }
            ImFont* font{io.Fonts->AddFontFromFileTTF(
                path, UiFontSize, &cjkConfig, io.Fonts->GetGlyphRangesChineseSimplifiedCommon())};
            if (font != nullptr)
            {
                runtime.HasCjkGlyphs = true;
                break;
            }
        }
        if (!runtime.HasCjkGlyphs)
        {
            (void)io.Fonts->AddFontDefault();
            std::fprintf(stderr, "debug ui: no CJK font found; Chinese labels fall back to English\n");
        }

        const char* monoCandidates[]{
            "C:/Windows/Fonts/consola.ttf",
            "C:/Windows/Fonts/cour.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
            "/System/Library/Fonts/Menlo.ttc",
        };
        for (const char* path : monoCandidates)
        {
            if (!FileExists(path))
            {
                continue;
            }
            ImFontConfig monoConfig;
            monoConfig.OversampleH = 2;
            monoConfig.OversampleV = 2;
            monoConfig.PixelSnapH = true;
            runtime.MonoFont = io.Fonts->AddFontFromFileTTF(path, MonoFontSize, &monoConfig);
            if (runtime.MonoFont != nullptr)
            {
                break;
            }
        }

        if (!ImGui_ImplSDL3_InitForOpenGL(InWindow.GetHandle(), SDL_GL_GetCurrentContext()))
        {
            std::fprintf(stderr, "ImGui SDL3 backend initialization failed\n");
            ImGui::DestroyContext();
            return false;
        }
        if (!ImGui_ImplOpenGL3_Init())
        {
            std::fprintf(stderr, "ImGui OpenGL3 backend initialization failed\n");
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            return false;
        }
        runtime.Initialized = true;
        return true;
    }

    void ShutdownLabDebugUi() noexcept
    {
        UiRuntime& runtime{Runtime()};
        if (!runtime.Initialized)
        {
            return;
        }
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        runtime = UiRuntime{};
    }

    [[nodiscard]] bool ProcessLabDebugUiEvent(const SDL_Event& InEvent) noexcept
    {
        if (!Runtime().Initialized)
        {
            return false;
        }
        return ImGui_ImplSDL3_ProcessEvent(&InEvent);
    }

    void BeginLabDebugUiFrame() noexcept
    {
        if (!Runtime().Initialized)
        {
            return;
        }
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ApplyUiScale();
        ImGui::NewFrame();
    }

    void EndLabDebugUiFrame() noexcept
    {
        if (!Runtime().Initialized)
        {
            return;
        }
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    }

    [[nodiscard]] bool LabDebugUiIsInitialized() noexcept
    {
        return Runtime().Initialized;
    }

    [[nodiscard]] bool LabDebugUiWantsKeyboard() noexcept
    {
        if (!Runtime().Initialized)
        {
            return false;
        }
        const ImGuiIO& io{ImGui::GetIO()};
        return io.WantTextInput || io.WantCaptureKeyboard;
    }

    [[nodiscard]] bool LabDebugUiWantsMouse() noexcept
    {
        return Runtime().Initialized && ImGui::GetIO().WantCaptureMouse;
    }

    // ===== 采样与图表 =====

    namespace
    {
        void UpdateFootSlipDisplay(LabDebugUiState& InOutState, const LabApp& InApp) noexcept
        {
            const LabKernelState& kernel{InApp.Kernel};
            for (std::uint32_t foot{0U}; foot < static_cast<std::uint32_t>(Anim::MaxFeet); ++foot)
            {
                LabFootSlipDisplay& display{InOutState.FootSlip[foot]};
                if (kernel.Ready && (foot < kernel.FootCount))
                {
                    const LabFootContact& contact{kernel.Feet[foot]};
                    display.LimitMeters = contact.SlipLimitMeters;
                    // 只在有锚点、且已经进入稳定支撑相时刷新；摆动/换步期间保留
                    // 上一次有效值，面板不会在跑步时闪成 0 或“--”。
                    if (contact.Stance && contact.SlipSampleValid)
                    {
                        display.SlipMeters = contact.SlipMeters;
                        display.PeakMeters = contact.PeakSlipMeters;
                        display.SpeedMps = contact.SlipSpeedMps;
                        display.Valid = true;
                    }
                }
                else
                {
                    display.LimitMeters = LabKernelSettings{}.PerLegSlipLimitMeters;
                }
            }
        }

        void SampleHistory(LabDebugUiState& InOutState, const LabApp& InApp, float InFrameSeconds) noexcept
        {
            InOutState.SmoothedFrameSeconds =
                (InOutState.SmoothedFrameSeconds <= 0.0F)
                    ? InFrameSeconds
                    : (InOutState.SmoothedFrameSeconds + ((InFrameSeconds - InOutState.SmoothedFrameSeconds) * 0.08F));
            if (InApp.Tick == InOutState.LastSampleTick)
            {
                return;
            }
            InOutState.LastSampleTick = static_cast<std::uint32_t>(InApp.Tick);
            if (!InApp.Settings.ProfileTick)
            {
                // 关闭采样后冻结历史；不能让曲线掉到 0 被误读成“耗时变好了”。
                return;
            }
            LabDebugSample sample{};
            sample.Movement = static_cast<float>(InApp.TickTiming.Movement);
            sample.Kernel = IsLabKernelActive(InApp) ? static_cast<float>(InApp.Kernel.LastStepMicroseconds) : 0.0F;
            sample.Query = static_cast<float>(InApp.TickTiming.Query);
            sample.Runtime = static_cast<float>(InApp.TickTiming.Runtime);
            sample.Pose = static_cast<float>(InApp.TickTiming.Pose);
            sample.Grounding = static_cast<float>(InApp.TickTiming.Grounding);
            sample.Contacts = static_cast<float>(InApp.TickTiming.Contacts);
            sample.Total = static_cast<float>(InApp.TickTiming.Total);
            sample.Frame = InFrameSeconds * 1000000.0F;
            sample.Search = InApp.MotionReport.SearchMicroseconds;
            sample.SlipRatio = static_cast<float>(InApp.Kernel.DistanceSlipRatio);
            sample.FootSlip = InApp.Kernel.FootSlipRatio;
            InOutState.History.Push(sample);
        }

        struct PlotSeries
        {
            const char* Chinese;
            const char* English;
            ImU32 Color;
            float LabDebugSample::* Field;
            float Scale;
        };

        [[nodiscard]] float NiceCeiling(float InValue) noexcept
        {
            const float value{std::max(InValue, 1.0e-4F)};
            const float exponent{std::floor(std::log10(value))};
            const float base{std::pow(10.0F, exponent)};
            const float normalized{value / base};
            float nice{1.0F};
            if (normalized > 5.0F)
            {
                nice = 10.0F;
            }
            else if (normalized > 2.0F)
            {
                nice = 5.0F;
            }
            else if (normalized > 1.0F)
            {
                nice = 2.0F;
            }
            return nice * base;
        }

        void DrawLegend(const LabDebugUiState& InState, const PlotSeries* InSeries, int InCount, const char* InId)
        {
            // 英文标签比中文长一倍以上；固定单行会越界。用 2–4 列的小表自动换行，
            // 色块与标签仍对齐。
            const int columns{std::max(1, std::min(InCount, (InCount > 4) ? 4 : InCount))};
            ImGui::PushID(InId);
            if (ImGui::BeginTable("##legend", columns, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX))
            {
                for (int column{0}; column < columns; ++column)
                {
                    ImGui::TableSetupColumn("##col", ImGuiTableColumnFlags_WidthStretch, 1.0F);
                }
                for (int index{0}; index < InCount; ++index)
                {
                    if ((index % columns) == 0)
                    {
                        ImGui::TableNextRow();
                    }
                    ImGui::TableSetColumnIndex(index % columns);
                    const ImVec2 origin{ImGui::GetCursorScreenPos()};
                    const float scale{UiScale()};
                    ImGui::Dummy(ImVec2(9.0F * scale, 9.0F * scale));
                    ImGui::GetWindowDrawList()->AddRectFilled(
                        ImVec2(origin.x, origin.y + (2.0F * scale)),
                        ImVec2(origin.x + (8.0F * scale), origin.y + (10.0F * scale)),
                        InSeries[index].Color);
                    ImGui::SameLine(0.0F, 4.0F * scale);
                    ImGui::TextUnformatted(Tr(InState, InSeries[index].Chinese, InSeries[index].English));
                }
                ImGui::EndTable();
            }
            ImGui::PopID();
        }

        /**
         * @brief 手绘折线图：共享时间轴、最多 8 条序列、悬停十字线。
         *
         * @param InFixedMin / InFixedMax 都大于 0 时使用固定量程（滑移比用）；否则按
         *        历史峰值自动取“好看”的整数刻度。
         */
        void DrawPlot(const LabDebugUiState& InState,
                      const char* InId,
                      const PlotSeries* InSeries,
                      int InSeriesCount,
                      float InHeight,
                      float InFixedMin,
                      float InFixedMax,
                      const char* InUnit,
                      float InBandMin = 0.0F,
                      float InBandMax = 0.0F)
        {
            const float scale{UiScale()};
            const float height{InHeight * scale};
            const int sampleCount{InState.History.Count()};
            const ImVec2 origin{ImGui::GetCursorScreenPos()};
            const float width{std::max(ImGui::GetContentRegionAvail().x, 80.0F)};
            ImGui::InvisibleButton(InId, ImVec2(width, height));
            const bool hovered{ImGui::IsItemHovered()};
            const ImVec2 end{origin.x + width, origin.y + height};
            ImDrawList* draw{ImGui::GetWindowDrawList()};
            draw->AddRectFilled(origin, end, PlotBackgroundColor);
            draw->AddRect(origin, end, GridColor);

            float minimum{InFixedMin};
            float maximum{InFixedMax};
            if (!(maximum > minimum))
            {
                minimum = 0.0F;
                float peak{0.0F};
                for (int index{0}; index < sampleCount; ++index)
                {
                    const LabDebugSample& sample{InState.History.At(index)};
                    for (int series{0}; series < InSeriesCount; ++series)
                    {
                        peak = std::max(peak, (sample.*(InSeries[series].Field)) * InSeries[series].Scale);
                    }
                }
                maximum = NiceCeiling(peak * 1.15F);
            }
            const float span{std::max(maximum - minimum, 1.0e-5F)};
            const auto toY = [&](float InValue) noexcept
            {
                const float t{std::clamp((InValue - minimum) / span, 0.0F, 1.0F)};
                return end.y - (t * (height - (8.0F * scale))) - (4.0F * scale);
            };

            if (InBandMax > InBandMin)
            {
                const float top{toY(InBandMax)};
                const float bottom{toY(InBandMin)};
                draw->AddRectFilled(
                    ImVec2(origin.x + 1.0F, top), ImVec2(end.x - 1.0F, bottom), IM_COL32(116, 194, 118, 26));
                draw->AddLine(ImVec2(origin.x, toY(1.0F)), ImVec2(end.x, toY(1.0F)), IM_COL32(116, 194, 118, 90));
            }
            for (int grid{0}; grid <= 3; ++grid)
            {
                const float t{static_cast<float>(grid) / 3.0F};
                const float y{end.y - (t * (height - (8.0F * scale))) - (4.0F * scale)};
                draw->AddLine(ImVec2(origin.x, y), ImVec2(end.x, y), GridColor);
            }

            std::array<ImVec2, LabDebugHistory::Capacity> points{};
            for (int series{0}; series < InSeriesCount; ++series)
            {
                if (sampleCount < 2)
                {
                    continue;
                }
                for (int index{0}; index < sampleCount; ++index)
                {
                    const float t{static_cast<float>(index) / static_cast<float>(sampleCount - 1)};
                    const float value{(InState.History.At(index).*(InSeries[series].Field)) * InSeries[series].Scale};
                    points[static_cast<std::size_t>(index)] = ImVec2(origin.x + (t * width), toY(value));
                }
                draw->AddPolyline(points.data(), sampleCount, InSeries[series].Color, ImDrawFlags_None, 1.5F);
            }

            char scaleLabel[64]{};
            std::snprintf(scaleLabel, sizeof(scaleLabel), "%.2f %s", static_cast<double>(maximum), InUnit);
            draw->AddText(ImVec2(origin.x + 6.0F, origin.y + 4.0F), MutedColor, scaleLabel);

            if (hovered && (sampleCount >= 2) && (width > 1.0F))
            {
                const float mouseX{ImGui::GetIO().MousePos.x};
                const float t{std::clamp((mouseX - origin.x) / width, 0.0F, 1.0F)};
                const int index{static_cast<int>(std::lround(t * static_cast<float>(sampleCount - 1)))};
                const float x{origin.x + ((static_cast<float>(index) / static_cast<float>(sampleCount - 1)) * width)};
                draw->AddLine(ImVec2(x, origin.y), ImVec2(x, end.y), IM_COL32(255, 255, 255, 36));
                const LabDebugSample& sample{InState.History.At(index)};
                for (int series{0}; series < InSeriesCount; ++series)
                {
                    draw->AddCircleFilled(ImVec2(x, toY((sample.*(InSeries[series].Field)) * InSeries[series].Scale)),
                                          (2.5F * scale),
                                          InSeries[series].Color);
                }
                ImGui::BeginTooltip();
                ImGui::TextUnformatted(Tr(InState, "悬停采样", "hovered sample"));
                for (int series{0}; series < InSeriesCount; ++series)
                {
                    ImGui::TextColored(ImColor(InSeries[series].Color),
                                       "%s: %.3f %s",
                                       Tr(InState, InSeries[series].Chinese, InSeries[series].English),
                                       static_cast<double>((sample.*(InSeries[series].Field)) * InSeries[series].Scale),
                                       InUnit);
                }
                ImGui::EndTooltip();
            }
            ImGui::Dummy(ImVec2(0.0F, 2.0F));
            DrawLegend(InState, InSeries, InSeriesCount, InId);
        }

        [[nodiscard]] float SampleField(const LabDebugHistory& InHistory,
                                        int InIndex,
                                        float LabDebugSample::* InField) noexcept
        {
            return InHistory.At(InIndex).*InField;
        }

        void DrawPhaseTable(const LabDebugUiState& InState, const LabDebugHistory& InHistory)
        {
            struct PhaseRow
            {
                const char* Chinese;
                const char* English;
                float LabDebugSample::* Field;
            };
            const PhaseRow rows[]{
                {"总 tick", "total tick", &LabDebugSample::Total},
                {"物理 / 移动", "physics / movement", &LabDebugSample::Movement},
                {"内核求解", "kernel solve", &LabDebugSample::Kernel},
                {"查询组装", "query build", &LabDebugSample::Query},
                {"MM 运行时", "MM runtime", &LabDebugSample::Runtime},
                {"姿态层", "pose layer", &LabDebugSample::Pose},
                {"显示接地", "grounding", &LabDebugSample::Grounding},
                {"接触采样", "contacts", &LabDebugSample::Contacts},
                {"MM 搜索", "MM search", &LabDebugSample::Search},
                {"渲染帧", "render frame", &LabDebugSample::Frame},
            };
            const int count{InHistory.Count()};
            if (!ImGui::BeginTable("##phase-table",
                                   4,
                                   ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp |
                                       ImGuiTableFlags_NoPadOuterX))
            {
                return;
            }
            ImGui::TableSetupColumn(Tr(InState, "阶段", "phase"), ImGuiTableColumnFlags_WidthStretch, 0.40F);
            ImGui::TableSetupColumn(Tr(InState, "最近", "last"), ImGuiTableColumnFlags_WidthStretch, 0.20F);
            ImGui::TableSetupColumn(Tr(InState, "平均", "avg"), ImGuiTableColumnFlags_WidthStretch, 0.20F);
            ImGui::TableSetupColumn(Tr(InState, "峰值", "peak"), ImGuiTableColumnFlags_WidthStretch, 0.20F);
            ImGui::TableHeadersRow();
            for (const PhaseRow& row : rows)
            {
                float last{0.0F};
                float sum{0.0F};
                float peak{0.0F};
                for (int index{0}; index < count; ++index)
                {
                    const float value{SampleField(InHistory, index, row.Field)};
                    sum += value;
                    peak = std::max(peak, value);
                    if (index == (count - 1))
                    {
                        last = value;
                    }
                }
                const float average{(count > 0) ? (sum / static_cast<float>(count)) : 0.0F};
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                LabelText(Tr(InState, row.Chinese, row.English));
                for (int column{1}; column <= 3; ++column)
                {
                    ImGui::TableSetColumnIndex(column);
                    const float value{(column == 1) ? last : ((column == 2) ? average : peak)};
                    MonoText("%.3f", static_cast<double>(value) * 0.001);
                }
            }
            ImGui::EndTable();
        }

        // ===== 选项页 =====

        void AutoValueText(const char* InFormat, ...) IM_FMTARGS(1);

        void DrawOptionsPage(LabDebugUiState& InOutState, LabApp& InOutApp)
        {
            const bool physical{IsLabKernelActive(InOutApp)};
            SectionHeader(Tr(InOutState, "移动模式", "locomotion mode"));
            if (ToggleButton(Tr(InOutState, "接触驱动（CBL）", "contact-driven (CBL)"), physical))
            {
                if (!SetLabContactLocomotion(InOutApp, true))
                {
                    AddNotice(InOutState, "内核装配失败，保持非物理模式", "kernel init failed; stayed kinematic");
                }
                InOutState.SettingsDirty = true;
            }
            ImGui::SameLine();
            if (ToggleButton(Tr(InOutState, "输入积分（非物理）", "kinematic (non-physical)"), !physical))
            {
                (void)SetLabContactLocomotion(InOutApp, false);
                InOutState.SettingsDirty = true;
            }
            MutedWrapped(Tr(InOutState,
                            "非物理模式由输入直接积分位移，不产生接触载荷与滑移读数；用于对照 CBL 规范。",
                            "Kinematic mode integrates input directly; no contact load or slip readouts. Use it "
                            "as the non-physical reference against the CBL spec."));
            if (physical)
            {
                if (ImGui::Checkbox(
                        Tr(InOutState, "步幅速度锁（非物理 A/B）", "stride velocity lock (non-physical A/B)"),
                        &InOutApp.Settings.StrideLockedVelocity))
                {
                    InOutState.SettingsDirty = true;
                }
                HelpMarker(Tr(InOutState,
                              "把身体水平速度直接写成支撑脚步幅，绕开接触冲量预算；只用于对照。",
                              "Writes support-foot stride velocity directly into body velocity, bypassing the "
                              "contact impulse budget. Comparison only."));
            }

            SectionHeader(Tr(InOutState, "叠加显示", "overlays"));
            if (ImGui::BeginTable("##layer-grid", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX))
            {
                ImGui::TableSetupColumn("##left", ImGuiTableColumnFlags_WidthStretch, 0.5F);
                ImGui::TableSetupColumn("##right", ImGuiTableColumnFlags_WidthStretch, 0.5F);
                const auto pair = [&InOutState](const char* InChineseA,
                                                const char* InEnglishA,
                                                bool* InValueA,
                                                const char* InChineseB,
                                                const char* InEnglishB,
                                                bool* InValueB)
                {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::Checkbox(Tr(InOutState, InChineseA, InEnglishA), InValueA);
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Checkbox(Tr(InOutState, InChineseB, InEnglishB), InValueB);
                };
                pair("骨骼 (F6)",
                     "Skeleton (F6)",
                     &InOutState.Layers.Skeleton,
                     "关节十字",
                     "Joint markers",
                     &InOutState.Layers.JointMarkers);
                pair("MM 预测曲线 (F7)",
                     "MM prediction (F7)",
                     &InOutState.Layers.MotionTrajectory,
                     "MM 候选轨迹",
                     "MM candidate trail",
                     &InOutState.Layers.CandidateTrajectory);
                pair("胶囊体预览 (F8)",
                     "Capsule preview (F8)",
                     &InOutState.Layers.Capsule,
                     "脚部接地贴花",
                     "Foot decals",
                     &InOutState.Layers.FootDecals);
                pair("脚部接地探针",
                     "Foot ground probes",
                     &InOutState.Layers.FootProbes,
                     "接地调试箭头",
                     "Grounding arrows",
                     &InOutState.Layers.FootGrounding);
                pair("接触法线",
                     "Contact normals",
                     &InOutState.Layers.SupportNormals,
                     "接触点",
                     "Contact points",
                     &InOutState.Layers.ContactPoints);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Checkbox(Tr(InOutState, "身体轴", "Body axes"), &InOutState.Layers.BodyAxes);
                ImGui::TableSetColumnIndex(1);
                if (ImGui::SmallButton(Tr(InOutState, "叠加层默认", "default overlays")))
                {
                    ResetLabDebugUiLayers(InOutState);
                }
                ImGui::EndTable();
            }
            if (InOutState.Layers.FootDecals)
            {
                char decalLabel[96]{};
                std::snprintf(decalLabel,
                              sizeof(decalLabel),
                              "%s %d / %d",
                              Tr(InOutState, "脚印历史", "footprint history"),
                              InOutApp.FootDecals.Count,
                              LabFootDecalState::Capacity);
                AutoValueText("%s", decalLabel);
            }
            MutedWrapped(Tr(InOutState,
                            "叠加层只画宿主侧读数；关掉不改变仿真、物理或滑移统计。",
                            "Overlays only draw host-side readouts; disabling them does not change simulation, "
                            "physics, or slip statistics."));

            SectionHeader(Tr(InOutState, "物理与接地开关", "physics and grounding"));
            const auto live =
                [&InOutState, &InOutApp](const char* InChinese, const char* InEnglish, bool* InValue, bool InKernelSide)
            {
                if (ImGui::Checkbox(Tr(InOutState, InChinese, InEnglish), InValue))
                {
                    if (InKernelSide)
                    {
                        CommitSettings(InOutApp, InOutState);
                    }
                    else
                    {
                        InOutState.SettingsDirty = true;
                    }
                }
            };
            live("显示层接地", "display grounding", &InOutApp.Settings.FootGrounding, false);
            live("脚部驱动身体高度", "foot-driven body height", &InOutApp.Settings.FootBodyFollow, false);
            live("身体地面跟随", "body ground follow", &InOutApp.Settings.GroundFollow, true);
            live("支撑面法向冲量", "support-normal impulse", &InOutApp.Settings.SupportImpulse, true);
            live("接触发力门控", "contact force gating", &InOutApp.Settings.ContactGating, true);
            live("材质摩擦表", "material friction table", &InOutApp.Settings.MaterialFriction, true);
            live("防滑调速器（实验）", "slip governor (experimental)", &InOutApp.Settings.SlipGovernor, true);
            live("逐脚表面速度", "per-foot surface velocity", &InOutApp.Settings.PerFootSurfaceVelocity, true);
            live("双支撑副脚锚点", "secondary foot anchor", &InOutApp.Settings.SecondaryFootLock, false);
            live("转向支撑脚 pivot", "turn support pivot", &InOutApp.Settings.TurnPivot, false);
            MutedWrapped(Tr(InOutState,
                            "脚锁 / 副脚锚点默认关闭：接触驱动下它们只会把腿拉长。",
                            "Foot lock and the secondary anchor default off: under contact drive they only "
                            "stretch the leg."));

            SectionHeader(Tr(InOutState, "追踪输出", "tracing"));
            if (ImGui::Checkbox(Tr(InOutState, "逐 tick 性能采样", "per-tick profiling"),
                                &InOutApp.Settings.ProfileTick))
            {
                InOutState.SettingsDirty = true;
            }
            HelpMarker(Tr(InOutState,
                          "记录每个阶段最近一 tick 的耗时，性能页用它画折线；关闭后历史停止更新。",
                          "Records the last tick's per-phase timings for the performance charts. History stops "
                          "updating when off."));
            if (ImGui::Checkbox(Tr(InOutState, "接触 trace", "contact trace"), &InOutApp.Settings.TraceContact))
            {
                CommitSettings(InOutApp, InOutState);
            }
            HelpMarker(Tr(InOutState,
                          "逐 tick 打印接触、牵引、滑移与内核步耗时到 stdout。",
                          "Prints contacts, traction, slip, and kernel step time to stdout every tick."));
            ImGui::Checkbox(Tr(InOutState, "MM trace", "MM trace"), &InOutApp.Settings.TraceMm);
            HelpMarker(Tr(InOutState,
                          "逐 tick 打印片段、帧、代价、评估帧数与搜索耗时。",
                          "Prints clip, frame, cost, evaluated frames, and search time every tick."));
            ImGui::Checkbox(Tr(InOutState, "协同 trace", "coupling trace"), &InOutApp.Settings.TraceCoupling);
            if (ImGui::Checkbox(Tr(InOutState, "120 tick 耗时汇总", "120-tick timing summary"),
                                &InOutApp.Settings.TraceTiming))
            {
                InOutState.SettingsDirty = true;
            }
        }

        // ===== 动画页 =====

        [[nodiscard]] bool ContainsCaseInsensitive(std::string_view InHaystack, std::string_view InNeedle) noexcept
        {
            if (InNeedle.empty())
            {
                return true;
            }
            if (InNeedle.size() > InHaystack.size())
            {
                return false;
            }
            for (std::size_t offset{0U}; (offset + InNeedle.size()) <= InHaystack.size(); ++offset)
            {
                bool match{true};
                for (std::size_t index{0U}; index < InNeedle.size(); ++index)
                {
                    const unsigned char left{static_cast<unsigned char>(InHaystack[offset + index])};
                    const unsigned char right{static_cast<unsigned char>(InNeedle[index])};
                    const auto lower = [](unsigned char InValue) noexcept
                    {
                        return static_cast<unsigned char>((InValue >= 'A' && InValue <= 'Z') ? (InValue + 32)
                                                                                             : InValue);
                    };
                    if (lower(left) != lower(right))
                    {
                        match = false;
                        break;
                    }
                }
                if (match)
                {
                    return true;
                }
            }
            return false;
        }

        /** @return 该腿上一 tick 的自动请求力；内核未就绪时给一个可编辑的起点。 */
        [[nodiscard]] float AutoForceForFoot(const LabApp& InApp, std::uint32_t InFoot) noexcept
        {
            if (InApp.Kernel.Ready && (InFoot < InApp.Kernel.FootCount))
            {
                return InApp.Kernel.Feet[InFoot].RequestedForceNewtons;
            }
            const double mass{InApp.Kernel.Ready ? InApp.Kernel.HostConfig.MassKilograms : 80.0};
            return static_cast<float>(mass * 3.0);
        }

        /** 一行“自动值”提示；避免按钮状态与读数各说各话。 */
        void AutoValueText(const char* InFormat, ...) IM_FMTARGS(1);
        void AutoValueText(const char* InFormat, ...)
        {
            char buffer[128]{};
            va_list args;
            va_start(args, InFormat);
            std::vsnprintf(buffer, sizeof(buffer), InFormat, args);
            va_end(args);
            ImGui::PushStyleColor(ImGuiCol_Text, MutedText);
            ImGui::TextUnformatted(buffer);
            ImGui::PopStyleColor();
        }

        /**
         * @brief 单条腿的内核发力控件。
         *
         * 所有滑块都是物理量：N、s、deg、μ、m/s。自动值保持当前速度伺服的
         * 行为；取消“自动”后才写入该腿的覆盖。
         */
        void DrawLegTuning(LabDebugUiState& InOutState, LabApp& InOutApp, LabLegTuning& InOutLeg, std::uint32_t InFoot)
        {
            ImGui::PushID(static_cast<int>(InFoot));
            const bool left{InFoot == 0U};
            const char* title{Tr(InOutState, left ? "左腿 (L)" : "右腿 (R)", left ? "left leg (L)" : "right leg (R)")};
            if (!ImGui::CollapsingHeader(title, ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::PopID();
                return;
            }
            const LabFootContact* contact{(InOutApp.Kernel.Ready && (InFoot < InOutApp.Kernel.FootCount))
                                              ? &InOutApp.Kernel.Feet[InFoot]
                                              : nullptr};
            {
                const LabFootSlipDisplay& slip{InOutState.FootSlip[InFoot]};
                char readout[192]{};
                std::snprintf(readout,
                              sizeof(readout),
                              "%s %.0f/%.0f N  %s %.1f mm / %s %.1f mm",
                              Tr(InOutState, "请求/推进", "req/prop"),
                              (contact != nullptr) ? contact->RequestedForceNewtons : 0.0F,
                              (contact != nullptr) ? contact->BodyForceNewtons : 0.0F,
                              Tr(InOutState, "滑移", "slip"),
                              static_cast<double>(slip.SlipMeters) * 1000.0,
                              Tr(InOutState, "门限", "limit"),
                              static_cast<double>(slip.LimitMeters) * 1000.0);
                if (slip.Valid)
                {
                    const bool ok{slip.SlipMeters <= slip.LimitMeters};
                    ImGui::TextColored(ok ? GreenText : RedText, "%s", readout);
                }
                else
                {
                    ImGui::TextUnformatted(readout);
                }
            }

            bool forceAuto{InOutLeg.ForceNewtons < 0.0F};
            if (ImGui::Checkbox(Tr(InOutState, "自动推进力", "automatic drive force"), &forceAuto))
            {
                InOutLeg.ForceNewtons = forceAuto ? -1.0F : std::max(50.0F, AutoForceForFoot(InOutApp, InFoot));
            }
            HelpMarker(
                Tr(InOutState,
                   "自动值来自速度伺服按载荷分给该腿的请求力；关闭后直接写该腿的 N。",
                   "Automatic uses the speed servo's force share for this leg; off writes this leg's force in N."));
            if (forceAuto)
            {
                AutoValueText(Tr(InOutState, "自动 %.0f N", "auto %.0f N"), AutoForceForFoot(InOutApp, InFoot));
            }
            else
            {
                (void)LabeledSlider(Tr(InOutState, "推进力", "drive force"),
                                    "leg-force",
                                    &InOutLeg.ForceNewtons,
                                    0.0F,
                                    3000.0F,
                                    "%.0f N",
                                    Tr(InOutState,
                                       "该腿请求的总推进力；静摩擦锥与载荷转移仍会封顶。",
                                       "Total requested drive force for this leg; the static friction cone and load "
                                       "transfer still cap it."));
            }

            bool windupAuto{InOutLeg.WindupSeconds < 0.0F};
            if (ImGui::Checkbox(Tr(InOutState, "自动前摇", "automatic wind-up"), &windupAuto))
            {
                const float globalWindup{InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.ForceWindupSeconds
                                                               : LabKernelSettings{}.ForceWindupSeconds};
                InOutLeg.WindupSeconds = windupAuto ? -1.0F : globalWindup;
            }
            if (windupAuto)
            {
                const float globalWindup{InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.ForceWindupSeconds
                                                               : LabKernelSettings{}.ForceWindupSeconds};
                AutoValueText(Tr(InOutState, "自动 %.3f s（全局）", "auto %.3f s (global)"), globalWindup);
            }
            else
            {
                (void)LabeledSlider(
                    Tr(InOutState, "前摇", "wind-up"),
                    "leg-windup",
                    &InOutLeg.WindupSeconds,
                    0.0F,
                    0.50F,
                    "%.3f s",
                    Tr(InOutState,
                       "该腿从支撑相开始到满力的时间；0 = 当帧满力，Run/Jog 步幅驱动跳过前摇。",
                       "Time from stance start to full force for this leg; 0 = immediate. Stride-driven "
                       "Run/Jog skips wind-up."));
            }

            (void)LabeledSlider(Tr(InOutState, "后摇（接触尾段）", "follow-through (contact tail)"),
                                "leg-follow-through",
                                &InOutLeg.FollowThroughSeconds,
                                0.0F,
                                0.40F,
                                "%.3f s",
                                Tr(InOutState,
                                   "该腿离开支撑相但仍贴地时的收敛时间；0 = 当帧断力。",
                                   "Decay time after this leg leaves stance while still touching; 0 = cut force "
                                   "immediately."));
            (void)LabeledSlider(Tr(InOutState, "发力方向", "drive direction"),
                                "leg-direction",
                                &InOutLeg.DirectionDegrees,
                                -90.0F,
                                90.0F,
                                "%.1f deg",
                                Tr(InOutState,
                                   "该腿推进力绕世界 Y 轴的偏转；用于检查左右腿发力方向是否对称。",
                                   "Rotates this leg's drive around world Y; use it to compare left/right symmetry."));

            bool brakeAuto{InOutLeg.BrakeCoefficient < 0.0F};
            if (ImGui::Checkbox(Tr(InOutState, "自动制动系数", "automatic brake coefficient"), &brakeAuto))
            {
                InOutLeg.BrakeCoefficient = brakeAuto
                                                ? -1.0F
                                                : (InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.BrakeCoefficient
                                                                         : LabKernelSettings{}.BrakeCoefficient);
            }
            if (brakeAuto)
            {
                const float globalBrake{InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.BrakeCoefficient
                                                              : LabKernelSettings{}.BrakeCoefficient};
                AutoValueText(Tr(InOutState, "自动 μ_b %.2f（全局）", "auto μ_b %.2f (global)"), globalBrake);
            }
            else
            {
                (void)LabeledSlider(Tr(InOutState, "制动系数 μ_b", "brake coefficient μ_b"),
                                    "leg-brake",
                                    &InOutLeg.BrakeCoefficient,
                                    0.0F,
                                    1.50F,
                                    "%.2f",
                                    Tr(InOutState,
                                       "该腿的腿部制动系数；按接触脚载荷加权进身体制动通道。",
                                       "This leg's braking coefficient; weighted by contact load into the body brake "
                                       "channel."));
            }

            bool slipAuto{InOutLeg.SlipLimitMeters < 0.0F};
            if (ImGui::Checkbox(Tr(InOutState, "自动滑移门限", "automatic slip limit"), &slipAuto))
            {
                InOutLeg.SlipLimitMeters = slipAuto
                                               ? -1.0F
                                               : (InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.PerLegSlipLimitMeters
                                                                        : LabKernelSettings{}.PerLegSlipLimitMeters);
            }
            if (slipAuto)
            {
                const float referenceSlip{InOutApp.Kernel.Ready ? InOutApp.Kernel.Settings.PerLegSlipLimitMeters
                                                                : LabKernelSettings{}.PerLegSlipLimitMeters};
                AutoValueText(Tr(InOutState, "自动 %.1f mm（逐腿参考）", "auto %.1f mm (per-leg reference)"),
                              static_cast<double>(referenceSlip) * 1000.0);
            }
            else
            {
                (void)LabeledSlider(Tr(InOutState, "滑移门限（m）", "slip limit (m)"),
                                    "leg-slip",
                                    &InOutLeg.SlipLimitMeters,
                                    0.005F,
                                    0.30F,
                                    "%.3f m",
                                    Tr(InOutState,
                                       "该腿的**绝对**滑移门限：当前接触点到本次落脚点的水平距离超过它后，"
                                       "只衰减这条腿的推进力，不影响另一条腿。绿色=在门限内，红色=超限。"
                                       "速率只在读数里作诊断，不参与门禁。",
                                       "This leg's absolute slip limit: horizontal distance from the current "
                                       "contact point to the plant anchor. Exceeding it derates only this leg's "
                                       "drive. Green = within, red = over. Rate is diagnostic only."));
            }
            if ((contact != nullptr) && ImGui::CollapsingHeader(Tr(InOutState, "本腿实时读数", "live leg readout")))
            {
                const float loadShare{std::clamp(contact->LoadShare, 0.0F, 1.0F)};
                if (BeginRows(left ? "##leg-readout-l" : "##leg-readout-r"))
                {
                    Row(Tr(InOutState, "请求 / 推进", "request / propulsion"),
                        "%.0f / %.0f N",
                        contact->RequestedForceNewtons,
                        contact->BodyForceNewtons);
                    const LabFootSlipDisplay& slip{InOutState.FootSlip[InFoot]};
                    Row(Tr(InOutState, "载荷 / 蓄力 / 绝对滑移", "load / charge / absolute slip"),
                        "%.0f %% / %.2f / %.1f mm",
                        loadShare * 100.0F,
                        contact->ForceCharge,
                        static_cast<double>(slip.SlipMeters) * 1000.0);
                    Row(Tr(InOutState, "滑移峰值 / 门限 / 速率", "slip peak / limit / rate"),
                        "%.1f / %.1f mm / %.2f m/s",
                        static_cast<double>(slip.PeakMeters) * 1000.0,
                        static_cast<double>(slip.LimitMeters) * 1000.0,
                        static_cast<double>(slip.SpeedMps));
                    EndRows();
                }
            }
            ImGui::PopID();
        }

        void DrawAnimationPage(LabDebugUiState& InOutState, LabApp& InOutApp, const LabMoveConfig& InMoveConfig)
        {
            if (!InOutApp.MotionMatchingReady)
            {
                MutedLabel(Tr(InOutState, "Motion Matching 未就绪。", "Motion Matching is not ready."));
                return;
            }
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            if (database.Clips.empty())
            {
                MutedLabel(Tr(InOutState, "数据库没有片段。", "The database has no clips."));
                return;
            }
            if (InOutApp.ClipTuning.size() != database.Clips.size())
            {
                ResetLabClipTuning(InOutApp);
            }
            const std::uint32_t currentClip{InOutApp.MotionReport.SelectedClip};
            const auto isConnected = [&InOutApp](std::uint32_t InClip) noexcept
            { return LabClipConnectedToRuntime(InOutApp, InClip); };

            // 只列出运动图实际消费的片段。Jump/Land/Roll/Swim/Crouch 与已移除的
            // Sprint 资产即使还在数据库里，也没有可编辑的发力输入。
            std::vector<int> connected{};
            connected.reserve(database.Clips.size());
            for (std::size_t index{0U}; index < database.Clips.size(); ++index)
            {
                if (isConnected(static_cast<std::uint32_t>(index)))
                {
                    connected.push_back(static_cast<int>(index));
                }
            }
            if (connected.empty())
            {
                MutedLabel(
                    Tr(InOutState, "没有已接入运动图的片段。", "No clips are connected to the locomotion graph."));
                return;
            }
            if (InOutState.FollowCurrentClip && (currentClip < database.Clips.size()) && isConnected(currentClip))
            {
                InOutState.SelectedClip = static_cast<std::int32_t>(currentClip);
            }
            const auto selectedIsConnected = [&connected](std::int32_t InClip) noexcept
            { return std::find(connected.begin(), connected.end(), static_cast<int>(InClip)) != connected.end(); };
            if (!selectedIsConnected(InOutState.SelectedClip))
            {
                InOutState.SelectedClip =
                    isConnected(currentClip) ? static_cast<std::int32_t>(currentClip) : connected.front();
            }

            const Anim::ClipInfo& selected{database.Clips[static_cast<std::size_t>(InOutState.SelectedClip)]};
            if (ImGui::CollapsingHeader(Tr(InOutState, "当前片段信息", "current clip info")))
            {
                if (BeginRows("##clip-info"))
                {
                    Row(Tr(InOutState, "片段", "clip"), "%s", selected.Name.c_str());
                    Row(Tr(InOutState, "时长", "duration"), "%.2f s", static_cast<double>(selected.Duration));
                    Row(Tr(InOutState, "authored 速度", "authored speed"),
                        "%.2f m/s",
                        static_cast<double>(selected.AuthoredSpeedMps));
                    Row(Tr(InOutState, "接触时长", "contact time"),
                        "%.3f s",
                        static_cast<double>(selected.ContactSeconds));
                    Row(Tr(InOutState, "播放 / 目标", "playback / target"),
                        "%.2f / %.2f m/s",
                        static_cast<double>(InOutApp.MotionQuery.PlaybackSpeedMps),
                        static_cast<double>(InOutApp.Movement.GaitTarget));
                    Row(Tr(InOutState, "帧 / 时间", "frame / time"),
                        "%u / %.2f s",
                        InOutApp.MotionReport.SelectedFrame,
                        static_cast<double>(InOutApp.MotionReport.FrameTime));
                    Row(Tr(InOutState, "标签位", "tag mask"), "0x%08X", selected.Tags);
                    RowText(Tr(InOutState, "循环", "looping"), YesNo(InOutState, selected.Looping));
                    EndRows();
                }
            }

            const bool animLayout{ImGui::BeginTable(
                "##animation-layout", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoPadOuterX)};
            if (animLayout)
            {
                ImGui::TableSetupColumn("##clips", ImGuiTableColumnFlags_WidthStretch, 0.42F);
                ImGui::TableSetupColumn("##tuning", ImGuiTableColumnFlags_WidthStretch, 0.58F);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
            }
            SectionHeader(Tr(InOutState, "片段列表（已接入）", "clip list (connected)"));
            ImGui::Checkbox(Tr(InOutState, "跟随当前片段", "follow current clip"), &InOutState.FollowCurrentClip);
            ImGui::SameLine();
            if (ImGui::SmallButton(Tr(InOutState, "选中当前", "select current")) && isConnected(currentClip))
            {
                InOutState.SelectedClip = static_cast<std::int32_t>(currentClip);
                InOutState.FollowCurrentClip = true;
            }
            ImGui::SetNextItemWidth(-1.0F);
            ImGui::InputTextWithHint("##clip-filter",
                                     Tr(InOutState, "筛选片段名…", "filter clip names…"),
                                     InOutState.ClipFilter.data(),
                                     InOutState.ClipFilter.size());
            std::vector<int> filtered{};
            std::vector<const char*> names{};
            filtered.reserve(connected.size());
            names.reserve(connected.size());
            for (const int index : connected)
            {
                if (ContainsCaseInsensitive(database.Clips[static_cast<std::size_t>(index)].Name,
                                            InOutState.ClipFilter.data()))
                {
                    filtered.push_back(index);
                    names.push_back(database.Clips[static_cast<std::size_t>(index)].Name.c_str());
                }
            }
            int listSelection{-1};
            for (std::size_t index{0U}; index < filtered.size(); ++index)
            {
                if (filtered[index] == InOutState.SelectedClip)
                {
                    listSelection = static_cast<int>(index);
                    break;
                }
            }
            if (!names.empty())
            {
                if (ImGui::ListBox("##clip-list", &listSelection, names.data(), static_cast<int>(names.size()), 7))
                {
                    InOutState.SelectedClip = filtered[static_cast<std::size_t>(listSelection)];
                    InOutState.FollowCurrentClip = false;
                }
            }
            else
            {
                MutedLabel(Tr(InOutState, "没有匹配的片段。", "No matching clips."));
            }
            char countLabel[96]{};
            std::snprintf(countLabel,
                          sizeof(countLabel),
                          "%s %zu / %zu",
                          Tr(InOutState, "已接入", "connected"),
                          connected.size(),
                          database.Clips.size());
            AutoValueText("%s", countLabel);
            MutedWrapped(Tr(InOutState,
                            "Jump / Land / Roll / Swim / Crouch 与已移除的 Sprint 片段没有接入移动查询，不在此列表。",
                            "Jump, land, roll, swim, crouch and removed Sprint clips are not connected to the "
                            "locomotion query and are not listed."));

            if (animLayout)
            {
                ImGui::TableNextColumn();
            }
            InOutState.SelectedClip =
                std::clamp(InOutState.SelectedClip, 0, static_cast<std::int32_t>(database.Clips.size()) - 1);
            LabClipTuning& tuning{InOutApp.ClipTuning[static_cast<std::size_t>(InOutState.SelectedClip)]};
            const char* currentClipName{(currentClip < database.Clips.size()) ? database.Clips[currentClip].Name.c_str()
                                                                              : "?"};
            const bool editingCurrent{isConnected(currentClip) &&
                                      (InOutState.SelectedClip == static_cast<std::int32_t>(currentClip))};
            SectionHeader(Tr(InOutState, "内核发力输入", "kernel drive inputs"));
            if (editingCurrent)
            {
                AutoValueText(Tr(InOutState, "正在调当前播放片段：%s", "tuning current playback: %s"), currentClipName);
            }
            if (!editingCurrent && isConnected(currentClip))
            {
                char mismatch[256]{};
                std::snprintf(mismatch,
                              sizeof(mismatch),
                              Tr(InOutState,
                                 "当前播放：%s；正在编辑：%s。其他片段的参数不会作用到当前播放，"
                                 "除非点“应用到当前播放片段”。",
                                 "Playing: %s; editing: %s. Another clip's tuning does not affect the current "
                                 "playback unless you apply it with the button below."),
                              currentClipName,
                              selected.Name.c_str());
                ColoredWrapped(AccentText, mismatch);
                if (ImGui::Button(Tr(InOutState, "应用到当前播放片段", "apply to current playback")))
                {
                    InOutApp.ClipTuning[static_cast<std::size_t>(currentClip)] = tuning;
                    AddNotice(InOutState, "已应用到当前播放片段", "Applied to current playback");
                }
            }
            MutedWrapped(Tr(InOutState,
                            "下面是直接写进内核的物理量：推进力 N、前摇/后摇 s、方向 deg、制动 μ_b、滑移门限。"
                            "自动值使用速度伺服；取消自动才覆盖该腿。只有进入支撑相的脚才会出力。"
                            "直接力会暂时关闭该腿的步幅传送带，便于直测发力；未覆盖的腿仍走原步幅权威。",
                            "These are physical values written into the kernel: force in N, wind-up and follow-through "
                            "in s, direction in deg, brake μ_b and slip limit. Automatic keeps the speed servo; turn "
                            "it off to override that leg. Only a foot in stance can push. A direct force temporarily "
                            "disables that leg's stride conveyor so the force can be felt in the demo; untouched legs "
                            "keep the original stride authority."));
            if (InOutApp.Kernel.Ready && (InOutApp.Kernel.FootCount >= 2U))
            {
                const auto summaryLeg =
                    [&InOutState](char InTag, float InForceNewtons, const LabFootSlipDisplay& InDisplay)
                {
                    ImGui::Text("%c %.0fN", InTag, InForceNewtons);
                    ImGui::SameLine(0.0F, 5.0F);
                    const bool ok{InDisplay.SlipMeters <= InDisplay.LimitMeters};
                    if (InDisplay.Valid)
                    {
                        ImGui::TextColored(ok ? GreenText : RedText,
                                           "%s %.1f/%.1f mm",
                                           Tr(InOutState, "滑移", "slip"),
                                           static_cast<double>(InDisplay.SlipMeters) * 1000.0,
                                           static_cast<double>(InDisplay.LimitMeters) * 1000.0);
                        return;
                    }
                    ImGui::Text("%s %.1f/%.1f mm",
                                Tr(InOutState, "滑移", "slip"),
                                static_cast<double>(InDisplay.SlipMeters) * 1000.0,
                                static_cast<double>(InDisplay.LimitMeters) * 1000.0);
                };
                summaryLeg('L', InOutApp.Kernel.Feet[0U].RequestedForceNewtons, InOutState.FootSlip[0U]);
                ImGui::SameLine(0.0F, 12.0F);
                summaryLeg('R', InOutApp.Kernel.Feet[1U].RequestedForceNewtons, InOutState.FootSlip[1U]);
            }
            if (ImGui::BeginTabBar("##leg-tabs", ImGuiTabBarFlags_FittingPolicyScroll))
            {
                if (ImGui::BeginTabItem(Tr(InOutState, "左腿 L", "left leg L")))
                {
                    DrawLegTuning(InOutState, InOutApp, LegTuningForFoot(tuning, 0U), 0U);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem(Tr(InOutState, "右腿 R", "right leg R")))
                {
                    DrawLegTuning(InOutState, InOutApp, LegTuningForFoot(tuning, 1U), 1U);
                    ImGui::EndTabItem();
                }
                ImGui::EndTabBar();
            }
            if (ImGui::Button(Tr(InOutState, "左腿参数复制到右腿", "copy left leg to right")))
            {
                LegTuningForFoot(tuning, 1U) = LegTuningForFoot(tuning, 0U);
                AddNotice(InOutState, "左腿参数已复制到右腿", "Left leg tuning copied to right");
            }
            ImGui::SameLine();
            if (ImGui::Button(Tr(InOutState, "本片段恢复默认", "reset this clip")))
            {
                tuning = LabClipTuning{};
                AddNotice(InOutState, "片段发力参数已恢复", "Clip drive tuning restored");
            }
            ImGui::SameLine();
            if (ImGui::Button(Tr(InOutState, "应用到全部片段", "apply to all clips")))
            {
                const LabClipTuning copy{tuning};
                for (LabClipTuning& entry : InOutApp.ClipTuning)
                {
                    entry = copy;
                }
                AddNotice(InOutState, "发力参数已应用到全部片段", "Drive tuning applied to all clips");
            }
            ImGui::SameLine();
            if (ImGui::Button(Tr(InOutState, "全部恢复默认", "reset all clips")))
            {
                ResetLabClipTuning(InOutApp);
                // ResetLabClipTuning 会重建 vector；此后不得再使用 tuning 引用。
                AddNotice(InOutState, "全部片段已恢复默认", "All clip tunings restored");
            }

            if (animLayout)
            {
                ImGui::EndTable();
            }

            SectionHeader(Tr(InOutState, "移动层参数", "movement parameters"));
            if (LabeledSlider(
                    Tr(InOutState, "移动转向速率", "moving turn rate"),
                    "moving-turn-rate",
                    &InOutApp.Settings.MoveTurnRate,
                    0.0F,
                    10.0F,
                    "%.2f rad/s",
                    Tr(InOutState, "0 = 使用默认分档（2.5 rad/s）。", "0 = use the default tier (2.5 rad/s).")))
            {
                InOutState.SettingsDirty = true;
            }
            if (LabeledSlider(
                    Tr(InOutState, "大角度转向速率", "large-turn rate"),
                    "large-turn-rate",
                    &InOutApp.Settings.FastTurnRate,
                    0.0F,
                    12.0F,
                    "%.2f rad/s",
                    Tr(InOutState, "0 = 使用默认分档（6.0 rad/s）。", "0 = use the default tier (6.0 rad/s).")))
            {
                InOutState.SettingsDirty = true;
            }
            if (BeginRows("##move-readout"))
            {
                Row(Tr(InOutState, "加速 / 减速", "accel / decel"),
                    "%.2f / %.2f m/s²",
                    static_cast<double>(InMoveConfig.AccelerationMps2),
                    static_cast<double>(InMoveConfig.DecelerationMps2));
                Row(Tr(InOutState, "转向牵引预算", "turn traction budget"),
                    "%.2f m/s²",
                    static_cast<double>(InMoveConfig.TurnDirectionTractionMps2));
                Row(Tr(InOutState, "最小转弯半径", "min turn radius"),
                    "%.2f m",
                    static_cast<double>(InMoveConfig.MinTurnRadiusMeters));
                EndRows();
            }
        }
    }  // namespace

    // ===== 性能页与物理页 =====

    namespace
    {
        void DrawPerformancePage(LabDebugUiState& InOutState, LabApp& InOutApp)
        {
            const double frameMs{static_cast<double>(InOutState.SmoothedFrameSeconds) * 1000.0};
            const double fps{(InOutState.SmoothedFrameSeconds > 1.0e-5F)
                                 ? (1.0 / static_cast<double>(InOutState.SmoothedFrameSeconds))
                                 : 0.0};
            SectionHeader(Tr(InOutState, "采样", "sampling"));
            bool profile{InOutApp.Settings.ProfileTick};
            if (ImGui::Checkbox(Tr(InOutState, "逐 tick 性能采样", "per-tick profiling"), &profile))
            {
                InOutApp.Settings.ProfileTick = profile;
                InOutState.SettingsDirty = true;
            }
            ImGui::SameLine();
            if (ImGui::Button(Tr(InOutState, "清空历史", "clear history")))
            {
                InOutState.History.Clear();
                InOutState.LastSampleTick = 0xFFFFFFFFU;
            }
            if (!profile)
            {
                ColoredWrapped(AccentText,
                               Tr(InOutState,
                                  "采样已关闭：历史保留但不再更新。",
                                  "Profiling is off: history is kept but no longer updates."));
            }
            if (BeginRows("##perf-summary"))
            {
                Row(Tr(InOutState, "渲染帧", "render frame"), "%.3f ms", frameMs);
                Row(Tr(InOutState, "FPS", "FPS"), "%.1f", fps);
                Row(Tr(InOutState, "采样窗口", "sample window"),
                    "%d / %d",
                    InOutState.History.Count(),
                    LabDebugHistory::Capacity);
                Row(Tr(InOutState, "最近 tick 总耗时", "last tick total"),
                    "%.3f ms",
                    static_cast<double>(InOutApp.TickTiming.Total) * 0.001);
                const bool kernelActive{IsLabKernelActive(InOutApp)};
                Row(Tr(InOutState, "内核求解 / 位移", "kernel solve / move"),
                    "%.3f / %.3f ms",
                    kernelActive ? static_cast<double>(InOutApp.Kernel.LastStepMicroseconds) * 0.001 : 0.0,
                    kernelActive ? static_cast<double>(InOutApp.Kernel.LastMovementMicroseconds) * 0.001 : 0.0);
                EndRows();
            }

            SectionHeader(Tr(InOutState, "各阶段耗时", "phase timings (ms)"));
            const PlotSeries phaseSeries[]{
                {"物理", "physics", AccentColor, &LabDebugSample::Movement, 0.001F},
                {"内核", "kernel", IM_COL32(238, 132, 86, 255), &LabDebugSample::Kernel, 0.001F},
                {"查询", "query", TealColor, &LabDebugSample::Query, 0.001F},
                {"MM", "MM", IM_COL32(112, 164, 232, 255), &LabDebugSample::Runtime, 0.001F},
                {"姿态", "pose", IM_COL32(166, 142, 224, 255), &LabDebugSample::Pose, 0.001F},
                {"接地", "ground", GreenColor, &LabDebugSample::Grounding, 0.001F},
                {"接触", "contact", IM_COL32(210, 190, 110, 255), &LabDebugSample::Contacts, 0.001F},
            };
            DrawPlot(InOutState, "##phase-plot", phaseSeries, 7, 150.0F, 0.0F, 0.0F, "ms");
            DrawPhaseTable(InOutState, InOutState.History);

            SectionHeader(Tr(InOutState, "tick 预算与帧", "tick budget and frame"));
            const PlotSeries budgetSeries[]{
                {"tick 总耗时", "tick total", TealColor, &LabDebugSample::Total, 0.001F},
                {"渲染帧", "render frame", AccentColor, &LabDebugSample::Frame, 0.001F},
            };
            DrawPlot(InOutState, "##budget-plot", budgetSeries, 2, 88.0F, 0.0F, 0.0F, "ms");

            SectionHeader(Tr(InOutState, "Motion Matching 计数", "motion matching counters"));
            if (BeginRows("##mm-counters"))
            {
                Row(Tr(InOutState, "评估帧数", "evaluated frames"), "%u", InOutApp.MotionReport.EvaluatedFrames);
                Row(Tr(InOutState, "最近搜索", "last search"),
                    "%.1f us",
                    static_cast<double>(InOutApp.MotionReport.SearchMicroseconds));
                Row(Tr(InOutState, "当前代价", "current cost"),
                    "%.4f",
                    static_cast<double>(InOutApp.MotionReport.CurrentCost));
                Row(Tr(InOutState, "过渡权重", "transition weight"),
                    "%.2f",
                    static_cast<double>(InOutApp.MotionReport.TransitionWeight));
                Row(Tr(InOutState, "质量标记", "quality flags"), "0x%08X", InOutApp.MotionReport.QualityFlags);
                Row(Tr(InOutState, "片段 / 帧", "clip / frame"),
                    "%u / %u",
                    InOutApp.MotionReport.SelectedClip,
                    InOutApp.MotionReport.SelectedFrame);
                EndRows();
            }
        }

        [[nodiscard]] const char* GroundingPhaseText(const LabDebugUiState& InState,
                                                     FootGroundingPhase InPhase) noexcept
        {
            switch (InPhase)
            {
                case FootGroundingPhase::Stance:
                    return Tr(InState, "支撑", "stance");
                case FootGroundingPhase::Swing:
                    return Tr(InState, "摆动", "swing");
                case FootGroundingPhase::Air:
                default:
                    return Tr(InState, "空中", "air");
            }
        }

        void DrawForceChecks(const LabDebugUiState& InState, const LabKernelState& InKernel)
        {
            const bool forceOk{InKernel.PropulsionForceNewtons <= (InKernel.AdhesionForceNewtons + 1.0)};
            const bool budgetOk{InKernel.RequestedForceNewtons <=
                                (InKernel.AdhesionForceNewtons + InKernel.SlipForceNewtons + 1.0)};
            const bool contactOk{(InKernel.StanceFootCount == 0U) || (InKernel.SupportNormalNewtons > 0.0)};
            const bool slipOk{(InKernel.DistanceSlipRatio >= 0.95) && (InKernel.DistanceSlipRatio <= 1.05) &&
                              (InKernel.SlipAlarmWindows == 0U)};
            if (BeginRows("##physics-checks"))
            {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                LabelText(Tr(InState, "摩擦锥", "friction cone"));
                ImGui::TableSetColumnIndex(1);
                StatusText(forceOk ? Tr(InState, "F_body <= T", "F_body <= T")
                                   : Tr(InState, "F_body > T", "F_body > T"),
                           forceOk);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                LabelText(Tr(InState, "请求力账本", "request ledger"));
                ImGui::TableSetColumnIndex(1);
                StatusText(budgetOk ? Tr(InState, "F_req = T + F_slip", "F_req = T + F_slip")
                                    : Tr(InState, "账本不平", "ledger mismatch"),
                           budgetOk);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                LabelText(Tr(InState, "接触载荷", "contact load"));
                ImGui::TableSetColumnIndex(1);
                StatusText(contactOk ? Tr(InState, "支撑相有法向载荷", "stance has normal load")
                                     : Tr(InState, "支撑相无载荷", "stance without load"),
                           contactOk);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                LabelText(Tr(InState, "滑移门禁 §13.6", "slip gate §13.6"));
                ImGui::TableSetColumnIndex(1);
                StatusText(slipOk ? Tr(InState, "窗口内 ±5%", "within ±5%")
                                  : Tr(InState, "窗口越界", "window out of range"),
                           slipOk);
                EndRows();
            }
        }

        void DrawFootTable(const LabDebugUiState& InState, const LabKernelState& InKernel)
        {
            if (!ImGui::BeginTable("##foot-table",
                                   9,
                                   ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp |
                                       ImGuiTableFlags_NoPadOuterX))
            {
                return;
            }
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthStretch, 0.06F);
            ImGui::TableSetupColumn(Tr(InState, "相位", "phase"), ImGuiTableColumnFlags_WidthStretch, 0.14F);
            ImGui::TableSetupColumn(Tr(InState, "载荷", "load"), ImGuiTableColumnFlags_WidthStretch, 0.11F);
            ImGui::TableSetupColumn("mu", ImGuiTableColumnFlags_WidthStretch, 0.08F);
            ImGui::TableSetupColumn(Tr(InState, "滑移 mm", "slip mm"), ImGuiTableColumnFlags_WidthStretch, 0.13F);
            ImGui::TableSetupColumn(Tr(InState, "峰值 mm", "peak mm"), ImGuiTableColumnFlags_WidthStretch, 0.11F);
            ImGui::TableSetupColumn(Tr(InState, "速率 m/s", "rate m/s"), ImGuiTableColumnFlags_WidthStretch, 0.11F);
            ImGui::TableSetupColumn(Tr(InState, "门限 mm", "limit mm"), ImGuiTableColumnFlags_WidthStretch, 0.11F);
            ImGui::TableSetupColumn(Tr(InState, "F_body", "F_body"), ImGuiTableColumnFlags_WidthStretch, 0.10F);
            ImGui::TableHeadersRow();
            for (std::uint32_t foot{0U}; (foot < InKernel.FootCount) && (foot < Anim::MaxFeet); ++foot)
            {
                const LabFootContact& contact{InKernel.Feet[foot]};
                const LabFootSlipDisplay& slip{InState.FootSlip[foot]};
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                MonoText("%u", foot);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(
                    contact.Stance ? GreenText : MutedText,
                    "%s",
                    contact.Stance ? Tr(InState, "支撑", "stance")
                                   : (contact.Touching ? Tr(InState, "接触", "touch") : Tr(InState, "摆动", "swing")));
                ImGui::TableSetColumnIndex(2);
                MonoText("%.3f", static_cast<double>(contact.LoadShare));
                ImGui::TableSetColumnIndex(3);
                MonoText("%.3f", static_cast<double>(contact.Friction));
                ImGui::TableSetColumnIndex(4);
                if (slip.Valid)
                {
                    const bool ok{slip.SlipMeters <= slip.LimitMeters};
                    ImGui::PushStyleColor(ImGuiCol_Text, ok ? GreenText : RedText);
                    MonoText("%.1f", static_cast<double>(slip.SlipMeters) * 1000.0);
                    ImGui::PopStyleColor();
                }
                else
                {
                    MonoText("%.1f", static_cast<double>(slip.SlipMeters) * 1000.0);
                }
                ImGui::TableSetColumnIndex(5);
                MonoText("%.1f", static_cast<double>(slip.PeakMeters) * 1000.0);
                ImGui::TableSetColumnIndex(6);
                MonoText("%.2f", static_cast<double>(slip.SpeedMps));
                ImGui::TableSetColumnIndex(7);
                MonoText("%.1f", static_cast<double>(slip.LimitMeters) * 1000.0);
                ImGui::TableSetColumnIndex(8);
                MonoText("%.3f", static_cast<double>(contact.BodyForceNewtons));
            }
            ImGui::EndTable();
        }

        void DrawGroundingTable(const LabDebugUiState& InState, const LabApp& InApp)
        {
            const FootGroundingDebug& ground{InApp.GroundingDebug};
            if (ground.FootCount == 0U)
            {
                MutedLabel(Tr(InState, "接地调试没有逐脚数据。", "Grounding debug has no per-foot data."));
                return;
            }
            if (!ImGui::BeginTable("##ground-table",
                                   6,
                                   ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp |
                                       ImGuiTableFlags_NoPadOuterX))
            {
                return;
            }
            ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthStretch, 0.08F);
            ImGui::TableSetupColumn(Tr(InState, "相位", "phase"), ImGuiTableColumnFlags_WidthStretch, 0.18F);
            ImGui::TableSetupColumn(Tr(InState, "净空", "clear"), ImGuiTableColumnFlags_WidthStretch, 0.18F);
            ImGui::TableSetupColumn(Tr(InState, "抬脚", "lift"), ImGuiTableColumnFlags_WidthStretch, 0.18F);
            ImGui::TableSetupColumn(Tr(InState, "脚底 Y", "sole Y"), ImGuiTableColumnFlags_WidthStretch, 0.19F);
            ImGui::TableSetupColumn(Tr(InState, "支撑 Y", "surface Y"), ImGuiTableColumnFlags_WidthStretch, 0.19F);
            ImGui::TableHeadersRow();
            for (std::uint32_t foot{0U}; (foot < ground.FootCount) && (foot < Anim::MaxFeet); ++foot)
            {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                MonoText("%u", foot);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextUnformatted(GroundingPhaseText(InState, ground.Phase[foot]));
                ImGui::TableSetColumnIndex(2);
                MonoText("%.1f mm", static_cast<double>(ground.Clearance[foot]) * 1000.0);
                ImGui::TableSetColumnIndex(3);
                MonoText("%.1f mm", static_cast<double>(ground.Lift[foot]) * 1000.0);
                ImGui::TableSetColumnIndex(4);
                MonoText("%.3f", static_cast<double>(ground.SoleWorld[foot].Y));
                ImGui::TableSetColumnIndex(5);
                MonoText("%.3f", static_cast<double>(ground.SurfaceHeight[foot]));
            }
            ImGui::EndTable();
        }

        void DrawPhysicsPage(LabDebugUiState& InOutState, LabApp& InOutApp)
        {
            const LabKernelState& kernel{InOutApp.Kernel};
            const bool physical{IsLabKernelActive(InOutApp)};
            if (kernel.Ready && (kernel.FootCount >= 2U))
            {
                SectionHeader(Tr(InOutState, "逐腿滑移", "per-leg slip"));
                if (BeginRows("##per-leg-slip"))
                {
                    const auto legRow = [&InOutState](const char* InLabel, const LabFootSlipDisplay& InDisplay)
                    {
                        ImGui::TableNextRow();
                        ImGui::TableSetColumnIndex(0);
                        LabelText(InLabel);
                        ImGui::TableSetColumnIndex(1);
                        const bool ok{InDisplay.SlipMeters <= InDisplay.LimitMeters};
                        if (InDisplay.Valid)
                        {
                            ImGui::PushStyleColor(ImGuiCol_Text, ok ? GreenText : RedText);
                        }
                        ImGui::Text("%.1f mm  /  %s %.1f mm  (%.2f m/s)",
                                    static_cast<double>(InDisplay.SlipMeters) * 1000.0,
                                    Tr(InOutState, "门限", "limit"),
                                    static_cast<double>(InDisplay.LimitMeters) * 1000.0,
                                    static_cast<double>(InDisplay.SpeedMps));
                        if (InDisplay.Valid)
                        {
                            ImGui::PopStyleColor();
                        }
                    };
                    legRow(Tr(InOutState, "左腿 滑移 / 门限", "left slip / limit"), InOutState.FootSlip[0U]);
                    legRow(Tr(InOutState, "右腿 滑移 / 门限", "right slip / limit"), InOutState.FootSlip[1U]);
                    EndRows();
                }
                MutedWrapped(Tr(InOutState,
                                "滑移 = 当前实际接触点到本次落脚锚点的水平绝对距离，单位 mm；门限默认 45 mm。"
                                "括号里的速率只作诊断。绿色 = 该腿在门限内，红色 = 该腿超过门限。",
                                "Slip = horizontal distance from the current contact point to the plant anchor "
                                "in mm; the default limit is 45 mm. The rate in parentheses is diagnostic only. "
                                "Green = this leg is within its own limit; red = over."));
            }
            SectionHeader(Tr(InOutState, "位移状态", "displacement state"));
            if (!kernel.Ready)
            {
                MutedWrapped(Tr(InOutState,
                                "本进程没有装配内核：按 F5 或上面的按钮切到接触驱动后再看物理读数。",
                                "The kernel was not assembled in this process. Press F5 or use the mode buttons "
                                "to switch to contact-driven locomotion."));
            }
            else if (!physical)
            {
                ColoredWrapped(AccentText,
                               Tr(InOutState,
                                  "非物理模式：以下是冻结的最后一次内核读数。",
                                  "Kinematic mode: the kernel readouts below are frozen at their last values."));
            }
            if (kernel.Ready && BeginRows("##physics-summary"))
            {
                Row(Tr(InOutState, "位置 / 速度", "position / speed"),
                    "(%.2f, %.2f, %.2f) / %.2f m/s",
                    static_cast<double>(InOutApp.Movement.Position.x),
                    static_cast<double>(InOutApp.Movement.Position.y),
                    static_cast<double>(InOutApp.Movement.Position.z),
                    static_cast<double>(HorizontalSpeed(InOutApp.Movement)));
                Row(Tr(InOutState, "步幅 / 请求", "stride / request"),
                    "%.2f / %.2f m/s",
                    static_cast<double>(glm::length(glm::vec3(kernel.StrideVelocity.x, 0.0F, kernel.StrideVelocity.z))),
                    static_cast<double>(HorizontalSpeed(InOutApp.Movement)));
                Row(Tr(InOutState, "接地 / 可站立", "grounded / walkable"),
                    "%u / %u",
                    kernel.Ground.Grounded,
                    kernel.Ground.Walkable);
                Row(Tr(InOutState, "接触 / 支撑 / 支撑相", "contact / support / stance"),
                    "%u / %u / %u",
                    kernel.ContactCount,
                    kernel.SupportedFootCount,
                    kernel.StanceFootCount);
                Row(Tr(InOutState, "接触点 / 参与者", "budget points / participants"),
                    "%u / %u",
                    kernel.BudgetPointCount,
                    kernel.BudgetParticipantCount);
                Row(Tr(InOutState, "坡面 cos / sin", "slope cos / sin"),
                    "%.3f / %.3f",
                    kernel.SlopeCosTheta,
                    kernel.SlopeSinTheta);
                Row(Tr(InOutState, "载荷转移", "load transfer"), "%.2f x", kernel.LoadTransfer);
                Row(Tr(InOutState, "法向载荷", "normal load"), "%.1f N", kernel.SupportNormalNewtons);
                EndRows();
            }

            if (kernel.Ready)
            {
                SectionHeader(Tr(InOutState, "物理校验", "physics checks"));
                DrawForceChecks(InOutState, kernel);

                const bool showForces{
                    ImGui::CollapsingHeader(Tr(InOutState, "力与加速度", "forces and accelerations"))};
                if (showForces)
                {
                    if (BeginRows("##force-rows"))
                    {
                        Row(Tr(InOutState, "请求 / 粘着 / 阻力", "request / adhesion / resistance"),
                            "%.1f / %.1f / %.1f N",
                            kernel.RequestedForceNewtons,
                            kernel.AdhesionForceNewtons,
                            kernel.ResistanceForceNewtons);
                        Row(Tr(InOutState, "打滑 / 净推进", "slip / net propulsion"),
                            "%.1f / %.1f N",
                            kernel.SlipForceNewtons,
                            kernel.PropulsionForceNewtons);
                        Row(Tr(InOutState, "a_req / a_body", "a_req / a_body"),
                            "%.2f / %.2f m/s²",
                            kernel.RequestedAccelMps2,
                            kernel.PropulsionAccelMps2);
                        Row(Tr(InOutState, "a_avail / a_applied", "a_avail / a_applied"),
                            "%.2f / %.2f m/s²",
                            kernel.AvailableAccelMps2,
                            kernel.AppliedAccelMps2);
                        Row(Tr(InOutState, "s = F_slip / F_req", "s = F_slip / F_req"),
                            "%.3f",
                            static_cast<double>(kernel.SlipFraction));
                        Row(Tr(InOutState, "r = R / capacity", "r = R / capacity"),
                            "%.3f",
                            static_cast<double>(kernel.ResistanceFraction));
                        Row(Tr(InOutState, "蓄力 / 支撑占空", "force charge / stance duty"),
                            "%.2f / %.2f",
                            static_cast<double>(kernel.ForceCharge),
                            static_cast<double>(kernel.StanceDuty));
                        Row(Tr(InOutState, "前摇 / 接触滞后", "wind-up / contact lag"),
                            "%.3f / %.3f s",
                            static_cast<double>(kernel.WindupSeconds),
                            static_cast<double>(kernel.ContactLagSeconds));
                        Row(Tr(InOutState, "可用牵引", "available traction"),
                            "%.1f N",
                            kernel.AvailableTractionNewtons);
                        Row(Tr(InOutState, "功率预算 / 主动力矩", "power budget / active torque"),
                            "%.0f W / %.2f N·m",
                            kernel.PowerBudgetWatts,
                            kernel.ActiveTorqueZ);
                        EndRows();
                    }
                }

                SectionHeader(Tr(InOutState, "脚部接地滑移", "foot-ground slip"));
                if (BeginRows("##slip-rows"))
                {
                    Row(Tr(InOutState, "身体级 §13.6 累计比", "body §13.6 cumulative ratio"),
                        "%.4f",
                        kernel.DistanceSlipRatio);
                    RowText(Tr(InOutState, "身体级滑移状态", "body slip state"),
                            SlipStateText(InOutState, kernel.DistanceSlipRatio));
                    Row(Tr(InOutState, "代码 / 动画距离", "code / animation distance"),
                        "%.3f / %.3f m",
                        kernel.CodeDistanceMeters,
                        kernel.AnimationDistanceMeters);
                    Row(Tr(InOutState, "越界窗口", "alarm windows"), "%u", kernel.SlipAlarmWindows);
                    Row(Tr(InOutState, "最大 / 平均绝对滑移", "max / mean absolute slip"),
                        "%.1f / %.1f mm",
                        static_cast<double>(kernel.MaxSlipMeters) * 1000.0,
                        static_cast<double>(kernel.MeanSlipMeters) * 1000.0);
                    Row(Tr(InOutState, "本次运行最大落脚滑移峰值", "max plant slip peak"),
                        "%.1f mm",
                        static_cast<double>(kernel.MaxPeakSlipMeters) * 1000.0);
                    Row(Tr(InOutState, "驱动脚世界滑速（诊断）", "drive foot world slip (diagnostic)"),
                        "%.3f m/s",
                        static_cast<double>(kernel.FootWorldSlipMps));
                    Row(Tr(InOutState, "滑速 / 身体速度（诊断）", "slip speed / body speed (diagnostic)"),
                        "%.3f",
                        static_cast<double>(kernel.FootSlipRatio));
                    Row(Tr(InOutState, "最大 / 平均滑移速率比（诊断）", "max / mean slip-rate ratio (diagnostic)"),
                        "%.3f / %.3f",
                        static_cast<double>(kernel.MaxSlipRatio),
                        static_cast<double>(kernel.MeanSlipRatio));
                    Row(Tr(InOutState, "传送 / 滚动换点（次数）", "teleports / roll switches"),
                        "%u / %u",
                        kernel.SlipTeleportCount,
                        kernel.SlipRollCount);
                    Row(Tr(InOutState, "速度缩放 / 播放对齐", "speed scale / playback align"),
                        "%.3f / %.3f",
                        static_cast<double>(kernel.SpeedScale),
                        static_cast<double>(kernel.PlaybackAlign));
                    Row(Tr(InOutState, "逐腿滑移门限平均 / μ_b", "mean per-leg limit / μ_b"),
                        "%.1f mm / %.2f",
                        static_cast<double>(kernel.SlipLimitEffectiveMeters) * 1000.0,
                        static_cast<double>(kernel.BrakeCoefficientEffective));
                    EndRows();
                }
                const PlotSeries slipSeries[]{
                    {"§13.6 累计比", "§13.6 cumulative", TealColor, &LabDebugSample::SlipRatio, 1.0F},
                    {"驱动脚滑速比", "drive foot slip ratio", AccentColor, &LabDebugSample::FootSlip, 1.0F},
                };
                DrawPlot(InOutState, "##slip-plot", slipSeries, 2, 100.0F, 0.6F, 1.4F, "x", 0.95F, 1.05F);

                SectionHeader(Tr(InOutState, "逐脚接触", "per-foot contact"));
                DrawFootTable(InOutState, kernel);

                SectionHeader(Tr(InOutState, "逐脚接地", "per-foot grounding"));
                if (BeginRows("##ground-summary"))
                {
                    Row(Tr(InOutState, "显示根偏移 / 目标", "display root offset / target"),
                        "%+.4f / %+.4f m",
                        static_cast<double>(InOutApp.GroundingDebug.RootOffset),
                        static_cast<double>(InOutApp.GroundingDebug.RootTarget));
                    EndRows();
                }
                DrawGroundingTable(InOutState, InOutApp);
            }
        }

        // ===== 页脚与主绘制 =====

        void DrawHeader(LabDebugUiState& InOutState, const LabApp& InApp)
        {
            if (ImGui::BeginTable("##debug-header", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoPadOuterX))
            {
                ImGui::TableSetupColumn("##title", ImGuiTableColumnFlags_WidthStretch, 0.70F);
                ImGui::TableSetupColumn("##lang", ImGuiTableColumnFlags_WidthStretch, 0.30F);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                const char* clip{LabClipName(InApp, InApp.MotionReport.SelectedClip)};
                ImGui::TextColored(AccentText, "CBL / %s", clip);
                ImGui::TableSetColumnIndex(1);
                if (!HasChineseGlyphs())
                {
                    ImGui::BeginDisabled();
                }
                const char* chineseLabel{HasChineseGlyphs() ? "中文" : "ZH"};
                if (ToggleButton(chineseLabel,
                                 (InOutState.Language == LabDebugLanguage::Chinese) && HasChineseGlyphs()))
                {
                    InOutState.Language = LabDebugLanguage::Chinese;
                }
                if (!HasChineseGlyphs())
                {
                    ImGui::EndDisabled();
                }
                ImGui::SameLine(0.0F, 4.0F);
                if (ToggleButton("EN", InOutState.Language == LabDebugLanguage::English))
                {
                    InOutState.Language = LabDebugLanguage::English;
                }
                ImGui::EndTable();
            }
            RuleLine();
            const bool physical{IsLabKernelActive(InApp)};
            ImGui::TextColored(physical ? GreenText : AccentText, "%s", ModeText(InOutState, physical));
            ImGui::SameLine(0.0F, 12.0F);
            MonoText("t=%llu  %.2f ms",
                     static_cast<unsigned long long>(InApp.Tick),
                     static_cast<double>(InApp.TickTiming.Total) * 0.001);
            if (InApp.Kernel.Ready && (InApp.Kernel.FootCount >= 2U))
            {
                const auto drawHeaderLeg = [&InOutState](char InTag, std::size_t InFoot) noexcept
                {
                    const LabFootSlipDisplay& display{InOutState.FootSlip[InFoot]};
                    ImGui::SameLine(0.0F, 8.0F);
                    if (!display.Valid)
                    {
                        ImGui::TextDisabled("%c %.1f mm", InTag, static_cast<double>(display.SlipMeters) * 1000.0);
                        return;
                    }
                    const bool ok{display.SlipMeters <= display.LimitMeters};
                    ImGui::TextColored(ok ? GreenText : RedText,
                                       "%c %.1f mm",
                                       InTag,
                                       static_cast<double>(display.SlipMeters) * 1000.0);
                };
                ImGui::SameLine(0.0F, 12.0F);
                MutedLabel(Tr(InOutState, "滑移", "slip"));
                drawHeaderLeg('L', 0U);
                drawHeaderLeg('R', 1U);
                if (ImGui::IsItemHovered())
                {
                    ImGui::BeginTooltip();
                    ImGui::TextUnformatted(Tr(InOutState,
                                              "滑移 = 当前实际接触点到本次落脚锚点的水平距离，单位 mm；"
                                              "L/R 各自与门限比较，绿色达标、红色超限。",
                                              "Slip = horizontal distance from the current contact point to the "
                                              "plant anchor in mm; L/R are compared with their own limits, "
                                              "green = within."));
                    ImGui::Separator();
                    const LabFootSlipDisplay& left{InOutState.FootSlip[0U]};
                    const LabFootSlipDisplay& right{InOutState.FootSlip[1U]};
                    ImGui::Text(Tr(InOutState,
                                   "左：%.1f mm / 门限 %.1f mm（峰值 %.1f mm）",
                                   "left: %.1f mm / limit %.1f mm (peak %.1f mm)"),
                                static_cast<double>(left.SlipMeters) * 1000.0,
                                static_cast<double>(left.LimitMeters) * 1000.0,
                                static_cast<double>(left.PeakMeters) * 1000.0);
                    ImGui::Text(Tr(InOutState,
                                   "右：%.1f mm / 门限 %.1f mm（峰值 %.1f mm）",
                                   "right: %.1f mm / limit %.1f mm (peak %.1f mm)"),
                                static_cast<double>(right.SlipMeters) * 1000.0,
                                static_cast<double>(right.LimitMeters) * 1000.0,
                                static_cast<double>(right.PeakMeters) * 1000.0);
                    ImGui::Text(Tr(InOutState, "身体级 §13.6 累计比 %.4f", "body-level §13.6 cumulative %.4f"),
                                InApp.Kernel.DistanceSlipRatio);
                    ImGui::EndTooltip();
                }
            }
        }

        void DrawFooter(LabDebugUiState& InOutState, LabApp& InOutApp)
        {
            ImGui::Separator();
            if (ImGui::Button(Tr(InOutState, "恢复默认 (F4)", "reset defaults (F4)")))
            {
                ResetLabDebugState(InOutApp);
                ResetLabDebugUiLayers(InOutState);
                InOutState.History.Clear();
                InOutState.LastSampleTick = 0xFFFFFFFFU;
                InOutState.FollowCurrentClip = true;
                InOutState.ClipFilter.fill('\0');
                InOutState.SelectedClip =
                    (InOutApp.MotionMatchingReady) ? static_cast<std::int32_t>(InOutApp.MotionReport.SelectedClip) : 0;
                InOutState.SettingsDirty = true;
                AddNotice(InOutState, "已恢复启动默认", "Startup defaults restored");
            }
            ImGui::SameLine();
            if (ImGui::Button(Tr(InOutState, "收起 (Esc)", "collapse (Esc)")))
            {
                InOutState.Expanded = false;
                InOutState.ExpandRequested = true;
            }
            if (ImGui::GetTime() < InOutState.NoticeUntilSeconds)
            {
                ImGui::SameLine(0.0F, 14.0F);
                ImGui::TextColored(GreenText,
                                   "%s",
                                   Tr(InOutState,
                                      (InOutState.NoticeChinese != nullptr) ? InOutState.NoticeChinese : "",
                                      (InOutState.NoticeEnglish != nullptr) ? InOutState.NoticeEnglish : ""));
            }
            MutedLabel(Tr(InOutState,
                          "F1 显示/隐藏 · F2 收起/展开 · F3 中英 · F5 物理/非物理",
                          "F1 show/hide · F2 collapse/expand · F3 language · F5 physics/kinematic"));
            MutedLabel(Tr(InOutState,
                          "F6 骨骼 · F7 MM 曲线 · F8 胶囊 · Esc 收起 · Ctrl+Q 退出",
                          "F6 skeleton · F7 MM curve · F8 capsule · Esc collapse · Ctrl+Q quit"));
        }
    }  // namespace

    void DrawLabDebugUi(LabDebugUiState& InOutState,
                        LabApp& InOutApp,
                        const LabMoveConfig& InMoveConfig,
                        float InFrameSeconds) noexcept
    {
        if (!Runtime().Initialized || !InOutState.Visible)
        {
            return;
        }
        SampleHistory(InOutState, InOutApp, InFrameSeconds);
        UpdateFootSlipDisplay(InOutState, InOutApp);

        const bool physical{IsLabKernelActive(InOutApp)};
        const char* clip{LabClipName(InOutApp, InOutApp.MotionReport.SelectedClip)};
        char title[256]{};
        std::snprintf(title,
                      sizeof(title),
                      "%s | %s | t=%llu | %.2f ms | %s###cbl-debug-ui",
                      Tr(InOutState, "CBL 调参台", "CBL debug console"),
                      clip,
                      static_cast<unsigned long long>(InOutApp.Tick),
                      static_cast<double>(InOutApp.TickTiming.Total) * 0.001,
                      ModeText(InOutState, physical));
        if (InOutState.ExpandRequested)
        {
            ImGui::SetNextWindowCollapsed(!InOutState.Expanded, ImGuiCond_Always);
            InOutState.ExpandRequested = false;
        }
        const ImGuiIO& io{ImGui::GetIO()};
        const float scale{UiScale()};
        const float displayWidth{std::max(io.DisplaySize.x, 1.0F)};
        const float displayHeight{std::max(io.DisplaySize.y, 1.0F)};
        const float margin{16.0F * scale};
        const float maxWidth{std::max(280.0F, displayWidth - (2.0F * margin))};
        const float maxHeight{std::max(220.0F, displayHeight - (2.0F * margin))};
        const bool layoutChanged{!InOutState.LayoutInitialized ||
                                 (std::fabs(displayWidth - InOutState.LastDisplayWidth) > 0.5F) ||
                                 (std::fabs(displayHeight - InOutState.LastDisplayHeight) > 0.5F)};
        if (layoutChanged)
        {
            const float widthScale{(InOutState.LastDisplayWidth > 1.0F) && (InOutState.LastPanelWidth > 1.0F)
                                       ? (displayWidth / InOutState.LastDisplayWidth)
                                       : 1.0F};
            const float heightScale{(InOutState.LastDisplayHeight > 1.0F) && (InOutState.LastPanelHeight > 1.0F)
                                        ? (displayHeight / InOutState.LastDisplayHeight)
                                        : 1.0F};
            const float defaultWidth{std::min(620.0F * scale, maxWidth)};
            const float defaultHeight{std::min(760.0F * scale, maxHeight)};
            const float minPanelWidth{std::min(360.0F * scale, maxWidth)};
            const float minPanelHeight{std::min(220.0F * scale, maxHeight)};
            const float panelWidth{std::clamp(InOutState.LastPanelWidth * widthScale, minPanelWidth, maxWidth)};
            const float panelHeight{std::clamp(InOutState.LastPanelHeight * heightScale, minPanelHeight, maxHeight)};
            ImGui::SetNextWindowPos(ImVec2(displayWidth - margin, margin), ImGuiCond_Always, ImVec2(1.0F, 0.0F));
            ImGui::SetNextWindowSize(ImVec2((InOutState.LastPanelWidth > 1.0F) ? panelWidth : defaultWidth,
                                            (InOutState.LastPanelHeight > 1.0F) ? panelHeight : defaultHeight),
                                     ImGuiCond_Always);
            InOutState.LayoutInitialized = true;
        }
        const float minWidth{std::min(480.0F * scale, maxWidth)};
        const float minHeight{std::min(240.0F * scale, maxHeight)};
        ImGui::SetNextWindowSizeConstraints(ImVec2(minWidth, minHeight), ImVec2(maxWidth, maxHeight));
        if (!ImGui::Begin(title, &InOutState.Visible, ImGuiWindowFlags_NoSavedSettings))
        {
            InOutState.Expanded = !ImGui::IsWindowCollapsed();
            InOutState.LastDisplayWidth = displayWidth;
            InOutState.LastDisplayHeight = displayHeight;
            ImGui::End();
            return;
        }
        InOutState.Expanded = !ImGui::IsWindowCollapsed();
        if (InOutState.Expanded)
        {
            const ImVec2 panelSize{ImGui::GetWindowSize()};
            InOutState.LastPanelWidth = panelSize.x;
            InOutState.LastPanelHeight = panelSize.y;
        }
        InOutState.LastDisplayWidth = displayWidth;
        InOutState.LastDisplayHeight = displayHeight;
        DrawHeader(InOutState, InOutApp);
        // 页脚固定：页签内容放在可滚动子窗口里，恢复默认与快捷键提示始终可见。
        const float footerHeight{ImGui::GetFrameHeightWithSpacing() + (ImGui::GetTextLineHeightWithSpacing() * 2.0F) +
                                 (18.0F * scale)};
        if (ImGui::BeginChild("##panel-scroll", ImVec2(0.0F, -footerHeight), ImGuiChildFlags_None))
        {
            const bool selectPage{InOutState.PageRequested};
            const LabDebugPage requestedPage{InOutState.Page};
            const auto pageFlags = [selectPage, requestedPage](LabDebugPage InPage)
            {
                return (selectPage && (requestedPage == InPage)) ? ImGuiTabItemFlags_SetSelected
                                                                 : ImGuiTabItemFlags_None;
            };
            if (ImGui::BeginTabBar("##cbl-pages", ImGuiTabBarFlags_FittingPolicyScroll))
            {
                if (ImGui::BeginTabItem(Tr(InOutState, "选项", "Options"), nullptr, pageFlags(LabDebugPage::Options)))
                {
                    InOutState.Page = LabDebugPage::Options;
                    DrawOptionsPage(InOutState, InOutApp);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem(
                        Tr(InOutState, "动画", "Animation"), nullptr, pageFlags(LabDebugPage::Animation)))
                {
                    InOutState.Page = LabDebugPage::Animation;
                    DrawAnimationPage(InOutState, InOutApp, InMoveConfig);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem(
                        Tr(InOutState, "性能", "Performance"), nullptr, pageFlags(LabDebugPage::Performance)))
                {
                    InOutState.Page = LabDebugPage::Performance;
                    DrawPerformancePage(InOutState, InOutApp);
                    ImGui::EndTabItem();
                }
                if (ImGui::BeginTabItem(
                        Tr(InOutState, "物理与脚部", "Physics & feet"), nullptr, pageFlags(LabDebugPage::Physics)))
                {
                    InOutState.Page = LabDebugPage::Physics;
                    DrawPhysicsPage(InOutState, InOutApp);
                    ImGui::EndTabItem();
                }
                ImGui::EndTabBar();
            }
            InOutState.PageRequested = false;
        }
        ImGui::EndChild();
        DrawFooter(InOutState, InOutApp);
        ImGui::End();
    }
}  // namespace Cbl::Demo::AnimationLab
