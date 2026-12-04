// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabDebugUi.h
 * @brief 动画 Lab 的调试面板：叠加层开关、逐片段逐腿发力调参、性能与物理分析。
 *
 * 面板只读写 @c LabApp 与 @c LabDebugUiState；渲染管线仍由 AnimationLabMain 负责。
 * 本头不包含 ImGui，可视化实现放在 LabDebugUi.cpp，探针与 headless 路径不链接它。
 * 所有控件由 Dear ImGui 提供，面板随窗口尺寸缩放并保持右上角锚点。
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

#include <array>
#include <cstdint>

union SDL_Event;

namespace Cbl::Demo::Core
{
    class Window;
}  // namespace Cbl::Demo::Core

namespace Cbl::Demo::AnimationLab
{
    /** 面板语言。中文字形缺失时绘制路径会自动退回英文。 */
    enum class LabDebugLanguage : std::uint8_t
    {
        Chinese = 0U,
        English = 1U,
    };

    /** 面板页签。 */
    enum class LabDebugPage : std::uint8_t
    {
        Options = 0U,
        Animation = 1U,
        Performance = 2U,
        Physics = 3U,
    };

    /** 3D 叠加层开关；只影响绘制，不影响仿真。 */
    struct LabDebugLayerOptions
    {
        bool Skeleton{false};
        bool JointMarkers{true};
        bool MotionTrajectory{true};
        bool CandidateTrajectory{true};
        bool Capsule{false};
        /** 默认开启：踩地贴花是接地层最直观的调试证据，可在选项页关闭。 */
        bool FootDecals{true};
        bool FootProbes{false};
        bool FootGrounding{false};
        bool SupportNormals{false};
        bool ContactPoints{false};
        bool BodyAxes{false};
    };

    /** 性能页的一帧采样，单位 µs。 */
    struct LabDebugSample
    {
        float Movement{0.0F};
        float Kernel{0.0F};
        float Query{0.0F};
        float Runtime{0.0F};
        float Pose{0.0F};
        float Grounding{0.0F};
        float Contacts{0.0F};
        float Total{0.0F};
        float Frame{0.0F};
        float Search{0.0F};
        float SlipRatio{1.0F};
        float FootSlip{0.0F};
    };

    /** 固定容量的环形历史；所有系列共用时间轴。 */
    struct LabDebugHistory
    {
        static constexpr int Capacity{180};

        void Push(const LabDebugSample& InSample) noexcept;
        void Clear() noexcept;
        [[nodiscard]] int Count() const noexcept { return Size; }
        /** @return 第 0 个为最旧样本；越界返回默认样本。 */
        [[nodiscard]] const LabDebugSample& At(int InIndex) const noexcept;

        std::array<LabDebugSample, Capacity> Samples{};
        int Head{0};
        int Size{0};
    };

    /** 逐腿滑移的显示缓存；没有新接触数据时保留上一次有效值。 */
    struct LabFootSlipDisplay
    {
        /** 本次落脚到当前实际接触点的绝对滑移，单位 m；面板着色的主指标。 */
        float SlipMeters{0.0F};
        /** 本次落脚的绝对滑移峰值，单位 m。 */
        float PeakMeters{0.0F};
        /** 该腿绝对滑移门限，单位 m。 */
        float LimitMeters{0.045F};
        /** 绝对滑移的径向变化率，单位 m/s；仅诊断。 */
        float SpeedMps{0.0F};
        bool Valid{false};
    };

    /** 面板的会话状态；默认值就是面板的“恢复默认”状态。 */
    struct LabDebugUiState
    {
        bool Visible{true};
        bool Expanded{true};
        /** 主循环按 F2 后置位；绘制路径消费一次。 */
        bool ExpandRequested{false};
        LabDebugLanguage Language{LabDebugLanguage::English};
        LabDebugPage Page{LabDebugPage::Options};
        /** 下一页绘制时强制选中 Page（启动参数 / 外部跳转），消费一次。 */
        bool PageRequested{false};
        LabDebugLayerOptions Layers{};
        /** 启动时的叠加层快照；恢复默认回到这里（尊重 --no-trajectory / --foot-debug）。 */
        LabDebugLayerOptions DefaultLayers{};
        LabDebugHistory History{};
        /** 逐腿滑移显示缓存：摆动/换步时保留上一次有效数值。 */
        std::array<LabFootSlipDisplay, Anim::MaxFeet> FootSlip{};
        /** 动画页选中片段；跟随当前片段时每帧同步为运行时选择。 */
        bool FollowCurrentClip{true};
        std::int32_t SelectedClip{0};
        /** 任一设置被面板改写，主循环据此重建 LabMoveConfig。 */
        bool SettingsDirty{false};
        std::uint32_t LastSampleTick{0xFFFFFFFFU};
        /** 抖动后的渲染帧时间，用于稳定 FPS 读数。 */
        float SmoothedFrameSeconds{0.0F};
        /** 动画页的片段筛选。 */
        std::array<char, 64> ClipFilter{};
        /** 页脚提示：中文 / 英文与到期时间（秒，ImGui 时间轴）。 */
        const char* NoticeChinese{nullptr};
        const char* NoticeEnglish{nullptr};
        double NoticeUntilSeconds{0.0};
        /** 上一次布局的显示尺寸与面板尺寸；窗口缩放时按同一比例跟随。 */
        float LastDisplayWidth{0.0F};
        float LastDisplayHeight{0.0F};
        float LastPanelWidth{0.0F};
        float LastPanelHeight{0.0F};
        bool LayoutInitialized{false};
    };

    /** @return ImGui 上下文与后端都就绪时为 true。 */
    [[nodiscard]] bool InitializeLabDebugUi(Core::Window& InWindow) noexcept;

    void ShutdownLabDebugUi() noexcept;

    /** @return 事件被 ImGui 消费时为 true（调用方仍应处理自己的快捷键）。 */
    [[nodiscard]] bool ProcessLabDebugUiEvent(const SDL_Event& InEvent) noexcept;

    void BeginLabDebugUiFrame() noexcept;

    /**
     * @brief 绘制整个面板并同步设置。
     *
     * @param InFrameSeconds 本渲染帧的墙钟耗时，性能页用它画帧时间。
     */
    void DrawLabDebugUi(LabDebugUiState& InOutState,
                        LabApp& InOutApp,
                        const LabMoveConfig& InMoveConfig,
                        float InFrameSeconds) noexcept;

    void EndLabDebugUiFrame() noexcept;

    [[nodiscard]] bool LabDebugUiIsInitialized() noexcept;

    [[nodiscard]] bool LabDebugUiWantsKeyboard() noexcept;

    [[nodiscard]] bool LabDebugUiWantsMouse() noexcept;

    /** 把 3D 叠加层恢复到默认集合。 */
    void ResetLabDebugUiLayers(LabDebugUiState& InOutState) noexcept;

    /** 在面板页脚显示一条 2.5 s 的双语提示（主循环快捷键用）。 */
    void NotifyLabDebugUi(LabDebugUiState& InOutState, const char* InChinese, const char* InEnglish) noexcept;
}  // namespace Cbl::Demo::AnimationLab
