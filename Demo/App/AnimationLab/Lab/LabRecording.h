// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabRecording.h
 * @brief 动画 Lab 的输入录制/回放：逐 tick 流式 CSV、重放与自检。
 */

#pragma once

// 内部头：只有 Demo/Apps/AnimationLab 下的翻译单元包含它。

#include <AnimationLab/Lab/LabState.h>

#include <array>
#include <cstdio>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    /** 一次录制的上限；60 Hz 下约 16 分钟。 */
    inline constexpr std::size_t MaxRecordedSamples{60000U};

    struct LabRecordSample
    {
        std::uint32_t Keys{0U};  // bit0 W，bit1 A，bit2 D，bit3 S，bit4 Shift
        float OrbitYaw{0.0F};
        float OrbitPitch{0.0F};
        float Distance{0.0F};
        std::array<float, 3> Target{};
        std::array<float, 3> Position{};
        float BodyYaw{0.0F};
        float ViewYaw{0.0F};
        float VelocityX{0.0F};
        float VelocityZ{0.0F};
        float DesiredX{0.0F};
        float DesiredZ{0.0F};
        std::array<float, Anim::TrajectorySampleCount * 2U> Trajectory{};
        std::int32_t Clip{-1};
        float Cost{0.0F};
        float Blend{0.0F};
    };

    struct LabRecordingHeader
    {
        std::string ModelPath{};
        std::string SupplementPath{};
        bool NoSupplement{false};
        bool RootMotion{false};
        bool NoRootMotionTurns{false};
        bool Diagonal{false};
        bool PivotLock{false};
        LabScene Scene{LabScene::Flat};
        bool Inertialization{true};
        /** 旧日志没有 continuous 键，默认按单片段回放；新日志显式写 0/1。 */
        bool Continuous{false};
        /** 移动转向速率覆盖；0 表示录制时用默认分档，回放也按默认分档。 */
        float MoveTurnRate{0.0F};
        float FastTurnRate{0.0F};
        float FixedDeltaSeconds{1.0F / 60.0F};
    };

    struct LabReplaySample
    {
        /** 与 LabRecordSample::Keys 同布局；旧日志没有 bit4，Shift 视为未按。 */
        std::uint32_t Keys{0U};
        float OrbitYaw{0.0F};
        float OrbitPitch{0.0F};
        float Distance{0.0F};
        std::array<float, 3> Target{};
        std::array<float, 3> Position{};
        float BodyYaw{0.0F};
        float ViewYaw{0.0F};
        float VelocityX{0.0F};
        float VelocityZ{0.0F};
        float DesiredX{0.0F};
        float DesiredZ{0.0F};
        std::array<float, Anim::TrajectorySampleCount * 2U> Trajectory{};
        std::string ClipName{};
        float Cost{0.0F};
        float Blend{0.0F};
    };

    /** 录制摘要的增量统计：避免每 2 s 重扫整段 CSV。 */
    struct LabRecordingStats
    {
        std::vector<std::pair<std::string, std::size_t>> ClipCounts{};
        std::size_t WalkFrames{0U};
        std::size_t BackwardFrames{0U};
        std::size_t TurnFrames{0U};
        std::size_t Switches{0U};
        std::size_t MovingFrames{0U};
        std::size_t BackwardWithForwardInput{0U};
        std::size_t BlendFrames{0U};
        float MaxBodyViewRadians{0.0F};
        std::int32_t PreviousClip{-1};

        // ===== 脚与地面的关系（summary 里逐次落盘，事后不用再猜）=====
        /** 支撑相逐帧残差的分桶：1 cm 一桶，0..20 cm；p90 就是"脚浮空"的量级。 */
        std::array<std::uint32_t, 21> StanceGapBuckets{};
        std::uint32_t StanceGapSamples{0U};
        float StanceGapMaxMeters{0.0F};
        /** 世界鞋底单帧竖直位移峰值（含摆动相）与超过 4 cm 的帧数：>4 cm 就是"脚被硬吸附"。 */
        float FootWorldStepMaxMeters{0.0F};
        std::uint32_t FootWorldStepJumpFrames{0U};
        /** 上面两个峰值出现的 tick / 脚，便于事后定位与回放。 */
        std::uint32_t FootWorldStepMaxTick{0U};
        std::uint32_t FootWorldStepMaxFoot{0U};
        std::uint32_t StanceGapMaxTick{0U};
        std::uint32_t StanceGapMaxFoot{0U};
        /** 上一帧各脚的世界鞋底高度；只用于算 @c FootWorldStepMaxMeters。 */
        std::array<float, Anim::MaxFeet> PreviousSoleX{};
        std::array<float, Anim::MaxFeet> PreviousSoleY{};
        std::array<float, Anim::MaxFeet> PreviousSoleZ{};
        /** 上一帧是否支撑相：单帧位移只在"连续两帧支撑"时才有意义。 */
        std::array<bool, Anim::MaxFeet> PreviousStance{};
        /** 落地（摆动→支撑）那一帧的接触点间隙峰值与样本数。 */
        float TouchdownGapMaxMeters{0.0F};
        std::uint32_t TouchdownSamples{0U};
        std::uint32_t TouchdownGapMaxTick{0U};
        std::array<bool, Anim::MaxFeet> PreviousSoleValid{};
    };

    struct LabRecorder
    {
        LabRecordingHeader Header{};
        std::vector<LabRecordSample> Samples{};
        LabRecordingStats Stats{};
        bool Capped{false};
        /** 自动流式 CSV；视觉模式启动即打开，不再依赖 F9。 */
        std::string Path{};
        std::FILE* File{nullptr};
        std::size_t NextSummaryTick{120U};
    };

    /** @return 片段名；越界或无效返回 '?'。 */
    [[nodiscard]] const char* ClipNameAt(const LabApp& InApp, std::int32_t InClip) noexcept;

    /** 追加一个样本；超过上限时置 Capped。 */
    void RecordLabSample(LabRecorder& InOutRecorder,
                         const LabApp& InApp,
                         const Scene::Camera& InCamera,
                         const bool* InKeys) noexcept;

    /** 打开流式 CSV；视觉模式启动即调用。 */
    [[nodiscard]] bool OpenStreamingRecording(LabRecorder& InOutRecorder);

    /** 关闭流式 CSV 并刷新统计。 */
    void CloseStreamingRecording(LabRecorder& InOutRecorder, const LabApp& InApp);

    /** 把内存样本落盘；OutAbsolutePath 返回绝对路径。 */
    [[nodiscard]] bool SaveLabRecording(const LabRecorder& InRecorder,
                                        const LabApp& InApp,
                                        const std::string& InPath,
                                        std::string& OutAbsolutePath);

    /** 解析一份录制文件（头 + 样本）。 */
    [[nodiscard]] bool ReadLabRecording(const char* InPath,
                                        LabRecordingHeader& OutHeader,
                                        std::vector<LabReplaySample>& OutSamples);

    /** 重写与录制文件同名的 summary。 */
    void WriteRecordingSummary(const LabRecorder& InRecorder, const LabApp& InApp, bool InFinal);

    /**
     * @brief 按录制表逐 tick 重放并比对片段序列。
     * @param InTraceGround 每 tick 打印接地数值（与视觉模式的 @c --trace-ground 同一格式）。
     */
    [[nodiscard]] bool RunReplay(LabApp& InOutApp,
                                 const LabRecordingHeader& InHeader,
                                 const std::vector<LabReplaySample>& InSamples,
                                 bool InTraceGround = false) noexcept;

    /** 录制/回放自检：落盘后重新解析并逐 tick 重放，要求逐帧一致。 */
    [[nodiscard]] bool RunRecordSelfTest(LabApp& InOutApp) noexcept;
}  // namespace Cbl::Demo::AnimationLab
