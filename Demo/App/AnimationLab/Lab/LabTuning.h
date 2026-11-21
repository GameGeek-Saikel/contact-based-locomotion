// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabTuning.h
 * @brief 动画 Lab 的实时调参：逐片段内核发力覆盖与物理/非物理位移切换。
 *
 * 调参只服务 Demo 的调试面板：它写内核输入侧的物理量（力、时间、方向、制动、
 * 滑移门限），不改数据库、不改 authored 动画资产。所有函数都可在运行中调用；
 * 默认覆盖必须与未接入面板时逐位一致。
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

#include <cstdint>

namespace Cbl::Demo::AnimationLab
{
    /** @return 与 authored 行为一致的片段覆盖（所有参数为自动值）。 */
    [[nodiscard]] LabClipTuning DefaultLabClipTuning() noexcept;

    /** 按数据库片段数重建覆盖表并全部恢复默认；可在运行时反复调用。 */
    void ResetLabClipTuning(LabApp& InOutApp) noexcept;

    /** @return 左/右腿覆盖；越界返回第 0/1 腿的安全引用。 */
    [[nodiscard]] LabLegTuning& LegTuningForFoot(LabClipTuning& InOutTuning, std::uint32_t InFoot) noexcept;
    [[nodiscard]] const LabLegTuning& LegTuningForFoot(const LabClipTuning& InTuning, std::uint32_t InFoot) noexcept;

    /**
     * @brief 标签是否属于已接入运动图的片段。
     *
     * Jump / Land / Roll / Swim / Crouch 与已移除的 Sprint 片段不参与移动查询；
     * 它们即使存在于数据库，也不能从调参面板编辑。
     */
    [[nodiscard]] bool LabClipTagsConnected(std::uint32_t InTags) noexcept;

    /** @return 片段是否由当前 Lab 的运动图实际消费（含冲刺 one-shot 的选择）。 */
    [[nodiscard]] bool LabClipConnectedToRuntime(const LabApp& InApp, std::uint32_t InClip) noexcept;

    /**
     * @brief 恢复启动时的调试状态：片段覆盖、移动模式和内核开关。
     *
     * 启动快照在 LoadLab 之后写入 @c LabApp::StartupSettings / @c StartupKernelSettings；
     * 因此命令行给出的 c --mode internal-reference-animation、c --no-foot-grounding 等仍然被尊重。
     */
    void ResetLabDebugState(LabApp& InOutApp) noexcept;

    /**
     * @brief 切换位移权威：CBL 接触驱动（物理）与输入积分（非物理）。
     *
     * 从非物理切回物理时，如果内核尚未装配，会按当前资产/场景现场装配一次；装配失败
     * 时保持非物理模式并返回 false。切换会清空内核速度（调试行为，避免旧动量跨模式）。
     *
     * @return 切换后是否处于内核接触驱动。
     */
    [[nodiscard]] bool SetLabContactLocomotion(LabApp& InOutApp, bool InEnabled) noexcept;

    /** 把 Lab 调试开关同步到内核设置与 HostConfig（材质摩擦表单独处理）。 */
    void ApplyLabDebugSettings(LabApp& InOutApp) noexcept;

    /**
     * @brief 重写内核的材质摩擦表：关掉材质摩擦时全部写成设计牵引 μ_pattern。
     *
     * 同时更新 @c kernel.World 与 @c kernel.StepInput.World 的碰撞摩擦，保证求解层
     * 与 Lab 的力拆分读同一张表；不重建几何。
     */
    void SetLabMaterialFrictionMode(LabApp& InOutApp, bool InMaterialFriction) noexcept;

    /** @return 按当前 Lab 设置装配内核所需的设置（仅缺省几何与开关）。 */
    [[nodiscard]] LabKernelSettings MakeLabDebugKernelSettings(const LabApp& InApp) noexcept;

    /** @return 片段名；越界返回 @c "?"。 */
    [[nodiscard]] const char* LabClipName(const LabApp& InApp, std::uint32_t InClip) noexcept;
}  // namespace Cbl::Demo::AnimationLab
