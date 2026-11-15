// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabProbes.h
 * @brief 动画 Lab 的无窗口探针入口。
 *
 * 所有探针都走真实的 `TickLab()`，返回 true 表示门禁通过；调用方只负责把
 * 退出码映射成进程返回值。探针之间不共享可变全局状态。
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

namespace Cbl::Demo::AnimationLab
{
    /** 统一的探针签名；不用 Options 的探针显式忽略参数。 */
    using LabProbeFn = bool (*)(LabApp&, const Options&) noexcept;

    [[nodiscard]] bool RunMonkey(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunCostProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunSteady(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunStopProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunStartProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunTransitionProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunSprintProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunSpin(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunMovingTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunReverseProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunOppositeProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunKeyboard8WayProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunNative8Probe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunContinuousProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunForeAftProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** Jog 后退对齐诊断：身体速度、片段 authored、支撑脚滑移。 */
    [[nodiscard]] bool RunJogBackwardProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 八向 Walk/Jog 的稳态速度与支撑脚漂移。 */
    [[nodiscard]] bool RunSpeedSlipProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunCameraSpinProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunTerrainProbe(LabApp& InOutApp, const Options& InOptions) noexcept;

    /**
     * @brief 融合档地形门禁：坡面高度跟随、台阶跨越、陡坡阻挡（位移层口径）。
     *
     * 与 @ref RunTerrainProbe 的区别：那个测**显示层接地**（先埋后抬、逐脚 IK、显示根重基），
     * 这个测**身体到底走不走得动**——坡上水平位移不被法线投影吃掉、高度跟坡面、台阶能上。
     */
    [[nodiscard]] bool RunFusedTerrainProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    [[nodiscard]] bool RunPredictionProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 前向预测与实际位移的一致性（青色曲线必须就是角色接下来要走的路）。 */
    [[nodiscard]] bool RunPredictionTrackProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 融合位移层验收：接地门控、地形摩擦与脚滑上限。 */
    [[nodiscard]] bool RunContactProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 方向性融合位移诊断：逐方向比较支撑脚滑移与姿态抖动。 */
    [[nodiscard]] bool RunDirectionProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 反向急停：A 走稳 → D，检查制动优先与方向层切换时机。 */
    [[nodiscard]] bool RunQuickStopProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 变向预测：WASD 换向为直线，按住方向转视角为圆弧。 */
    [[nodiscard]] bool RunDirectionPredictionProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 输入缓冲：WA→S 松键噪声、全松土狼时间与 A→D 直切过渡。 */
    [[nodiscard]] bool RunInputBufferProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 快速 A/D 蠕动：方向切换快于步态周期时不应产生净位移。 */
    [[nodiscard]] bool RunJitterProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** Idle 起步：Enter 蓄力期不得移动，片段必须从首 tick 推进，Enter→Loop 不得停帧。 */
    [[nodiscard]] bool RunEnterProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 只用移动键换向：腿部制动系数必须让旧动量在急停窗口内被吃掉。 */
    [[nodiscard]] bool RunKeyBrakeProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 按住方向转视角：身体速度跟随朝向、支撑脚不滑、Lean 混合生效。 */
    [[nodiscard]] bool RunCameraTurnProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 制动收尾：显示姿态不能因为副脚锚点把腿拉长而闪腿。 */
    [[nodiscard]] bool RunBrakeFootProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 侧移奔跑的发力对齐：加速只能由主发力脚（左移左腿、右移右腿）的支撑相承担。 */
    [[nodiscard]] bool RunSideDriveProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 奔跑中换向：W↔WA↔WD 必须逐步转向，不能先停到 Idle。 */
    [[nodiscard]] bool RunRunSteerProbe(LabApp& InOutApp, const Options& InOptions) noexcept;
    /** 片段切换不得硬切：切换那一 tick 必须有活动过渡。 */
    [[nodiscard]] bool RunHardCutProbe(LabApp& InOutApp, const Options& InOptions) noexcept;

    [[nodiscard]] bool RunHeadless(LabApp& InOutApp, const Options& InOptions) noexcept;

    /** 纯相机数学探针：不需要加载资产，因此在 LoadLab 之前执行。 */
    [[nodiscard]] bool RunCameraFollowProbe() noexcept;
}  // namespace Cbl::Demo::AnimationLab
