// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Modes.h
 * @brief Demo 的运行模式入口。
 *
 * 一个可执行文件、四种模式：共用同一套宿主支撑（Kit）、同一份资产、同一个构建目标。
 * 模式只选择“跑哪条主循环”，不改变链接与依赖——纯动画模式仍然链接内核，只是不启动它。
 */

#pragma once

namespace Cbl::Demo
{
    /**
     * @brief 动画 Lab：默认是**融合 Demo**（动画 + CBL 内核位移），
     *        \c --mode animation 时退化为纯动画子集（输入积分位移，不驱动内核角色）。
     *
     * @param InAnimationSubset true = 纯动画子集；false = 融合档（默认）。
     */
    int RunAnimationLab(int argc, char** argv, bool InAnimationSubset = false);

    /** PCMF 纯动画预览：最小 PCML 回环，不启动内核角色。 */
    int RunPcmfLab(int argc, char** argv);

    /** 纯物理模式 · 可视化：只跑内核接触/积分与胶囊代理。 */
    int RunPhysicsVisual(int argc, char** argv);

    /** 纯物理模式 · headless：固定脚本 + StateHash，供确定性回归。 */
    int RunPhysicsHeadless(int argc, char** argv);
}  // namespace Cbl::Demo
