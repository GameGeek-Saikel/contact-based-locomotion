// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Modes.h
 * @brief Demo 的三种运行模式入口。
 *
 * 一个可执行文件、三种模式：共用同一套宿主支撑（Kit）、同一份资产、同一个构建目标。
 * 模式只选择"跑哪条主循环"，不改变链接与依赖——纯动画模式仍然链接内核，只是不启动它。
 */

#pragma once

namespace Cbl::Demo
{
    /** 集成模式：内核 + 动画 + 协同桥（默认）。 */
    int RunIntegrated(int argc, char** argv);

    /** 纯动画模式：只跑 Motion Matching 与动画运行时，不驱动内核角色。 */
    int RunAnimationLab(int argc, char** argv);

    /** 纯物理模式 · 可视化：只跑内核接触/积分与胶囊代理。 */
    int RunPhysicsVisual(int argc, char** argv);

    /** 纯物理模式 · headless：固定脚本 + StateHash，供确定性回归。 */
    int RunPhysicsHeadless(int argc, char** argv);
}  // namespace Cbl::Demo
