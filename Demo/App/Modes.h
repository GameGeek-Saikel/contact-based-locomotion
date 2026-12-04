// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Modes.h
 * @brief Demo 的运行模式入口。
 *
 * 一个可执行文件、三种展示层与三种参考模式：共用同一套宿主支撑（Kit）、同一份资产、
 * 同一个构建目标。模式只选择“跑哪条主循环”，不改变链接与依赖——纯动画模式仍然链接内核，
 * 只是不启动它。
 */

#pragma once

namespace Cbl::Demo
{
    /** The three rewritten showcase layers. */
    enum class ShowcaseLayer
    {
        /** Demo body: kernel displacement + PCMF + debug terrain. */
        Fused,

        /** PCMF-only animation showcase: blending/presets without the kernel. */
        Animation,

        /** Pure physics showcase: kernel displacement + one forced UAL animation. */
        Physics,
    };

    /**
     * @brief 借用的 Motion Matching 参考 Lab。
     *
     *        The rewritten three showcase layers do not use this entry point; it remains
     *        as a reference implementation behind \c --mode internal-reference /
     *        \c --mode internal-reference-animation.
     *
     * @param InAnimationSubset true = pure-animation reference; false = fused reference.
     */
    int RunAnimationLab(int argc, char** argv, bool InAnimationSubset = false, bool InClipShowcase = false);

    /** PCMF showcase loop for one of the three layers. */
    int RunPcmfLab(int argc, char** argv, ShowcaseLayer InLayer);

    /** 胶囊参考（`--mode internal-capsule`）· 可视化：只跑内核接触/积分与胶囊代理。 */
    int RunPhysicsVisual(int argc, char** argv);

    /** 胶囊参考（`--mode internal-capsule`）· headless：固定脚本 + StateHash，供确定性回归。 */
    int RunPhysicsHeadless(int argc, char** argv);
}  // namespace Cbl::Demo
