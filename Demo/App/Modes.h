// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Modes.h
 * @brief Demo 的运行模式入口。
 *
 * 一个可执行文件、三种展示层：共用同一套宿主支撑（Kit）、同一份资产、同一个构建目标。
 * 模式只选择“跑哪条主循环”，不改变链接与依赖。
 */

#pragma once

namespace Cbl::Demo
{
    /** The three showcase layers. */
    enum class ShowcaseLayer
    {
        /** Fused: kernel displacement + PCMF + debug terrain. */
        Fused,

        /** PCMF-only animation showcase: blending and presets without the kernel body. */
        Animation,

        /** Pure physics: kernel displacement + one forced UAL animation. */
        Physics,
    };

    /** PCMF showcase loop for one of the three layers. */
    int RunPcmfLab(int argc, char** argv, ShowcaseLayer InLayer);
}  // namespace Cbl::Demo
