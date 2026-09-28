// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Medium.h
 * @brief 介质参数。
 *
 * 线性阻尼按隐式形式 v ← v / (1 + k·dt) 参与积分，大 dt 下不发散；Density / DragCoefficient / Area
 * 为二次阻力预留，当前不参与积分。
 */

#pragma once

namespace Cbl::Kernel::Physics
{
    /** 介质参数。 */
    struct MediumResponse
    {
        /** 重力加速度，单位 m/s²，沿 -Z。 */
        double Gravity{9.81};

        /** 线性阻尼系数，单位 1/s，隐式积分。 */
        double LinearDamping{0.0};

        /** 介质密度，单位 kg/m³。 */
        double Density{1.2};

        double DragCoefficient{0.0};

        /** 迎风面积，单位 m²。 */
        double Area{0.0};
    };
}  // namespace Cbl::Kernel::Physics
