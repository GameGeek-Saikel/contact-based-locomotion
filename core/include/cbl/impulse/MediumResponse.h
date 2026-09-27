// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MediumResponse.h
 * @brief 介质参数（规范 §6.1 的极简版）。
 *
 * 本阶段只使用重力与线性阻尼：线性阻尼用隐式形式 v ← v / (1 + k·dt)，在大 dt 下
 * 也不会发散。二次阻力项（rho / Cd / A）字段在此保留，按规范由介质模型在 M0-B 落地。
 *
 * **三类力的分工（内核唯一积分公式，见 Integrator.cpp）**：
 *   - 瞬时冲量（本步的事件/接触/发力）走 `StepInput::Impulse`：Δv = J/m，**不乘 dt**；
 *   - 持续加速度（`Gravity` 等与速度无关项）：v += a·dt，位移贡献 ½·a·dt²；
 *   - 线性阻尼（`LinearDamping`）：隐式因子 1/(1+k·dt)，二阶且无条件稳定。
 * 把重力并进"冲量"并整步用 p += v·dt，会引入 ½a·dt² 的一阶误差（随更新率变化）。
 *
 * @note 重力沿 -Z 方向（本项目与测试场景一致，Z 轴向上）。
 */

#pragma once

namespace Cbl::Kernel::Impulse
{
    /** 介质参数。 */
    struct MediumResponse
    {
        /** 重力加速度，单位 m/s²，沿 -Z。 */
        double Gravity{9.81};

        /** 线性阻尼系数，单位 1/s，隐式积分。 */
        double LinearDamping{0.0};

        /** 介质密度，单位 kg/m³（供 M0-B 的二次阻力使用）。 */
        double Density{1.2};

        /** 阻力系数（供 M0-B 使用）。 */
        double DragCoefficient{0.0};

        /** 迎风面积，单位 m²（供 M0-B 使用）。 */
        double Area{0.0};
    };
}  // namespace Cbl::Kernel::Impulse
