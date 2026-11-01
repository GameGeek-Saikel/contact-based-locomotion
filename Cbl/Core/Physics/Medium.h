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

        /**
         * 升力系数（规范 §6.1 的 \c Cl）。
         *
         * **当前只作为数据**：升力项 \f$ -\tfrac12 \rho C_l A |v| (v \times \hat u_{lift}) \f$
         * 还需要升力方向 \f$ \hat u_{lift} \f$，而它不是介质参数（由形态 / 姿态决定）；
         * 形状侧给出该方向后再接线（见 ContractGaps 第 30 条的能力 C1）。
         */
        double LiftCoefficient{0.0};

        /**
         * 排开体积 V，单位 m³（规范 §6.1 的 \c displacedV）；浮力 \f$ B = \rho V g \f$ 沿 +Z。
         *
         * **0 = 不产生浮力**（默认），因此旧行为逐位不变。质量 m 与 ρ·V 相等时为中性浮力。
         */
        double DisplacedVolumeCubicMeters{0.0};

        /**
         * 介质自身的静摩擦 / 动摩擦系数（规范 §6.1 的 \c muStatic / \c muKinetic）。
         *
         * **当前只作为数据**：地面接触的 μ 来自**材质表**（逐接触），介质级 μ 的接线属于能力 C2
         * （各向异性摩擦，见 ContractGaps 第 31 条）。
         */
        double StaticFriction{0.0};

        double KineticFriction{0.0};

        /**
         * 介质切换宽限窗口，单位 s（规范 §6.1 的 \c transition）。
         *
         * **当前只作为数据**：切换去抖需要宿主持有"上一介质"的窗口状态，内核不引入持久状态
         * （ImplementationNotes §9）；窗口逻辑落在宿主介质栈上。
         */
        double TransitionSeconds{0.0};
    };
}  // namespace Cbl::Kernel::Physics
