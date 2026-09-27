// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file WorkingState.h
 * @brief 工位层：tick 内的高精度工作值与**误差反馈残差**。
 *
 * 规范化状态是权威，但它的量子比工位层粗。如果每 tick 都直接从规范化状态重算，低速
 * 位移会被量子死区吞掉（60 tps 下 1.46 cm/s 以下不动），舍入偏置也会线性累积。
 *
 * 本模块用「反量化 + 残差回灌」解决：
 *   工位值 = 反量化(规范化状态) + 上一 tick 的残差
 *   规范化状态 = 量化(工位值)
 *   残差 = 工位值 − 反量化(规范化状态)
 * 残差因此恒有界（小于一个量子），偏置不累积，死区被跨 tick 的残差累积填平。
 */

#pragma once

#include <cbl/state/CanonicalState.h>

namespace Cbl::Kernel::Numeric
{
    /** 工位层状态：世界坐标下的高精度位置、速度与残差；单位 m、m/s。 */
    struct WorkingState
    {
        /** 位置，单位 m。 */
        double PositionX{0.0};
        double PositionY{0.0};
        double PositionZ{0.0};

        /** 速度，单位 m/s。 */
        double VelocityX{0.0};
        double VelocityY{0.0};
        double VelocityZ{0.0};

        /** 位置残差，单位 m；上界为一个位置量子。 */
        double PositionResidualX{0.0};
        double PositionResidualY{0.0};
        double PositionResidualZ{0.0};

        /**
         * @note 速度残差的上界是「速率量化误差 + |v| × 方向量化误差」：方向是逐轴量化的，
         *       速率越大，方向误差带来的速度残差越大（100 m/s 时约 2.6e-3 m/s）。关键是它
         *       不随 tick 累积——每 tick 都由工位值重新导出，因此不会漂移。
         */

        /** 速度残差 X，单位 m/s。 */
        double VelocityResidualX{0.0};

        /** 速度残差 Y，单位 m/s。 */
        double VelocityResidualY{0.0};

        /** 速度残差 Z，单位 m/s。 */
        double VelocityResidualZ{0.0};
    };

    /** @return 速度模长，单位 m/s。 */
    [[nodiscard]] double GetSpeed(const WorkingState& InWorking) noexcept;
}  // namespace Cbl::Kernel::Numeric
