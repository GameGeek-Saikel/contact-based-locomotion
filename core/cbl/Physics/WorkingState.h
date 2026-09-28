// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file WorkingState.h
 * @brief 工位层：tick 内的高精度工作值与**误差反馈残差**，浮点与定点两层在同一份契约里。
 *
 * 规范化状态是权威，但它的量子比工位层粗。如果每 tick 都直接从规范化状态重算，低速
 * 位移会被量子死区吞掉（60 tps 下 1.46 cm/s 以下不动），舍入偏置也会线性累积。
 *
 * 本模块用「反量化 + 残差回灌」解决：
 *   工位值 = 反量化(规范化状态) + 上一 tick 的残差
 *   规范化状态 = 量化(工位值)
 *   残差 = 工位值 − 反量化(规范化状态)
 * 残差因此恒有界（小于一个量子），偏置不累积，死区被跨 tick 的残差累积填平。
 *
 * @ref WorkingState 用 @c double 承载，@ref FixedWorkingState 用定标 @c int64 承载同一套语义：
 *   - 位置：1/2^24 m（规范化状态是 1/4096 m，多 12 位保护位）
 *   - 速度：2^-24 刻度承载，由 2^-31 量化的 speed×dir 重建后**右移** 7 位
 * 定点层全程只用整数与 FixedMath 的舍入/饱和基本操作，因此**跨平台逐位一致由构造保证**；
 * 浮点只出现在每 tick 的配置项入口（重力、阻尼、冲量）与规范化状态的边界换算上。
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Physics
{
    /** 浮点工位层状态：世界坐标下的高精度位置、速度与残差；单位 m、m/s。 */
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
         * 速度残差 X，单位 m/s。
         *
         * @note 速度残差的上界是「速率量化误差 + |v| × 方向量化误差」：方向是逐轴量化的，
         *       速率越大，方向误差带来的速度残差越大（100 m/s 时约 2.6e-3 m/s）。关键是它
         *       不随 tick 累积——每 tick 都由工位值重新导出，因此不会漂移。
         */
        double VelocityResidualX{0.0};

        /** 速度残差 Y，单位 m/s。 */
        double VelocityResidualY{0.0};

        /** 速度残差 Z，单位 m/s。 */
        double VelocityResidualZ{0.0};
    };

    /** @return 速度模长，单位 m/s。 */
    [[nodiscard]] inline double GetSpeed(const WorkingState& InWorking) noexcept
    {
        return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY) +
                         (InWorking.VelocityZ * InWorking.VelocityZ));
    }

    /** 定点工位层状态；位置为 1/2^24 m，速度为 2^-24 刻度承载（由 2^-31 量化的 speed×dir 重建后右移 7 位）。 */
    struct FixedWorkingState
    {
        /** 位置 X 的定点原始值（1/2^24 m）。 */
        std::int64_t PositionX{0};

        /** 位置 Y 的定点原始值（1/2^24 m）。 */
        std::int64_t PositionY{0};

        /** 位置 Z 的定点原始值（1/2^24 m）。 */
        std::int64_t PositionZ{0};

        /** 速度 X 的定点原始值（1/2^24 m/s）。 */
        std::int64_t VelocityX{0};

        /** 速度 Y 的定点原始值（1/2^24 m/s）。 */
        std::int64_t VelocityY{0};

        /** 速度 Z 的定点原始值（1/2^24 m/s）。 */
        std::int64_t VelocityZ{0};

        /** 位置残差 X（1/2^24 m），恒小于一个位置量子。 */
        std::int64_t PositionResidualX{0};

        /** 位置残差 Y（1/2^24 m）。 */
        std::int64_t PositionResidualY{0};

        /** 位置残差 Z（1/2^24 m）。 */
        std::int64_t PositionResidualZ{0};

        /** 速度残差 X（1/2^24 m/s）；上界与 @ref WorkingState::VelocityResidualX 同口径。 */
        std::int64_t VelocityResidualX{0};

        /** 速度残差 Y（1/2^24 m/s）。 */
        std::int64_t VelocityResidualY{0};

        /** 速度残差 Z（1/2^24 m/s）。 */
        std::int64_t VelocityResidualZ{0};
    };
}  // namespace Cbl::Kernel::Physics
