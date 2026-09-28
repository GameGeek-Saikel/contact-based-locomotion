// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file WorkingState.h
 * @brief 工位层：物理步内的高精度工作值与误差反馈残差。
 *
 * 规范化状态的量子较粗，逐 tick 从它重算会把低速位移吞进量子死区，舍入偏置也会线性累积；
 * 工位值 = 反量化(规范化状态) + 上次残差，残差 = 工位值 − 反量化(规范化状态)，恒小于一个量子，
 * 因此偏置不累积。浮点与定点两层承载同一套语义。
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
         * @note 上界是「速率量化误差 + |v| × 方向量化误差」：方向逐轴量化，速率越大残差越大
         *       （100 m/s 时约 2.6e-3 m/s），但它每 tick 都由工位值重新导出，不随 tick 累积。
         */
        double VelocityResidualX{0.0};

        /** 速度残差 Y，单位 m/s。 */
        double VelocityResidualY{0.0};

        /** 速度残差 Z，单位 m/s。 */
        double VelocityResidualZ{0.0};
    };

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
