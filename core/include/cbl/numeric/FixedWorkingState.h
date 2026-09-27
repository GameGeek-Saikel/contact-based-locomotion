// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedWorkingState.h
 * @brief 定点工位层：全整数的高精度工作值与误差反馈残差。
 *
 * 与浮点工位层（WorkingState）语义完全对应，只是把 double 换成定标 int64：
 *   - 位置：1/2^24 m（规范化状态是 1/4096 m，多 12 位保护位）
 *   - 速度：2^-24 刻度承载，由 2^-31 量化的 speed×dir 重建后**右移** 7 位
 *
 * 状态演算全程只用整数与 FixedMath 的舍入/饱和原语，因此**跨平台逐位一致由构造保证**；
 * 浮点只出现在每 tick 的配置项入口（重力、阻尼、冲量）与规范化状态的边界换算上。
 */

#pragma once

#include <cstdint>

namespace Cbl::Kernel::Numeric
{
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

        /** 位置残差 Y。 */
        std::int64_t PositionResidualY{0};

        /** 位置残差 Z。 */
        std::int64_t PositionResidualZ{0};

        /** 速度残差 X（1/2^24 m/s）。 */
        std::int64_t VelocityResidualX{0};

        /** 速度残差 Y。 */
        std::int64_t VelocityResidualY{0};

        /** 速度残差 Z。 */
        std::int64_t VelocityResidualZ{0};
    };
}  // namespace Cbl::Kernel::Numeric
