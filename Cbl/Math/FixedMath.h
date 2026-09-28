// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedMath.h
 * @brief 定点工位层的最小算术操作：带舍入与饱和的乘除、移位、整数平方根。
 *
 * 为什么这几个函数是自研而不是用库：CNL 的 128 位类型依赖 @c __int128（MSVC 没有），
 * 而内核的刻度选择让所有中间量都能在 64 位内闭合（见 FixedIntegrator.h 的量级说明）。
 * 自研范围被压到最小：舍入到最近、远离零、溢出饱和，语义与 Quantization.h 一致。
 *
 * 工位层刻度：位置与速度都是 2^-24。位置比规范化状态（2^-12）多 12 位保护位；
 * 速度以 2^-24 刻度承载，由 2^-31 量化的 speed×dir 重建后右移 7 位（除以 2^7）。
 */

#pragma once

#include <cstdint>

namespace Cbl::Kernel::Math
{
    /** 工位层位置刻度指数：1/2^24 m。 */
    inline constexpr std::uint32_t PositionWorkFractionBits{24U};  // CBL-ALLOW: 工位层量子契约常量

    /** 工位层速度刻度指数：1/2^24 m/s。 */
    inline constexpr std::uint32_t VelocityWorkFractionBits{24U};

    /**
     * @brief 绝对值。
     *
     * @param InValue 待取绝对值的量。
     * @return 绝对值，以无符号承载；对 INT64_MIN 也安全（先加 1 再取负，避免溢出）。
     */
    [[nodiscard]] std::uint64_t Magnitude(std::int64_t InValue) noexcept;

    /**
     * @brief 计算 value × numerator / denominator，舍入到最近、远离零，溢出饱和。
     *
     * @param InValue 被乘数。
     * @param InNumerator 分子。
     * @param InDenominator 分母，必须为正。
     * @return 结果；分母非正时返回 0。
     */
    [[nodiscard]] std::int64_t MulDivRound(std::int64_t InValue,
                                           std::int64_t InNumerator,
                                           std::int64_t InDenominator) noexcept;

    /**
     * @brief 计算 value × multiplier / 2^shift，舍入到最近、溢出饱和。
     *
     * @param InValue 被乘数。
     * @param InMultiplier 乘数。
     * @param InShift 右移位数，必须小于 62。
     * @return 结果。
     */
    [[nodiscard]] std::int64_t MulShiftRound(std::int64_t InValue,
                                             std::int64_t InMultiplier,
                                             std::uint32_t InShift) noexcept;

    /**
     * @brief 计算 value / 2^bits，舍入到最近、远离零。
     *
     * @param InValue 被除数。
     * @param InBits 右移位数。
     * @return 结果；@p InBits 为 0 时原样返回。**@p InBits ≥ 63 时不再舍入**：结果恒为 0
     *         （非负）或 -1（负），与 @ref ShiftRightFloor 一致——int64 里没有 2^63 的可表示
     *         商，饱和到 0 / -1 是唯一有定义的结果。
     */
    [[nodiscard]] std::int64_t ShiftRightRound(std::int64_t InValue, std::uint32_t InBits) noexcept;

    /**
     * @brief 计算 value / 2^bits，向下取整。
     *
     * 重锁专用：结果永不向上，避免累积向上舍入偏置。
     *
     * @param InValue 被除数。
     * @param InBits 右移位数。
     * @return 结果。
     */
    [[nodiscard]] std::int64_t ShiftRightFloor(std::int64_t InValue, std::uint32_t InBits) noexcept;

    /**
     * @brief 无符号整数平方根。
     *
     * @param InValue 被开方数。
     * @return 向下取整的平方根。
     */
    [[nodiscard]] std::uint64_t IntegerSqrt(std::uint64_t InValue) noexcept;

    /**
     * @brief 边界换算：把实数按 2^fractionBits 定标成定点原始值，溢出饱和。
     *
     * 只用于每 tick 的配置项（重力、阻尼、冲量）入口，状态演算本身不再经过浮点。
     *
     * @param InValue 实数。
     * @param InFractionBits 小数位数。
     * @return 定点原始值；NaN 返回 0，正负无穷返回对应极值。
     */
    [[nodiscard]] std::int64_t FromScaledDouble(double InValue, std::uint32_t InFractionBits) noexcept;
}  // namespace Cbl::Kernel::Math
