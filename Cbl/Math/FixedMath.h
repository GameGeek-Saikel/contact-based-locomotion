// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedMath.h
 * @brief 定点工位层的最小算术操作：带舍入与饱和的乘除、移位、整数平方根。
 *
 * 自研而非用 CNL：其 128 位类型依赖 @c __int128（MSVC 没有）；刻度选择保证中间量在 64 位内闭合。
 * 舍入口径为「舍入到最近、远离零」，溢出饱和，与 Quantization.h 一致。
 * 工位层位置与速度均为 2^-24 刻度；位置比规范化状态（2^-12）多 12 位保护位。
 */

#pragma once

#include <cstdint>

namespace Cbl::Kernel::Math
{
    /** 位置工位刻度，单位 m。 */
    inline constexpr std::uint32_t PositionWorkFractionBits{24U};  // CBL-ALLOW: 工位层量子契约常量

    /** 速度工位刻度，单位 m/s。 */
    inline constexpr std::uint32_t VelocityWorkFractionBits{24U};

    /** @return 绝对值；对 INT64_MIN 也安全。 */
    [[nodiscard]] std::uint64_t Magnitude(std::int64_t InValue) noexcept;

    /**
     * @brief 舍入到最近、远离零的乘除，溢出饱和。
     *
     * @param InDenominator 必须为正。
     * @return 分母非正时返回 0：一次配置笔误会让后续量化饱和成瞬移，这里宁可让本步不推进。
     */
    [[nodiscard]] std::int64_t MulDivRound(std::int64_t InValue,
                                           std::int64_t InNumerator,
                                           std::int64_t InDenominator) noexcept;

    /**
     * @brief 乘以 multiplier 后右移 shift 位，舍入到最近、溢出饱和。
     *
     * @param InShift 右移位数，必须小于 62。
     */
    [[nodiscard]] std::int64_t MulShiftRound(std::int64_t InValue,
                                             std::int64_t InMultiplier,
                                             std::uint32_t InShift) noexcept;

    /**
     * @brief 除以 2^bits，舍入到最近、远离零。
     *
     * @return @p InBits 为 0 时原样返回；@p InBits ≥ 63 时恒为 0（非负）或 -1（负）——
     *         int64 里没有 2^63 的可表示商，饱和到 0 / -1 是唯一有定义的结果。
     */
    [[nodiscard]] std::int64_t ShiftRightRound(std::int64_t InValue, std::uint32_t InBits) noexcept;

    /** @note 重锁专用：结果永不向上，避免累积向上舍入偏置。 */
    [[nodiscard]] std::int64_t ShiftRightFloor(std::int64_t InValue, std::uint32_t InBits) noexcept;

    /** @return 向下取整的平方根。 */
    [[nodiscard]] std::uint64_t IntegerSqrt(std::uint64_t InValue) noexcept;

    /**
     * @brief 把实数按 2^fractionBits 定标成定点原始值，溢出饱和。
     *
     * @note 只用于每个物理步的配置项（重力、阻尼、冲量）入口；状态演算本身不再经过浮点。
     * @return NaN 返回 0，正负无穷返回对应极值。
     */
    [[nodiscard]] std::int64_t FromScaledDouble(double InValue, std::uint32_t InFractionBits) noexcept;
}  // namespace Cbl::Kernel::Math
