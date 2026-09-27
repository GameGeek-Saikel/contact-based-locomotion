// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Quantization.h
 * @brief 浮点与规范化定标整数之间的换算，以及误差反馈用的残差。
 *
 * 换算规则：量化 = 舍入到最近后饱和（非有限值按 0 或极值处理）；反量化 = 乘量子，
 * 因为量子是 2 的幂，反量化在二进制浮点里逐位无损。往返误差因此完全来自量化一步，
 * 上界为 q/2。
 *
 * 重锁（RelockDown）只作用于速率与角速度：位置一旦向下重锁，每个周期都会产生
 * 一个单向的位置偏差（q/2 每周期），10 秒可达毫米量级，因此内核禁止对位置重锁。
 */

#pragma once

#include <cbl/fixed/Quanta.h>
#include <cbl/numeric/Cnl.h>

#include <cstdint>
#include <limits>

namespace Cbl::Kernel::Fixed
{
    /**
     * @brief 按缩放因子把实数舍入到最近的整数原始值，并饱和。
     *
     * @param InValue 实数。
     * @param InScale 缩放因子，通常为 2^FractionBits。
     * @param InMinRaw 承载类型的最小原始值。
     * @param InMaxRaw 承载类型的最大原始值。
     * @return 饱和后的原始值；NaN 返回 0，正负无穷返回对应极值。
     */
    [[nodiscard]] std::int64_t QuantizeToRawBits(double InValue,
                                                 double InScale,
                                                 std::int64_t InMinRaw,
                                                 std::int64_t InMaxRaw) noexcept;

    /**
     * @brief 同 QuantizeToRawBits，但向下取整（趋向负无穷）。
     *
     * @return 饱和后的原始值；向下重锁永不向上取整。
     */
    [[nodiscard]] std::int64_t RelockDownRawBits(double InValue,
                                                 double InScale,
                                                 std::int64_t InMinRaw,
                                                 std::int64_t InMaxRaw) noexcept;

    /** @return 反量化：原始值乘以量子。 */
    [[nodiscard]] double DequantizeToValue(std::int64_t InRaw, double InQuantum) noexcept;

    /**
     * @brief 量化模板：把实数装入指定定标类型。
     *
     * @tparam TScalar 目标定标类型。
     * @tparam TRep 承载类型。
     * @tparam FractionBits 小数位数；量子为 2^-FractionBits。
     * @param InValue 实数。
     * @return 舍入到最近并饱和后的定标值。
     */
    template<class TScalar, class TRep, int FractionBits>
    [[nodiscard]] TScalar QuantizeToNearest(double InValue) noexcept
    {
        constexpr double scale{PowerOfTwo(FractionBits)};
        const std::int64_t raw{QuantizeToRawBits(InValue,
                                                 scale,
                                                 static_cast<std::int64_t>(std::numeric_limits<TRep>::lowest()),
                                                 static_cast<std::int64_t>(std::numeric_limits<TRep>::max()))};
        return cnl::from_rep<TScalar, TRep>{}(static_cast<TRep>(raw));
    }

    /** @return 位置量化（1/4096 m）。 */
    [[nodiscard]] inline Numeric::PositionScalar QuantizePosition(double InMeters) noexcept
    {
        return QuantizeToNearest<Numeric::PositionScalar, std::int64_t, PositionFractionBits>(InMeters);
    }

    /** @return 位置反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizePosition(Numeric::PositionScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::PositionScalar>{}(InValue), PositionQuantum);
    }

    /** @return 位置的量化残差，用于误差反馈。 */
    [[nodiscard]] inline double GetPositionResidual(double InMeters, Numeric::PositionScalar InQuantized) noexcept
    {
        return InMeters - DequantizePosition(InQuantized);
    }

    /** @return 速率量化（1/65536 m/s）。 */
    [[nodiscard]] inline Numeric::SpeedScalar QuantizeSpeed(double InMetersPerSecond) noexcept
    {
        return QuantizeToNearest<Numeric::SpeedScalar, std::int32_t, SpeedFractionBits>(InMetersPerSecond);
    }

    /** @return 速率反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeSpeed(Numeric::SpeedScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::SpeedScalar>{}(InValue), SpeedQuantum);
    }

    /** @return 速率的量化残差，用于误差反馈。 */
    [[nodiscard]] inline double GetSpeedResidual(double InMetersPerSecond, Numeric::SpeedScalar InQuantized) noexcept
    {
        return InMetersPerSecond - DequantizeSpeed(InQuantized);
    }

    /** @return 速率向下重锁（舍入趋向负无穷）。 */
    [[nodiscard]] Numeric::SpeedScalar RelockDownSpeed(double InMetersPerSecond) noexcept;

    /** @return 角速度向下重锁（舍入趋向负无穷）。 */
    [[nodiscard]] Numeric::YawRateScalar RelockDownYawRate(double InRadiansPerSecond) noexcept;

    /** @return 方向单轴量化（Q0.15）。 */
    [[nodiscard]] inline Numeric::DirectionAxisScalar QuantizeDirectionAxis(double InUnitComponent) noexcept
    {
        return QuantizeToNearest<Numeric::DirectionAxisScalar, std::int16_t, DirectionFractionBits>(InUnitComponent);
    }

    /** @return 方向单轴反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeDirectionAxis(Numeric::DirectionAxisScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::DirectionAxisScalar>{}(InValue), DirectionQuantum);
    }

    /** @return 方向单轴的量化残差，用于误差反馈。 */
    [[nodiscard]] inline double GetDirectionResidual(double InUnitComponent,
                                                     Numeric::DirectionAxisScalar InQuantized) noexcept
    {
        return InUnitComponent - DequantizeDirectionAxis(InQuantized);
    }

    /** @return 角速度量化（1/65536 rad/s）。 */
    [[nodiscard]] inline Numeric::YawRateScalar QuantizeYawRate(double InRadiansPerSecond) noexcept
    {
        return QuantizeToNearest<Numeric::YawRateScalar, std::int32_t, YawRateFractionBits>(InRadiansPerSecond);
    }

    /** @return 角速度反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeYawRate(Numeric::YawRateScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::YawRateScalar>{}(InValue), YawRateQuantum);
    }

    /** @return 质量的量化（1 g）；质量只在校准期写入，不做误差反馈。 */
    [[nodiscard]] inline Numeric::MassScalar QuantizeMass(double InKilograms) noexcept
    {
        // 质量以 g 为量子，先换算到 g 再按 2^0 缩放写入。
        return QuantizeToNearest<Numeric::MassScalar, std::uint32_t, 0>(InKilograms * MassScale);
    }

    /** @return 质量反量化；返回千克。 */
    [[nodiscard]] inline double DequantizeMass(Numeric::MassScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::MassScalar>{}(InValue), MassQuantum);
    }

    /** @return 冲量量化（1/65536 kg·m/s）。 */
    [[nodiscard]] inline Numeric::ImpulseScalar QuantizeImpulse(double InKilogramMetersPerSecond) noexcept
    {
        return QuantizeToNearest<Numeric::ImpulseScalar, std::int32_t, ImpulseFractionBits>(InKilogramMetersPerSecond);
    }

    /** @return 冲量反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeImpulse(Numeric::ImpulseScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::ImpulseScalar>{}(InValue), ImpulseQuantum);
    }

    /** @return 功率量化（1/1024 W）。 */
    [[nodiscard]] inline Numeric::PowerScalar QuantizePower(double InWatts) noexcept
    {
        return QuantizeToNearest<Numeric::PowerScalar, std::int32_t, PowerFractionBits>(InWatts);
    }

    /** @return 功率反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizePower(Numeric::PowerScalar InValue) noexcept
    {
        return DequantizeToValue(cnl::to_rep<Numeric::PowerScalar>{}(InValue), PowerQuantum);
    }
}  // namespace Cbl::Kernel::Fixed
