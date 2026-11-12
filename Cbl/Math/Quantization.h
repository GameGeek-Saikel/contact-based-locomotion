// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Quantization.h
 * @brief 浮点与规范化定标整数之间的换算，以及误差反馈用的残差。
 *
 * 位置不做向下重锁：重锁每个周期产生单向偏差 q/2，10 秒累计可达毫米量级，因此只对速率与角速度重锁。
 */

#pragma once

#include <cstdint>
#include <limits>

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Scalars.h>

namespace Cbl::Kernel::Math
{
    /**
     * @brief 把实数按缩放因子舍入到最近的原始值并饱和。
     *
     * @return NaN 返回 0，正负无穷返回对应极值。
     */
    [[nodiscard]] std::int64_t QuantizeToRawBits(double InValue,
                                                 double InScale,
                                                 std::int64_t InMinRaw,
                                                 std::int64_t InMaxRaw) noexcept;

    template<class Scalar, class Rep, int FractionBits> [[nodiscard]] Scalar QuantizeToNearest(double InValue) noexcept
    {
        constexpr double scale{PowerOfTwo(FractionBits)};
        const std::int64_t raw{QuantizeToRawBits(InValue,
                                                 scale,
                                                 static_cast<std::int64_t>(std::numeric_limits<Rep>::lowest()),
                                                 static_cast<std::int64_t>(std::numeric_limits<Rep>::max()))};
        return cnl::from_rep<Scalar, Rep>{}(static_cast<Rep>(raw));
    }

    [[nodiscard]] inline Math::PositionScalar QuantizePosition(double InMeters) noexcept
    {
        return QuantizeToNearest<Math::PositionScalar, std::int64_t, PositionFractionBits>(InMeters);
    }

    [[nodiscard]] inline double DequantizePosition(Math::PositionScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::PositionScalar>{}(InValue)) * PositionQuantum;
    }

    [[nodiscard]] inline Math::SpeedScalar QuantizeSpeed(double InMetersPerSecond) noexcept
    {
        return QuantizeToNearest<Math::SpeedScalar, std::int32_t, SpeedFractionBits>(InMetersPerSecond);
    }

    [[nodiscard]] inline double DequantizeSpeed(Math::SpeedScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::SpeedScalar>{}(InValue)) * SpeedQuantum;
    }

    [[nodiscard]] inline double GetSpeedResidual(double InMetersPerSecond, Math::SpeedScalar InQuantized) noexcept
    {
        return InMetersPerSecond - DequantizeSpeed(InQuantized);
    }

    /** @return 舍入趋向负无穷，结果永不向上取整。 */
    [[nodiscard]] Math::SpeedScalar RelockDownSpeed(double InMetersPerSecond) noexcept;

    /** @return 舍入趋向负无穷，结果永不向上取整。 */
    [[nodiscard]] Math::YawRateScalar RelockDownYawRate(double InRadiansPerSecond) noexcept;

    [[nodiscard]] inline Math::DirectionAxisScalar QuantizeDirectionAxis(double InUnitComponent) noexcept
    {
        return QuantizeToNearest<Math::DirectionAxisScalar, std::int16_t, DirectionFractionBits>(InUnitComponent);
    }

    [[nodiscard]] inline double DequantizeDirectionAxis(Math::DirectionAxisScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::DirectionAxisScalar>{}(InValue)) * DirectionQuantum;
    }

    [[nodiscard]] inline Math::YawRateScalar QuantizeYawRate(double InRadiansPerSecond) noexcept
    {
        return QuantizeToNearest<Math::YawRateScalar, std::int32_t, YawRateFractionBits>(InRadiansPerSecond);
    }

    [[nodiscard]] inline Math::AngleScalar QuantizeAngle(double InRadians) noexcept
    {
        return QuantizeToNearest<Math::AngleScalar, std::int32_t, AngleFractionBits>(InRadians);
    }

    [[nodiscard]] inline double DequantizeAngle(Math::AngleScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::AngleScalar>{}(InValue)) * AngleQuantum;
    }

    [[nodiscard]] inline double DequantizeYawRate(Math::YawRateScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::YawRateScalar>{}(InValue)) * YawRateQuantum;
    }

    /** @note 质量只在校准期写入，不参与逐物理步的误差反馈。 */
    [[nodiscard]] inline Math::MassScalar QuantizeMass(double InKilograms) noexcept
    {
        return QuantizeToNearest<Math::MassScalar, std::uint32_t, 0>(InKilograms * MassScale);
    }

    [[nodiscard]] inline double DequantizeMass(Math::MassScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::MassScalar>{}(InValue)) * MassQuantum;
    }

    [[nodiscard]] inline Math::ImpulseScalar QuantizeImpulse(double InKilogramMetersPerSecond) noexcept
    {
        return QuantizeToNearest<Math::ImpulseScalar, std::int32_t, ImpulseFractionBits>(InKilogramMetersPerSecond);
    }

    [[nodiscard]] inline double DequantizeImpulse(Math::ImpulseScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::ImpulseScalar>{}(InValue)) * ImpulseQuantum;
    }

    /** @note Locomotion 侧的裸 int32 换算也走这里，不另写一份。 */
    [[nodiscard]] inline Math::PowerScalar QuantizePower(double InWatts) noexcept
    {
        return QuantizeToNearest<Math::PowerScalar, std::int32_t, PowerFractionBits>(InWatts);
    }

    [[nodiscard]] inline double DequantizePower(Math::PowerScalar InValue) noexcept
    {
        return static_cast<double>(cnl::to_rep<Math::PowerScalar>{}(InValue)) * PowerQuantum;
    }
}  // namespace Cbl::Kernel::Math
