// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file QuantizationTest.cpp
 * @brief 浮点与规范化定标整数换算的验收测试。
 *
 * 覆盖：舍入到最近（远离零）、反量化的逐位无损、往返幂等、非有限与越界输入、
 * 残差上界、向下重锁不得向上取整，以及规范 §7.2 的量化误差表与死区公式。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/numeric/Cnl.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace Cbl::Kernel::Tests
{
    /** @return 定标值的原始承载值。 */
    template<class TScalar> [[nodiscard]] std::int64_t GetRaw(TScalar InValue) noexcept
    {
        return static_cast<std::int64_t>(cnl::to_rep<TScalar>{}(InValue));
    }

    TEST(Quantization, RoundsToNearestWithHalfAwayFromZero)
    {
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(0.5 * Fixed::SpeedQuantum)), 1);
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(0.49 * Fixed::SpeedQuantum)), 0);
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(-0.5 * Fixed::SpeedQuantum)), -1);
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(-0.49 * Fixed::SpeedQuantum)), 0);
    }

    TEST(Quantization, DequantizeIsBitExact)
    {
        const std::int32_t raws[]{0, 1, -1, 4096, -123456789, 2147483647};
        for (const std::int32_t raw : raws)
        {
            const Numeric::SpeedScalar value{cnl::from_rep<Numeric::SpeedScalar, std::int32_t>{}(raw)};
            EXPECT_EQ(Fixed::DequantizeSpeed(value), static_cast<double>(raw) * Fixed::SpeedQuantum);
        }
    }

    TEST(Quantization, RoundTripIsIdempotent)
    {
        const double values[]{0.0, 1.5, -1.5, 1.0e-3, -1.0e-3, 7.25, -7.25, 1.0e6};
        for (const double value : values)
        {
            const Numeric::SpeedScalar quantized{Fixed::QuantizeSpeed(value)};
            const Numeric::SpeedScalar requantized{Fixed::QuantizeSpeed(Fixed::DequantizeSpeed(quantized))};
            EXPECT_EQ(GetRaw(requantized), GetRaw(quantized));
        }
    }

    TEST(Quantization, NonFiniteAndOutOfRangeInputsSaturate)
    {
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(std::numeric_limits<double>::quiet_NaN())), 0);
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(std::numeric_limits<double>::infinity())),
                  std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(-std::numeric_limits<double>::infinity())),
                  std::numeric_limits<std::int32_t>::lowest());
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(1.0e30)), std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(GetRaw(Fixed::QuantizeSpeed(-1.0e30)), std::numeric_limits<std::int32_t>::lowest());
        EXPECT_EQ(GetRaw(Fixed::QuantizePosition(1.0e300)), std::numeric_limits<std::int64_t>::max());
    }

    TEST(Quantization, ResidualStaysWithinHalfQuantum)
    {
        const double values[]{0.0, 0.5, -0.5, 1.0e-5, -1.0e-5, 123.456, -123.456};
        for (const double value : values)
        {
            const double residual{Fixed::GetSpeedResidual(value, Fixed::QuantizeSpeed(value))};
            EXPECT_LE(std::fabs(residual), Fixed::QuantizationErrorBound(Fixed::SpeedQuantum));
        }
    }

    TEST(Quantization, RelockDownNeverRoundsUp)
    {
        const double values[]{0.0, 1.4 * Fixed::SpeedQuantum, -1.4 * Fixed::SpeedQuantum, 7.9, -7.9, 1.0e-9, -1.0e-9};
        for (const double value : values)
        {
            const double locked{Fixed::DequantizeSpeed(Fixed::RelockDownSpeed(value))};
            EXPECT_LE(locked, value);
            EXPECT_LT(value - locked, Fixed::SpeedQuantum);
        }
    }

    TEST(Quantization, DirectionAxisCoversUnitRange)
    {
        EXPECT_EQ(GetRaw(Fixed::QuantizeDirectionAxis(1.0)), 32767);
        EXPECT_EQ(GetRaw(Fixed::QuantizeDirectionAxis(-1.0)), -32768);
        EXPECT_DOUBLE_EQ(Fixed::DequantizeDirectionAxis(Fixed::QuantizeDirectionAxis(-1.0)), -1.0);
    }

    TEST(Quanta, NormativeWorstCaseBiasMatchesSpec)
    {
        constexpr std::uint32_t ticks{600};
        EXPECT_NEAR(Fixed::WorstCaseFullBias(1.0 / 1024.0, ticks), 0.586, 5.0e-4);
        EXPECT_NEAR(Fixed::WorstCaseFullBias(1.0 / 4096.0, ticks), 0.146, 5.0e-4);
        EXPECT_NEAR(Fixed::WorstCaseFullBias(Fixed::SpeedQuantum, ticks), 0.0092, 5.0e-5);
    }

    // 无偏随机游走：教科书公式为 q·sqrt(N/12)。规范 §7.2 第三列与同一量子成
    // 3.874 倍的正比关系（对应 q·sqrt(N/40)），与本函数相差 0.548 倍；
    // 该差异在 docs/NumericAndConsistency.md 中显式记录。
    TEST(Quanta, RandomWalkSigmaUsesUnbiasedFormula)
    {
        constexpr std::uint32_t ticks{600};
        EXPECT_NEAR(Fixed::RandomWalkSigma(Fixed::SpeedQuantum, ticks), 1.0789e-4, 1.0e-8);
        EXPECT_NEAR(Fixed::RandomWalkSigma(Fixed::SpeedQuantum, ticks) / Fixed::SpeedQuantum, 7.0711, 1.0e-3);
    }

    TEST(Quanta, DeadZoneSpeedFollowsPhysicsRate)
    {
        EXPECT_NEAR(Fixed::DeadZoneSpeed(Fixed::PositionQuantum, 60U), 0.0146484375, 1.0e-12);
        EXPECT_NEAR(Fixed::DeadZoneSpeed(Fixed::PositionQuantum, 20U), 0.0048828125, 1.0e-12);
    }

    TEST(Quanta, ErrorBoundsFollowQuantum)
    {
        EXPECT_DOUBLE_EQ(Fixed::QuantizationErrorBound(Fixed::SpeedQuantum), Fixed::SpeedQuantum / 2.0);
        EXPECT_NEAR(Fixed::QuantizationErrorRms(Fixed::SpeedQuantum) / Fixed::SpeedQuantum, 0.288675, 1.0e-6);
        EXPECT_NEAR(Fixed::SquareRoot(2.0), 1.4142135623730951, 1.0e-12);
    }
}  // namespace Cbl::Kernel::Tests
