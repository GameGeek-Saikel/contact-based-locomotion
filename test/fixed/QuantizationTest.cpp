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

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Scalars.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    /** @return 定标值的原始承载值。 */
    template<class TScalar> [[nodiscard]] std::int64_t GetRaw(TScalar InValue) noexcept
    {
        return static_cast<std::int64_t>(cnl::to_rep<TScalar>{}(InValue));
    }

    TEST(Quantization, RoundsToNearestWithHalfAwayFromZero)
    {
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(0.5 * Math::SpeedQuantum)), 1);
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(0.49 * Math::SpeedQuantum)), 0);
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(-0.5 * Math::SpeedQuantum)), -1);
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(-0.49 * Math::SpeedQuantum)), 0);
    }

    TEST(Quantization, DequantizeIsBitExact)
    {
        const std::int32_t raws[]{0, 1, -1, 4096, -123456789, 2147483647};
        for (const std::int32_t raw : raws)
        {
            const Math::SpeedScalar value{cnl::from_rep<Math::SpeedScalar, std::int32_t>{}(raw)};
            EXPECT_EQ(Math::DequantizeSpeed(value), static_cast<double>(raw) * Math::SpeedQuantum);
        }
    }

    TEST(Quantization, RoundTripIsIdempotent)
    {
        const double values[]{0.0, 1.5, -1.5, 1.0e-3, -1.0e-3, 7.25, -7.25, 1.0e6};
        for (const double value : values)
        {
            const Math::SpeedScalar quantized{Math::QuantizeSpeed(value)};
            const Math::SpeedScalar requantized{Math::QuantizeSpeed(Math::DequantizeSpeed(quantized))};
            EXPECT_EQ(GetRaw(requantized), GetRaw(quantized));
        }
    }

    TEST(Quantization, NonFiniteAndOutOfRangeInputsSaturate)
    {
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(std::numeric_limits<double>::quiet_NaN())), 0);
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(std::numeric_limits<double>::infinity())),
                  std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(-std::numeric_limits<double>::infinity())),
                  std::numeric_limits<std::int32_t>::lowest());
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(1.0e30)), std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(GetRaw(Math::QuantizeSpeed(-1.0e30)), std::numeric_limits<std::int32_t>::lowest());
        EXPECT_EQ(GetRaw(Math::QuantizePosition(1.0e300)), std::numeric_limits<std::int64_t>::max());
    }

    TEST(Quantization, ResidualStaysWithinHalfQuantum)
    {
        const double values[]{0.0, 0.5, -0.5, 1.0e-5, -1.0e-5, 123.456, -123.456};
        for (const double value : values)
        {
            const double residual{Math::GetSpeedResidual(value, Math::QuantizeSpeed(value))};
            EXPECT_LE(std::fabs(residual), Math::QuantizationErrorBound(Math::SpeedQuantum));
        }
    }

    TEST(Quantization, RelockDownNeverRoundsUp)
    {
        const double values[]{0.0, 1.4 * Math::SpeedQuantum, -1.4 * Math::SpeedQuantum, 7.9, -7.9, 1.0e-9, -1.0e-9};
        for (const double value : values)
        {
            const double locked{Math::DequantizeSpeed(Math::RelockDownSpeed(value))};
            EXPECT_LE(locked, value);
            EXPECT_LT(value - locked, Math::SpeedQuantum);
        }
    }

    TEST(Quantization, DirectionAxisCoversUnitRange)
    {
        EXPECT_EQ(GetRaw(Math::QuantizeDirectionAxis(1.0)), 32767);
        EXPECT_EQ(GetRaw(Math::QuantizeDirectionAxis(-1.0)), -32768);
        EXPECT_DOUBLE_EQ(Math::DequantizeDirectionAxis(Math::QuantizeDirectionAxis(-1.0)), -1.0);
    }

    TEST(Quanta, NormativeWorstCaseBiasMatchesSpec)
    {
        constexpr std::uint32_t ticks{600};
        EXPECT_NEAR(Math::WorstCaseFullBias(1.0 / 1024.0, ticks), 0.586, 5.0e-4);
        EXPECT_NEAR(Math::WorstCaseFullBias(1.0 / 4096.0, ticks), 0.146, 5.0e-4);
        EXPECT_NEAR(Math::WorstCaseFullBias(Math::SpeedQuantum, ticks), 0.0092, 5.0e-5);
    }

    // 无偏随机游走：教科书公式为 q·sqrt(N/12)。规范 §7.2 第三列与同一量子成
    // 3.874 倍的正比关系（对应 q·sqrt(N/40)），与本函数相差 0.548 倍；
    // 该差异在 docs/NumericAndConsistency.md 中显式记录。
    TEST(Quanta, RandomWalkSigmaUsesUnbiasedFormula)
    {
        constexpr std::uint32_t ticks{600};
        EXPECT_NEAR(Math::RandomWalkSigma(Math::SpeedQuantum, ticks), 1.0789e-4, 1.0e-8);
        EXPECT_NEAR(Math::RandomWalkSigma(Math::SpeedQuantum, ticks) / Math::SpeedQuantum, 7.0711, 1.0e-3);
    }

    TEST(Quanta, DeadZoneSpeedFollowsPhysicsRate)
    {
        EXPECT_NEAR(Math::DeadZoneSpeed(Math::PositionQuantum, 60U), 0.0146484375, 1.0e-12);
        EXPECT_NEAR(Math::DeadZoneSpeed(Math::PositionQuantum, 20U), 0.0048828125, 1.0e-12);
    }

    TEST(Quanta, ErrorBoundsFollowQuantum)
    {
        EXPECT_DOUBLE_EQ(Math::QuantizationErrorBound(Math::SpeedQuantum), Math::SpeedQuantum / 2.0);
        EXPECT_NEAR(Math::QuantizationErrorRms(Math::SpeedQuantum) / Math::SpeedQuantum, 0.288675, 1.0e-6);
        EXPECT_NEAR(Math::SquareRoot(2.0), 1.4142135623730951, 1.0e-12);
    }
}  // namespace Cbl::Tests
