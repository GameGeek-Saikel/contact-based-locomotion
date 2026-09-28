// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FixedMathTest.cpp
 * @brief 定点算术基本操作的验收测试：舍入方向、饱和、移位与整数平方根。
 */

#include <Cbl/Math/FixedMath.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Math::FromScaledDouble;
    using Math::IntegerSqrt;
    using Math::Magnitude;
    using Math::MulDivRound;
    using Math::MulShiftRound;
    using Math::ShiftRightFloor;
    using Math::ShiftRightRound;

    TEST(FixedMath, MultiplicationRoundsToNearestAwayFromZero)
    {
        EXPECT_EQ(MulDivRound(1, 1, 3), 0);
        EXPECT_EQ(MulDivRound(2, 1, 3), 1);
        EXPECT_EQ(MulDivRound(1, 1, 2), 1);
        EXPECT_EQ(MulDivRound(-1, 1, 2), -1);
        EXPECT_EQ(MulDivRound(-1, 1, 3), 0);
        EXPECT_EQ(MulDivRound(3, 2, 3), 2);
        EXPECT_EQ(MulDivRound(0, 12345, 7), 0);
        EXPECT_EQ(MulDivRound(42, 0, 7), 0);
    }

    TEST(FixedMath, MultiplicationSaturatesInsteadOfWrapping)
    {
        constexpr std::int64_t maximum{std::numeric_limits<std::int64_t>::max()};
        constexpr std::int64_t minimum{std::numeric_limits<std::int64_t>::lowest()};
        EXPECT_EQ(MulDivRound(maximum, 2, 1), maximum);
        EXPECT_EQ(MulDivRound(minimum, 2, 1), minimum);
        EXPECT_EQ(MulDivRound(maximum, -2, 1), minimum);
        EXPECT_EQ(MulDivRound(10, 1, 0), 0);
        EXPECT_EQ(MulDivRound(10, 1, -5), 0);
    }

    TEST(FixedMath, ShiftsRoundOrFloorAsDesigned)
    {
        EXPECT_EQ(ShiftRightRound(3, 2), 1);
        EXPECT_EQ(ShiftRightFloor(3, 2), 0);
        EXPECT_EQ(ShiftRightRound(-1, 2), 0);
        EXPECT_EQ(ShiftRightFloor(-1, 2), -1);
        EXPECT_EQ(ShiftRightRound(1, 0), 1);
        EXPECT_EQ(ShiftRightFloor(-7, 1), -4);
        EXPECT_EQ(MulShiftRound(1000, 32768, 15), 1000);
        EXPECT_EQ(MulShiftRound(-3, 1, 1), -2);
    }

    TEST(FixedMath, MagnitudeHandlesMinimumValue)
    {
        EXPECT_EQ(Magnitude(0), 0U);
        EXPECT_EQ(Magnitude(-1), 1U);
        EXPECT_EQ(Magnitude(std::numeric_limits<std::int64_t>::lowest()), 9223372036854775808ULL);
    }

    TEST(FixedMath, IntegerSquareRootIsExactOnPerfectSquares)
    {
        EXPECT_EQ(IntegerSqrt(0U), 0U);
        EXPECT_EQ(IntegerSqrt(1U), 1U);
        EXPECT_EQ(IntegerSqrt(15U), 3U);
        EXPECT_EQ(IntegerSqrt(16U), 4U);
        EXPECT_EQ(IntegerSqrt(1ULL << 40U), 1ULL << 20U);
        const std::uint64_t value{123456789U};
        const std::uint64_t root{IntegerSqrt(value)};
        EXPECT_LE(root * root, value);
        EXPECT_GT((root + 1U) * (root + 1U), value);
    }

    TEST(FixedMath, BoundaryConversionSaturatesAndHandlesNonFinite)
    {
        EXPECT_EQ(FromScaledDouble(1.5, 16U), 98304);
        EXPECT_EQ(FromScaledDouble(-1.5, 16U), -98304);
        EXPECT_EQ(FromScaledDouble(0.0, 24U), 0);
        EXPECT_EQ(FromScaledDouble(std::numeric_limits<double>::quiet_NaN(), 16U), 0);
        EXPECT_EQ(FromScaledDouble(std::numeric_limits<double>::infinity(), 16U),
                  std::numeric_limits<std::int64_t>::max());
        EXPECT_EQ(FromScaledDouble(-std::numeric_limits<double>::infinity(), 16U),
                  std::numeric_limits<std::int64_t>::lowest());
        EXPECT_EQ(FromScaledDouble(1.0e300, 16U), std::numeric_limits<std::int64_t>::max());
    }
}  // namespace Cbl::Tests
