// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Quantization.cpp
 * @brief 量化的非内联实现。
 */

#include <cbl/Math/Quantization.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    // 把已经过 round/floor 的双精度结果安全地落到 int64。
    //
    // 直接对越界或非有限的 double 做 llround 是未定义行为，因此先在双精度域里
    // 比较边界，只有严格落在开区间内才做转换；边界与特殊值各自显式返回。
    [[nodiscard]] std::int64_t ClampRoundedToRaw(double InRounded,
                                                 double InValue,
                                                 std::int64_t InMinRaw,
                                                 std::int64_t InMaxRaw) noexcept
    {
        if (!std::isfinite(InRounded))
        {
            if (InValue > 0.0)
            {
                return InMaxRaw;
            }
            if (InValue < 0.0)
            {
                return InMinRaw;
            }
            return 0;
        }

        const double min_raw{static_cast<double>(InMinRaw)};
        const double max_raw{static_cast<double>(InMaxRaw)};
        if (InRounded >= max_raw)
        {
            return InMaxRaw;
        }
        if (InRounded <= min_raw)
        {
            return InMinRaw;
        }
        return static_cast<std::int64_t>(InRounded);
    }

    /** @return 同 QuantizeToRawBits，但向下取整（趋向负无穷）；只在本文件内使用。 */
    [[nodiscard]] std::int64_t RelockDownRawBits(double InValue,
                                                 double InScale,
                                                 std::int64_t InMinRaw,
                                                 std::int64_t InMaxRaw) noexcept
    {
        const double floored{std::floor(InValue * InScale)};
        return ClampRoundedToRaw(floored, InValue, InMinRaw, InMaxRaw);
    }
}  // namespace

namespace Cbl::Kernel::Math
{
    std::int64_t QuantizeToRawBits(double InValue,
                                   double InScale,
                                   std::int64_t InMinRaw,
                                   std::int64_t InMaxRaw) noexcept
    {
        const double rounded{std::round(InValue * InScale)};
        return ClampRoundedToRaw(rounded, InValue, InMinRaw, InMaxRaw);
    }

    Math::SpeedScalar RelockDownSpeed(double InMetersPerSecond) noexcept
    {
        const std::int64_t raw{RelockDownRawBits(InMetersPerSecond,
                                                 SpeedScale,
                                                 std::numeric_limits<std::int32_t>::lowest(),
                                                 std::numeric_limits<std::int32_t>::max())};
        return cnl::from_rep<Math::SpeedScalar, std::int32_t>{}(static_cast<std::int32_t>(raw));
    }

    Math::YawRateScalar RelockDownYawRate(double InRadiansPerSecond) noexcept
    {
        const std::int64_t raw{RelockDownRawBits(InRadiansPerSecond,
                                                 YawRateScale,
                                                 std::numeric_limits<std::int32_t>::lowest(),
                                                 std::numeric_limits<std::int32_t>::max())};
        return cnl::from_rep<Math::YawRateScalar, std::int32_t>{}(static_cast<std::int32_t>(raw));
    }
}  // namespace Cbl::Kernel::Math
