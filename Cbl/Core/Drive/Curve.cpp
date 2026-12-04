// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Curve.cpp
 * @brief Curve interpolation and the signed share.
 */

#include <Cbl/Core/Drive/Curve.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Kernel::Drive
{
    std::int32_t EvaluateCurve(const std::int32_t (&InSamples)[CurveSampleCount], std::uint32_t InSQ16) noexcept
    {
        const std::uint32_t s{std::min(InSQ16, CurveOneQ16)};
        const std::uint32_t scaled{s * MaxCurveIntervals};
        const std::uint32_t index{scaled >> 16U};
        if (index >= MaxCurveIntervals)
        {
            return InSamples[MaxCurveIntervals];
        }
        const std::int64_t fraction{static_cast<std::int64_t>(scaled & 0xFFFFU)};
        const std::int64_t delta{static_cast<std::int64_t>(InSamples[index + 1U]) - InSamples[index]};
        const std::int64_t interpolated{static_cast<std::int64_t>(InSamples[index]) + ((delta * fraction) >> 16U)};
        return static_cast<std::int32_t>(std::clamp<std::int64_t>(interpolated, -65536, 65536));
    }

    std::int32_t CurveDelta(const std::int32_t (&InSamples)[CurveSampleCount],
                            std::uint32_t InS0Q16,
                            std::uint32_t InS1Q16) noexcept
    {
        const std::int64_t g0{EvaluateCurve(InSamples, InS0Q16)};
        const std::int64_t g1{EvaluateCurve(InSamples, InS1Q16)};
        return static_cast<std::int32_t>(std::clamp<std::int64_t>(g1 - g0, -65536, 65536));
    }

    std::uint32_t CurveTimeQ16(std::uint32_t InTick,
                               std::uint32_t InEnableTick,
                               std::uint32_t InReleaseTick) noexcept
    {
        return CurveTimeSeededQ16(InTick, InEnableTick, InReleaseTick, 0U);
    }

    std::uint32_t CurveTimeSeededQ16(std::uint32_t InTick,
                                     std::uint32_t InEnableTick,
                                     std::uint32_t InReleaseTick,
                                     std::uint32_t InStartShareQ16) noexcept
    {
        const std::uint32_t base{std::min(InStartShareQ16, CurveOneQ16)};
        if (InTick <= InEnableTick)
        {
            return base;
        }
        const std::uint32_t window{InReleaseTick > InEnableTick ? InReleaseTick - InEnableTick : 1U};
        const std::uint32_t elapsed{InTick - InEnableTick};
        if (elapsed >= window)
        {
            return CurveOneQ16;
        }
        const std::uint64_t span{static_cast<std::uint64_t>(CurveOneQ16 - base)};
        const std::uint64_t scaled{(span * static_cast<std::uint64_t>(elapsed)) /
                                   static_cast<std::uint64_t>(window)};
        return static_cast<std::uint32_t>(static_cast<std::uint64_t>(base) + scaled);
    }

    std::int32_t RowNetShareQ16(const std::int32_t (&InSamples)[CurveSampleCount]) noexcept
    {
        return std::clamp(InSamples[MaxCurveIntervals], 0, 65536);
    }
}  // namespace Cbl::Kernel::Drive
