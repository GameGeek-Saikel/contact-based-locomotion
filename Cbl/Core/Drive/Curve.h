// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Curve.h
 * @brief Integer evaluation of the baked cumulative curve and its per-tick delta.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Drive/Bank.h>

namespace Cbl::Kernel::Drive
{
    /** Q16 one. */
    inline constexpr std::uint32_t CurveOneQ16{65536U};

    /** @return The cumulative value at Q16 normalized time @p InSQ16. */
    [[nodiscard]] std::int32_t EvaluateCurve(const std::int32_t (&InSamples)[CurveSampleCount],
                                             std::uint32_t InSQ16) noexcept;

    /**
     * @brief The signed gross curve increment over [s0, s1).
     *
     * @return Q16 increment in [-65536, 65536]; negative on a reverse lobe or a trailing brake.
     */
    [[nodiscard]] std::int32_t CurveDelta(const std::int32_t (&InSamples)[CurveSampleCount],
                                          std::uint32_t InS0Q16,
                                          std::uint32_t InS1Q16) noexcept;

    /** @return The normalized time Q16 for a tick inside [enable, release). */
    [[nodiscard]] std::uint32_t CurveTimeQ16(std::uint32_t InTick,
                                             std::uint32_t InEnableTick,
                                             std::uint32_t InReleaseTick) noexcept;

    /**
     * @brief The normalized time Q16 with a host-supplied start share.
     *
     * A plant that was already loaded before the visible cycle starts at @p InStartShareQ16 and
     * spreads the remaining curve to Q16 one over [enable, release). A zero share is the normal
     * window.
     */
    [[nodiscard]] std::uint32_t CurveTimeSeededQ16(std::uint32_t InTick,
                                                   std::uint32_t InEnableTick,
                                                   std::uint32_t InReleaseTick,
                                                   std::uint32_t InStartShareQ16) noexcept;

    /** @return The row net share, Q16: sample[MaxCurveIntervals], or zero for an invalid curve. */
    [[nodiscard]] std::int32_t RowNetShareQ16(const std::int32_t (&InSamples)[CurveSampleCount]) noexcept;
}  // namespace Cbl::Kernel::Drive
