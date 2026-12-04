// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ResolvedRow.h
 * @brief The per-limb blend of the active drive rows for one contact index.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Resolved-row flag bits. */
    enum class ResolvedFlag : std::uint16_t
    {
        None = 0U,

        /** At least one active animation has no row for this limb and contact index. */
        MissingRow = 1U << 0U,

        /** The weight sum is below Q16 one; the missing weight contributes zero. */
        PartialWeight = 1U << 1U,

        /** The active contact index changed for this limb. */
        ContactIndexChanged = 1U << 2U,
    };

    /** One resolved row; a POD block the plant captures. */
    struct ResolvedRow
    {
        /** One when at least one row contributes with a nonzero weight. */
        std::uint8_t Valid{0U};

        /** Limb channel. */
        std::uint8_t LimbChannel{0U};

        /** Active contact index. */
        std::uint8_t ContactIndex{0U};

        /** Number of contributing rows. */
        std::uint8_t RowCount{0U};

        /** Sum of the contributing weights, Q16. */
        std::uint16_t WeightSumQ16{0U};

        /** Contributing bank row indices. */
        std::uint16_t RowIndex[MaxActiveAnims]{};

        /** Contributing row weights, Q16. */
        std::uint16_t RowWeightQ16[MaxActiveAnims]{};

        /** Blended net impulse, 1/65536 kg m/s per axis. */
        std::int32_t NetImpulseX{0};
        std::int32_t NetImpulseY{0};
        std::int32_t NetImpulseZ{0};

        /** Blended gross forward lobe, 1/65536 kg m/s per axis; net / G(1). */
        std::int32_t GrossImpulseX{0};
        std::int32_t GrossImpulseY{0};
        std::int32_t GrossImpulseZ{0};

        /** Blended onset, physics ticks. */
        std::uint16_t OnsetTicks{0U};

        /** Blended stance window, physics ticks. */
        std::uint16_t WindowTicks{0U};

        /** Blended cumulative curve, Q16 signed. */
        std::int32_t CurveSamples[CurveSampleCount]{};

        /** Maximum row friction demand, Q16.16. */
        std::uint32_t FrictionQ16{0U};

        /** @ref ResolvedFlag bit mask. */
        std::uint16_t Flags{0U};
    };

    static_assert(Math::IsPodContract<ResolvedRow>(), "the resolved row must be trivially copyable");

    /**
     * @brief Resolve the directive and the bank into one row per limb.
     *
     * A missing row contributes zero and the remaining weights are not renormalized. A limb with no
     * contributing weight is invalid and drives nothing.
     */
    void ResolveRows(const Bank& InBank, const Directive& InDirective, ResolvedRow (&OutRows)[MaxLimbs]) noexcept;
}  // namespace Cbl::Kernel::Drive
