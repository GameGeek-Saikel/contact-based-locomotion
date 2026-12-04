// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Directive.h
 * @brief The committed drive directive: active animations, Q16 weights, contact indices, and release ticks.
 *
 * The animation proposes a directive; the coupling validates and commits it; the kernel consumes only a
 * committed directive. A draft never reaches the kernel.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Directive flag bits. */
    enum class DirectiveFlag : std::uint16_t
    {
        None = 0U,

        /** The directive is executable. */
        Valid = 1U << 0U,

        /** The first tick or a fallback: no active animation. */
        Bootstrap = 1U << 1U,

        /** The tick carries a lease extension, not a new proposal. */
        Lease = 1U << 2U,

        /** The commit refreshed the previous directive and released no anchor. */
        Refresh = 1U << 3U,

        /** The proposal was rejected; the committed directive is unchanged. */
        Rejected = 1U << 4U,
    };

    [[nodiscard]] constexpr bool HasDirectiveFlag(std::uint16_t InFlags, DirectiveFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /** One committed directive. */
    struct Directive
    {
        /** Tick the directive applies to. */
        std::uint64_t Tick{0U};

        /** Committed plan id; zero on a bootstrap directive. */
        std::uint32_t PlanId{0U};

        /** Plan validity, inclusive. */
        std::uint32_t PlanValidFrom{0U};

        /** Plan validity, exclusive. */
        std::uint32_t PlanValidTo{0U};

        /** Lease length in ticks; zero when not leased. */
        std::uint16_t LeaseTicks{0U};

        /** Active animation count, 0..MaxActiveAnims. */
        std::uint8_t ActiveCount{0U};

        /** Active limb count, 0..MaxLimbs. */
        std::uint8_t LimbCount{0U};

        /** Bit per limb: ContactIndex is valid. */
        std::uint8_t ContactValidMask{0U};

        /** Bit per limb: ReleaseTick is valid. */
        std::uint8_t ReleaseValidMask{0U};

        /** @ref DirectiveFlag bit mask. */
        std::uint16_t Flags{0U};

        /** Explicit padding. */
        std::uint16_t Reserved0{0U};

        /** Active animation ids, nonzero and unique. */
        std::uint32_t ActiveAnimId[MaxActiveAnims]{};

        /** Active animation weights, Q16; the sum is at most 65536. */
        std::uint16_t ActiveWeightQ16[MaxActiveAnims]{};

        /** Explicit padding. */
        std::uint16_t Reserved1{0U};

        /** Active contact index per limb. */
        std::uint8_t ContactIndex[MaxLimbs]{};

        /** Explicit padding. */
        std::uint8_t Reserved2{0U};

        /** Exclusive release tick per limb. */
        std::uint32_t ReleaseTick[MaxLimbs]{};

        /** Explicit padding. */
        std::uint32_t Reserved3{0U};
    };

    static_assert(Math::IsPodContract<Directive>(), "the directive must be trivially copyable");

    /** Directive validation bits. */
    enum class DirectiveError : std::uint32_t
    {
        None = 0U,
        Counts = 1U << 0U,
        AnimationId = 1U << 1U,
        Weight = 1U << 2U,
        ContactIndex = 1U << 3U,
        ReleaseTick = 1U << 4U,
        PlanWindow = 1U << 5U,
        Flags = 1U << 6U,
    };

    /** @return The first validation error, or None. */
    [[nodiscard]] DirectiveError ValidateDirective(const Directive& InDirective) noexcept;

    /** @return True when the directive is valid and covers the tick. */
    [[nodiscard]] bool IsDirectiveExecutable(const Directive& InDirective, std::uint32_t InTick) noexcept;
}  // namespace Cbl::Kernel::Drive
