// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Support.h
 * @brief Strength-limited gravity support for a loaded gait.
 *
 * The support channel is the character's ground force against the tangential gravity. It is derived
 * from the support normal, the action's loaded-stance duty, and the bank's global strength. It is
 * not a row, not a slope parameter, and not a target speed: the force is ramped and shared with the
 * drive through the same friction cone. When the strength or friction cannot pay the demand, the
 * body decelerates and falls by the ordinary integration.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Support diagnostic bits. */
    enum class SupportFlag : std::uint32_t
    {
        None = 0U,

        /** At least one plant is loaded and the support force is non-zero. */
        Active = 1U << 0U,

        /** The strength or row headroom clipped the requested force. */
        Limited = 1U << 1U,

        /** No loaded plant; the support target is zero. */
        NoSupport = 1U << 2U,

        /** The slope is level; the support target is zero. */
        Flat = 1U << 3U,

        /** A non-finite or out-of-range input failed closed. */
        InvalidInput = 1U << 4U,
    };

    [[nodiscard]] constexpr std::uint32_t ToMask(SupportFlag InFlag) noexcept
    {
        return static_cast<std::uint32_t>(InFlag);
    }

    [[nodiscard]] constexpr bool HasSupportFlag(std::uint32_t InMask, SupportFlag InFlag) noexcept
    {
        return (InMask & ToMask(InFlag)) != 0U;
    }

    /** One support-channel input. */
    struct SupportInput
    {
        /** Body mass, kg. */
        double MassKilograms{0.0};

        /** Medium gravity, m/s^2. */
        double GravityMps2{0.0};

        /** Support normal in the kernel frame; need not be normalized. */
        double NormalX{0.0};
        double NormalY{0.0};
        double NormalZ{1.0};

        /** Loaded-stance fraction of the action's cycle, [0, 1]; zero disables the channel. */
        double SupportDuty{0.0};

        /** Strength ceiling in body-weight multiples; zero disables the channel. */
        double MaxForceBodyWeights{0.0};

        /** Global fallback loading time, s; zero applies the target in one tick. */
        double ForceRiseSeconds{0.0};

        /** Per-limb first-order loading time, s; zero uses the global fallback. */
        double LimbForceRiseSeconds[MaxLimbs]{};

        /** Peak mechanical power per limb, W; zero disables that limb's cap. */
        double MaxLimbPowerWatts[MaxLimbs]{};

        /** Maximum support force per limb, N; zero falls back to the global headroom. */
        double MaxLimbForceNewtons[MaxLimbs]{};

        /** Body horizontal speed used for the support power cap, m/s. */
        double BodySpeedMps{0.0};

        /** Physics step, s. */
        double DeltaSeconds{0.0};

        /** Support force carried from the previous tick, N. */
        double PreviousForceNewtons{0.0};

        /** Authored row force this tick per limb, N; used for the strength headroom. */
        double RowForceNewtons[MaxLimbs]{};

        /** Per-limb loads; loaded plants share the support force by normal load. */
        Contacts::PlantLoad Loads[MaxLimbs]{};
    };

    static_assert(Math::IsPodContract<SupportInput>(), "the support input must be trivially copyable");

    /** One support-channel result. */
    struct SupportResult
    {
        /** Ramped support force after the strength and row headroom caps, N. */
        double ForceNewtons{0.0};

        /** Requested support force before the caps, N. */
        double TargetNewtons{0.0};

        /** Up-slope horizontal unit direction; zero when the slope is level. */
        double DirectionX{0.0};
        double DirectionY{0.0};

        /** World-frame support impulse per limb, kg m/s. */
        double ImpulseX[MaxLimbs]{};
        double ImpulseY[MaxLimbs]{};

        /** @ref SupportFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::IsPodContract<SupportResult>(), "the support result must be trivially copyable");

    /**
     * @brief Compute one tick of the strength-limited gravity support.
     *
     * The target is `m g sin(theta) / duty` when a plant is loaded, capped by
     * `max_force_bw m g` and by the headroom left after the authored row force. The force is
     * first-order ramped and distributed over the loaded plants by their normal load. During
     * unloaded flight the same ramp preloads the memory force; it is not applied until a plant is
     * loaded, so a short stance can begin near the authored rise target. The result is added to the
     * drive before the friction cone, so the cone remains the final authority.
     */
    [[nodiscard]] SupportResult ComputeSupport(const SupportInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Drive
