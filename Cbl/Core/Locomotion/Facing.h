// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Facing.h
 * @brief Accounted facing channel: a yaw rate that follows the achieved speed and never writes velocity.
 *
 * The rate limit is omega = min(a_lat / max(|v|, v_eps), omega_pivot). The turn request maps
 * proportionally to +-omega_pivot and is clipped by that limit; the channel writes the facing angle
 * and the angular ledger, never the velocity. A request above what friction supports is obeyed and
 * reported as TurnSlip; a yaw impulse above YawCap is clipped and reported.
 */

#pragma once

#include <cstdint>

#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    /** One angular momentum quantum: 1/65536 kg m^2/s. */
    inline constexpr double AngularImpulseQuantum{1.0 / 65536.0};

    /** Squared radius of gyration, m^2; the yaw inertia is this times the mass. */
    inline constexpr double YawInertiaRadiusSquared{0.15};

    /** Diagnostic bits of @ref FacingResult::Flags. */
    enum class FacingFlag : std::uint32_t
    {
        None = 0U,

        /** The angular impulse was clipped by YawCap. */
        YawCapClipped = 1U << 0U,

        /** The requested turn exceeds what mu * g supports. */
        TurnSlip = 1U << 1U,

        /** A non-finite input failed closed with no facing change. */
        InvalidInput = 1U << 2U,
    };

    [[nodiscard]] constexpr bool HasFacingFlag(std::uint32_t InFlags, FacingFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** The angular ledger of the accountable facing channel. */
    struct FacingLedger
    {
        /** Signed turn-channel angular impulse, quanta. */
        std::int64_t YawImpulseIn{0};

        /** Signed accounted reaction that closes the identity against YawMomentum. */
        std::int64_t ReactionImpulse{0};

        /** Contact torque is not modeled; fixed zero. */
        std::int64_t ContactTorqueImpulse{0};

        /** Angular momentum of the accounted turn, quanta. */
        std::int64_t YawMomentum{0};

        /** Per-tick angular impulse cap, quanta. */
        std::int64_t YawCap{0};

        /** @ref FacingFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<FacingLedger, 48U, 8U>(), "the facing ledger is 48 bytes");
    static_assert(Math::IsPodContract<FacingLedger>(), "the facing ledger must be trivially copyable");

    /** Persistent facing state. */
    struct FacingState
    {
        /** Body yaw angle, rad. */
        double YawRadians{0.0};

        /** Applied yaw rate, rad/s. */
        double YawRate{0.0};

        FacingLedger Ledger{};
    };

    static_assert(Math::HasSizeAndAlign<FacingState, 64U, 8U>(), "the facing state is 64 bytes");
    static_assert(Math::IsPodContract<FacingState>(), "the facing state must be trivially copyable");

    /** Turn limits supplied by the designer profile. */
    struct FacingProfile
    {
        /** Lateral acceleration limit, m/s^2. */
        double TurnLatAccelMps2{4.0};

        /** Turn-in-place yaw rate cap, rad/s. */
        double PivotYawRateRadPerSec{3.14159265358979323846};

        /** Speed floor that keeps the a_lat / v term finite, m/s. */
        double SpeedEpsilon{0.05};

        /** Per-tick angular impulse cap, kg m^2/s; a non-positive value derives it from the profile. */
        double YawCapMomentum{0.0};
    };

    static_assert(Math::HasSizeAndAlign<FacingProfile, 32U, 8U>(), "the facing profile is 32 bytes");
    static_assert(Math::IsPodContract<FacingProfile>(), "the facing profile must be trivially copyable");

    /** One facing tick. */
    struct FacingInput
    {
        FacingState State{};

        /** Turn request, [-1, 1]; the sign is the turn direction. */
        double TurnRequest{0.0};

        /** Achieved horizontal speed of this tick, m/s. */
        double SpeedMps{0.0};

        /** Body mass, kg. */
        double MassKilograms{0.0};

        /** Physics step, s. */
        double DeltaSeconds{0.0};

        /** Contact friction coefficient, dimensionless; the TurnSlip diagnostic uses it. */
        double Mu{1.0};

        /** Gravity magnitude, m/s^2. */
        double Gravity{9.81};

        /** External yaw impulse of this tick, kg m^2/s; clipped by YawCap. */
        double ExternalYawImpulse{0.0};

        FacingProfile Profile{};
    };

    static_assert(Math::HasSizeAndAlign<FacingInput, 152U, 8U>(), "the facing input is 152 bytes");
    static_assert(Math::IsPodContract<FacingInput>(), "the facing input must be trivially copyable");

    /** One facing tick result. */
    struct FacingResult
    {
        FacingState State{};

        /** Yaw change this tick, rad. */
        double AppliedYaw{0.0};

        /** Requested yaw rate before the speed limit, rad/s. */
        double RequestedYawRate{0.0};

        /** Yaw rate the achieved speed allows, rad/s. */
        double AvailableYawRate{0.0};

        /** @ref FacingFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<FacingResult, 96U, 8U>(), "the facing result is 96 bytes");
    static_assert(Math::IsPodContract<FacingResult>(), "the facing result must be trivially copyable");

    /** @return min(a_lat / max(|v|, v_eps), omega_pivot), rad/s, non-negative. */
    [[nodiscard]] double ComputeTurnYawRateLimit(const FacingProfile& InProfile, double InSpeedMps) noexcept;

    /** @return The yaw inertia 0.15 * mass, kg m^2, non-negative. */
    [[nodiscard]] double ComputeYawInertia(double InMassKilograms) noexcept;

    /** @brief Advance the facing channel one tick; the velocity is not an output of this module. */
    [[nodiscard]] FacingResult AdvanceFacing(const FacingInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Locomotion