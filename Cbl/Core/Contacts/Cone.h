// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Cone.h
 * @brief One friction cone per plant resultant: absorption is served first, then the drive is scaled.
 *
 * Drive and absorption act on the same plant, so they consume one cone. The cap is
 * mu_s * sum_k N_k * dt while sticking and mu_k * sum_k N_k * dt while sliding. Absorption is clipped
 * to the cap and to the stopping impulse m*|v|, then the drive is scaled by the largest lambda in
 * [0, 1] with |J_abs + lambda * J_drive| <= cap. The cone is applied to the resultant, never to the
 * two terms separately: a lower mu removes drive, not absorption, so speed falls.
 */

#pragma once

#include <cstdint>

#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    /** Load and friction state of one plant, read from the contact budget. */
    struct PlantLoad
    {
        /** Sum of the plant's loaded sole-point normal loads N_k, N. */
        double NormalSumNewtons{0.0};

        /** Static friction coefficient mu_s, dimensionless. */
        double MuStatic{1.0};

        /** Kinetic friction coefficient mu_k, dimensionless. */
        double MuKinetic{1.0};

        /** One when at least one sole point of the plant is loaded. */
        std::uint8_t Loaded{0U};

        /** One when the plant is sliding; selects the kinetic cap. */
        std::uint8_t Sliding{0U};

        /** Explicit padding. */
        std::uint16_t Reserved0{0U};

        std::uint32_t Reserved1{0U};
    };

    static_assert(Math::HasSizeAndAlign<PlantLoad, 32U, 8U>(), "the plant load view is 32 bytes");
    static_assert(Math::IsPodContract<PlantLoad>(), "the plant load view must be trivially copyable");

    /** Diagnostic bits of @ref DriveConeResult::Flags. */
    enum class ConeFlag : std::uint32_t
    {
        None = 0U,

        /** The cone removed part of the drive (lambda < 1). */
        FrictionClip = 1U << 0U,

        /** Absorption was clipped by the cap or by the stopping impulse. */
        AbsorbClipped = 1U << 1U,

        /** The plant uses the kinetic cap this tick. */
        Sliding = 1U << 2U,

        /** The plant has no loaded point; no drive and no absorption. */
        NoLoad = 1U << 3U,

        /** A non-finite input or a negative step failed closed. */
        InvalidInput = 1U << 4U,
    };

    [[nodiscard]] constexpr bool HasConeFlag(std::uint32_t InFlags, ConeFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** Cone input for one plant; impulses are kg m/s. */
    struct DriveConeInput
    {
        double DriveX{0.0};

        double DriveY{0.0};

        double AbsorptionX{0.0};

        double AbsorptionY{0.0};

        PlantLoad Load{};

        /** Physics step, s. */
        double DeltaSeconds{0.0};

        /** Body mass, kg. */
        double MassKilograms{0.0};

        /** Achieved horizontal speed, m/s; the stopping impulse is m times it. */
        double SpeedMps{0.0};
    };

    static_assert(Math::HasSizeAndAlign<DriveConeInput, 88U, 8U>(), "the cone input is 88 bytes");
    static_assert(Math::IsPodContract<DriveConeInput>(), "the cone input must be trivially copyable");

    /** Cone output for one plant; impulses are kg m/s. */
    struct DriveConeResult
    {
        double DriveX{0.0};

        double DriveY{0.0};

        double AbsorptionX{0.0};

        double AbsorptionY{0.0};

        /** Drive scale admitted by the cone, [0, 1]. */
        double Lambda{1.0};

        /** Drive impulse removed by the cone, magnitude in kg m/s. */
        double ClippedDrive{0.0};

        /** Absorption impulse removed by the cap, magnitude in kg m/s. */
        double ClippedAbsorption{0.0};

        /** @ref ConeFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<DriveConeResult, 64U, 8U>(), "the cone result is 64 bytes");
    static_assert(Math::IsPodContract<DriveConeResult>(), "the cone result must be trivially copyable");

    /**
     * @brief Apply one resultant cone to the drive and the absorption of one plant.
     *
     * @return The admitted drive and absorption, lambda, the clipped magnitudes, and diagnostics.
     */
    [[nodiscard]] DriveConeResult SolveDriveCone(const DriveConeInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Contacts