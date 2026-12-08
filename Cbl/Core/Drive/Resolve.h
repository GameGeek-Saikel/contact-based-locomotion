// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Resolve.h
 * @brief One tick of plant drive, transition brake, the cone, gravity, and the work rows.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Energy.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Drive flag bits. */
    enum class DriveFlag : std::uint32_t
    {
        None = 0U,
        FrictionClip = 1U << 0U,
        NoLoad = 1U << 2U,
        Sliding = 1U << 3U,
        GripDemand = 1U << 4U,
        InvalidInput = 1U << 5U,
        BrakeClipped = 1U << 6U,
        SupportAssist = 1U << 7U,
        SupportClipped = 1U << 8U,
    };

    /** Per-limb drive evidence. */
    struct LimbReport
    {
        /** Plant id; zero when no plant. */
        std::uint32_t PlantId{0U};

        /** Limb channel. */
        std::uint8_t LimbChannel{0U};

        /** Contact index. */
        std::uint8_t ContactIndex{0U};

        /** Explicit padding. */
        std::uint16_t Reserved0{0U};

        /** Limb clock. */
        std::uint16_t LimbClock{0U};

        /** Explicit padding. */
        std::uint16_t Reserved1{0U};

        /** Remaining net impulse magnitude, 1/65536 kg m/s. */
        std::int32_t Remaining{0};

        /** Delivered impulse magnitude, 1/65536 kg m/s. */
        std::int32_t Delivered{0};

        /** Normal load, 1/1024 N. */
        std::int32_t NormalLoadRaw{0};

        /** Tangential impulse the cone allows, 1/65536 kg m/s. */
        std::int32_t Traction{0};

        /** Support force handed to the cone this tick, N * 1024. */
        std::int32_t SupportForceRaw{0};

        /** Cone lambda, [0, 1]. */
        double Lambda{1.0};

        /** Transmission at close, Q16; zero while open. */
        std::uint16_t TransmissionQ16{0U};

        /** @ref DriveFlag bit mask. */
        std::uint32_t Flags{0U};
    };

    static_assert(Math::IsPodContract<LimbReport>(), "the limb report must be trivially copyable");

    /** One drive-resolution input. */
    struct ResolveInput
    {
        /** Plant tick result. */
        PlantTickResult Plants{};

        /** Per-limb loads and friction. */
        Contacts::PlantLoad Loads[MaxLimbs]{};

        /** Friction demand per limb, Q16.16. */
        std::uint32_t FrictionDemandQ16[MaxLimbs]{};

        /** Pre-step velocity, m/s. */
        double VelocityX{0.0};
        double VelocityY{0.0};

        /** Body facing unit vector in the horizontal plane. */
        double FacingDirX{1.0};
        double FacingDirY{0.0};

        /** Body mass, kg. */
        double MassKilograms{0.0};

        /** Physics step, s. */
        double DeltaSeconds{0.0};

        /** Slope gravity impulse, kg m/s. */
        double GravityX{0.0};
        double GravityY{0.0};

        /** Transition-brake impulse per limb, kg m/s. */
        double BrakeX[MaxLimbs]{};
        double BrakeY[MaxLimbs]{};

        /** Strength-limited support impulse per limb, kg m/s. */
        double SupportX[MaxLimbs]{};
        double SupportY[MaxLimbs]{};
    };

    static_assert(Math::IsPodContract<ResolveInput>(), "the resolve input must be trivially copyable");

    /** One drive-resolution result. */
    struct ResolveResult
    {
        /** Post-cone drive impulse, support force included, kg m/s. */
        double DriveX{0.0};
        double DriveY{0.0};

        /** Post-cone authored row impulse, support force excluded, kg m/s. */
        double RowX{0.0};
        double RowY{0.0};

        /** Post-cone transition-brake impulse, kg m/s. */
        double BrakeX{0.0};
        double BrakeY{0.0};

        /** Support impulse handed to the cone, kg m/s. */
        double SupportX{0.0};
        double SupportY{0.0};

        /** Gravity impulse, kg m/s. */
        double GravityX{0.0};
        double GravityY{0.0};

        /** Ordered sum handed to the integrator, kg m/s. */
        double TotalX{0.0};
        double TotalY{0.0};

        /** Work ledger for brake, drive, and gravity. */
        EnergyLedger Ledger{};

        /** Per-limb evidence. */
        LimbReport Limbs[MaxLimbs]{};

        /** @ref DriveFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Velocity after brake, drive, and gravity, m/s. */
        double FinalVelocityX{0.0};
        double FinalVelocityY{0.0};

        /** Kinetic delta of the resolved channels, J. */
        double KineticDeltaJoules{0.0};
    };

    static_assert(Math::IsPodContract<ResolveResult>(), "the resolve result must be trivially copyable");

    /** @brief Resolve the plants, brake, cone, gravity, and the work rows. */
    [[nodiscard]] ResolveResult ResolveDrive(const ResolveInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Drive
