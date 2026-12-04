// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TransitionBrake.h
 * @brief The body-level one-gravity transition brake, distributed over the loaded plants by normal load.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Transition-brake flag bits. */
    enum class BrakeFlag : std::uint32_t
    {
        None = 0U,
        NoInput = 1U << 0U,
        DirectionChange = 1U << 1U,
        NoLoad = 1U << 2U,
        InvalidInput = 1U << 3U,
    };

    /** One transition-brake tick input. */
    struct BrakeInput
    {
        /** Pre-step horizontal velocity, m/s. */
        double VelocityX{0.0};
        double VelocityY{0.0};

        /** Body mass, kg. */
        double MassKilograms{0.0};

        /** Physics step, s. */
        double DeltaSeconds{0.0};

        /** Medium gravity, m/s^2. */
        double GravityMps2{9.81};

        /** One while the movement input is held. */
        std::uint8_t MovementHeld{0U};

        /** One while the saved intent is primed. */
        std::uint8_t Primed{0U};

        /** One while the previous tick had movement input. */
        std::uint8_t PrevMovementHeld{0U};

        /** Explicit padding. */
        std::uint8_t Reserved0{0U};

        /** Previous unit intent. */
        double PrevIntentX{0.0};
        double PrevIntentY{0.0};

        /** Current unit intent. */
        double IntentX{0.0};
        double IntentY{0.0};

        /** Per-limb contact loads. */
        Contacts::PlantLoad Loads[MaxLimbs]{};

        /** Bit per limb: the load is valid. */
        std::uint8_t LoadedMask{0U};

        /** Explicit padding. */
        std::uint8_t Reserved1[3]{};
    };

    static_assert(Math::IsPodContract<BrakeInput>(), "the brake input must be trivially copyable");

    /** One transition-brake tick result. */
    struct BrakeResult
    {
        /** Brake impulse per limb, kg m/s. */
        double ImpulseX[MaxLimbs]{};
        double ImpulseY[MaxLimbs]{};

        /** Total requested drop, m/s (times mass is the impulse). */
        double TotalDropMps{0.0};

        /** @ref BrakeFlag bit mask. */
        std::uint32_t Flags{0U};
    };

    static_assert(Math::IsPodContract<BrakeResult>(), "the brake result must be trivially copyable");

    /** @brief Compute the body-level transition brake for one tick. */
    [[nodiscard]] BrakeResult ComputeTransitionBrake(const BrakeInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Drive
