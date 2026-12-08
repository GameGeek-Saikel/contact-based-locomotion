// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Step.h
 * @brief One authoritative drive tick: rows, plants, transition brake, cone, gravity, forced, fixed integration.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Energy.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Resolve.h>
#include <Cbl/Core/Locomotion/Facing.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/FixedIntegrator.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Persistent drive memory: the previous movement intent for the transition brake. */
    struct DriveMemory
    {
        /** Previous unit intent X. */
        double PrevIntentX{0.0};

        /** Previous unit intent Y. */
        double PrevIntentY{0.0};

        /** Ramped strength-limited support force carried across ticks, N. */
        double SupportForceNewtons{0.0};

        /** One while previous movement input was held. */
        std::uint8_t PrevMovementHeld{0U};

        /** One after the first tick. */
        std::uint8_t Primed{0U};

        /** Explicit padding. */
        std::uint16_t Reserved{0U};
    };

    static_assert(Math::IsPodContract<DriveMemory>(), "the drive memory must be trivially copyable");
    static_assert(Math::HasSizeAndAlign<DriveMemory, 32U, 8U>(), "the drive memory is 32 bytes");

    /** Step flag bits. */
    enum class StepFlag : std::uint32_t
    {
        None = 0U,
        MissingBank = 1U << 0U,
        InvalidBank = 1U << 1U,
        InvalidDirective = 1U << 2U,
        InvalidInput = 1U << 3U,
        SlopeGravity = 1U << 4U,
        External = 1U << 5U,
        ClosureMismatch = 1U << 6U,
        YawCapClipped = 1U << 7U,
        OffsetIgnored = 1U << 8U,
        SupportAssist = 1U << 9U,
        SupportLimited = 1U << 10U,
    };

    /** One step input. */
    struct StepInput
    {
        /** Canonical state at the start of the tick. */
        Physics::CanonicalState State{};

        /** Fixed working state at the start of the tick. */
        Physics::FixedWorkingState Working{};

        /** Physics step. */
        Time::TickDelta Delta{};

        /** Baked bank. */
        const Bank* BankPtr{nullptr};

        /** One when the host validated the bank after its last edit; the step then skips the
            O(row count squared) duplicate scan and checks only the header. */
        std::uint8_t BankPrevalidated{0U};

        /** Committed directive. */
        Directive Directive{};

        /** Plant counters. */
        PlantSet Plants{};

        /** Per-limb Q16 curve share already delivered when a plant opens; zero for a normal open. */
        std::uint16_t PlantStartShareQ16[MaxLimbs]{};

        /** Previous intent memory. */
        DriveMemory Memory{};

        /** Accounted facing state. */
        Locomotion::FacingState Facing{};

        /** Per-limb contact loads. */
        Contacts::PlantLoad Loads[MaxLimbs]{};

        /** Per-limb loads used only by the support channel; zero falls back to Loads. */
        Contacts::PlantLoad SupportLoads[MaxLimbs]{};

        /** One when SupportLoads is populated. */
        std::uint8_t HasSupportLoads{0U};

        /** Peak mechanical power per limb, W; zero disables that limb's cap. */
        double MaxLimbPowerWatts[MaxLimbs]{};

        /** Maximum support force per limb, N; zero falls back to the global bank cap. */
        double MaxLimbForceNewtons[MaxLimbs]{};

        /** Per-limb support loading time, s; zero uses the bank fallback. */
        double LimbForceRiseSeconds[MaxLimbs]{};

        /** Body horizontal speed, m/s. */
        double BodySpeedMps{0.0};

        /** Unit intent direction. */
        double IntentDirX{0.0};
        double IntentDirY{0.0};

        /** Body facing unit vector in the horizontal plane. */
        double FacingDirX{1.0};
        double FacingDirY{0.0};

        /** Intent magnitude, [0, 1]. */
        double IntentMagnitude{0.0};

        /** Turn request, [-1, 1]. */
        double TurnRequest{0.0};

        /** One while the movement input is held. */
        std::uint8_t MovementHeld{0U};

        /** One when the ground normal is valid. */
        std::uint8_t HasGroundNormal{0U};

        /** One when an external impulse is applied. */
        std::uint8_t HasExternalImpulse{0U};

        /** Active media row. */
        std::uint8_t ActiveMedia{0U};

        /** Explicit padding. */
        std::uint8_t Reserved0{0U};

        /** Current physics tick. */
        std::uint32_t Tick{0U};

        /** Unit ground normal. */
        double GroundNormalX{0.0};
        double GroundNormalY{0.0};
        double GroundNormalZ{1.0};

        /** Loaded-stance fraction of the active action's cycle, [0, 1]; zero disables the support assist. */
        double SupportDuty{0.0};

        /** World external impulse, kg m/s. */
        Physics::ImpulseVector ExternalImpulse{};

        /** Character-space lever arm, m. */
        Physics::ImpulseVector ExternalOffset{};

        /** Physics step index. */
        std::uint64_t StepIndex{0U};
    };

    static_assert(Math::IsPodContract<StepInput>(), "the step input must be trivially copyable");

    /** One step result. */
    struct StepResult
    {
        /** Fixed integration result. */
        Physics::FixedStepResult Step{};

        /** Next plant set. */
        PlantSet Plants{};

        /** Close records produced by this tick's plant advance. */
        PlantCloseRecord Closes[MaxLimbs]{};

        /** Number of valid close records. */
        std::uint32_t CloseCount{0U};

        /** @ref PlantFlag bits of the plant result, including close flags. */
        std::uint32_t PlantFlags{0U};

        /** Resolved rows. */
        ResolvedRow Rows[MaxLimbs]{};

        /** Next drive memory. */
        DriveMemory Memory{};

        /** Drive evidence and the work rows. */
        ResolveResult Drive{};

        /** Accounted facing result. */
        Locomotion::FacingResult Facing{};

        /** Strength-limited support force before the cone, N. */
        double SupportForceNewtons{0.0};

        /** Requested support force before the strength and row caps, N. */
        double SupportTargetNewtons{0.0};

        /** One when the support channel delivered a non-zero force. */
        std::uint8_t SupportActive{0U};

        /** Explicit padding. */
        std::uint8_t Reserved0{0U};
        std::uint16_t Reserved1{0U};
        std::uint32_t Reserved2{0U};

        /** Combined work ledger. */
        EnergyLedger Ledger{};

        /** @ref StepFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::IsPodContract<StepResult>(), "the step result must be trivially copyable");

    /**
     * @brief Run one authoritative drive tick.
     *
     * @note The resolved drive rows are **sustained** impulses: the fixed step applies
     *       @c dv = J_drive / m to the velocity and writes the position with the trapezoid's
     *       half-tick share @c 0.5 * dv * dt, matching the Studio replay
     *       (@c Tools/src/core/simulation/drivePreview.ts). The brake, slope gravity, and the
     *       external impulse stay instantaneous (they use @c Impulse and keep @c v_after * dt).
     */
    [[nodiscard]] StepResult StepDrive(const StepInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Drive
