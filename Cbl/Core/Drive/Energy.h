// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Energy.h
 * @brief The body work ledger: sequential source and loss rows, with a closure check.
 */

#pragma once

#include <cstdint>

#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Work quantum: 1/1024 J. */
    inline constexpr std::int64_t WorkScale{1024};

    /** Work quantum in joules. */
    inline constexpr double WorkQuantum{1.0 / static_cast<double>(WorkScale)};

    /** Signed work count in quanta. */
    using WorkScalar = std::int64_t;

    /** Body rows; the order is frozen for the report. */
    enum class EnergyRow : std::uint8_t
    {
        ActuatorWorkIn = 0,
        GravityWork = 1,
        ContactWork = 2,
        BrakeWork = 3,
        FrictionDissipation = 4,
        ContactImpactLoss = 5,
        ForcedWork = 6,
        DampingWork = 7,
        RegenStored = 8,
        RegenWorkIn = 9,
        LiftWork = 10,
        LiftActuatorBudget = 11,
        Count = 12,
    };

    /** Ledger flag bits. */
    enum class EnergyFlag : std::uint32_t
    {
        None = 0U,
        BudgetClipped = 1U << 0U,
        RegenClipped = 1U << 1U,
        InvalidInput = 1U << 2U,
        DebtUnrepaid = 1U << 3U,
        ClosureMismatch = 1U << 4U,
    };

    /** The body work ledger. */
    struct EnergyLedger
    {
        WorkScalar ActuatorWorkIn{0};
        WorkScalar GravityWork{0};
        WorkScalar ContactWork{0};
        WorkScalar BrakeWork{0};
        WorkScalar FrictionDissipation{0};
        WorkScalar ContactImpactLoss{0};
        WorkScalar ForcedWork{0};
        WorkScalar DampingWork{0};
        WorkScalar RegenStored{0};
        WorkScalar RegenWorkIn{0};
        WorkScalar LiftWork{0};
        WorkScalar LiftActuatorBudget{0};
        std::uint32_t Flags{0U};
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<EnergyLedger, 104U, 8U>(), "the energy ledger is 104 bytes");
    static_assert(Math::IsPodContract<EnergyLedger>(), "the energy ledger must be trivially copyable");

    /** Closure tolerance in work quanta: one per body row plus one. */
    inline constexpr WorkScalar ClosureTolerance{8};

    /** @return The work count of a joule value, rounded to nearest. */
    [[nodiscard]] WorkScalar QuantizeWork(double InJoules) noexcept;

    /** @return The joule value of a work count. */
    [[nodiscard]] double DequantizeWork(WorkScalar InWork) noexcept;

    /** @brief Add a signed joule amount to one row; non-finite input is ignored and flagged. */
    void BookWork(EnergyLedger& OutLedger, EnergyRow InRow, double InJoules) noexcept;

    /** @brief Add a signed quantum count to one row. */
    void AddWork(EnergyLedger& OutLedger, EnergyRow InRow, WorkScalar InWork) noexcept;

    /** @return The quantum count of one row; an out-of-range row returns zero. */
    [[nodiscard]] WorkScalar GetWork(const EnergyLedger& InLedger, EnergyRow InRow) noexcept;

    /** @return The body closure residual in quanta. */
    [[nodiscard]] WorkScalar ClosureResidual(const EnergyLedger& InLedger, double InKineticDeltaJoules) noexcept;

    /** @return True when the body closure is within ClosureTolerance. */
    [[nodiscard]] bool IsEnergyClosed(const EnergyLedger& InLedger, double InKineticDeltaJoules) noexcept;

    /** @return True when the row signs are valid. */
    [[nodiscard]] bool EnergySignsValid(const EnergyLedger& InLedger) noexcept;
}  // namespace Cbl::Kernel::Drive
