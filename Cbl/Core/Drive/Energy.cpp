// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Energy.cpp
 * @brief Work booking and closure.
 */

#include <Cbl/Core/Drive/Energy.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] WorkScalar* RowPointer(EnergyLedger& OutLedger, EnergyRow InRow) noexcept
        {
            switch (InRow)
            {
                case EnergyRow::ActuatorWorkIn:
                    return &OutLedger.ActuatorWorkIn;
                case EnergyRow::GravityWork:
                    return &OutLedger.GravityWork;
                case EnergyRow::ContactWork:
                    return &OutLedger.ContactWork;
                case EnergyRow::BrakeWork:
                    return &OutLedger.BrakeWork;
                case EnergyRow::FrictionDissipation:
                    return &OutLedger.FrictionDissipation;
                case EnergyRow::ContactImpactLoss:
                    return &OutLedger.ContactImpactLoss;
                case EnergyRow::ForcedWork:
                    return &OutLedger.ForcedWork;
                case EnergyRow::DampingWork:
                    return &OutLedger.DampingWork;
                case EnergyRow::RegenStored:
                    return &OutLedger.RegenStored;
                case EnergyRow::RegenWorkIn:
                    return &OutLedger.RegenWorkIn;
                case EnergyRow::LiftWork:
                    return &OutLedger.LiftWork;
                case EnergyRow::LiftActuatorBudget:
                    return &OutLedger.LiftActuatorBudget;
                case EnergyRow::Count:
                default:
                    return nullptr;
            }
        }

        [[nodiscard]] const WorkScalar* RowPointer(const EnergyLedger& InLedger, EnergyRow InRow) noexcept
        {
            switch (InRow)
            {
                case EnergyRow::ActuatorWorkIn:
                    return &InLedger.ActuatorWorkIn;
                case EnergyRow::GravityWork:
                    return &InLedger.GravityWork;
                case EnergyRow::ContactWork:
                    return &InLedger.ContactWork;
                case EnergyRow::BrakeWork:
                    return &InLedger.BrakeWork;
                case EnergyRow::FrictionDissipation:
                    return &InLedger.FrictionDissipation;
                case EnergyRow::ContactImpactLoss:
                    return &InLedger.ContactImpactLoss;
                case EnergyRow::ForcedWork:
                    return &InLedger.ForcedWork;
                case EnergyRow::DampingWork:
                    return &InLedger.DampingWork;
                case EnergyRow::RegenStored:
                    return &InLedger.RegenStored;
                case EnergyRow::RegenWorkIn:
                    return &InLedger.RegenWorkIn;
                case EnergyRow::LiftWork:
                    return &InLedger.LiftWork;
                case EnergyRow::LiftActuatorBudget:
                    return &InLedger.LiftActuatorBudget;
                case EnergyRow::Count:
                default:
                    return nullptr;
            }
        }
    }  // namespace

    WorkScalar QuantizeWork(double InJoules) noexcept
    {
        if (!std::isfinite(InJoules))
        {
            return 0;
        }
        return static_cast<WorkScalar>(std::llround(InJoules / WorkQuantum));
    }

    double DequantizeWork(WorkScalar InWork) noexcept
    {
        return static_cast<double>(InWork) * WorkQuantum;
    }

    void AddWork(EnergyLedger& OutLedger, EnergyRow InRow, WorkScalar InWork) noexcept
    {
        WorkScalar* row{RowPointer(OutLedger, InRow)};
        if (row == nullptr)
        {
            OutLedger.Flags |= static_cast<std::uint32_t>(EnergyFlag::InvalidInput);
            return;
        }
        *row += InWork;
    }

    void BookWork(EnergyLedger& OutLedger, EnergyRow InRow, double InJoules) noexcept
    {
        if (!std::isfinite(InJoules))
        {
            OutLedger.Flags |= static_cast<std::uint32_t>(EnergyFlag::InvalidInput);
            return;
        }
        AddWork(OutLedger, InRow, QuantizeWork(InJoules));
    }

    WorkScalar GetWork(const EnergyLedger& InLedger, EnergyRow InRow) noexcept
    {
        const WorkScalar* row{RowPointer(InLedger, InRow)};
        return row != nullptr ? *row : 0;
    }

    WorkScalar ClosureResidual(const EnergyLedger& InLedger, double InKineticDeltaJoules) noexcept
    {
        if (!std::isfinite(InKineticDeltaJoules))
        {
            return 0;
        }
        const WorkScalar body{InLedger.ActuatorWorkIn + InLedger.GravityWork + InLedger.ContactWork +
                              InLedger.BrakeWork + InLedger.ForcedWork + InLedger.DampingWork -
                              InLedger.FrictionDissipation - InLedger.ContactImpactLoss};
        return QuantizeWork(InKineticDeltaJoules) - body;
    }

    bool IsEnergyClosed(const EnergyLedger& InLedger, double InKineticDeltaJoules) noexcept
    {
        const WorkScalar residual{ClosureResidual(InLedger, InKineticDeltaJoules)};
        return (residual >= -ClosureTolerance) && (residual <= ClosureTolerance);
    }

    bool EnergySignsValid(const EnergyLedger& InLedger) noexcept
    {
        return (InLedger.ActuatorWorkIn >= 0) && (InLedger.FrictionDissipation >= 0) &&
               (InLedger.ContactImpactLoss >= 0) && (InLedger.RegenStored >= 0) && (InLedger.RegenWorkIn >= 0) &&
               (InLedger.LiftWork >= 0) && (InLedger.LiftActuatorBudget >= 0) && (InLedger.BrakeWork <= 0) &&
               (InLedger.DampingWork <= 0);
    }
}  // namespace Cbl::Kernel::Drive
