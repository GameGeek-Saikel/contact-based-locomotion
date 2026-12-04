// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Facing.cpp
 * @brief Accounted facing channel and angular ledger.
 */

#include <Cbl/Core/Locomotion/Facing.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        [[nodiscard]] std::int64_t QuantizeAngular(double InKilogramMetersSquaredPerSecond) noexcept
        {
            if (!std::isfinite(InKilogramMetersSquaredPerSecond))
            {
                return 0;
            }
            return static_cast<std::int64_t>(std::llround(InKilogramMetersSquaredPerSecond / AngularImpulseQuantum));
        }

        [[nodiscard]] bool IsFinite(const FacingInput& InInput) noexcept
        {
            return std::isfinite(InInput.TurnRequest) && std::isfinite(InInput.SpeedMps) &&
                   std::isfinite(InInput.MassKilograms) && std::isfinite(InInput.DeltaSeconds) &&
                   std::isfinite(InInput.Mu) && std::isfinite(InInput.Gravity) &&
                   std::isfinite(InInput.Profile.TurnLatAccelMps2) &&
                   std::isfinite(InInput.Profile.PivotYawRateRadPerSec) &&
                   std::isfinite(InInput.Profile.SpeedEpsilon) && std::isfinite(InInput.Profile.YawCapMomentum) &&
                   std::isfinite(InInput.State.YawRadians) && std::isfinite(InInput.State.YawRate) &&
                   InInput.DeltaSeconds >= 0.0 && InInput.MassKilograms >= 0.0 && InInput.SpeedMps >= 0.0;
        }
    }  // namespace

    double ComputeTurnYawRateLimit(const FacingProfile& InProfile, double InSpeedMps) noexcept
    {
        const double pivot = std::fmax(0.0, InProfile.PivotYawRateRadPerSec);
        const double lateral = std::fmax(0.0, InProfile.TurnLatAccelMps2);
        const double epsilon = std::fmax(1.0e-6, InProfile.SpeedEpsilon);
        const double speed = std::fmax(std::fabs(InSpeedMps), epsilon);
        return std::fmin(lateral / speed, pivot);
    }

    double ComputeYawInertia(double InMassKilograms) noexcept
    {
        return InMassKilograms > 0.0 ? YawInertiaRadiusSquared * InMassKilograms : 0.0;
    }

    FacingResult AdvanceFacing(const FacingInput& InInput) noexcept
    {
        FacingResult result{};
        result.State = InInput.State;
        result.State.Ledger.ContactTorqueImpulse = 0;
        if (!IsFinite(InInput))
        {
            result.Flags = static_cast<std::uint32_t>(FacingFlag::InvalidInput);
            result.State.Ledger.Flags |= result.Flags;
            return result;
        }

        const double pivot = std::fmax(0.0, InInput.Profile.PivotYawRateRadPerSec);
        const double available = ComputeTurnYawRateLimit(InInput.Profile, InInput.SpeedMps);
        const double request = std::clamp(InInput.TurnRequest, -1.0, 1.0);
        result.RequestedYawRate = request * pivot;
        result.AvailableYawRate = available;

        const double appliedRate = std::clamp(result.RequestedYawRate, -available, available);
        result.AppliedYaw = appliedRate * InInput.DeltaSeconds;
        result.State.YawRadians += result.AppliedYaw;

        const double inertia = ComputeYawInertia(InInput.MassKilograms);
        const double cap = InInput.Profile.YawCapMomentum > 0.0 ? InInput.Profile.YawCapMomentum : inertia * pivot;
        double angularDelta = inertia * (appliedRate - InInput.State.YawRate);
        if (std::fabs(angularDelta) > cap && cap >= 0.0)
        {
            angularDelta = std::clamp(angularDelta, -cap, cap);
            result.Flags |= static_cast<std::uint32_t>(FacingFlag::YawCapClipped);
        }
        if (std::isfinite(InInput.ExternalYawImpulse) && cap > 0.0)
        {
            const double clampedExternal = std::clamp(InInput.ExternalYawImpulse, -cap, cap);
            if (clampedExternal != InInput.ExternalYawImpulse)
            {
                result.Flags |= static_cast<std::uint32_t>(FacingFlag::YawCapClipped);
            }
            result.State.Ledger.YawImpulseIn += QuantizeAngular(clampedExternal);
        }
        result.State.Ledger.YawImpulseIn += QuantizeAngular(angularDelta);
        result.State.Ledger.YawCap = QuantizeAngular(cap);
        result.State.Ledger.YawMomentum = QuantizeAngular(inertia * appliedRate);
        result.State.Ledger.ReactionImpulse = result.State.Ledger.YawMomentum - result.State.Ledger.YawImpulseIn;

        const double epsilon = std::fmax(1.0e-6, InInput.Profile.SpeedEpsilon);
        const double availableLateral = InInput.Mu * InInput.Gravity;
        if (InInput.SpeedMps > epsilon && std::fabs(appliedRate) * InInput.SpeedMps > availableLateral)
        {
            result.Flags |= static_cast<std::uint32_t>(FacingFlag::TurnSlip);
        }

        result.State.YawRate = appliedRate;
        result.State.Ledger.Flags |= result.Flags;
        return result;
    }
}  // namespace Cbl::Kernel::Locomotion