// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file TransitionBrake.cpp
 * @brief Body-level brake demand and load-share distribution.
 */

#include <Cbl/Core/Drive/TransitionBrake.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        [[nodiscard]] bool Normalize(double& OutX, double& OutY, double InX, double InY) noexcept
        {
            const double length{std::sqrt(InX * InX + InY * InY)};
            if (!(length > 1.0e-9))
            {
                OutX = 0.0;
                OutY = 0.0;
                return false;
            }
            OutX = InX / length;
            OutY = InY / length;
            return true;
        }
    }  // namespace

    BrakeResult ComputeTransitionBrake(const BrakeInput& InInput) noexcept
    {
        BrakeResult result{};
        if (!IsFinite(InInput.VelocityX) || !IsFinite(InInput.VelocityY) || !IsFinite(InInput.MassKilograms) ||
            !IsFinite(InInput.DeltaSeconds) || !IsFinite(InInput.GravityMps2) || !IsFinite(InInput.PrevIntentX) ||
            !IsFinite(InInput.PrevIntentY) || !IsFinite(InInput.IntentX) || !IsFinite(InInput.IntentY) ||
            (InInput.MassKilograms <= 0.0) || (InInput.DeltaSeconds <= 0.0) || (InInput.GravityMps2 <= 0.0))
        {
            result.Flags |= static_cast<std::uint32_t>(BrakeFlag::InvalidInput);
            return result;
        }

        const double speed{std::sqrt(InInput.VelocityX * InInput.VelocityX + InInput.VelocityY * InInput.VelocityY)};
        if (!(speed > 0.0))
        {
            return result;
        }

        double drop{0.0};
        double directionX{0.0};
        double directionY{0.0};
        const double maxDrop{InInput.GravityMps2 * InInput.DeltaSeconds};

        if (InInput.MovementHeld == 0U)
        {
            drop = std::min(speed, maxDrop);
            (void)Normalize(directionX, directionY, -InInput.VelocityX, -InInput.VelocityY);
            result.Flags |= static_cast<std::uint32_t>(BrakeFlag::NoInput);
        }
        else if ((InInput.Primed != 0U) && (InInput.PrevMovementHeld != 0U))
        {
            double previousX{0.0};
            double previousY{0.0};
            double currentX{0.0};
            double currentY{0.0};
            if (!Normalize(previousX, previousY, InInput.PrevIntentX, InInput.PrevIntentY) ||
                !Normalize(currentX, currentY, InInput.IntentX, InInput.IntentY))
            {
                return result;
            }
            const double dot{previousX * currentX + previousY * currentY};
            const double retiredX{previousX - dot * currentX};
            const double retiredY{previousY - dot * currentY};
            double retiredDirX{0.0};
            double retiredDirY{0.0};
            if (!Normalize(retiredDirX, retiredDirY, retiredX, retiredY))
            {
                return result;
            }
            const double retiredSpeed{std::fabs(InInput.VelocityX * retiredDirX + InInput.VelocityY * retiredDirY)};
            if (!(retiredSpeed > 0.0))
            {
                return result;
            }
            drop = std::min(retiredSpeed, maxDrop);
            directionX = -retiredDirX;
            directionY = -retiredDirY;
            result.Flags |= static_cast<std::uint32_t>(BrakeFlag::DirectionChange);
        }

        if (!(drop > 0.0))
        {
            return result;
        }

        double normalTotal{0.0};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            if (((InInput.LoadedMask >> limb) & 1U) != 0U)
            {
                normalTotal += std::max(0.0, InInput.Loads[limb].NormalSumNewtons);
            }
        }
        if (!(normalTotal > 0.0))
        {
            result.Flags |= static_cast<std::uint32_t>(BrakeFlag::NoLoad);
            return result;
        }

        const double totalImpulse{InInput.MassKilograms * drop};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            if (((InInput.LoadedMask >> limb) & 1U) == 0U)
            {
                continue;
            }
            const double normal{std::max(0.0, InInput.Loads[limb].NormalSumNewtons)};
            if (!(normal > 0.0))
            {
                continue;
            }
            const double share{totalImpulse * (normal / normalTotal)};
            result.ImpulseX[limb] = directionX * share;
            result.ImpulseY[limb] = directionY * share;
        }
        result.TotalDropMps = drop;
        return result;
    }
}  // namespace Cbl::Kernel::Drive
