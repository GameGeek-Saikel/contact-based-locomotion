// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Support.cpp
 * @brief Strength-limited gravity support implementation.
 */

#include <Cbl/Core/Drive/Support.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] bool IsFinitePositive(double InValue) noexcept
        {
            return std::isfinite(InValue) && (InValue >= 0.0);
        }

    }  // namespace

    SupportResult ComputeSupport(const SupportInput& InInput) noexcept
    {
        SupportResult result{};
        if (!std::isfinite(InInput.MassKilograms) || !(InInput.MassKilograms > 0.0) ||
            !std::isfinite(InInput.GravityMps2) || !(InInput.GravityMps2 > 0.0) || !std::isfinite(InInput.NormalX) ||
            !std::isfinite(InInput.NormalY) || !std::isfinite(InInput.NormalZ) || !std::isfinite(InInput.SupportDuty) ||
            (InInput.SupportDuty < 0.0) || (InInput.SupportDuty > 1.0) ||
            !IsFinitePositive(InInput.MaxForceBodyWeights) || !IsFinitePositive(InInput.ForceRiseSeconds) ||
            !IsFinitePositive(InInput.BodySpeedMps) || !std::isfinite(InInput.DeltaSeconds) ||
            !(InInput.DeltaSeconds > 0.0) || !std::isfinite(InInput.PreviousForceNewtons) ||
            !(InInput.PreviousForceNewtons >= 0.0))
        {
            result.Flags = ToMask(SupportFlag::InvalidInput);
            return result;
        }

        for (double power : InInput.MaxLimbPowerWatts)
        {
            if (!IsFinitePositive(power))
            {
                result.Flags = ToMask(SupportFlag::InvalidInput);
                return result;
            }
        }

        const double maxForce{InInput.MaxForceBodyWeights * InInput.MassKilograms * InInput.GravityMps2};
        if (!(maxForce > 0.0) || !(InInput.SupportDuty > 0.0))
        {
            result.Flags = ToMask(SupportFlag::NoSupport);
            return result;
        }

        double normalLength{std::sqrt(InInput.NormalX * InInput.NormalX + InInput.NormalY * InInput.NormalY +
                                      InInput.NormalZ * InInput.NormalZ)};
        if (!(normalLength > 1.0e-9))
        {
            result.Flags = ToMask(SupportFlag::InvalidInput);
            return result;
        }
        const double normalX{InInput.NormalX / normalLength};
        const double normalY{InInput.NormalY / normalLength};
        const double normalZ{InInput.NormalZ / normalLength};
        const double horizontal{std::sqrt(normalX * normalX + normalY * normalY)};
        if (!(horizontal > 1.0e-9))
        {
            result.Flags = ToMask(SupportFlag::Flat);
            return result;
        }
        if (!(normalZ > 0.0))
        {
            result.Flags = ToMask(SupportFlag::NoSupport);
            return result;
        }

        std::uint32_t loadedCount{0U};
        double totalLoad{0.0};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            const Contacts::PlantLoad& load{InInput.Loads[limb]};
            if ((load.Loaded != 0U) && (load.NormalSumNewtons > 0.0) && std::isfinite(load.NormalSumNewtons))
            {
                ++loadedCount;
                totalLoad += load.NormalSumNewtons;
            }
        }
        double rowForce{0.0};
        for (double force : InInput.RowForceNewtons)
        {
            if (std::isfinite(force) && (force > 0.0))
            {
                rowForce += force;
            }
        }

        const double gravityDemand{InInput.MassKilograms * InInput.GravityMps2 * horizontal};
        // The slope gravity channel is gated on a loaded contact, and this support is applied only
        // while a plant is loaded. Both therefore share the same loaded windows, and balancing
        // them needs the same force, not the gravity divided by the duty. Dividing by the duty
        // was correct only when gravity was booked on every tick; with contact-gated gravity it
        // over-drives a flight-heavy gait up the slope.
        const double requested{gravityDemand};
        const double headroom{std::max(0.0, maxForce - rowForce)};
        double target{std::min(requested, headroom)};
        double perLimbForce{std::numeric_limits<double>::infinity()};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            const Contacts::PlantLoad& load{InInput.Loads[limb]};
            if ((load.Loaded == 0U) || !(load.NormalSumNewtons > 0.0))
            {
                continue;
            }
            const double share{load.NormalSumNewtons / totalLoad};
            if ((InInput.MaxLimbForceNewtons[limb] > 0.0) && (share > 0.0))
            {
                perLimbForce = std::min(perLimbForce, InInput.MaxLimbForceNewtons[limb] / share);
            }
            if ((InInput.BodySpeedMps > 0.05) && (InInput.MaxLimbPowerWatts[limb] > 0.0) && (share > 0.0))
            {
                perLimbForce = std::min(perLimbForce, InInput.MaxLimbPowerWatts[limb] / (InInput.BodySpeedMps * share));
            }
        }
        if (target > perLimbForce)
        {
            target = perLimbForce;
            result.Flags |= ToMask(SupportFlag::Limited);
        }
        result.TargetNewtons = target;
        if (target + 1.0e-9 < requested)
        {
            result.Flags |= ToMask(SupportFlag::Limited);
        }

        double force{InInput.PreviousForceNewtons};
        double rise{InInput.ForceRiseSeconds};
        double riseWeight{0.0};
        double riseSum{0.0};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            const Contacts::PlantLoad& load{InInput.Loads[limb]};
            if ((load.Loaded == 0U) || !(load.NormalSumNewtons > 0.0) || !(InInput.LimbForceRiseSeconds[limb] > 0.0))
            {
                continue;
            }
            const double share{load.NormalSumNewtons / totalLoad};
            riseWeight += share;
            riseSum += share * InInput.LimbForceRiseSeconds[limb];
        }
        if (riseWeight > 0.0)
        {
            rise = riseSum / riseWeight;
        }
        const double alpha{(rise > 0.0) ? (InInput.DeltaSeconds / (rise + InInput.DeltaSeconds)) : 1.0};
        force += (target - force) * alpha;
        force = std::clamp(force, 0.0, maxForce);
        result.ForceNewtons = force;
        if (loadedCount == 0U)
        {
            // Preload the support force during flight so a short stance starts at the
            // authored rise time instead of beginning from zero. The force is not applied
            // until a plant is loaded; only the next tick's PreviousForceNewtons carries it.
            result.Flags |= ToMask(SupportFlag::NoSupport);
            return result;
        }
        if (!(force > 0.0))
        {
            return result;
        }

        result.DirectionX = -normalX / horizontal;
        result.DirectionY = -normalY / horizontal;
        const double totalImpulse{force * InInput.DeltaSeconds};
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            const Contacts::PlantLoad& load{InInput.Loads[limb]};
            if ((load.Loaded == 0U) || !(load.NormalSumNewtons > 0.0))
            {
                continue;
            }
            const double share{load.NormalSumNewtons / totalLoad};
            const double impulse{totalImpulse * share};
            result.ImpulseX[limb] = result.DirectionX * impulse;
            result.ImpulseY[limb] = result.DirectionY * impulse;
        }
        result.Flags |= ToMask(SupportFlag::Active);
        return result;
    }
}  // namespace Cbl::Kernel::Drive
