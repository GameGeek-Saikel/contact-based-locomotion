// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Cone.cpp
 * @brief One resultant cone per plant with absorption served first.
 */

#include <Cbl/Core/Contacts/Cone.h>

#include <cmath>

namespace Cbl::Kernel::Contacts
{
    namespace
    {
        [[nodiscard]] bool IsFiniteInput(const DriveConeInput& InInput) noexcept
        {
            return std::isfinite(InInput.DriveX) && std::isfinite(InInput.DriveY) &&
                   std::isfinite(InInput.AbsorptionX) && std::isfinite(InInput.AbsorptionY) &&
                   std::isfinite(InInput.Load.NormalSumNewtons) && std::isfinite(InInput.Load.MuStatic) &&
                   std::isfinite(InInput.Load.MuKinetic) && std::isfinite(InInput.DeltaSeconds) &&
                   std::isfinite(InInput.MassKilograms) && std::isfinite(InInput.SpeedMps) &&
                   InInput.DeltaSeconds >= 0.0 && InInput.MassKilograms >= 0.0 && InInput.SpeedMps >= 0.0;
        }

        [[nodiscard]] double Length(double InX, double InY) noexcept
        {
            return std::sqrt((InX * InX) + (InY * InY));
        }
    }  // namespace

    DriveConeResult SolveDriveCone(const DriveConeInput& InInput) noexcept
    {
        DriveConeResult result{};
        if (!IsFiniteInput(InInput))
        {
            result.DriveX = 0.0;
            result.DriveY = 0.0;
            result.AbsorptionX = 0.0;
            result.AbsorptionY = 0.0;
            result.Lambda = 0.0;
            result.Flags = static_cast<std::uint32_t>(ConeFlag::InvalidInput);
            return result;
        }

        result.DriveX = InInput.DriveX;
        result.DriveY = InInput.DriveY;
        result.AbsorptionX = InInput.AbsorptionX;
        result.AbsorptionY = InInput.AbsorptionY;
        result.Lambda = 1.0;

        if (InInput.Load.Loaded == 0U || InInput.Load.NormalSumNewtons <= 0.0)
        {
            result.DriveX = 0.0;
            result.DriveY = 0.0;
            result.AbsorptionX = 0.0;
            result.AbsorptionY = 0.0;
            result.Lambda = 0.0;
            result.Flags = static_cast<std::uint32_t>(ConeFlag::NoLoad);
            return result;
        }

        const bool sliding = InInput.Load.Sliding != 0U;
        const double mu = sliding ? InInput.Load.MuKinetic : InInput.Load.MuStatic;
        const double cap = mu * InInput.Load.NormalSumNewtons * InInput.DeltaSeconds;
        if (cap <= 0.0)
        {
            result.DriveX = 0.0;
            result.DriveY = 0.0;
            result.AbsorptionX = 0.0;
            result.AbsorptionY = 0.0;
            result.Lambda = 0.0;
            result.ClippedDrive = Length(InInput.DriveX, InInput.DriveY);
            result.Flags = static_cast<std::uint32_t>(ConeFlag::FrictionClip) |
                           (sliding ? static_cast<std::uint32_t>(ConeFlag::Sliding) : 0U);
            return result;
        }

        if (sliding)
        {
            result.Flags |= static_cast<std::uint32_t>(ConeFlag::Sliding);
        }

        // Absorption is served first and never reverses the velocity.
        const double absorptionLength = Length(InInput.AbsorptionX, InInput.AbsorptionY);
        const double stoppingImpulse = InInput.MassKilograms * InInput.SpeedMps;
        const double absorptionAllowance = std::fmin(cap, stoppingImpulse);
        if (absorptionLength > absorptionAllowance)
        {
            const double scale = absorptionLength > 0.0 ? absorptionAllowance / absorptionLength : 0.0;
            result.AbsorptionX = InInput.AbsorptionX * scale;
            result.AbsorptionY = InInput.AbsorptionY * scale;
            result.ClippedAbsorption = absorptionLength - absorptionAllowance;
            result.Flags |= static_cast<std::uint32_t>(ConeFlag::AbsorbClipped);
        }

        const double driveLength = Length(InInput.DriveX, InInput.DriveY);
        if (driveLength <= 0.0)
        {
            return result;
        }

        const double combinedX = result.AbsorptionX + InInput.DriveX;
        const double combinedY = result.AbsorptionY + InInput.DriveY;
        if (Length(combinedX, combinedY) <= cap)
        {
            return result;
        }

        // Largest lambda with |J_abs + lambda * J_drive| <= cap; a quadratic in lambda.
        const double a = (InInput.DriveX * InInput.DriveX) + (InInput.DriveY * InInput.DriveY);
        const double b = 2.0 * ((result.AbsorptionX * InInput.DriveX) + (result.AbsorptionY * InInput.DriveY));
        const double c =
            (result.AbsorptionX * result.AbsorptionX) + (result.AbsorptionY * result.AbsorptionY) - (cap * cap);
        double lambda = 0.0;
        const double discriminant = (b * b) - (4.0 * a * c);
        if (a > 0.0 && discriminant >= 0.0)
        {
            lambda = (-b + std::sqrt(discriminant)) / (2.0 * a);
        }
        lambda = std::fmin(1.0, std::fmax(0.0, lambda));

        result.DriveX = InInput.DriveX * lambda;
        result.DriveY = InInput.DriveY * lambda;
        result.Lambda = lambda;
        result.ClippedDrive = driveLength * (1.0 - lambda);
        if (lambda < 1.0)
        {
            result.Flags |= static_cast<std::uint32_t>(ConeFlag::FrictionClip);
        }
        return result;
    }
}  // namespace Cbl::Kernel::Contacts