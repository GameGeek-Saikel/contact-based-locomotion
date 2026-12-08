// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Resolve.cpp
 * @brief Plant-resultant cone, gravity, and the work rows.
 */

#include <Cbl/Core/Drive/Resolve.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <Cbl/Math/Quanta.h>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] double Length(double InX, double InY) noexcept
        {
            return std::sqrt(InX * InX + InY * InY);
        }

        [[nodiscard]] double Kinetic(double InMass, double InVelocityX, double InVelocityY) noexcept
        {
            return 0.5 * InMass * (InVelocityX * InVelocityX + InVelocityY * InVelocityY);
        }

        [[nodiscard]] bool IsFiniteInput(const ResolveInput& InInput) noexcept
        {
            if (!std::isfinite(InInput.VelocityX) || !std::isfinite(InInput.VelocityY) ||
                !std::isfinite(InInput.MassKilograms) || !std::isfinite(InInput.DeltaSeconds) ||
                !std::isfinite(InInput.GravityX) || !std::isfinite(InInput.GravityY))
            {
                return false;
            }
            for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
            {
                if (!std::isfinite(InInput.Loads[limb].NormalSumNewtons) ||
                    !std::isfinite(InInput.Loads[limb].MuStatic) || !std::isfinite(InInput.Loads[limb].MuKinetic) ||
                    !std::isfinite(InInput.BrakeX[limb]) || !std::isfinite(InInput.BrakeY[limb]) ||
                    !std::isfinite(InInput.SupportX[limb]) || !std::isfinite(InInput.SupportY[limb]))
                {
                    return false;
                }
            }
            return (InInput.MassKilograms > 0.0) && (InInput.DeltaSeconds > 0.0);
        }

        [[nodiscard]] std::int32_t QuantizeForceRaw(double InNewtons) noexcept
        {
            const double raw{InNewtons * 1024.0};
            return static_cast<std::int32_t>(std::clamp(raw,
                                                        static_cast<double>(std::numeric_limits<std::int32_t>::min()),
                                                        static_cast<double>(std::numeric_limits<std::int32_t>::max())));
        }

        [[nodiscard]] const PlantCloseRecord* FindClose(const PlantTickResult& InPlants, std::uint32_t InLimb) noexcept
        {
            const std::uint32_t count{std::min(InPlants.CloseCount, MaxLimbs)};
            for (std::uint32_t index{0U}; index < count; ++index)
            {
                if (InPlants.Closes[index].Limb == InLimb)
                {
                    return &InPlants.Closes[index];
                }
            }
            return nullptr;
        }
    }  // namespace

    ResolveResult ResolveDrive(const ResolveInput& InInput) noexcept
    {
        ResolveResult result{};
        if (!IsFiniteInput(InInput))
        {
            result.Flags |= static_cast<std::uint32_t>(DriveFlag::InvalidInput);
            return result;
        }

        const double mass{InInput.MassKilograms};
        const double delta{InInput.DeltaSeconds};
        const double speed{Length(InInput.VelocityX, InInput.VelocityY)};
        double facingX{InInput.FacingDirX};
        double facingY{InInput.FacingDirY};
        const double facingLength{Length(facingX, facingY)};
        if (facingLength > 1.0e-9)
        {
            facingX /= facingLength;
            facingY /= facingLength;
        }
        else
        {
            facingX = 1.0;
            facingY = 0.0;
        }

        double driveX{0.0};
        double driveY{0.0};
        double brakeX{0.0};
        double brakeY{0.0};
        const std::uint32_t limbCount{std::min(InInput.Plants.Set.Count, MaxLimbs)};

        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const PlantState& plant{InInput.Plants.Set.Limbs[limb]};
            const Contacts::PlantLoad& load{InInput.Loads[limb]};
            LimbReport& report{result.Limbs[limb]};
            report.LimbChannel = static_cast<std::uint8_t>(limb);
            report.ContactIndex = plant.ContactIndex;
            report.PlantId = plant.PlantId;
            report.LimbClock = plant.LimbClock;

            const double rowForward{static_cast<double>(InInput.Plants.DriveX[limb]) * Math::ImpulseQuantum};
            const double rowRight{static_cast<double>(InInput.Plants.DriveY[limb]) * Math::ImpulseQuantum};
            // L frame: forward = facing, right = (-facingY, facingX). A positive ImpulseY pushes
            // to the body's right, not its left.
            const double rawDriveX{rowForward * facingX - rowRight * facingY};
            const double rawDriveY{rowForward * facingY + rowRight * facingX};
            report.Remaining = static_cast<std::int32_t>(
                std::llround(std::sqrt(static_cast<double>(plant.RemainingX) * plant.RemainingX +
                                       static_cast<double>(plant.RemainingY) * plant.RemainingY +
                                       static_cast<double>(plant.RemainingZ) * plant.RemainingZ)));
            report.Delivered = static_cast<std::int32_t>(
                std::llround(std::sqrt(static_cast<double>(plant.DeliveredX) * plant.DeliveredX +
                                       static_cast<double>(plant.DeliveredY) * plant.DeliveredY +
                                       static_cast<double>(plant.DeliveredZ) * plant.DeliveredZ)));
            report.NormalLoadRaw = QuantizeForceRaw(load.NormalSumNewtons);
            report.SupportForceRaw = QuantizeForceRaw(std::sqrt(InInput.SupportX[limb] * InInput.SupportX[limb] +
                                                                InInput.SupportY[limb] * InInput.SupportY[limb]) /
                                                      delta);
            if (const PlantCloseRecord* close{FindClose(InInput.Plants, limb)})
            {
                report.TransmissionQ16 = close->TransmissionQ16;
            }
            if (InInput.FrictionDemandQ16[limb] > 0U &&
                (load.MuStatic * 65536.0 < static_cast<double>(InInput.FrictionDemandQ16[limb])))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::GripDemand);
            }

            if ((load.Loaded == 0U) || (load.NormalSumNewtons <= 0.0))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::NoLoad);
                result.Flags |= static_cast<std::uint32_t>(DriveFlag::NoLoad);
                continue;
            }

            Contacts::DriveConeInput coneInput{};
            coneInput.DriveX = rawDriveX + InInput.SupportX[limb];
            coneInput.DriveY = rawDriveY + InInput.SupportY[limb];
            coneInput.AbsorptionX = InInput.BrakeX[limb];
            coneInput.AbsorptionY = InInput.BrakeY[limb];
            coneInput.Load = load;
            coneInput.DeltaSeconds = delta;
            coneInput.MassKilograms = mass;
            coneInput.SpeedMps = speed;
            const Contacts::DriveConeResult cone{Contacts::SolveDriveCone(coneInput)};

            driveX += cone.DriveX;
            driveY += cone.DriveY;
            // Keep the authored row separate from the support force. The host's contact-force
            // layer must not split the climb support a second time, so it consumes only this
            // row. The cone scales the combined drive by lambda, so the row carries the same
            // clip the whole resultant received.
            result.RowX += rawDriveX * cone.Lambda;
            result.RowY += rawDriveY * cone.Lambda;
            brakeX += cone.AbsorptionX;
            brakeY += cone.AbsorptionY;
            result.SupportX += InInput.SupportX[limb];
            result.SupportY += InInput.SupportY[limb];
            report.Lambda = cone.Lambda;
            const double mu{load.Sliding != 0U ? load.MuKinetic : load.MuStatic};
            const double traction{std::max(0.0, mu * load.NormalSumNewtons * delta)};
            report.Traction = static_cast<std::int32_t>(std::llround(traction / Math::ImpulseQuantum));

            if (Contacts::HasConeFlag(cone.Flags, Contacts::ConeFlag::FrictionClip))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::FrictionClip);
                if ((InInput.SupportX[limb] != 0.0) || (InInput.SupportY[limb] != 0.0))
                {
                    report.Flags |= static_cast<std::uint32_t>(DriveFlag::SupportClipped);
                    result.Flags |= static_cast<std::uint32_t>(DriveFlag::SupportClipped);
                }
            }
            if ((InInput.SupportX[limb] != 0.0) || (InInput.SupportY[limb] != 0.0))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::SupportAssist);
                result.Flags |= static_cast<std::uint32_t>(DriveFlag::SupportAssist);
            }
            if (Contacts::HasConeFlag(cone.Flags, Contacts::ConeFlag::AbsorbClipped))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::BrakeClipped);
            }
            if (Contacts::HasConeFlag(cone.Flags, Contacts::ConeFlag::Sliding))
            {
                report.Flags |= static_cast<std::uint32_t>(DriveFlag::Sliding);
            }
            result.Flags |= report.Flags;
        }

        // The authored impulse is delivered in full: the only limits on a drive row are the
        // friction cone and the slope gravity.
        result.DriveX = driveX;
        result.DriveY = driveY;
        result.BrakeX = brakeX;
        result.BrakeY = brakeY;
        result.GravityX = InInput.GravityX;
        result.GravityY = InInput.GravityY;
        result.TotalX = result.DriveX + result.BrakeX + result.GravityX;
        result.TotalY = result.DriveY + result.BrakeY + result.GravityY;

        const double k0{Kinetic(mass, InInput.VelocityX, InInput.VelocityY)};
        const double v1x{InInput.VelocityX + result.BrakeX / mass};
        const double v1y{InInput.VelocityY + result.BrakeY / mass};
        const double k1{Kinetic(mass, v1x, v1y)};
        BookWork(result.Ledger, EnergyRow::ContactWork, k1 - k0);

        const double v2x{v1x + result.DriveX / mass};
        const double v2y{v1y + result.DriveY / mass};
        const double k2{Kinetic(mass, v2x, v2y)};
        if (k2 >= k1)
        {
            BookWork(result.Ledger, EnergyRow::ActuatorWorkIn, k2 - k1);
        }
        else
        {
            BookWork(result.Ledger, EnergyRow::ContactWork, k2 - k1);
        }

        const double v3x{v2x + result.GravityX / mass};
        const double v3y{v2y + result.GravityY / mass};
        const double k3{Kinetic(mass, v3x, v3y)};
        BookWork(result.Ledger, EnergyRow::GravityWork, k3 - k2);

        result.FinalVelocityX = v3x;
        result.FinalVelocityY = v3y;
        result.KineticDeltaJoules = k3 - k0;
        return result;
    }
}  // namespace Cbl::Kernel::Drive
