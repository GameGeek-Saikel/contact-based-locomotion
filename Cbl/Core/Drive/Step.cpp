// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Step.cpp
 * @brief The ordered drive tick.
 */

#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Drive/Support.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <Cbl/Core/Drive/Curve.h>
#include <Cbl/Core/Drive/ResolvedRow.h>
#include <Cbl/Core/Drive/TransitionBrake.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Quantization.h>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] std::uint8_t BuildMask(const Contacts::PlantLoad (&InLoads)[MaxLimbs], bool InSliding) noexcept
        {
            std::uint8_t mask{0U};
            for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
            {
                const bool set{InSliding ? (InLoads[limb].Sliding != 0U) : (InLoads[limb].Loaded != 0U)};
                if (set)
                {
                    mask = static_cast<std::uint8_t>(mask | (1U << limb));
                }
            }
            return mask;
        }

        [[nodiscard]] double SpeedOf(const Physics::CanonicalState& InState) noexcept
        {
            const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};
            return std::sqrt(velocity.X * velocity.X + velocity.Y * velocity.Y);
        }

        struct SlopeImpulse
        {
            double X{0.0};
            double Y{0.0};
            bool Valid{false};
        };

        [[nodiscard]] SlopeImpulse ComputeSlope(const StepInput& InInput, const Media& InMedia, double InMass) noexcept
        {
            SlopeImpulse result{};
            if ((InInput.HasGroundNormal == 0U) || !(InMass > 0.0) || !(InMedia.GravityMps2 > 0.0))
            {
                return result;
            }
            // A ground normal is a plane, not a contact. Without a loaded sole the body is in
            // flight: gravity still acts vertically, but it has no support tangent to project
            // onto and no down-slope impulse may be booked. The paper gates this channel on a
            // confirmed contact for the same reason.
            bool anyLoaded{false};
            for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
            {
                if ((InInput.Loads[limb].Loaded != 0U) && (InInput.Loads[limb].NormalSumNewtons > 0.0))
                {
                    anyLoaded = true;
                    break;
                }
            }
            if (!anyLoaded)
            {
                return result;
            }
            double nx{InInput.GroundNormalX};
            double ny{InInput.GroundNormalY};
            double nz{InInput.GroundNormalZ};
            const double length{std::sqrt(nx * nx + ny * ny + nz * nz)};
            if (!(length > 1.0e-9))
            {
                return result;
            }
            nx /= length;
            ny /= length;
            nz /= length;
            if (nz < 0.0)
            {
                nx = -nx;
                ny = -ny;
                nz = -nz;
            }
            const double sinTheta{std::sqrt(std::max(0.0, 1.0 - nz * nz))};
            const double hx{nx * nz};
            const double hy{ny * nz};
            const double hLength{std::sqrt(hx * hx + hy * hy)};
            if (!(sinTheta > 0.0) || !(hLength > 1.0e-9))
            {
                return result;
            }
            const double magnitude{
                InMass * InMedia.GravityMps2 * sinTheta *
                (static_cast<double>(InInput.Delta.Numerator) / static_cast<double>(InInput.Delta.Denominator))};
            result.X = magnitude * hx / hLength;
            result.Y = magnitude * hy / hLength;
            result.Valid = true;
            return result;
        }

        [[nodiscard]] double ExternalYawImpulse(const StepInput& InInput) noexcept
        {
            double forwardX{InInput.FacingDirX};
            double forwardY{InInput.FacingDirY};
            const double length{std::sqrt(forwardX * forwardX + forwardY * forwardY)};
            if (length > 1.0e-9)
            {
                forwardX /= length;
                forwardY /= length;
            }
            else
            {
                forwardX = 1.0;
                forwardY = 0.0;
            }
            // L frame: right = (-forwardY, forwardX).
            const double rightX{-forwardY};
            const double rightY{forwardX};
            const double leverForward{InInput.ExternalOffset.X};
            const double leverRight{InInput.ExternalOffset.Y};
            return leverForward * (InInput.ExternalImpulse.X * rightX + InInput.ExternalImpulse.Y * rightY) -
                   leverRight * (InInput.ExternalImpulse.X * forwardX + InInput.ExternalImpulse.Y * forwardY);
        }
    }  // namespace

    StepResult StepDrive(const StepInput& InInput) noexcept
    {
        StepResult result{};
        result.Step.State = InInput.State;
        result.Step.Working = InInput.Working;
        result.Plants = InInput.Plants;
        result.Memory = InInput.Memory;
        result.Facing.State = InInput.Facing;

        if (InInput.BankPtr == nullptr)
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::MissingBank);
            return result;
        }
        const Bank& bank{*InInput.BankPtr};
        if (InInput.BankPrevalidated != 0U)
        {
            if ((bank.Magic != BankMagic) || (bank.Format != BankFormat))
            {
                result.Flags |= static_cast<std::uint32_t>(StepFlag::InvalidBank);
                return result;
            }
        }
        else if (ValidateBank(bank).Flags != 0U)
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::InvalidBank);
            return result;
        }
        if (ValidateDirective(InInput.Directive) != DirectiveError::None)
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::InvalidDirective);
            return result;
        }

        double mass{Math::DequantizeMass(InInput.State.MassGram)};
        if (!(mass > 0.0))
        {
            mass = Math::DequantizeMass(bank.Character.Mass);
        }
        const double delta{Time::GetDeltaSeconds(InInput.Delta)};
        if (!(mass > 0.0) || !(delta > 0.0))
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::InvalidInput);
            return result;
        }
        if (!std::isfinite(InInput.SupportDuty) || (InInput.SupportDuty < 0.0) || (InInput.SupportDuty > 1.0))
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::InvalidInput);
            return result;
        }

        ResolvedRow rows[MaxLimbs]{};
        ResolveRows(bank, InInput.Directive, rows);
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            result.Rows[limb] = rows[limb];
        }

        PlantTickInput plantInput{};
        plantInput.Tick = InInput.Tick;
        plantInput.LoadedMask = BuildMask(InInput.Loads, false);
        plantInput.SlidingMask = BuildMask(InInput.Loads, true);
        plantInput.ReleaseValidMask = InInput.Directive.ReleaseValidMask;
        plantInput.SpeedMps = SpeedOf(InInput.State);
        plantInput.MassKilograms = mass;
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            plantInput.Rows[limb] = rows[limb];
            plantInput.ReleaseTick[limb] = InInput.Directive.ReleaseTick[limb];
            plantInput.StartShareQ16[limb] = InInput.PlantStartShareQ16[limb];
        }
        const PlantTickResult plantResult{AdvancePlants(InInput.Plants, plantInput)};
        result.Plants = plantResult.Set;
        result.CloseCount = std::min(plantResult.CloseCount, MaxLimbs);
        result.PlantFlags = plantResult.Flags;
        for (std::uint32_t closeIndex{0U}; closeIndex < result.CloseCount; ++closeIndex)
        {
            result.Closes[closeIndex] = plantResult.Closes[closeIndex];
        }

        const Media& media{bank.Media[std::min<std::uint32_t>(InInput.ActiveMedia, bank.MediaCount - 1U)]};

        BrakeInput brakeInput{};
        brakeInput.VelocityX = Physics::GetVelocity(InInput.State).X;
        brakeInput.VelocityY = Physics::GetVelocity(InInput.State).Y;
        brakeInput.MassKilograms = mass;
        brakeInput.DeltaSeconds = delta;
        brakeInput.GravityMps2 = media.GravityMps2;
        brakeInput.MovementHeld = InInput.MovementHeld;
        brakeInput.Primed = InInput.Memory.Primed;
        brakeInput.PrevMovementHeld = InInput.Memory.PrevMovementHeld;
        brakeInput.PrevIntentX = InInput.Memory.PrevIntentX;
        brakeInput.PrevIntentY = InInput.Memory.PrevIntentY;
        brakeInput.IntentX = InInput.IntentDirX;
        brakeInput.IntentY = InInput.IntentDirY;
        brakeInput.LoadedMask = plantInput.LoadedMask;
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            brakeInput.Loads[limb] = InInput.Loads[limb];
        }
        const BrakeResult brake{ComputeTransitionBrake(brakeInput)};

        const SlopeImpulse slope{ComputeSlope(InInput, media, mass)};
        if (slope.Valid)
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::SlopeGravity);
        }

        SupportInput supportInput{};
        supportInput.MassKilograms = mass;
        supportInput.GravityMps2 = media.GravityMps2;
        if (InInput.HasGroundNormal != 0U)
        {
            supportInput.NormalX = InInput.GroundNormalX;
            supportInput.NormalY = InInput.GroundNormalY;
            supportInput.NormalZ = InInput.GroundNormalZ;
        }
        supportInput.SupportDuty = InInput.SupportDuty;
        supportInput.MaxForceBodyWeights = bank.Character.MaxForceBodyWeights;
        supportInput.ForceRiseSeconds = bank.Character.ForceRiseSeconds;
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            supportInput.MaxLimbPowerWatts[limb] = InInput.MaxLimbPowerWatts[limb];
            supportInput.MaxLimbForceNewtons[limb] = InInput.MaxLimbForceNewtons[limb];
            supportInput.LimbForceRiseSeconds[limb] = InInput.LimbForceRiseSeconds[limb];
        }
        supportInput.BodySpeedMps = InInput.BodySpeedMps;
        supportInput.DeltaSeconds = delta;
        supportInput.PreviousForceNewtons = InInput.Memory.SupportForceNewtons;
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            const double driveX{static_cast<double>(plantResult.DriveX[limb]) * Math::ImpulseQuantum};
            const double driveY{static_cast<double>(plantResult.DriveY[limb]) * Math::ImpulseQuantum};
            supportInput.RowForceNewtons[limb] = std::sqrt(driveX * driveX + driveY * driveY) / delta;
            supportInput.Loads[limb] =
                (InInput.HasSupportLoads != 0U) ? InInput.SupportLoads[limb] : InInput.Loads[limb];
        }
        const SupportResult support{ComputeSupport(supportInput)};
        result.SupportForceNewtons = support.ForceNewtons;
        result.SupportTargetNewtons = support.TargetNewtons;
        if (HasSupportFlag(support.Flags, SupportFlag::Active))
        {
            result.SupportActive = 1U;
            result.Flags |= static_cast<std::uint32_t>(StepFlag::SupportAssist);
        }
        if (HasSupportFlag(support.Flags, SupportFlag::Limited))
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::SupportLimited);
        }

        ResolveInput resolveInput{};
        resolveInput.Plants = plantResult;
        resolveInput.VelocityX = brakeInput.VelocityX;
        resolveInput.VelocityY = brakeInput.VelocityY;
        resolveInput.FacingDirX = InInput.FacingDirX;
        resolveInput.FacingDirY = InInput.FacingDirY;
        resolveInput.MassKilograms = mass;
        resolveInput.DeltaSeconds = delta;
        resolveInput.GravityX = slope.X;
        resolveInput.GravityY = slope.Y;
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            resolveInput.Loads[limb] = InInput.Loads[limb];
            resolveInput.FrictionDemandQ16[limb] = rows[limb].FrictionQ16;
            resolveInput.BrakeX[limb] = brake.ImpulseX[limb];
            resolveInput.BrakeY[limb] = brake.ImpulseY[limb];
            resolveInput.SupportX[limb] = support.ImpulseX[limb];
            resolveInput.SupportY[limb] = support.ImpulseY[limb];
        }
        result.Drive = ResolveDrive(resolveInput);
        result.Ledger = result.Drive.Ledger;

        // The drive channel is a sustained impulse: a plant spreads its authored row over the
        // whole tick, so the position must take the trapezoid's half-tick share (0.5 * dv * dt)
        // instead of a tick-start kick (dv * dt). The integrator already carries that channel:
        // Physics::StepInput::SustainedImpulse adds dv = J/m to the velocity and lets the
        // position average the velocity before and after the step.
        //
        // Slope gravity is an acceleration over the whole tick, not an instantaneous impulse.
        // It must use the same sustained channel as the support that cancels it; otherwise the
        // velocity cancels while the position keeps a half-tick downhill bias every tick. The
        // brake and the external impulse remain true tick-start impulses.
        double instantX{result.Drive.BrakeX};
        double instantY{result.Drive.BrakeY};
        const double k0{0.5 * mass *
                        (brakeInput.VelocityX * brakeInput.VelocityX + brakeInput.VelocityY * brakeInput.VelocityY)};
        double forcedX{0.0};
        double forcedY{0.0};
        if (InInput.HasExternalImpulse != 0U)
        {
            forcedX = InInput.ExternalImpulse.X;
            forcedY = InInput.ExternalImpulse.Y;
            instantX += forcedX;
            instantY += forcedY;
            result.Flags |= static_cast<std::uint32_t>(StepFlag::External);
            if (InInput.ExternalOffset.Z != 0.0)
            {
                result.Flags |= static_cast<std::uint32_t>(StepFlag::OffsetIgnored);
            }
        }

        const double k3{k0 + result.Drive.KineticDeltaJoules};
        const double v4x{result.Drive.FinalVelocityX + forcedX / mass};
        const double v4y{result.Drive.FinalVelocityY + forcedY / mass};
        const double k4{0.5 * mass * (v4x * v4x + v4y * v4y)};
        BookWork(result.Ledger, EnergyRow::ForcedWork, k4 - k3);

        const double damping{media.LinearDragPerSecond * delta};
        const double v5x{damping > 0.0 ? v4x / (1.0 + damping) : v4x};
        const double v5y{damping > 0.0 ? v4y / (1.0 + damping) : v4y};
        const double k5{0.5 * mass * (v5x * v5x + v5y * v5y)};
        BookWork(result.Ledger, EnergyRow::DampingWork, k5 - k4);

        Physics::FixedStepInput fixed{};
        fixed.State = InInput.State;
        fixed.Working = InInput.Working;
        fixed.Delta = InInput.Delta;
        fixed.Impulse = Physics::ImpulseVector{instantX, instantY, 0.0};
        fixed.SustainedImpulse = Physics::ImpulseVector{
            result.Drive.DriveX + result.Drive.GravityX, result.Drive.DriveY + result.Drive.GravityY, 0.0};
        fixed.Medium.Gravity = 0.0;
        fixed.Medium.LinearDamping = media.LinearDragPerSecond;
        fixed.StepIndex = InInput.StepIndex;
        result.Step = Physics::FixedStep(fixed);

        const double finalSpeed{
            std::sqrt(Physics::GetVelocity(result.Step.State).X * Physics::GetVelocity(result.Step.State).X +
                      Physics::GetVelocity(result.Step.State).Y * Physics::GetVelocity(result.Step.State).Y)};
        const double kEnd{0.5 * mass * finalSpeed * finalSpeed};
        if (!IsEnergyClosed(result.Ledger, kEnd - k0))
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::ClosureMismatch);
            result.Ledger.Flags |= static_cast<std::uint32_t>(EnergyFlag::ClosureMismatch);
        }

        Locomotion::FacingProfile facingProfile{};
        facingProfile.TurnLatAccelMps2 = static_cast<double>(bank.Character.TurnLatAccelRaw) / 1024.0;
        facingProfile.PivotYawRateRadPerSec = Math::DequantizeYawRate(bank.Character.PivotYawRate);
        facingProfile.SpeedEpsilon = 0.05;
        Locomotion::FacingInput facingInput{};
        facingInput.State = InInput.Facing;
        facingInput.TurnRequest = InInput.TurnRequest;
        facingInput.SpeedMps = finalSpeed;
        facingInput.MassKilograms = mass;
        facingInput.DeltaSeconds = delta;
        facingInput.Mu = std::max(0.0, media.MuStatic);
        facingInput.Gravity = std::max(0.0, media.GravityMps2);
        facingInput.ExternalYawImpulse = InInput.HasExternalImpulse != 0U ? ExternalYawImpulse(InInput) : 0.0;
        facingInput.Profile = facingProfile;
        result.Facing = Locomotion::AdvanceFacing(facingInput);
        if (Locomotion::HasFacingFlag(result.Facing.Flags, Locomotion::FacingFlag::YawCapClipped))
        {
            result.Flags |= static_cast<std::uint32_t>(StepFlag::YawCapClipped);
        }

        result.Memory.PrevIntentX = InInput.IntentDirX;
        result.Memory.PrevIntentY = InInput.IntentDirY;
        result.Memory.SupportForceNewtons = support.ForceNewtons;
        result.Memory.PrevMovementHeld = InInput.MovementHeld;
        result.Memory.Primed = 1U;
        return result;
    }
}  // namespace Cbl::Kernel::Drive
