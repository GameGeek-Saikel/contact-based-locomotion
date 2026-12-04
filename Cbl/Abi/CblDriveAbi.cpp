// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblDriveAbi.cpp
 * @brief C boundary for the per-animation drive core.
 */

#include <Cbl/Abi/CblDriveAbi.h>

#include <algorithm>
#include <cstring>
#include <type_traits>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Step.h>

namespace
{
    using Cbl::Kernel::Contacts::PlantLoad;
    using Cbl::Kernel::Drive::Bank;
    using Cbl::Kernel::Drive::Directive;
    using Cbl::Kernel::Drive::DriveMemory;
    using Cbl::Kernel::Drive::MakePlantSet;
    using Cbl::Kernel::Drive::MaxLimbs;
    using Cbl::Kernel::Drive::PlantSet;
    using Cbl::Kernel::Drive::StepDrive;
    using Cbl::Kernel::Drive::StepFlag;
    using Cbl::Kernel::Drive::StepInput;
    using Cbl::Kernel::Drive::StepResult;
    using Cbl::Kernel::Locomotion::FacingState;
    using Cbl::Kernel::Physics::CanonicalState;
    using Cbl::Kernel::Physics::FixedWorkingState;

    static_assert(sizeof(CblCanonicalState) == sizeof(CanonicalState),
                  "the C canonical state mirrors the kernel state");
    static_assert(sizeof(CblFixedWorkingState) == sizeof(FixedWorkingState),
                  "the C fixed working state mirrors the kernel");
    static_assert(sizeof(CblDriveLoad) == sizeof(PlantLoad), "the C load mirrors the kernel load");
    static_assert(CBL_DRIVE_PLANT_SET_BYTES >= sizeof(PlantSet), "the C plant blob is large enough");
    static_assert(CBL_DRIVE_MEMORY_BYTES >= sizeof(DriveMemory), "the C memory blob is large enough");
    static_assert(CBL_DRIVE_FACING_BYTES >= sizeof(FacingState), "the C facing blob is large enough");

    [[nodiscard]] Directive ToDirective(const CblDriveDirective& InDirective) noexcept
    {
        Directive directive{};
        directive.Tick = InDirective.Tick;
        directive.PlanId = InDirective.PlanId;
        directive.PlanValidFrom = InDirective.PlanValidFrom;
        directive.PlanValidTo = InDirective.PlanValidTo;
        directive.LeaseTicks = InDirective.LeaseTicks;
        directive.ActiveCount = InDirective.ActiveCount;
        directive.LimbCount = InDirective.LimbCount;
        directive.ContactValidMask = InDirective.ContactValidMask;
        directive.ReleaseValidMask = InDirective.ReleaseValidMask;
        directive.Flags = InDirective.Flags;
        for (std::uint32_t index{0U}; index < CBL_DRIVE_MAX_ACTIVE_ANIMS; ++index)
        {
            directive.ActiveAnimId[index] = InDirective.ActiveAnimId[index];
            directive.ActiveWeightQ16[index] = InDirective.ActiveWeightQ16[index];
        }
        for (std::uint32_t limb{0U}; limb < CBL_DRIVE_MAX_LIMBS; ++limb)
        {
            directive.ContactIndex[limb] = InDirective.ContactIndex[limb];
            directive.ReleaseTick[limb] = InDirective.ReleaseTick[limb];
        }
        return directive;
    }

}  // namespace

extern "C"
{
    uint32_t CBL_CALL cbl_drive_bank_bytes(void)
    {
        return static_cast<uint32_t>(sizeof(Bank));
    }

    CblStatus CBL_CALL cbl_drive_bank_validate(const void* bank, uint32_t size)
    {
        if (bank == nullptr)
        {
            return CblStatus_NullArgument;
        }
        if (size < sizeof(Bank))
        {
            return CblStatus_BufferTooSmall;
        }
        Bank local{};
        std::memcpy(&local, bank, sizeof(Bank));
        return Cbl::Kernel::Drive::ValidateBank(local).Flags == 0U ? CblStatus_Ok : CblStatus_InvalidArgument;
    }

    uint32_t CBL_CALL cbl_drive_plant_set_bytes(void)
    {
        return static_cast<uint32_t>(sizeof(PlantSet));
    }

    CblStatus CBL_CALL cbl_drive_plant_set_init(void* plants, uint32_t size, uint32_t limb_count)
    {
        if (plants == nullptr)
        {
            return CblStatus_NullArgument;
        }
        if (size < sizeof(PlantSet))
        {
            return CblStatus_BufferTooSmall;
        }
        if (limb_count > MaxLimbs)
        {
            return CblStatus_CountOutOfRange;
        }
        const PlantSet set{MakePlantSet(limb_count)};
        std::memcpy(plants, &set, sizeof(PlantSet));
        return CblStatus_Ok;
    }

    CblStatus CBL_CALL cbl_drive_step(const CblDriveCoreInput* input, CblDriveCoreResult* output)
    {
        if ((input == nullptr) || (output == nullptr))
        {
            return CblStatus_NullArgument;
        }
        if (input->StructSize < sizeof(CblDriveCoreInput))
        {
            return CblStatus_StructSizeMismatch;
        }
        if (output->StructSize < sizeof(CblDriveCoreResult))
        {
            return CblStatus_StructSizeMismatch;
        }
        if ((input->Bank == nullptr) || (input->BankSize < sizeof(Bank)))
        {
            return CblStatus_InvalidArgument;
        }

        Bank bank{};
        std::memcpy(&bank, input->Bank, sizeof(Bank));
        if (Cbl::Kernel::Drive::ValidateBank(bank).Flags != 0U)
        {
            return CblStatus_InvalidArgument;
        }

        PlantSet plants{};
        std::memcpy(&plants, input->Plants, sizeof(PlantSet));
        DriveMemory memory{};
        std::memcpy(&memory, input->Memory, sizeof(DriveMemory));
        FacingState facing{};
        std::memcpy(&facing, input->Facing, sizeof(FacingState));

        StepInput step{};
        std::memcpy(&step.State, &input->State, sizeof(CanonicalState));
        std::memcpy(&step.Working, &input->Working, sizeof(FixedWorkingState));
        step.BankPtr = &bank;
        step.Directive = ToDirective(input->Directive);
        step.Plants = plants;
        step.Memory = memory;
        step.Facing = facing;
        for (std::uint32_t limb{0U}; limb < CBL_DRIVE_MAX_LIMBS; ++limb)
        {
            step.Loads[limb].NormalSumNewtons = input->Loads[limb].NormalSumNewtons;
            step.Loads[limb].MuStatic = input->Loads[limb].MuStatic;
            step.Loads[limb].MuKinetic = input->Loads[limb].MuKinetic;
            step.Loads[limb].Loaded = input->Loads[limb].Loaded;
            step.Loads[limb].Sliding = input->Loads[limb].Sliding;
        }
        step.IntentDirX = input->Intent.DirectionX;
        step.IntentDirY = input->Intent.DirectionY;
        step.FacingDirX = input->Intent.FacingDirX;
        step.FacingDirY = input->Intent.FacingDirY;
        step.IntentMagnitude = input->Intent.Magnitude;
        step.TurnRequest = input->Intent.TurnRequest;
        step.MovementHeld = input->Intent.MovementHeld;
        step.HasGroundNormal = input->Intent.HasGroundNormal;
        step.HasExternalImpulse = input->Intent.HasExternalImpulse;
        step.ActiveMedia = input->Intent.ActiveMedia;
        step.Tick = input->Intent.Tick;
        step.GroundNormalX = input->Intent.GroundNormalX;
        step.GroundNormalY = input->Intent.GroundNormalY;
        step.GroundNormalZ = input->Intent.GroundNormalZ;
        step.SupportDuty = input->Intent.SupportDuty;
        step.ExternalImpulse = Cbl::Kernel::Physics::ImpulseVector{
            input->Intent.ExternalImpulseX, input->Intent.ExternalImpulseY, input->Intent.ExternalImpulseZ};
        step.ExternalOffset = Cbl::Kernel::Physics::ImpulseVector{
            input->Intent.ExternalOffsetX, input->Intent.ExternalOffsetY, input->Intent.ExternalOffsetZ};
        step.StepIndex = input->Intent.StepIndex;
        step.Delta = Cbl::Kernel::Time::TickDelta{input->Intent.DeltaNumerator, input->Intent.DeltaDenominator};

        const StepResult result{StepDrive(step)};
        if ((result.Flags & static_cast<std::uint32_t>(StepFlag::InvalidBank)) != 0U ||
            (result.Flags & static_cast<std::uint32_t>(StepFlag::InvalidDirective)) != 0U ||
            (result.Flags & static_cast<std::uint32_t>(StepFlag::InvalidInput)) != 0U)
        {
            return CblStatus_InvalidArgument;
        }

        output->StructSize = sizeof(CblDriveCoreResult);
        std::memcpy(&output->State, &result.Step.State, sizeof(CanonicalState));
        std::memcpy(&output->Working, &result.Step.Working, sizeof(FixedWorkingState));
        output->Applied = input->Directive;
        std::memcpy(output->Plants, &result.Plants, sizeof(PlantSet));
        std::memcpy(output->Memory, &result.Memory, sizeof(DriveMemory));
        std::memcpy(output->Facing, &result.Facing.State, sizeof(FacingState));
        output->CloseCount = std::min(result.CloseCount, static_cast<std::uint32_t>(CBL_DRIVE_MAX_LIMBS));
        output->PlantFlags = result.PlantFlags;
        for (std::uint32_t closeIndex{0U}; closeIndex < output->CloseCount; ++closeIndex)
        {
            CblDriveClose& close{output->Closes[closeIndex]};
            close = CblDriveClose{};
            close.Limb = result.Closes[closeIndex].Limb;
            close.Flags = result.Closes[closeIndex].Flags;
            close.PlantId = result.Closes[closeIndex].PlantId;
            close.ShortfallX = result.Closes[closeIndex].ShortfallX;
            close.ShortfallY = result.Closes[closeIndex].ShortfallY;
            close.ShortfallZ = result.Closes[closeIndex].ShortfallZ;
            close.TransmissionQ16 = result.Closes[closeIndex].TransmissionQ16;
        }
        for (std::uint32_t limb{0U}; limb < CBL_DRIVE_MAX_LIMBS; ++limb)
        {
            CblDriveLimbSummary& summary{output->Limbs[limb]};
            summary = CblDriveLimbSummary{};
            summary.PlantId = result.Drive.Limbs[limb].PlantId;
            summary.LimbChannel = result.Drive.Limbs[limb].LimbChannel;
            summary.ContactIndex = result.Drive.Limbs[limb].ContactIndex;
            summary.Enabled = result.Plants.Limbs[limb].Enabled;
            summary.Flags = static_cast<uint8_t>(result.Drive.Limbs[limb].Flags);
            summary.LimbClock = result.Drive.Limbs[limb].LimbClock;
            summary.Remaining = result.Drive.Limbs[limb].Remaining;
            summary.Delivered = result.Drive.Limbs[limb].Delivered;
            summary.NormalLoadRaw = result.Drive.Limbs[limb].NormalLoadRaw;
            summary.Traction = result.Drive.Limbs[limb].Traction;
            summary.SupportForceRaw = result.Drive.Limbs[limb].SupportForceRaw;
            summary.Lambda = result.Drive.Limbs[limb].Lambda;
            summary.TransmissionQ16 = result.Drive.Limbs[limb].TransmissionQ16;
        }
        output->Ledger.ActuatorWorkIn = result.Ledger.ActuatorWorkIn;
        output->Ledger.GravityWork = result.Ledger.GravityWork;
        output->Ledger.ContactWork = result.Ledger.ContactWork;
        output->Ledger.BrakeWork = result.Ledger.BrakeWork;
        output->Ledger.FrictionDissipation = result.Ledger.FrictionDissipation;
        output->Ledger.ContactImpactLoss = result.Ledger.ContactImpactLoss;
        output->Ledger.ForcedWork = result.Ledger.ForcedWork;
        output->Ledger.DampingWork = result.Ledger.DampingWork;
        output->Ledger.RegenStored = result.Ledger.RegenStored;
        output->Ledger.RegenWorkIn = result.Ledger.RegenWorkIn;
        output->Ledger.LiftWork = result.Ledger.LiftWork;
        output->Ledger.LiftActuatorBudget = result.Ledger.LiftActuatorBudget;
        output->Ledger.Flags = result.Ledger.Flags;
        output->SupportForceNewtons = result.SupportForceNewtons;
        output->SupportTargetNewtons = result.SupportTargetNewtons;
        output->Flags = result.Flags;
        return CblStatus_Ok;
    }
}
