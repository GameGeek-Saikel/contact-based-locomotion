// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblDriveAbiTest.cpp
 * @brief The C boundary drives the per-animation bank through the opaque plant blob.
 */

#include <Cbl/Abi/CblDriveAbi.h>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Curve.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Quanta.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

namespace
{
    [[nodiscard]] Cbl::Kernel::Drive::Bank MakeBank()
    {
        using namespace Cbl::Kernel::Drive;
        Bank bank{};
        bank.RowCount = 1U;
        bank.MediaCount = 1U;
        bank.Character.Mass = Cbl::Kernel::Math::QuantizeMass(80.0);
        bank.Media[0].GravityMps2 = 9.81;
        bank.Media[0].MuStatic = 1.0;
        bank.Media[0].MuKinetic = 1.0;
        auto& row = bank.Rows[0];
        row.AnimId = 1U;
        row.PartId = 1U;
        row.LimbChannel = 0U;
        row.ContactIndex = 0U;
        row.StanceTicks = 10U;
        row.OnsetTicks = 0U;
        row.ImpulseX = static_cast<std::int32_t>(80.0 / Cbl::Kernel::Math::ImpulseQuantum);
        row.FrictionQ16 = 65535U;
        for (std::uint32_t index = 0U; index < CurveSampleCount; ++index)
        {
            row.CurveSamples[index] = static_cast<std::int32_t>((index * 65536U) / (CurveSampleCount - 1U));
        }
        return bank;
    }
}  // namespace

TEST(CblDriveAbi, StepDrivesThroughTheC_Boundary)
{
    const Cbl::Kernel::Drive::Bank bank{MakeBank()};
    Cbl::Kernel::Physics::CanonicalStateSpec spec{};
    spec.MassKilograms = 80.0;

    CblDriveCoreInput input{};
    input.StructSize = sizeof(CblDriveCoreInput);
    const Cbl::Kernel::Physics::CanonicalState initial{Cbl::Kernel::Physics::MakeCanonicalState(spec)};
    std::memcpy(&input.State, &initial, sizeof(CblCanonicalState));
    input.Bank = &bank;
    input.BankSize = sizeof(bank);

    input.Directive.Tick = 0U;
    input.Directive.PlanId = 1U;
    input.Directive.PlanValidFrom = 0U;
    input.Directive.PlanValidTo = 50U;
    input.Directive.ActiveCount = 1U;
    input.Directive.LimbCount = 1U;
    input.Directive.ContactValidMask = 1U;
    input.Directive.ReleaseValidMask = 1U;
    input.Directive.ReleaseTick[0] = 10U;
    input.Directive.ActiveAnimId[0] = 1U;
    input.Directive.ActiveWeightQ16[0] = 65535U;
    input.Directive.ContactIndex[0] = 0U;
    input.Directive.Flags = 1U;

    ASSERT_EQ(cbl_drive_plant_set_init(input.Plants, sizeof(input.Plants), 1U), CblStatus_Ok);

    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = 80.0 * 9.81;
    input.Loads[0].MuStatic = 1.0;
    input.Loads[0].MuKinetic = 1.0;

    input.Intent.DirectionX = 1.0;
    input.Intent.FacingDirX = 1.0;
    input.Intent.FacingDirY = 0.0;
    input.Intent.Magnitude = 1.0;
    input.Intent.MovementHeld = 1U;
    input.Intent.HasGroundNormal = 1U;
    input.Intent.GroundNormalZ = 1.0;
    input.Intent.DeltaNumerator = 1U;
    input.Intent.DeltaDenominator = 60U;

    CblDriveCoreResult output{};
    output.StructSize = sizeof(CblDriveCoreResult);
    for (std::uint32_t tick = 0U; tick < 10U; ++tick)
    {
        input.Intent.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.PlanValidFrom = 0U;
        input.Directive.PlanValidTo = 50U;
        input.Directive.ReleaseTick[0] = 10U;
        const CblStatus status{cbl_drive_step(&input, &output)};
        ASSERT_EQ(status, CblStatus_Ok);
        input.State = output.State;
        input.Working = output.Working;
        std::memcpy(input.Plants, output.Plants, sizeof(input.Plants));
        std::memcpy(input.Memory, output.Memory, sizeof(input.Memory));
        std::memcpy(input.Facing, output.Facing, sizeof(input.Facing));
        input.Intent.StepIndex = tick + 1U;
        input.Loads[0].Loaded = 1U;
    }

    const double speed{static_cast<double>(input.State.Speed) / 65536.0};
    EXPECT_NEAR(speed, 1.0, 0.02);
    EXPECT_EQ(output.Flags & 0x40U, 0U);
}
