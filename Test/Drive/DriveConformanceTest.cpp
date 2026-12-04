// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveConformanceTest.cpp
 * @brief G1-G13 and G15 fixtures for the per-animation drive core.
 */

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Curve.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Energy.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/ResolvedRow.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Drive/TransitionBrake.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Quanta.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>

namespace
{
    using namespace Cbl::Kernel::Drive;
    using Cbl::Kernel::Physics::CanonicalState;
    using Cbl::Kernel::Physics::GetVelocity;
    using Cbl::Kernel::Time::TickDelta;

    constexpr double Mass{80.0};
    constexpr double Gravity{9.81};
    constexpr double DeltaSeconds{1.0 / 60.0};

    [[nodiscard]] Bank MakeBank(double InImpulse0,
                                double InImpulse1,
                                std::uint16_t InStance = 10U,
                                std::uint16_t InOnset = 0U)
    {
        Bank bank{};
        bank.RowCount = 2U;
        bank.MediaCount = 1U;
        bank.Character.Mass = Cbl::Kernel::Math::QuantizeMass(Mass);
        bank.Character.TurnLatAccelRaw = static_cast<std::int32_t>(std::llround(3.5 * 1024.0));
        bank.Character.PivotYawRate = Cbl::Kernel::Math::QuantizeYawRate(2.5);
        bank.Media[0].GravityMps2 = Gravity;
        bank.Media[0].MuStatic = 1.0;
        bank.Media[0].MuKinetic = 1.0;
        const auto fill = [&](Row& InRow, std::uint32_t InLimb, double InImpulse)
        {
            InRow.AnimId = 1U;
            InRow.PartId = 1U;
            InRow.LimbChannel = static_cast<std::uint8_t>(InLimb);
            InRow.ContactIndex = 0U;
            InRow.StanceTicks = InStance;
            InRow.OnsetTicks = InOnset;
            InRow.ImpulseX = static_cast<std::int32_t>(std::llround(InImpulse / Cbl::Kernel::Math::ImpulseQuantum));
            InRow.FrictionQ16 = 65536U;
            for (std::uint32_t index{0U}; index < CurveSampleCount; ++index)
            {
                InRow.CurveSamples[index] = static_cast<std::int32_t>((index * 65536U) / (CurveSampleCount - 1U));
            }
        };
        fill(bank.Rows[0], 0U, InImpulse0);
        fill(bank.Rows[1], 1U, InImpulse1);
        return bank;
    }

    [[nodiscard]] Directive MakeDirective(std::uint32_t InLimbCount = 1U, std::uint32_t InRelease = 10U)
    {
        Directive directive{};
        directive.Tick = 0U;
        directive.PlanId = 1U;
        directive.PlanValidFrom = 0U;
        directive.PlanValidTo = 50U;
        directive.ActiveCount = 1U;
        directive.LimbCount = static_cast<std::uint8_t>(InLimbCount);
        directive.ContactValidMask = static_cast<std::uint8_t>((1U << InLimbCount) - 1U);
        directive.ReleaseValidMask = static_cast<std::uint8_t>((1U << InLimbCount) - 1U);
        directive.ActiveAnimId[0] = 1U;
        directive.ActiveWeightQ16[0] = 65535U;
        for (std::uint32_t limb{0U}; limb < InLimbCount; ++limb)
        {
            directive.ContactIndex[limb] = 0U;
            directive.ReleaseTick[limb] = InRelease;
        }
        directive.Flags = static_cast<std::uint16_t>(DirectiveFlag::Valid);
        return directive;
    }

    [[nodiscard]] StepInput MakeInput(
        const Bank& InBank, const Directive& InDirective, double InMass, double InMu, double InNormalPerLimb)
    {
        Cbl::Kernel::Physics::CanonicalStateSpec spec{};
        spec.MassKilograms = InMass;
        StepInput input{};
        input.BankPtr = &InBank;
        input.Directive = InDirective;
        input.Plants = MakePlantSet(InDirective.LimbCount);
        input.State = Cbl::Kernel::Physics::MakeCanonicalState(spec);
        input.Delta = TickDelta{1U, 60U};
        input.MovementHeld = 1U;
        input.IntentDirX = 1.0;
        input.FacingDirX = 1.0;
        input.IntentMagnitude = 1.0;
        input.HasGroundNormal = 1U;
        input.GroundNormalZ = 1.0;
        for (std::uint32_t limb{0U}; limb < input.Directive.LimbCount; ++limb)
        {
            input.Loads[limb].Loaded = 1U;
            input.Loads[limb].NormalSumNewtons = InNormalPerLimb;
            input.Loads[limb].MuStatic = InMu;
            input.Loads[limb].MuKinetic = InMu;
        }
        return input;
    }

    [[nodiscard]] StepResult RunTicks(const Bank& InBank,
                                      Directive InDirective,
                                      std::uint32_t InTicks,
                                      double InMass = Mass,
                                      double InMu = 1.0,
                                      double InNormalPerLimb = Mass * Gravity,
                                      std::uint32_t InDropTick = 0xFFFFFFFFU)
    {
        StepInput input{MakeInput(InBank, InDirective, InMass, InMu, InNormalPerLimb)};
        StepResult result{};
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            input.Tick = tick;
            InDirective.Tick = tick;
            Directive tickDirective{InDirective};
            for (std::uint32_t limb{0U}; limb < tickDirective.LimbCount; ++limb)
            {
                const std::uint8_t bit{static_cast<std::uint8_t>(1U << limb)};
                if (((tickDirective.ReleaseValidMask & bit) != 0U) && (tickDirective.ReleaseTick[limb] <= tick))
                {
                    tickDirective.ReleaseValidMask = static_cast<std::uint8_t>(tickDirective.ReleaseValidMask & ~bit);
                }
            }
            input.Directive = tickDirective;
            for (std::uint32_t limb{0U}; limb < input.Directive.LimbCount; ++limb)
            {
                input.Loads[limb].Loaded = (tick == InDropTick) ? 0U : 1U;
            }
            result = StepDrive(input);
            input.State = result.Step.State;
            input.Working = result.Step.Working;
            input.Plants = result.Plants;
            input.Memory = result.Memory;
            input.Facing = result.Facing.State;
            input.StepIndex = tick + 1U;
            for (std::uint32_t limb{0U}; limb < input.Directive.LimbCount; ++limb)
            {
                input.Loads[limb].Loaded = ((tick + 1U) == InDropTick) ? 0U : 1U;
            }
        }
        return result;
    }

    [[nodiscard]] double Speed(const StepResult& InResult)
    {
        const auto velocity{GetVelocity(InResult.Step.State)};
        return std::sqrt(velocity.X * velocity.X + velocity.Y * velocity.Y);
    }
}  // namespace

TEST(DriveConformance, G1LoopBalance)
{
    const Bank bank{MakeBank(40.0, -40.0)};
    const Directive directive{MakeDirective(2U)};
    ResolvedRow rows[MaxLimbs]{};
    ResolveRows(bank, directive, rows);
    EXPECT_NEAR(rows[0].NetImpulseX + rows[1].NetImpulseX, 0.0, 2.0);
}

TEST(DriveConformance, G2NetTotalAndImpulseShort)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const StepResult complete{RunTicks(bank, MakeDirective(1U, 10U), 10U)};
    EXPECT_NEAR(Speed(complete), 1.0, 0.02);
    EXPECT_EQ(complete.Plants.Limbs[0].RemainingX, 0);

    const StepResult shortPlant{RunTicks(bank, MakeDirective(1U, 10U), 6U, Mass, 1.0, Mass * Gravity, 5U)};
    ASSERT_EQ(shortPlant.CloseCount, 1U);
    EXPECT_GT(shortPlant.Closes[0].ShortfallX, 0);
    EXPECT_TRUE(HasPlantFlag(shortPlant.Closes[0].Flags, PlantFlag::ImpulseShort));
}

TEST(DriveConformance, G3MassScaling)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const double slow{Speed(RunTicks(bank, MakeDirective(1U), 10U, 80.0))};
    const double fast{Speed(RunTicks(bank, MakeDirective(1U), 10U, 40.0))};
    EXPECT_NEAR(fast / slow, 2.0, 0.02);
}

TEST(DriveConformance, G4FrictionMonotonicity)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const double high{Speed(RunTicks(bank, MakeDirective(1U), 10U, Mass, 1.0, 100.0))};
    const double low{Speed(RunTicks(bank, MakeDirective(1U), 10U, Mass, 0.2, 100.0))};
    EXPECT_LE(low, high + 1.0e-6);
    EXPECT_LT(low, high);
}

TEST(DriveConformance, G5WindowIndependence)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const double narrow{Speed(RunTicks(bank, MakeDirective(1U, 10U), 10U))};
    const double wide{Speed(RunTicks(bank, MakeDirective(1U, 20U), 20U))};
    EXPECT_NEAR(narrow, wide, 0.02);
}

TEST(DriveConformance, G6Onset)
{
    const Bank bank{MakeBank(80.0, 0.0, 10U, 5U)};
    EXPECT_NEAR(Speed(RunTicks(bank, MakeDirective(1U, 10U), 5U, Mass, 1.0, 2000.0)), 0.0, 0.01);
    EXPECT_NEAR(Speed(RunTicks(bank, MakeDirective(1U, 10U), 10U, Mass, 1.0, 2000.0)), 1.0, 0.02);
}

TEST(DriveConformance, G7Release)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const double atRelease{Speed(RunTicks(bank, MakeDirective(1U, 10U), 10U))};
    const double afterRelease{Speed(RunTicks(bank, MakeDirective(1U, 10U), 11U))};
    EXPECT_NEAR(atRelease, afterRelease, 1.0e-6);
}

TEST(DriveConformance, G8Determinism)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const StepResult first{RunTicks(bank, MakeDirective(1U), 10U)};
    const StepResult second{RunTicks(bank, MakeDirective(1U), 10U)};
    EXPECT_EQ(std::memcmp(&first.Step.State, &second.Step.State, sizeof(CanonicalState)), 0);
    EXPECT_EQ(std::memcmp(&first.Plants, &second.Plants, sizeof(PlantSet)), 0);
    EXPECT_EQ(std::memcmp(&first.Ledger, &second.Ledger, sizeof(EnergyLedger)), 0);
}

TEST(DriveConformance, G11BrakeStopsAtOneG)
{
    double velocity{8.0};
    double distance{0.0};
    std::uint32_t ticks{0U};
    while ((velocity > 0.0) && (ticks < 240U))
    {
        BrakeInput input{};
        input.VelocityX = velocity;
        input.MassKilograms = Mass;
        input.DeltaSeconds = DeltaSeconds;
        input.GravityMps2 = Gravity;
        input.MovementHeld = 0U;
        input.Loads[0].Loaded = 1U;
        input.Loads[0].NormalSumNewtons = Mass * Gravity;
        input.LoadedMask = 1U;
        const BrakeResult brake{ComputeTransitionBrake(input)};
        const double previous{velocity};
        velocity += brake.ImpulseX[0] / Mass;
        distance += 0.5 * (previous + velocity) * DeltaSeconds;
        ++ticks;
    }
    EXPECT_GE(velocity, -1.0e-9);
    EXPECT_NEAR(static_cast<double>(ticks) * DeltaSeconds, 8.0 / Gravity, 0.05);
    EXPECT_NEAR(distance, (8.0 * 8.0) / (2.0 * Gravity), 0.20);
}

TEST(DriveConformance, G12EnergyClosure)
{
    const Bank bank{MakeBank(80.0, 0.0)};
    const StepResult result{RunTicks(bank, MakeDirective(1U), 1U)};
    const auto velocity{GetVelocity(result.Step.State)};
    const double finalKinetic{0.5 * Mass * (velocity.X * velocity.X + velocity.Y * velocity.Y)};
    EXPECT_TRUE(IsEnergyClosed(result.Ledger, finalKinetic));
    EXPECT_EQ(result.Flags & static_cast<std::uint32_t>(StepFlag::ClosureMismatch), 0U);
}

TEST(DriveConformance, G13MultiPlantBrake)
{
    BrakeInput input{};
    input.VelocityX = 8.0;
    input.MassKilograms = Mass;
    input.DeltaSeconds = DeltaSeconds;
    input.GravityMps2 = Gravity;
    input.MovementHeld = 0U;
    input.LoadedMask = 0xFFU;
    for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
    {
        input.Loads[limb].Loaded = 1U;
        input.Loads[limb].NormalSumNewtons = Mass * Gravity;
    }
    const BrakeResult brake{ComputeTransitionBrake(input)};
    double sumX{0.0};
    for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
    {
        EXPECT_LE(brake.ImpulseX[limb], 0.0);
        sumX += brake.ImpulseX[limb];
    }
    EXPECT_NEAR(-sumX / Mass, Gravity * DeltaSeconds, 1.0e-9);
    EXPECT_LE(-sumX, Mass * 8.0);
}

TEST(DriveConformance, G15SelectionDeterminism)
{
    Bank bank{MakeBank(80.0, 40.0)};
    bank.Rows[1].LimbChannel = 0U;
    bank.Rows[0].AnimId = 1U;
    bank.Rows[1].AnimId = 2U;
    Directive forward{MakeDirective(1U)};
    forward.ActiveCount = 2U;
    forward.ActiveAnimId[0] = 1U;
    forward.ActiveAnimId[1] = 2U;
    forward.ActiveWeightQ16[0] = 32768U;
    forward.ActiveWeightQ16[1] = 32768U;
    Directive reverse{forward};
    reverse.ActiveAnimId[0] = 2U;
    reverse.ActiveAnimId[1] = 1U;
    ResolvedRow first[MaxLimbs]{};
    ResolvedRow second[MaxLimbs]{};
    ResolveRows(bank, forward, first);
    ResolveRows(bank, reverse, second);
    EXPECT_NEAR(first[0].NetImpulseX, second[0].NetImpulseX, 2.0);
    for (std::uint32_t index{0U}; index < CurveSampleCount; ++index)
    {
        EXPECT_NEAR(first[0].CurveSamples[index], second[0].CurveSamples[index], 2);
    }
}

TEST(DriveConformance, ExternalOffsetUsesFacing)
{
    const Bank bank{MakeBank(0.0, 0.0)};
    Directive directive{MakeDirective(0U)};
    StepInput input{MakeInput(bank, directive, Mass, 1.0, 0.0)};
    input.HasExternalImpulse = 1U;
    input.ExternalImpulse = Cbl::Kernel::Physics::ImpulseVector{1.0, 0.0, 0.0};
    input.ExternalOffset = Cbl::Kernel::Physics::ImpulseVector{1.0, 0.0, 0.0};
    input.FacingDirX = 0.0;
    input.FacingDirY = 1.0;
    const StepResult sideOn{StepDrive(input)};
    // At +Y facing, the +X impulse acts at a forward lever and yaws toward -Z.
    EXPECT_LT(sideOn.Facing.State.Ledger.YawImpulseIn, 0);

    input.FacingDirX = 1.0;
    input.FacingDirY = 0.0;
    const StepResult forward{StepDrive(input)};
    EXPECT_EQ(forward.Facing.State.Ledger.YawImpulseIn, 0);
}
