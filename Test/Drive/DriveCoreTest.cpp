// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveCoreTest.cpp
 * @brief Acceptance for the per-animation bank, directive, resolved row, plant, and fixed drive step.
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

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace
{
    using Cbl::Kernel::Drive::Bank;
    using Cbl::Kernel::Drive::BankFlag;
    using Cbl::Kernel::Drive::ComputeTransitionBrake;
    using Cbl::Kernel::Drive::CurveSampleCount;
    using Cbl::Kernel::Drive::Directive;
    using Cbl::Kernel::Drive::DirectiveError;
    using Cbl::Kernel::Drive::DirectiveFlag;
    using Cbl::Kernel::Drive::DriveMemory;
    using Cbl::Kernel::Drive::EnergyLedger;
    using Cbl::Kernel::Drive::EnergyRow;
    using Cbl::Kernel::Drive::IsEnergyClosed;
    using Cbl::Kernel::Drive::MakePlantSet;
    using Cbl::Kernel::Drive::MaxLimbs;
    using Cbl::Kernel::Drive::PlantSet;
    using Cbl::Kernel::Drive::ResolvedRow;
    using Cbl::Kernel::Drive::ResolveRows;
    using Cbl::Kernel::Drive::StepDrive;
    using Cbl::Kernel::Drive::StepFlag;
    using Cbl::Kernel::Drive::StepInput;
    using Cbl::Kernel::Drive::StepResult;
    using Cbl::Kernel::Drive::ValidateBank;
    using Cbl::Kernel::Drive::ValidateDirective;
    using Cbl::Kernel::Physics::CanonicalState;
    using Cbl::Kernel::Physics::GetVelocity;
    using Cbl::Kernel::Time::TickDelta;

    constexpr double Mass{80.0};

    [[nodiscard]] Bank MakeBank()
    {
        Bank bank{};
        bank.RowCount = 1U;
        bank.MediaCount = 1U;
        bank.Character.Mass = Cbl::Kernel::Math::QuantizeMass(Mass);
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
        for (std::uint32_t i = 0U; i < CurveSampleCount; ++i)
        {
            row.CurveSamples[i] = static_cast<std::int32_t>((i * 65536U) / (CurveSampleCount - 1U));
        }
        return bank;
    }

    [[nodiscard]] Directive MakeDirective()
    {
        Directive directive{};
        directive.Tick = 0U;
        directive.PlanId = 1U;
        directive.PlanValidFrom = 0U;
        directive.PlanValidTo = 50U;
        directive.ActiveCount = 1U;
        directive.LimbCount = 1U;
        directive.ContactValidMask = 1U;
        directive.ReleaseValidMask = 1U;
        directive.ReleaseTick[0] = 10U;
        directive.ActiveAnimId[0] = 1U;
        directive.ActiveWeightQ16[0] = 65535U;
        directive.ContactIndex[0] = 0U;
        directive.Flags = static_cast<std::uint16_t>(DirectiveFlag::Valid);
        return directive;
    }

    [[nodiscard]] CanonicalState MakeState()
    {
        Cbl::Kernel::Physics::CanonicalStateSpec spec{};
        spec.MassKilograms = Mass;
        return Cbl::Kernel::Physics::MakeCanonicalState(spec);
    }

    [[nodiscard]] StepResult RunDriveRow(double InForwardImpulse,
                                         double InRightImpulse,
                                         double InFacingX,
                                         double InFacingY)
    {
        Bank bank{MakeBank()};
        bank.Rows[0].ImpulseX =
            static_cast<std::int32_t>(std::llround(InForwardImpulse / Cbl::Kernel::Math::ImpulseQuantum));
        bank.Rows[0].ImpulseY =
            static_cast<std::int32_t>(std::llround(InRightImpulse / Cbl::Kernel::Math::ImpulseQuantum));
        StepInput input{};
        input.BankPtr = &bank;
        input.Directive = MakeDirective();
        input.Plants = MakePlantSet(1U);
        input.Delta = TickDelta{1U, 60U};
        input.State = MakeState();
        input.Loads[0].Loaded = 1U;
        input.Loads[0].NormalSumNewtons = Mass * 9.81;
        input.Loads[0].MuStatic = 1.0;
        input.Loads[0].MuKinetic = 1.0;
        input.MovementHeld = 1U;
        input.IntentDirX = 1.0;
        input.IntentMagnitude = 1.0;
        input.FacingDirX = InFacingX;
        input.FacingDirY = InFacingY;
        input.HasGroundNormal = 1U;
        input.GroundNormalZ = 1.0;
        StepResult result{};
        for (std::uint32_t tick{0U}; tick < 10U; ++tick)
        {
            input.Tick = tick;
            input.Directive.Tick = tick;
            input.Directive.ReleaseTick[0] = 10U;
            result = StepDrive(input);
            input.State = result.Step.State;
            input.Working = result.Step.Working;
            input.Plants = result.Plants;
            input.Memory = result.Memory;
            input.Facing = result.Facing.State;
            input.StepIndex = tick + 1U;
        }
        return result;
    }
}  // namespace

TEST(DriveCore, BankAndDirectiveValidate)
{
    const Bank bank{MakeBank()};
    EXPECT_EQ(ValidateBank(bank).Flags, 0U);
    const Directive directive{MakeDirective()};
    EXPECT_EQ(ValidateDirective(directive), DirectiveError::None);
}

TEST(DriveCore, ResolveRowsBlendsTheNet)
{
    const Bank bank{MakeBank()};
    const Directive directive{MakeDirective()};
    ResolvedRow rows[MaxLimbs]{};
    ResolveRows(bank, directive, rows);
    ASSERT_EQ(rows[0].Valid, 1U);
    EXPECT_EQ(rows[0].ContactIndex, 0U);
    EXPECT_EQ(rows[0].RowCount, 1U);
    EXPECT_NEAR(rows[0].NetImpulseX, 80 * 65536, 100);
    EXPECT_EQ(rows[0].OnsetTicks, 0U);
    EXPECT_EQ(rows[0].WindowTicks, 10U);
    EXPECT_NEAR(rows[0].CurveSamples[16], 65536, 1);
}

TEST(DriveCore, StepDriveDeliversTheNetOverTheWindow)
{
    const Bank bank{MakeBank()};
    Directive directive{MakeDirective()};
    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = directive;
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = MakeState();
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81;
    input.Loads[0].MuStatic = 1.0;
    input.Loads[0].MuKinetic = 1.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;

    for (std::uint32_t tick = 0U; tick < 10U; ++tick)
    {
        input.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.PlanValidFrom = 0U;
        input.Directive.PlanValidTo = 50U;
        input.Directive.ReleaseTick[0] = 10U;
        const auto result = StepDrive(input);
        ASSERT_EQ(result.Flags & static_cast<std::uint32_t>(StepFlag::InvalidBank), 0U);
        ASSERT_EQ(result.Flags & static_cast<std::uint32_t>(StepFlag::InvalidDirective), 0U);
        input.State = result.Step.State;
        input.Working = result.Step.Working;
        input.Plants = result.Plants;
        input.Memory = result.Memory;
        input.Facing = result.Facing.State;
        input.StepIndex = tick + 1U;
        input.Loads[0].Loaded = 1U;
    }

    const auto velocity = GetVelocity(input.State);
    EXPECT_NEAR(velocity.X, 80.0 / Mass, 0.02);
    EXPECT_NEAR(input.Plants.Limbs[0].RemainingX, 0, 1);
}

TEST(DriveCore, SeededPlantStartsAtTheCurveShare)
{
    const Bank bank{MakeBank()};
    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = MakeDirective();
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = MakeState();
    // The host enters at the speed the seeded share already delivered before the visible start.
    input.State = Cbl::Kernel::Physics::SetVelocity(input.State, Cbl::Kernel::Physics::VelocityVector{0.5, 0.0, 0.0});
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81;
    input.Loads[0].MuStatic = 100.0;
    input.Loads[0].MuKinetic = 100.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;
    // The identity curve delivers 80 N·s; the host already delivered the first half before the
    // visible start, so the plant must deliver only the remaining 40 N·s over the window.
    input.PlantStartShareQ16[0] = 32768U;
    double firstDrive{0.0};
    for (std::uint32_t tick{0U}; tick < 10U; ++tick)
    {
        input.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.ReleaseTick[0] = 10U;
        const StepResult result = StepDrive(input);
        if (tick == 0U)
        {
            firstDrive = result.Drive.DriveX;
        }
        input.State = result.Step.State;
        input.Working = result.Step.Working;
        input.Plants = result.Plants;
        input.Memory = result.Memory;
        input.Facing = result.Facing.State;
        input.StepIndex = tick + 1U;
    }
    EXPECT_NEAR(firstDrive, 4.0, 0.1);
    EXPECT_NEAR(GetVelocity(input.State).X, 1.0, 0.02);
    EXPECT_NEAR(input.Plants.Limbs[0].RemainingX, 0, 1);
}

TEST(DriveCore, NegativeTailDeliversTheGrossCurveAndTheNet)
{
    Bank bank{MakeBank()};
    auto& row = bank.Rows[0];
    row.ImpulseX = static_cast<std::int32_t>(80.0 / Cbl::Kernel::Math::ImpulseQuantum);
    // Rise to the gross lobe by sample 8, then brake back to a 0.5 net share.
    for (std::uint32_t i = 0U; i <= 8U; ++i)
    {
        row.CurveSamples[i] = static_cast<std::int32_t>(i * 8192U);
    }
    for (std::uint32_t i = 9U; i < CurveSampleCount; ++i)
    {
        row.CurveSamples[i] = 65536 - static_cast<std::int32_t>((i - 8U) * 4096U);
    }
    ASSERT_EQ(ValidateBank(bank).Flags, 0U);

    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = MakeDirective();
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = MakeState();
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81;
    input.Loads[0].MuStatic = 100.0;
    input.Loads[0].MuKinetic = 100.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;

    double smallest{0.0};
    for (std::uint32_t tick{0U}; tick < 10U; ++tick)
    {
        input.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.ReleaseTick[0] = 10U;
        const StepResult result = StepDrive(input);
        smallest = std::min(smallest, result.Drive.DriveX);
        input.State = result.Step.State;
        input.Working = result.Step.Working;
        input.Plants = result.Plants;
        input.Memory = result.Memory;
        input.Facing = result.Facing.State;
        input.StepIndex = tick + 1U;
    }

    // The gross lobe is 80 N·s and the net is 40 N·s.
    EXPECT_NEAR(GetVelocity(input.State).X, 0.5, 0.02);
    EXPECT_NEAR(input.Plants.Limbs[0].RemainingX, 0, 1);
    EXPECT_LT(smallest, 0.0);
}

TEST(DriveCore, CurveAboveTheNetKeepsDeliveringItsTail)
{
    Bank bank{MakeBank()};
    auto& row = bank.Rows[0];
    row.ImpulseX = static_cast<std::int32_t>(80.0 / Cbl::Kernel::Math::ImpulseQuantum);
    // The curve reaches the 0.5 net at sample 2, rises to the gross lobe, and brakes back to the
    // net. Reaching the net mid-window must not end delivery: the trailing reverse lobe still
    // leaves the plant.
    constexpr std::int32_t Samples[CurveSampleCount]{0,
                                                     32768,
                                                     32768,
                                                     40960,
                                                     49152,
                                                     57344,
                                                     65536,
                                                     65536,
                                                     65536,
                                                     57344,
                                                     49152,
                                                     40960,
                                                     32768,
                                                     32768,
                                                     32768,
                                                     32768,
                                                     32768};
    for (std::uint32_t index{0U}; index < CurveSampleCount; ++index)
    {
        row.CurveSamples[index] = Samples[index];
    }
    ASSERT_EQ(ValidateBank(bank).Flags, 0U);

    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = MakeDirective();
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = MakeState();
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81;
    input.Loads[0].MuStatic = 100.0;
    input.Loads[0].MuKinetic = 100.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;

    double smallest{0.0};
    double largest{0.0};
    for (std::uint32_t tick{0U}; tick < 10U; ++tick)
    {
        input.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.ReleaseTick[0] = 10U;
        const StepResult result = StepDrive(input);
        smallest = std::min(smallest, result.Drive.DriveX);
        largest = std::max(largest, result.Drive.DriveX);
        input.State = result.Step.State;
        input.Working = result.Step.Working;
        input.Plants = result.Plants;
        input.Memory = result.Memory;
        input.Facing = result.Facing.State;
        input.StepIndex = tick + 1U;
    }

    EXPECT_NEAR(GetVelocity(input.State).X, 0.5, 0.02);
    EXPECT_NEAR(input.Plants.Limbs[0].RemainingX, 0, 1);
    EXPECT_LT(smallest, 0.0);
    EXPECT_GT(largest, 0.0);
}

TEST(DriveCore, RowDirectionUsesTheLeftHandedRight)
{
    const auto velocity = [](const StepResult& InResult) { return GetVelocity(InResult.Step.State); };

    const auto forward = velocity(RunDriveRow(80.0, 0.0, 1.0, 0.0));
    EXPECT_NEAR(forward.X, 1.0, 0.02);
    EXPECT_NEAR(forward.Y, 0.0, 0.02);

    const auto right = velocity(RunDriveRow(0.0, 80.0, 1.0, 0.0));
    EXPECT_NEAR(right.X, 0.0, 0.02);
    EXPECT_NEAR(right.Y, 1.0, 0.02);

    const auto turnedForward = velocity(RunDriveRow(80.0, 0.0, 0.0, 1.0));
    EXPECT_NEAR(turnedForward.X, 0.0, 0.02);
    EXPECT_NEAR(turnedForward.Y, 1.0, 0.02);

    const auto turnedRight = velocity(RunDriveRow(0.0, 80.0, 0.0, 1.0));
    EXPECT_NEAR(turnedRight.X, -1.0, 0.02);
    EXPECT_NEAR(turnedRight.Y, 0.0, 0.02);
}

TEST(DriveCore, StrengthSupportCancelsSlopeGravity)
{
    constexpr double slopeTangent{0.33};
    const double normalLength{std::sqrt(1.0 + (slopeTangent * slopeTangent))};
    const double sine{slopeTangent / normalLength};
    const double cosine{1.0 / normalLength};
    const double delta{1.0 / 60.0};

    const auto step = [&](double InStrength)
    {
        Bank bank{MakeBank()};
        bank.Rows[0].ImpulseX = 0;
        bank.Rows[0].ImpulseY = 0;
        bank.Character.MaxForceBodyWeights = InStrength;
        bank.Character.ForceRiseSeconds = 0.0;

        StepInput input{};
        input.BankPtr = &bank;
        input.Directive = MakeDirective();
        input.Plants = MakePlantSet(1U);
        input.Delta = TickDelta{1U, 60U};
        input.State =
            Cbl::Kernel::Physics::SetVelocity(MakeState(), Cbl::Kernel::Physics::VelocityVector{1.0, 0.0, 0.0});
        input.Loads[0].Loaded = 1U;
        input.Loads[0].NormalSumNewtons = Mass * 9.81 * cosine;
        input.Loads[0].MuStatic = 1.0;
        input.Loads[0].MuKinetic = 1.0;
        input.MovementHeld = 1U;
        input.IntentDirX = 1.0;
        input.IntentMagnitude = 1.0;
        input.HasGroundNormal = 1U;
        input.GroundNormalX = -slopeTangent / normalLength;
        input.GroundNormalZ = cosine;
        input.SupportDuty = 1.0;
        return StepDrive(input);
    };

    const StepResult assisted{step(3.0)};
    EXPECT_NEAR(assisted.SupportForceNewtons, Mass * 9.81 * sine, 1.0);
    EXPECT_NEAR(assisted.Drive.SupportX, Mass * 9.81 * sine * delta, 0.05);
    // The row and the support are separate readouts: a host phase that splits the contact
    // impulse must consume the row, never the support that cancels this slope's gravity.
    EXPECT_NEAR(assisted.Drive.RowX, 0.0, 1.0e-9);
    EXPECT_NEAR(assisted.Drive.DriveX, assisted.Drive.SupportX, 0.05);
    EXPECT_NEAR(GetVelocity(assisted.Step.State).X, 1.0, 0.002);

    const StepResult unassisted{step(0.0)};
    EXPECT_NEAR(GetVelocity(unassisted.Step.State).X, 1.0 - (9.81 * sine * delta), 0.002);

    const StepResult weak{step(0.1)};
    EXPECT_NEAR(weak.SupportForceNewtons, Mass * 9.81 * 0.1, 1.0);
    EXPECT_LT(GetVelocity(weak.Step.State).X, 0.99);
    EXPECT_TRUE((weak.Flags & static_cast<std::uint32_t>(StepFlag::SupportLimited)) != 0U);
}

TEST(DriveCore, SlopeGravityUsesTheSustainedChannel)
{
    // A slope gravity impulse that cancels against support must cancel in position as well
    // as in velocity. When gravity is integrated as a tick-start impulse while support is
    // sustained, the body keeps a half-tick downhill displacement every tick with zero
    // velocity: the slope idle ratchet.
    constexpr double slopeTangent{0.33};
    const double normalLength{std::sqrt(1.0 + (slopeTangent * slopeTangent))};
    const double sine{slopeTangent / normalLength};
    const double cosine{1.0 / normalLength};
    constexpr double delta{1.0 / 60.0};

    const auto step = [&](double InStrength)
    {
        Bank bank{MakeBank()};
        bank.Rows[0].ImpulseX = 0;
        bank.Rows[0].ImpulseY = 0;
        bank.Character.MaxForceBodyWeights = InStrength;
        bank.Character.ForceRiseSeconds = 0.0;

        StepInput input{};
        input.BankPtr = &bank;
        input.Directive = MakeDirective();
        input.Plants = MakePlantSet(1U);
        input.Delta = TickDelta{1U, 60U};
        input.State = MakeState();
        input.Loads[0].Loaded = 1U;
        input.Loads[0].NormalSumNewtons = Mass * 9.81 * cosine;
        input.Loads[0].MuStatic = 1.0;
        input.Loads[0].MuKinetic = 1.0;
        input.MovementHeld = 0U;
        input.HasGroundNormal = 1U;
        input.GroundNormalX = -slopeTangent / normalLength;
        input.GroundNormalZ = cosine;
        input.SupportDuty = 1.0;
        return StepDrive(input);
    };

    const StepResult falling{step(0.0)};
    const double fallingVelocity{Cbl::Kernel::Physics::GetVelocity(falling.Step.State).X};
    const double fallingPosition{Cbl::Kernel::Math::DequantizePosition(falling.Step.State.PositionX)};
    EXPECT_NEAR(fallingVelocity, -9.81 * sine * delta, 1.0e-3);
    // Sustained gravity takes the trapezoid's half-tick share, not the full-tick kick.
    // The position is quantized to 1/4096 m, so allow one position quantum of rounding;
    // an instantaneous gravity channel would be a full tick away (about 5e-4 m).
    EXPECT_NEAR(fallingPosition, 0.5 * fallingVelocity * delta, 1.0e-4);

    const StepResult supported{step(3.0)};
    EXPECT_NEAR(Cbl::Kernel::Physics::GetVelocity(supported.Step.State).X, 0.0, 1.0e-3);
    EXPECT_NEAR(Cbl::Kernel::Math::DequantizePosition(supported.Step.State.PositionX), 0.0, 1.0e-5)
        << "support and gravity must cancel in position, not only in velocity";
}

TEST(DriveCore, StrengthPowerCapsTheSupportForce)
{
    constexpr double slopeTangent{0.33};
    const double normalLength{std::sqrt(1.0 + (slopeTangent * slopeTangent))};
    const double cosine{1.0 / normalLength};

    Bank bank{MakeBank()};
    bank.Rows[0].ImpulseX = 0;
    bank.Rows[0].ImpulseY = 0;
    bank.Character.MaxForceBodyWeights = 3.0;
    bank.Character.ForceRiseSeconds = 0.0;

    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = MakeDirective();
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = Cbl::Kernel::Physics::SetVelocity(MakeState(), Cbl::Kernel::Physics::VelocityVector{1.0, 0.0, 0.0});
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81 * cosine;
    input.Loads[0].MuStatic = 1.0;
    input.Loads[0].MuKinetic = 1.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalX = -slopeTangent / normalLength;
    input.GroundNormalZ = cosine;
    input.SupportDuty = 1.0;
    input.MaxLimbPowerWatts[0] = 100.0;
    input.MaxLimbPowerWatts[1] = 100.0;
    input.BodySpeedMps = 1.0;

    const StepResult result{StepDrive(input)};
    EXPECT_NEAR(result.SupportForceNewtons, 100.0, 0.1);
    EXPECT_TRUE((result.Flags & static_cast<std::uint32_t>(StepFlag::SupportLimited)) != 0U);
}
TEST(DriveCore, StrengthRiseTimeRampsTheSupportForce)
{
    constexpr double slopeTangent{0.33};
    const double normalLength{std::sqrt(1.0 + (slopeTangent * slopeTangent))};
    const double sine{slopeTangent / normalLength};
    const double cosine{1.0 / normalLength};

    Bank bank{MakeBank()};
    bank.Rows[0].ImpulseX = 0;
    bank.Rows[0].ImpulseY = 0;
    bank.Character.MaxForceBodyWeights = 3.0;
    bank.Character.ForceRiseSeconds = 0.08;

    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = MakeDirective();
    input.Plants = MakePlantSet(1U);
    input.Delta = TickDelta{1U, 60U};
    input.State = Cbl::Kernel::Physics::SetVelocity(MakeState(), Cbl::Kernel::Physics::VelocityVector{1.0, 0.0, 0.0});
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81 * cosine;
    input.Loads[0].MuStatic = 1.0;
    input.Loads[0].MuKinetic = 1.0;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalX = -slopeTangent / normalLength;
    input.GroundNormalZ = cosine;
    input.SupportDuty = 1.0;

    const StepResult first{StepDrive(input)};
    EXPECT_GT(first.SupportForceNewtons, 0.0);
    EXPECT_LT(first.SupportForceNewtons, Mass * 9.81 * sine);
    EXPECT_NEAR(first.SupportForceNewtons, Mass * 9.81 * sine * (1.0 / 60.0) / (0.08 + (1.0 / 60.0)), 1.0);

    input.State = first.Step.State;
    input.Working = first.Step.Working;
    input.Plants = first.Plants;
    input.Memory = first.Memory;
    input.Facing = first.Facing.State;
    input.Tick = 1U;
    input.Directive.Tick = 1U;
    const StepResult second{StepDrive(input)};
    EXPECT_GT(second.SupportForceNewtons, first.SupportForceNewtons);
}
TEST(DriveCore, TransitionBrakeIsCappedAndDistributed)
{
    Cbl::Kernel::Drive::BrakeInput input{};
    input.VelocityX = 8.0;
    input.MassKilograms = Mass;
    input.DeltaSeconds = 1.0 / 60.0;
    input.GravityMps2 = 9.81;
    input.MovementHeld = 0U;
    input.Loads[0].NormalSumNewtons = Mass * 9.81;
    input.Loads[0].Loaded = 1U;
    input.LoadedMask = 1U;
    const auto result = ComputeTransitionBrake(input);
    EXPECT_TRUE((result.Flags & static_cast<std::uint32_t>(Cbl::Kernel::Drive::BrakeFlag::NoInput)) != 0U);
    EXPECT_NEAR(result.TotalDropMps, 9.81 / 60.0, 1.0e-9);
    EXPECT_NEAR(result.ImpulseX[0], -Mass * (9.81 / 60.0), 1.0e-9);
    EXPECT_NEAR(result.ImpulseY[0], 0.0, 1.0e-12);
}
