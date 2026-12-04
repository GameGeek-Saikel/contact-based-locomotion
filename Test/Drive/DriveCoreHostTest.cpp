// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveCoreHostTest.cpp
 * @brief End-to-end bake and step: authoring text -> DriveBank -> DriveDirective -> StepDrive.
 */

#include <Demo/Kit/Config/DriveBankLoader.h>

#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Quantization.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

namespace
{
    constexpr const char* ProfileText = R"TOML(
format = "cbl.profile"
[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2
[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset = 0.08
impulse = [157.0, 0.0, 0.0]
shape = [-0.0714, -0.1429, -0.2, 0.0308, 0.2231, 0.4154, 0.6077, 0.8]
)TOML";

    constexpr const char* BindingText = R"TOML(
format = "cbl.binding"
[anim.Walk_Fwd_Loop]
pattern_regime = "walk"
stride_m = 1.4
cadence_max_hz = 1.35
stance_window_s = 0.62
sole_point_count = 4
[anim.Walk_Fwd_Loop.part.left]
bone = "foot_l"
limb = 0
contact_indices = [0]
)TOML";

    constexpr const char* TuningText = R"TOML(
format = "cbl.tuning"
[tuning]
tick_rate_hz = 60
steps_per_second = 60
stop_speed_mps = 0.05
slip_limit_m = 0.08
max_step_height_m = 0.22
max_slope_cos = 0.7071067811865476
[medium.ground]
gravity_mps2 = 9.81
buoyancy = 0.0
linear_drag_per_s = 0.0
quadratic_drag_per_m = 0.0
mu_static = 0.9
mu_kinetic = 0.9
)TOML";
}  // namespace

TEST(DriveCoreHost, BakedBankDrivesTheBody)
{
    using namespace Cbl::Kernel::Drive;
    const auto loaded = Cbl::Demo::Config::LoadDriveBank(ProfileText, BindingText, TuningText);
    ASSERT_TRUE(loaded.Ok) << loaded.Error;
    ASSERT_EQ(loaded.Bank.RowCount, 1U);
    ASSERT_EQ(loaded.Bank.MediaCount, 1U);

    const Bank& bank = loaded.Bank;
    Directive directive{};
    directive.Tick = 0U;
    directive.PlanId = 1U;
    directive.PlanValidFrom = 0U;
    directive.PlanValidTo = 50U;
    directive.ActiveCount = 1U;
    directive.LimbCount = 1U;
    directive.ContactValidMask = 1U;
    directive.ReleaseValidMask = 1U;
    directive.ReleaseTick[0] = 38U;
    directive.ActiveAnimId[0] = bank.Rows[0].AnimId;
    directive.ActiveWeightQ16[0] = 65535U;
    directive.ContactIndex[0] = 0U;
    directive.Flags = static_cast<std::uint16_t>(DirectiveFlag::Valid);

    Cbl::Kernel::Physics::CanonicalStateSpec spec{};
    spec.MassKilograms = 80.0;
    Cbl::Kernel::Physics::CanonicalState state{Cbl::Kernel::Physics::MakeCanonicalState(spec)};

    StepInput input{};
    input.BankPtr = &bank;
    input.Directive = directive;
    input.Plants = MakePlantSet(1U);
    input.Delta = Cbl::Kernel::Time::TickDelta{1U, 60U};
    input.State = state;
    input.Loads[0].Loaded = 1U;
    input.Loads[0].NormalSumNewtons = 80.0 * 9.81;
    input.Loads[0].MuStatic = 0.9;
    input.Loads[0].MuKinetic = 0.9;
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;

    StepResult result{};
    for (std::uint32_t tick = 0U; tick < 38U; ++tick)
    {
        input.Tick = tick;
        input.Directive.Tick = tick;
        input.Directive.PlanValidFrom = 0U;
        input.Directive.PlanValidTo = 50U;
        input.Directive.ReleaseTick[0] = 38U;
        result = StepDrive(input);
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

    const auto velocity = Cbl::Kernel::Physics::GetVelocity(input.State);
    const double speed = std::sqrt(velocity.X * velocity.X + velocity.Y * velocity.Y);
    const double expected = (157.0 * 0.8) / 80.0;
    EXPECT_NEAR(speed, expected, 0.02);
    EXPECT_EQ(result.Plants.Limbs[0].RemainingX, 0);
    EXPECT_EQ(result.Flags & static_cast<std::uint32_t>(StepFlag::ClosureMismatch), 0U);
}
