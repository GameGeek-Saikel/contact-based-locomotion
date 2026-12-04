// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveBankLoaderTest.cpp
 * @brief Bake the three authoring documents into the per-animation bank.
 */

#include <Demo/Kit/Config/DriveBankLoader.h>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Quanta.h>

#include <gtest/gtest.h>

#include <cmath>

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

[external.explosion]
impulse = [-300.0, -120.0, 0.0]
offset = [0.0, -0.40, 0.0]
onset = 0.0
duration = 0.0
shape = [1.0]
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

TEST(DriveBankLoader, BakesThePerAnimationRow)
{
    const Cbl::Demo::Config::DriveBankLoadResult result{
        Cbl::Demo::Config::LoadDriveBank(ProfileText, BindingText, TuningText)};
    ASSERT_TRUE(result.Ok) << result.Error;
    EXPECT_EQ(result.Bank.RowCount, 1U);
    EXPECT_EQ(result.Bank.ExternalCount, 1U);
    EXPECT_EQ(result.Bank.MediaCount, 1U);

    const auto& row = result.Bank.Rows[0];
    EXPECT_EQ(row.AnimId, 1U);
    EXPECT_EQ(row.PartId, 1U);
    EXPECT_EQ(row.LimbChannel, 0U);
    EXPECT_EQ(row.ContactIndex, 0U);
    EXPECT_EQ(row.StanceTicks, 38U);
    EXPECT_EQ(row.OnsetTicks, 5U);
    EXPECT_EQ(row.ImpulseX, static_cast<std::int32_t>(std::llround(157.0 / Cbl::Kernel::Math::ImpulseQuantum)));
    EXPECT_EQ(row.ImpulseY, 0);
    EXPECT_EQ(row.ImpulseZ, 0);
    EXPECT_EQ(row.FrictionQ16, static_cast<std::uint32_t>(std::llround(0.59 * 65536.0)));
    EXPECT_EQ(row.CurveSamples[0], 0);
    EXPECT_NEAR(static_cast<double>(row.CurveSamples[Cbl::Kernel::Drive::MaxCurveIntervals]),
                static_cast<double>(std::llround(0.8 * 65536.0)),
                1.0);

    EXPECT_NEAR(Cbl::Kernel::Math::DequantizeMass(result.Bank.Character.Mass), 80.0, 1.0e-9);
    EXPECT_NEAR(result.Bank.Media[0].MuStatic, 0.9, 1.0e-12);
    EXPECT_EQ(result.Bank.Externals[0].OffsetY, static_cast<std::int32_t>(std::llround(-0.40 * 65536.0)));
}

TEST(DriveBankLoader, RemovedPowerBudgetKeyIsAnUnknownTuningKey)
{
    // The actuator power budget no longer exists; a project that still carries the key must fail
    // closed rather than being silently ignored.
    constexpr const char* Tuning = R"TOML(
format = "cbl.tuning"

[tuning]
tick_rate_hz = 60
steps_per_second = 60
power_budget_w = 2000.0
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
    const auto result = Cbl::Demo::Config::LoadDriveBank(ProfileText, BindingText, Tuning);
    EXPECT_FALSE(result.Ok);
    EXPECT_NE(result.Error.find("unknown key power_budget_w"), std::string::npos) << result.Error;
}

TEST(DriveBankLoader, BakesMultipleMediaInFileOrder)
{
    constexpr const char* tuning = R"TOML(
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
mu_static = 99999.0
mu_kinetic = 99999.0

[medium.dry_asphalt]
gravity_mps2 = 9.81
buoyancy = 0.0
linear_drag_per_s = 0.0
quadratic_drag_per_m = 0.0
mu_static = 0.9
mu_kinetic = 0.9

[medium.ice]
gravity_mps2 = 9.81
buoyancy = 0.0
linear_drag_per_s = 0.0
quadratic_drag_per_m = 0.0
mu_static = 0.1
mu_kinetic = 0.05
)TOML";
    const Cbl::Demo::Config::DriveBankLoadResult result{
        Cbl::Demo::Config::LoadDriveBank(ProfileText, BindingText, tuning)};
    ASSERT_TRUE(result.Ok) << result.Error;
    ASSERT_EQ(result.Bank.MediaCount, 3U);
    ASSERT_EQ(result.Media.size(), 3U);
    EXPECT_EQ(result.Media[0].Name, "ground");
    EXPECT_EQ(result.Media[1].Name, "dry_asphalt");
    EXPECT_EQ(result.Media[2].Name, "ice");
    EXPECT_DOUBLE_EQ(result.Bank.Media[0].MuStatic, 99999.0);
    EXPECT_DOUBLE_EQ(result.Bank.Media[1].MuStatic, 0.9);
    EXPECT_DOUBLE_EQ(result.Bank.Media[2].MuKinetic, 0.05);
}
TEST(DriveBankLoader, RejectsAProfileRowWithoutBinding)
{
    constexpr const char* MissingPart = R"TOML(
format = "cbl.profile"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

[anim."Walk_Fwd_Loop".right.0]
friction = 0.59
onset = 0.08
impulse = [157.0, 0.0, 0.0]
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBank(MissingPart, BindingText, TuningText);
    EXPECT_FALSE(result.Ok);
    EXPECT_NE(result.Error.find("part absent"), std::string::npos);
}

namespace
{
    constexpr const char* ProjectText = R"TOML(
format = "cbl.project"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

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

[anim."Walk_Fwd_Loop".bake]
pattern_regime = "walk"
stride_m = 1.4
cadence_max_hz = 1.35
stance_window_s = 0.62
sole_point_count = 4

[anim."Walk_Fwd_Loop".part.left]
bone = "foot_l"
limb = 0
contact_indices = [0]
)TOML";

    constexpr const char* ProfileWithoutCharacter = R"TOML(
format = "cbl.profile"

[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset = 0.08
impulse = [157.0, 0.0, 0.0]
shape = [-0.0714, -0.1429, -0.2, 0.0308, 0.2231, 0.4154, 0.6077, 0.8]

[external.explosion]
impulse = [-300.0, -120.0, 0.0]
offset = [0.0, -0.40, 0.0]
onset = 0.0
duration = 0.0
shape = [1.0]
)TOML";
}  // namespace

TEST(DriveBankLoader, BakesTheCharacterStrengthFromTheProfile)
{
    std::string profile{ProfileText};
    const std::string pivotLine{"pivot_rate = 143.2"};
    const std::size_t pivotAt{profile.find(pivotLine)};
    ASSERT_NE(pivotAt, std::string::npos);
    profile.replace(pivotAt, pivotLine.size(), "pivot_rate = 143.2\nmax_force_bw = 2.5\nforce_rise_time = 0.12");

    const auto direct{Cbl::Demo::Config::LoadDriveBank(profile, BindingText, TuningText)};
    ASSERT_TRUE(direct.Ok) << direct.Error;
    EXPECT_DOUBLE_EQ(direct.Bank.Character.MaxForceBodyWeights, 2.5);
    EXPECT_DOUBLE_EQ(direct.Bank.Character.ForceRiseSeconds, 0.12);

    const auto project{Cbl::Demo::Config::LoadDriveBankFromProject(ProjectText, profile)};
    ASSERT_TRUE(project.Ok) << project.Error;
    EXPECT_DOUBLE_EQ(project.Bank.Character.MaxForceBodyWeights, 2.5);
    EXPECT_DOUBLE_EQ(project.Bank.Character.ForceRiseSeconds, 0.12);
}
TEST(DriveBankLoader, ProjectAndProfileMatchTheLegacyThreeDocuments)
{
    const auto legacy = Cbl::Demo::Config::LoadDriveBank(ProfileText, BindingText, TuningText);
    const auto project = Cbl::Demo::Config::LoadDriveBankFromProject(ProjectText, ProfileWithoutCharacter);
    ASSERT_TRUE(legacy.Ok) << legacy.Error;
    ASSERT_TRUE(project.Ok) << project.Error;

    EXPECT_EQ(project.Bank.RowCount, legacy.Bank.RowCount);
    EXPECT_EQ(project.Bank.ExternalCount, legacy.Bank.ExternalCount);
    EXPECT_EQ(project.Bank.MediaCount, legacy.Bank.MediaCount);
    EXPECT_EQ(project.Bank.Character.Mass, legacy.Bank.Character.Mass);
    EXPECT_EQ(project.Bank.Policy.TickRate, legacy.Bank.Policy.TickRate);

    ASSERT_EQ(project.Bank.RowCount, 1U);
    const auto& projectRow = project.Bank.Rows[0];
    const auto& legacyRow = legacy.Bank.Rows[0];
    EXPECT_EQ(projectRow.AnimId, legacyRow.AnimId);
    EXPECT_EQ(projectRow.PartId, legacyRow.PartId);
    EXPECT_EQ(projectRow.LimbChannel, legacyRow.LimbChannel);
    EXPECT_EQ(projectRow.ContactIndex, legacyRow.ContactIndex);
    EXPECT_EQ(projectRow.StanceTicks, legacyRow.StanceTicks);
    EXPECT_EQ(projectRow.OnsetTicks, legacyRow.OnsetTicks);
    EXPECT_EQ(projectRow.ImpulseX, legacyRow.ImpulseX);
    EXPECT_EQ(projectRow.FrictionQ16, legacyRow.FrictionQ16);

    ASSERT_EQ(project.Animations.size(), legacy.Animations.size());
    EXPECT_EQ(project.Animations[0].Name, legacy.Animations[0].Name);
    EXPECT_EQ(project.Animations[0].Regime, legacy.Animations[0].Regime);
    EXPECT_DOUBLE_EQ(project.Animations[0].StrideMeters, legacy.Animations[0].StrideMeters);
    EXPECT_DOUBLE_EQ(project.Animations[0].CadenceMaxHz, legacy.Animations[0].CadenceMaxHz);
    EXPECT_DOUBLE_EQ(project.Animations[0].StanceSeconds, legacy.Animations[0].StanceSeconds);
}

TEST(DriveBankLoader, ProjectWithoutCharacterIsAnError)
{
    constexpr const char* NoCharacter = R"TOML(
format = "cbl.project"

[tuning]
tick_rate_hz = 60
steps_per_second = 60
stop_speed_mps = 0.05
slip_limit_m = 0.08
max_step_height_m = 0.22
max_slope_cos = 0.7071067811865476

[medium.ground]
gravity_mps2 = 9.81
mu_static = 0.9
mu_kinetic = 0.9
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBankFromProject(NoCharacter, ProfileWithoutCharacter);
    EXPECT_FALSE(result.Ok);
    EXPECT_NE(result.Error.find("missing [character]"), std::string::npos);
}

TEST(DriveBankLoader, PartOnlyProjectUsesNeutralTimingDefaults)
{
    constexpr const char* PartOnly = R"TOML(
format = "cbl.project"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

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

[anim."Walk_Fwd_Loop".part.left]
bone = "foot_l"
limb = 0
contact_indices = [0]
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBankFromProject(PartOnly, ProfileWithoutCharacter);
    ASSERT_TRUE(result.Ok) << result.Error;
    ASSERT_EQ(result.Bank.RowCount, 1U);
    EXPECT_EQ(result.Bank.Rows[0].StanceTicks, 60U);
    ASSERT_EQ(result.Animations.size(), 1U);
    EXPECT_EQ(result.Animations[0].Name, "Walk_Fwd_Loop");
    EXPECT_DOUBLE_EQ(result.Animations[0].StanceSeconds, 1.0);
    EXPECT_DOUBLE_EQ(result.Animations[0].StrideMeters, 1.4);
    EXPECT_DOUBLE_EQ(result.Animations[0].CadenceMaxHz, 8.0);
}

TEST(DriveBankLoader, BakesACurveAboveItsFinalSampleAndAPlateau)
{
    constexpr const char* Shaped = R"TOML(
format = "cbl.profile"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset = 0.0
impulse = [157.0, 0.0, 0.0]
shape = [0.25, 0.25, 0.9, 0.5, 0.25, 0.25, 0.25, 0.25]
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBank(Shaped, BindingText, TuningText);
    ASSERT_TRUE(result.Ok) << result.Error;
    ASSERT_EQ(result.Bank.RowCount, 1U);
    const auto& row = result.Bank.Rows[0];
    EXPECT_EQ(row.CurveSamples[0], 0);
    // The lobe above the final sample survives the bake instead of being flattened onto it.
    EXPECT_NEAR(static_cast<double>(row.CurveSamples[6]), 65536.0, 1.0);
    EXPECT_NEAR(static_cast<double>(row.CurveSamples[Cbl::Kernel::Drive::MaxCurveIntervals]), 18204.0, 1.0);
    EXPECT_GT(row.CurveSamples[6], row.CurveSamples[Cbl::Kernel::Drive::MaxCurveIntervals]);
    // The trailing plateau bakes as authored; it is not clamped below the net share.
    EXPECT_NEAR(static_cast<double>(row.CurveSamples[10]),
                static_cast<double>(row.CurveSamples[Cbl::Kernel::Drive::MaxCurveIntervals]),
                1.0);
    EXPECT_EQ(Cbl::Kernel::Drive::ValidateBank(result.Bank).Flags, 0U);
}

TEST(DriveBankLoader, RejectsACurveThatDoesNotEndOnAPush)
{
    constexpr const char* NegativeNet = R"TOML(
format = "cbl.profile"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset = 0.0
impulse = [157.0, 0.0, 0.0]
shape = [0.5, -0.2]
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBank(NegativeNet, BindingText, TuningText);
    EXPECT_FALSE(result.Ok);
    EXPECT_NE(result.Error.find("invalid shape"), std::string::npos);
}

TEST(DriveBankLoader, RejectsADecreasingExternalShape)
{
    constexpr const char* Decreasing = R"TOML(
format = "cbl.profile"

[character]
mass = 80.0
turn_accel = 3.5
pivot_rate = 143.2

[anim."Walk_Fwd_Loop".left.0]
friction = 0.59
onset = 0.0
impulse = [157.0, 0.0, 0.0]

[external.explosion]
impulse = [-300.0, -120.0, 0.0]
offset = [0.0, -0.40, 0.0]
shape = [0.2, 0.1]
)TOML";
    const auto result = Cbl::Demo::Config::LoadDriveBank(Decreasing, BindingText, TuningText);
    EXPECT_FALSE(result.Ok);
    EXPECT_NE(result.Error.find("invalid shape"), std::string::npos);
}
