// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file main.cpp
 * @brief Headless host for the per-animation drive core: bake the two documents, run a walk-to-jog script, print the body.
 */

#include <Demo/Kit/Config/DriveBankLoader.h>

#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Quantization.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>

namespace
{
    [[nodiscard]] std::string ReadText(const std::string& InPath)
    {
        std::ifstream stream{InPath};
        if (!stream)
        {
            return {};
        }
        std::ostringstream buffer{};
        buffer << stream.rdbuf();
        return buffer.str();
    }
}  // namespace

int main(int argc, char** argv)
{
    using namespace Cbl::Kernel::Drive;
    std::string assets{CBL_DRIVE_ASSETS_DIR};
    if (argc > 1)
    {
        assets = argv[1];
    }
    const std::string project{ReadText(assets + "/ProjectConfig.toml")};
    const std::string profile{ReadText(assets + "/LocomotionProfile.toml")};
    if (project.empty() || profile.empty())
    {
        std::cerr << "cannot read the drive documents under " << assets << "\n";
        return 1;
    }

    const Cbl::Demo::Config::DriveBankLoadResult loaded{Cbl::Demo::Config::LoadDriveBankFromProject(project, profile)};
    if (!loaded.Ok)
    {
        std::cerr << "bank load failed: " << loaded.Error << "\n";
        return 1;
    }
    const Bank& bank{loaded.Bank};
    std::cout << "rows=" << bank.RowCount << " media=" << bank.MediaCount << "\n";
    if (bank.RowCount < 4U)
    {
        std::cerr << "the script needs the walk and jog rows\n";
        return 1;
    }

    const double mass{Cbl::Kernel::Math::DequantizeMass(bank.Character.Mass)};
    Cbl::Kernel::Physics::CanonicalStateSpec spec{};
    spec.MassKilograms = mass;
    const Cbl::Kernel::Physics::CanonicalState initial{Cbl::Kernel::Physics::MakeCanonicalState(spec)};

    StepInput input{};
    input.BankPtr = &bank;
    input.Plants = MakePlantSet(1U);
    input.State = initial;
    input.Delta = Cbl::Kernel::Time::TickDelta{1U, bank.Policy.StepsPerSecond};
    input.MovementHeld = 1U;
    input.IntentDirX = 1.0;
    input.FacingDirX = 1.0;
    input.IntentMagnitude = 1.0;
    input.HasGroundNormal = 1U;
    input.GroundNormalZ = 1.0;
    input.Loads[0].NormalSumNewtons = mass * bank.Media[0].GravityMps2;
    input.Loads[0].MuStatic = bank.Media[0].MuStatic;
    input.Loads[0].MuKinetic = bank.Media[0].MuKinetic;
    input.Loads[0].Loaded = 1U;

    const auto findAnimation = [&loaded](std::string_view InName) -> const Cbl::Demo::Config::DriveAnimationInfo*
    {
        for (const auto& animation : loaded.Animations)
        {
            if (animation.Name == InName)
            {
                return &animation;
            }
        }
        return nullptr;
    };
    const auto* walkInfo{findAnimation("Walk_Fwd_Loop")};
    const auto* jogInfo{findAnimation("Jog_Fwd_Loop")};
    if ((walkInfo == nullptr) || (jogInfo == nullptr))
    {
        std::cerr << "the bank has no Walk_Fwd_Loop or Jog_Fwd_Loop\n";
        return 1;
    }
    const auto* walkRow{FindRow(bank, walkInfo->AnimId, 0U, 0U)};
    const auto* jogRow{FindRow(bank, jogInfo->AnimId, 0U, 0U)};
    if ((walkRow == nullptr) || (jogRow == nullptr))
    {
        std::cerr << "the bank has no left row for the walk or jog animation\n";
        return 1;
    }
    const std::uint32_t walkAnim{walkInfo->AnimId};
    const std::uint16_t walkStance{walkRow->StanceTicks};
    const std::uint32_t jogAnim{jogInfo->AnimId};
    const std::uint16_t jogStance{jogRow->StanceTicks};

    StepResult last{};
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        const bool jog{tick >= 300U};
        input.Tick = tick;
        input.Directive = Directive{};
        input.Directive.Tick = tick;
        input.Directive.PlanId = 1U;
        input.Directive.PlanValidFrom = tick;
        input.Directive.PlanValidTo = tick + 64U;
        input.Directive.ActiveCount = 1U;
        input.Directive.LimbCount = 1U;
        input.Directive.ContactValidMask = 1U;
        input.Directive.ReleaseValidMask = 1U;
        input.Directive.ReleaseTick[0] = tick + (jog ? jogStance : walkStance);
        input.Directive.ActiveAnimId[0] = jog ? jogAnim : walkAnim;
        input.Directive.ActiveWeightQ16[0] = 65535U;
        input.Directive.ContactIndex[0] = 0U;
        input.Directive.Flags = static_cast<std::uint16_t>(DirectiveFlag::Valid);

        // One no-load tick at the walk-to-jog switch closes the open plant so the new row is captured.
        input.Loads[0].Loaded = tick == 300U ? 0U : 1U;
        last = StepDrive(input);
        if ((last.Flags & static_cast<std::uint32_t>(StepFlag::InvalidBank)) != 0U ||
            (last.Flags & static_cast<std::uint32_t>(StepFlag::InvalidDirective)) != 0U ||
            (last.Flags & static_cast<std::uint32_t>(StepFlag::InvalidInput)) != 0U)
        {
            std::cerr << "step rejected at tick " << tick << " flags=" << last.Flags << "\n";
            return 1;
        }
        input.State = last.Step.State;
        input.Working = last.Step.Working;
        input.Plants = last.Plants;
        input.Memory = last.Memory;
        input.Facing = last.Facing.State;
        input.StepIndex = tick + 1U;

        if ((tick % 60U) == 0U)
        {
            const auto velocity{Cbl::Kernel::Physics::GetVelocity(input.State)};
            const double speed{std::sqrt(velocity.X * velocity.X + velocity.Y * velocity.Y)};
            std::cout << "tick=" << tick << " phase=" << (jog ? "jog" : "walk") << " speed=" << speed
                      << " remaining=" << last.Plants.Limbs[0].RemainingX << " closure=" << last.Flags << "\n";
        }
    }

    const auto velocity{Cbl::Kernel::Physics::GetVelocity(input.State)};
    const double speed{std::sqrt(velocity.X * velocity.X + velocity.Y * velocity.Y)};
    std::cout << "final speed=" << speed << " remaining=" << input.Plants.Limbs[0].RemainingX << " flags=" << last.Flags
              << "\n";
    return (last.Flags & static_cast<std::uint32_t>(StepFlag::ClosureMismatch)) != 0U ? 2 : 0;
}
