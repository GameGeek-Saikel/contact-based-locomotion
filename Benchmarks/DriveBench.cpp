// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveBench.cpp
 * @brief Drive-step microbenchmark: prevalidated versus per-tick bank validation.
 */

#include <Cbl/Core/Contacts/Cone.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Quantization.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <vector>

namespace Cbl::Kernel::Bench
{
    namespace
    {
        constexpr std::uint32_t MeasureRounds{32U};

        constexpr std::uint32_t IterationsPerRound{2000U};

        [[nodiscard]] Drive::Bank MakeBenchBank() noexcept
        {
            Drive::Bank bank{};
            bank.RowCount = 2U;
            bank.MediaCount = 1U;
            bank.ExternalCount = 0U;
            bank.Character.Mass = Math::QuantizeMass(80.0);
            bank.Character.MaxForceBodyWeights = 3.0;
            bank.Character.ForceRiseSeconds = 0.08;
            bank.Media[0].GravityMps2 = 9.81;
            bank.Media[0].MuStatic = 1.0;
            bank.Media[0].MuKinetic = 1.0;
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                Drive::Row& row{bank.Rows[limb]};
                row.AnimId = 1U;
                row.PartId = 1U;
                row.LimbChannel = static_cast<std::uint8_t>(limb);
                row.ContactIndex = 0U;
                row.StanceTicks = 30U;
                row.OnsetTicks = 0U;
                row.ImpulseX = cnl::to_rep<Math::ImpulseScalar>{}(Math::QuantizeImpulse(40.0));
                row.ImpulseY = 0;
                row.ImpulseZ = 0;
                row.CurveSamples[Drive::MaxCurveIntervals] = 65536;
                row.FrictionQ16 = 65536U;
            }
            return bank;
        }

        [[nodiscard]] Drive::Directive MakeBenchDirective() noexcept
        {
            Drive::Directive directive{};
            directive.Tick = 0U;
            directive.PlanId = 1U;
            directive.PlanValidFrom = 0U;
            directive.PlanValidTo = 60U;
            directive.ActiveCount = 1U;
            directive.LimbCount = 2U;
            directive.ContactValidMask = 0x3U;
            directive.ReleaseValidMask = 0x3U;
            directive.Flags = static_cast<std::uint16_t>(Drive::DirectiveFlag::Valid);
            directive.ActiveAnimId[0] = 1U;
            directive.ActiveWeightQ16[0] = 65535U;
            directive.ContactIndex[0] = 0U;
            directive.ContactIndex[1] = 0U;
            directive.ReleaseTick[0] = 30U;
            directive.ReleaseTick[1] = 30U;
            return directive;
        }

        [[nodiscard]] double MedianMs(std::vector<double>& InSamples) noexcept
        {
            std::sort(InSamples.begin(), InSamples.end());
            return InSamples[InSamples.size() / 2U];
        }

        [[nodiscard]] double Measure(bool InPrevalidated) noexcept
        {
            const Drive::Bank bank{MakeBenchBank()};
            const Drive::Directive directive{MakeBenchDirective()};

            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = Physics::VelocityVector{1.0, 0.0, 0.0};
            spec.MassKilograms = 80.0;
            Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
            Physics::FixedWorkingState working{};
            Physics::LoadFromCanonical(state, working);

            Drive::PlantSet plants{Drive::MakePlantSet(2U)};
            Drive::DriveMemory memory{};
            std::vector<double> samples{};
            samples.reserve(MeasureRounds);
            for (std::uint32_t round{0U}; round < MeasureRounds; ++round)
            {
                const auto start{std::chrono::steady_clock::now()};
                for (std::uint32_t iteration{0U}; iteration < IterationsPerRound; ++iteration)
                {
                    Drive::StepInput input{};
                    input.State = state;
                    input.Working = working;
                    input.Delta = Time::TickDelta{1U, 60U, 0U};
                    input.BankPtr = &bank;
                    input.BankPrevalidated = InPrevalidated ? 1U : 0U;
                    input.Directive = directive;
                    input.Plants = plants;
                    input.Memory = memory;
                    input.HasGroundNormal = 1U;
                    input.GroundNormalZ = 1.0;
                    input.SupportDuty = 1.0;
                    input.BodySpeedMps = 1.0;
                    input.MovementHeld = 1U;
                    input.IntentDirX = 1.0;
                    input.IntentDirY = 0.0;
                    input.FacingDirX = 1.0;
                    input.FacingDirY = 0.0;
                    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                    {
                        input.Loads[limb].NormalSumNewtons = 392.4;
                        input.Loads[limb].MuStatic = 1.0;
                        input.Loads[limb].MuKinetic = 1.0;
                        input.Loads[limb].Loaded = 1U;
                    }
                    const Drive::StepResult result{Drive::StepDrive(input)};
                    state = result.Step.State;
                    working = result.Step.Working;
                    plants = result.Plants;
                    memory = result.Memory;
                }
                const auto end{std::chrono::steady_clock::now()};
                samples.push_back(std::chrono::duration<double, std::milli>(end - start).count() /
                                  static_cast<double>(IterationsPerRound));
            }
            return MedianMs(samples);
        }
    }  // namespace

    int RunDriveBench() noexcept
    {
        const double validatedMs{Measure(false)};
        const double prevalidatedMs{Measure(true)};
        std::printf("BENCH drive.step.validated.median_ms=%0.6f\n", validatedMs);
        std::printf("BENCH drive.step.prevalidated.median_ms=%0.6f\n", prevalidatedMs);
        std::printf("BENCH drive.step.prevalidated.speedup=%.3f\n",
                    (prevalidatedMs > 0.0) ? (validatedMs / prevalidatedMs) : 0.0);
        return 0;
    }
}  // namespace Cbl::Kernel::Bench
