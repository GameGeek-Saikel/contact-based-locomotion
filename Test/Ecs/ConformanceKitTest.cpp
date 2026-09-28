// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ConformanceKitTest.cpp
 * @brief 一致性套件：同一批系统与输入在三种宿主存储形状下必须逐位一致。
 */

#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <Cbl/Tests/TestWorlds.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::Step;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;

    namespace
    {
        constexpr std::size_t EntityCount{32U};
        constexpr std::uint32_t TickCount{600U};
        constexpr std::uint32_t ImpulseTick{100U};
        constexpr double Mass{80.0};

        /** @return 第 InIndex 个实体的初始状态，各实体取值互异以保证哈希可区分。 */
        [[nodiscard]] CanonicalState MakeInitialState(std::size_t InIndex)
        {
            const double speed{0.5 + (0.25 * static_cast<double>(InIndex % 8U))};
            CanonicalStateSpec spec{};
            spec.PositionX = 10.0 + static_cast<double>(InIndex);
            spec.PositionY = -3.0 - (0.5 * static_cast<double>(InIndex));
            spec.PositionZ = 2.0;
            spec.Velocity = VelocityVector{speed, 0.1 * static_cast<double>(InIndex % 4U), 0.0};
            spec.MassKilograms = Mass;
            return Physics::MakeCanonicalState(spec);
        }

        /** 仅在第 ImpulseTick 个 tick 给一次冲量。 */
        [[nodiscard]] Physics::ImpulseVector MakeImpulse(std::size_t InIndex, std::uint32_t InTick)
        {
            Physics::ImpulseVector impulse{};
            if (InTick == ImpulseTick)
            {
                impulse.X = 40.0 + static_cast<double>(InIndex);
                impulse.Z = 8.0;
            }
            return impulse;
        }
    }  // namespace

    /**
     * @brief 在任意宿主存储形状上跑同一段脚本，返回全部实体最终状态的哈希。
     */
    template<class WorldType> [[nodiscard]] std::uint64_t RunScript(WorldType& InOutWorld)
    {
        const std::size_t count{InOutWorld.GetCount()};
        std::vector<StepResult> results(count);
        for (std::size_t index = 0U; index < count; ++index)
        {
            results[index].State = MakeInitialState(index);
            InOutWorld.Store(index, results[index].State);
        }

        for (std::uint32_t tick = 0U; tick < TickCount; ++tick)
        {
            for (std::size_t index = 0U; index < count; ++index)
            {
                StepInput input{};
                input.State = InOutWorld.Load(index);
                input.Working = results[index].Working;
                input.Delta = Time::GetPhysicsDelta(Time::PhysicsConfig{60U});
                input.Impulse = MakeImpulse(index, tick);
                input.Medium.Gravity = 9.81;
                input.StepIndex = tick;

                results[index] = Step(input);
                InOutWorld.Store(index, results[index].State);
            }
        }

        std::uint64_t hash{0U};
        for (std::size_t index = 0U; index < count; ++index)
        {
            const CanonicalState state{InOutWorld.Load(index)};
            hash = Replay::HashBytes(&state, sizeof(state), hash);
        }
        return hash;
    }

    TEST(ConformanceKit, AllStorageShapesProduceIdenticalResults)
    {
        TAosWorld aos{EntityCount};
        TPackedWorld packed{EntityCount};
        TChunkedWorld chunked{EntityCount};

        const std::uint64_t AosHash{RunScript(aos)};
        const std::uint64_t PackedHash{RunScript(packed)};
        const std::uint64_t ChunkedHash{RunScript(chunked)};

        EXPECT_EQ(AosHash, PackedHash);
        EXPECT_EQ(AosHash, ChunkedHash);
        EXPECT_NE(AosHash, 0U);
    }

    TEST(ConformanceKit, RepeatingTheScriptIsDeterministic)
    {
        TAosWorld first{EntityCount};
        TAosWorld second{EntityCount};
        EXPECT_EQ(RunScript(first), RunScript(second));
    }
}  // namespace Cbl::Tests
