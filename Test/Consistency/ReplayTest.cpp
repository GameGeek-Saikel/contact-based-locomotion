// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReplayTest.cpp
 * @brief 一致性的基础验收：重复运行逐位一致（规范 §5.2 D2）、交错运行等价于串行
 *        （§5.1 A1 纯函数），以及回放帧的字节往返。
 */

#include <Cbl/Core/Replay/ReplayFrame.h>
#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::MediumResponse;
    using Physics::VelocityVector;
    using Replay::DeserializeReplayFrame;
    using Replay::HashState;
    using Replay::ReplayFrame;
    using Replay::SerializeReplayFrame;
    using Time::MakeTickConfig60;
    using Time::TickConfig;

    namespace
    {
        constexpr std::uint32_t PhysicsStepCount{600U};
        constexpr double Mass{80.0};

        /** @return 第 index 个实体的初始状态。 */
        [[nodiscard]] CanonicalState MakeInitialState(std::size_t InIndex)
        {
            CanonicalStateSpec spec{};
            spec.PositionX = static_cast<double>(InIndex);
            spec.Velocity = VelocityVector{1.0 + (0.5 * static_cast<double>(InIndex % 4U)), 0.25, 0.0};
            spec.MassKilograms = Mass;
            return Physics::MakeCanonicalState(spec);
        }

        /** @return 第 InPhysicsStep 个物理步的脚本冲量。 */
        [[nodiscard]] ImpulseVector MakeImpulse(std::uint32_t InPhysicsStep, std::size_t InIndex)
        {
            ImpulseVector impulse{};
            if (((InPhysicsStep % 120U) == 0U) && (InPhysicsStep > 0U))
            {
                impulse.X = 25.0 + static_cast<double>(InIndex);
                impulse.Z = 5.0;
            }
            return impulse;
        }
    }  // namespace

    TEST(Replay, RepeatedRunsProduceIdenticalHashSequences)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::size_t entity_count{8U};

        std::array<std::vector<std::uint64_t>, 2U> sequences{};
        for (std::size_t run = 0U; run < sequences.size(); ++run)
        {
            for (std::size_t index = 0U; index < entity_count; ++index)
            {
                TStepper stepper{MakeInitialState(index), config};
                std::uint64_t seed{0U};
                for (std::uint32_t tick = 0U; tick < PhysicsStepCount; ++tick)
                {
                    stepper.AdvancePhysicsStep(MakeImpulse(tick, index), MakeVacuumMedium(), 2000.0);
                    seed = HashState(stepper.GetState(), seed);
                }
                sequences[run].push_back(seed);
            }
        }
        EXPECT_EQ(sequences[0], sequences[1]);

        // 再跑一次第一组，确认不是偶然：同一输入必须逐位复现。
        std::vector<std::uint64_t> repeat{};
        for (std::size_t index = 0U; index < entity_count; ++index)
        {
            TStepper stepper{MakeInitialState(index), config};
            std::uint64_t seed{0U};
            for (std::uint32_t tick = 0U; tick < PhysicsStepCount; ++tick)
            {
                stepper.AdvancePhysicsStep(MakeImpulse(tick, index), MakeVacuumMedium(), 2000.0);
                seed = HashState(stepper.GetState(), seed);
            }
            repeat.push_back(seed);
        }
        EXPECT_EQ(sequences[0], repeat);
    }

    // 规范 §5.1 A1：Step 是纯函数。交错推进多个实体必须与逐个推进等价。
    TEST(Replay, InterleavedEntitiesMatchSequentialRuns)
    {
        const TickConfig config{MakeTickConfig60()};
        constexpr std::size_t entity_count{4U};

        std::array<std::uint64_t, entity_count> sequential{};
        for (std::size_t index = 0U; index < entity_count; ++index)
        {
            TStepper stepper{MakeInitialState(index), config};
            for (std::uint32_t tick = 0U; tick < PhysicsStepCount; ++tick)
            {
                stepper.AdvancePhysicsStep(MakeImpulse(tick, index), MakeVacuumMedium(), 2000.0);
            }
            sequential[index] = stepper.GetStateHash();
        }

        std::array<TStepper, entity_count> steppers{TStepper{MakeInitialState(0U), config},
                                                    TStepper{MakeInitialState(1U), config},
                                                    TStepper{MakeInitialState(2U), config},
                                                    TStepper{MakeInitialState(3U), config}};
        for (std::uint32_t tick = 0U; tick < PhysicsStepCount; ++tick)
        {
            for (std::size_t index = 0U; index < entity_count; ++index)
            {
                steppers[index].AdvancePhysicsStep(MakeImpulse(tick, index), MakeVacuumMedium(), 2000.0);
            }
        }
        for (std::size_t index = 0U; index < entity_count; ++index)
        {
            EXPECT_EQ(steppers[index].GetStateHash(), sequential[index]);
        }
    }

    TEST(Replay, FramesRoundTripThroughCanonicalBytes)
    {
        ReplayFrame frame{};
        frame.TickIndex = 123456789U;
        frame.Input.MoveX = -7;
        frame.Input.MoveY = 9;
        frame.Input.LookYaw = -300;
        frame.Input.Charge = 200U;
        frame.Input.Buttons = 0xABCDU;
        frame.StateHash = 0x0123456789ABCDEFULL;

        std::uint8_t bytes[Replay::ReplayFrameSerializedSize]{};
        ASSERT_TRUE(SerializeReplayFrame(frame, bytes, sizeof(bytes)));

        ReplayFrame restored{};
        ASSERT_TRUE(DeserializeReplayFrame(bytes, sizeof(bytes), restored));
        EXPECT_EQ(restored.TickIndex, frame.TickIndex);
        EXPECT_EQ(restored.Input.MoveX, frame.Input.MoveX);
        EXPECT_EQ(restored.Input.MoveY, frame.Input.MoveY);
        EXPECT_EQ(restored.Input.LookYaw, frame.Input.LookYaw);
        EXPECT_EQ(restored.Input.Charge, frame.Input.Charge);
        EXPECT_EQ(restored.Input.Buttons, frame.Input.Buttons);
        EXPECT_EQ(restored.StateHash, frame.StateHash);

        std::uint8_t too_small[4U]{};
        EXPECT_FALSE(SerializeReplayFrame(frame, too_small, sizeof(too_small)));
        EXPECT_FALSE(DeserializeReplayFrame(bytes, 4U, restored));
    }
}  // namespace Cbl::Tests
