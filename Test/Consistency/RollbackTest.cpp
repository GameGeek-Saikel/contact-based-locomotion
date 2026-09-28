// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RollbackTest.cpp
 * @brief 回滚重放：给定同一批输入，从快照恢复后重新推进必须逐位一致。
 *
 * 这是「物理唯一性」的运行期证明：状态与工位层构成完备的模拟状态，没有隐藏的
 * 全局量；否则回滚后不可能重现同一条轨迹。
 */

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <Cbl/Tests/TestSimulation.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::MediumResponse;
    using Physics::VelocityVector;
    using Time::MakeTickConfig60;

    TEST(Rollback, RestoringSnapshotReproducesIdenticalTrajectory)
    {
        /** 回滚点：从第 200 个物理步的快照恢复，单位物理步。 */
        constexpr std::uint32_t rollback_at{200U};

        /** 重放长度：回滚后重放的物理步数，单位物理步。 */
        constexpr std::uint32_t horizon{120U};

        CanonicalStateSpec spec{};
        spec.PositionX = 5.0;
        spec.PositionZ = 1.5;
        spec.Velocity = VelocityVector{3.0, 0.5, 0.0};
        spec.MassKilograms = 80.0;

        std::vector<ImpulseVector> impulses(horizon);
        for (std::uint32_t index = 0U; index < horizon; ++index)
        {
            ImpulseVector impulse{};
            if ((index % 30U) == 0U)
            {
                impulse.X = 15.0 + static_cast<double>(index);
                impulse.Z = 3.0;
            }
            impulses[index] = impulse;
        }

        TStepper stepper{Physics::MakeCanonicalState(spec), MakeTickConfig60()};
        for (std::uint32_t index = 0U; index < rollback_at; ++index)
        {
            stepper.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 2000.0);
        }

        const Physics::CanonicalState snapshot_state{stepper.GetState()};
        const Physics::WorkingState snapshot_working{stepper.GetWorking()};
        const std::uint64_t snapshot_step{stepper.GetPhysicsStep()};
        const std::uint64_t snapshot_hash{stepper.GetStateHash()};

        for (const ImpulseVector& impulse : impulses)
        {
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 2000.0);
        }
        const std::uint64_t forward_hash{stepper.GetStateHash()};

        // 回滚到快照，再用同一批输入重放。
        stepper.Restore(snapshot_state, snapshot_working, snapshot_step);
        EXPECT_EQ(stepper.GetStateHash(), snapshot_hash);
        for (const ImpulseVector& impulse : impulses)
        {
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), 2000.0);
        }
        EXPECT_EQ(stepper.GetStateHash(), forward_hash);
    }
}  // namespace Cbl::Tests
