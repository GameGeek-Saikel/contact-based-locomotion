// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactReplayTest.cpp
 * @brief 接触日志记录 / 回放：重放只喂回记录的快照，不再做几何查询。
 */

#include <Cbl/Tests/ContactSolveSupport.h>

#include <Cbl/Tests/HostHarness.h>

#include <Cbl/Core/Replay/StateHash.h>

#include <gtest/gtest.h>

#include <cstring>
#include <cstdint>
#include <vector>
#include <Cbl/Tests/BitEquality.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        struct RecordedStep
        {
            Contacts::CollisionSnapshot Current{};
            Contacts::CollisionSnapshot Previous{};
            Physics::ImpulseVector Impulse{};
            std::uint64_t BaseHash{0U};
            std::uint64_t StateHash{0U};
            std::uint64_t ContentHash{0U};
        };

        /**
         * @brief 用角色当前位置装配一个单探针批；半径经测试替身按 1/2^24 m 饱和收窄。
         */
        void BuildProbeBatch(const HostGeometry::ReferenceCharacter& InCharacter,
                             const HostGeometry::ReferenceCharacterConfig& InConfig,
                             Contacts::ProbeRequestBatch& OutBatch) noexcept
        {
            const HostGeometry::KernelRaw3 center{GetCharacterProbeCenter(InCharacter, InConfig)};
            FillSingleProbeRequest(OutBatch,
                                   Contacts::ShapeKind::Sphere,
                                   center,
                                   center,
                                   InConfig.ProbeRadius,
                                   0,
                                   Contacts::QueryKind::Overlap);
        }
    }  // namespace

    TEST(HostReplay, RecordedContactLogReplaysToIdenticalHashSequence)
    {
        // 带凹凸地形（斜坡 + 石子）的固定世界，让接触集合每帧都在变。
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        ASSERT_TRUE(AddRamp(world, -4, 4, 2, 6, 2U, FlagSupportCapable));
        for (std::uint32_t index = 0U; index < 6U; ++index)
        {
            ASSERT_TRUE(HostGeometry::AddSphere(
                world,
                Raw3(RawQuarter(static_cast<std::int64_t>(index) * 4 - 4), RawQuarter(2), RawFraction(1, 10)),
                RawFraction(1, 10),
                10U + index,
                0U,
                FlagSupportCapable));
        }

        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};

        HostGeometry::ReferenceCharacter character{MakeCharacterAt(-6.0, 0.0, 0.3)};
        std::vector<RecordedStep> log;
        log.reserve(90U);

        Physics::CanonicalStateSpec InitialSpec{};
        InitialSpec.PositionX = -6.0;
        InitialSpec.PositionY = 0.0;
        InitialSpec.PositionZ = 0.3;
        InitialSpec.MassKilograms = 80.0;
        const Physics::CanonicalState InitialState{Physics::MakeCanonicalState(InitialSpec)};

        for (std::uint32_t step = 0U; step < 90U; ++step)
        {
            RecordedStep record{};
            Contacts::ProbeRequestBatch batch{};
            BuildProbeBatch(character, config, batch);
            (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, record.Current);
            record.Previous = character.PreviousSnapshot;
            record.Impulse = Physics::ImpulseVector{};
            record.BaseHash = Replay::HashState(character.State, 0U);
            record.ContentHash = Contacts::ComputeContentHash(record.Current, 0U);
            const Physics::StepResult result{
                StepFromSnapshot(record.Current,
                                 record.Previous,
                                 character.State,
                                 character.Working,
                                 config.Support,
                                 HostGeometry::MakeSupportContext(world, Physics::GetVelocity(character.State), true),
                                 record.Impulse,
                                 medium,
                                 1.0e9,
                                 step)};
            character.State = result.State;
            character.Working = result.Working;
            character.PreviousSnapshot = record.Current;
            record.StateHash = Replay::HashState(character.State, 0U);
            log.push_back(record);
        }

        // 重放：不碰世界、不做几何查询，只按记录的「快照 + 输入」重新跑内核。
        Physics::CanonicalState state{InitialState};
        Physics::WorkingState working{};
        std::vector<std::uint64_t> replayed;
        replayed.reserve(log.size());
        for (std::size_t step = 0U; step < log.size(); ++step)
        {
            const RecordedStep& record{log[step]};
            // 记录的内容哈希必须与重算一致（口径与内存布局解耦）。
            EXPECT_EQ(Contacts::ComputeContentHash(record.Current, 0U), record.ContentHash);
            const Physics::StepResult result{
                StepFromSnapshot(record.Current,
                                 record.Previous,
                                 state,
                                 working,
                                 config.Support,
                                 HostGeometry::MakeSupportContext(world, Physics::GetVelocity(state), true),
                                 record.Impulse,
                                 medium,
                                 1.0e9,
                                 step)};
            state = result.State;
            working = result.Working;
            replayed.push_back(Replay::HashState(state, 0U));
        }

        ASSERT_EQ(replayed.size(), log.size());
        for (std::size_t step = 0U; step < log.size(); ++step)
        {
            EXPECT_EQ(replayed[step], log[step].StateHash) << "step=" << step;
        }
    }

    TEST(HostReplay, RepeatedProbeQueriesProduceByteIdenticalSnapshots)
    {
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        ASSERT_TRUE(AddRamp(world, 0, 4, 4, 4, 2U, FlagSupportCapable));

        Contacts::ProbeRequestBatch batch{};
        batch.Count = 2U;
        for (std::uint32_t index = 0U; index < 2U; ++index)
        {
            batch.ActorId[index] = index;
            batch.ProbeIndex[index] = index;
            batch.Role[index] = Contacts::ProbeRole::ContactProbe;
            batch.ShapeKinds[index] = Contacts::ShapeKind::Sphere;
            batch.Radius[index] = HostGeometry::SaturateToInt32(ProbeRadiusRaw);
            batch.PositionX[index] = RawMeters(static_cast<std::int64_t>(index) * 2);
            batch.PositionY[index] = 0;
            batch.PositionZ[index] = RawQuarter(1);
            batch.PreviousPositionX[index] = batch.PositionX[index];
            batch.PreviousPositionY[index] = 0;
            batch.PreviousPositionZ[index] = RawQuarter(1);
            batch.QueryKinds[index] = Contacts::QueryKind::Overlap;
        }

        Contacts::CollisionSnapshot first{};
        Contacts::CollisionSnapshot second{};
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, first);
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, second);
        EXPECT_TRUE(AreBitIdentical(first, second));
        EXPECT_EQ(Contacts::ComputeContentHash(first, 0U), Contacts::ComputeContentHash(second, 0U));
    }
}  // namespace Cbl::Tests
