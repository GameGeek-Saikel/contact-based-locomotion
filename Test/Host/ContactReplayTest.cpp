// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactReplayTest.cpp
 * @brief M0-B / B6b 宿主一致性套件：**接触日志记录 / 回放**（N10）。
 *
 * 记录每步的「快照 + 输入」序列，重放时**不再做任何几何查询**、只喂回记录的快照，断言：
 *   - 状态哈希序列逐位一致；
 *   - 快照内容哈希（@c ComputeContentHash）与记录值一致；
 *   - 同一探针批在同一世界上重复产出的快照**逐字节相同**（适配器本身是确定性的）。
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
        /** 一条记录：本步快照 + 上一步快照 + 输入 + 结果哈希。 */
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
         * 用角色当前位置装配一个单探针批。
         *
         * 装配走测试替身的 @ref FillSingleProbeRequest（半径按 1/2^24 m 饱和收窄），
         * 本函数只负责「角色位置 → 探针中心」这一步。
         */
        void BuildProbeBatch(const HostGeometry::ReferenceCharacter& InCharacter,
                             const HostGeometry::ReferenceCharacterConfig& InConfig,
                             Contacts::ProbeRequestBatch& OutBatch) noexcept
        {
            const HostGeometry::KernelRaw3 center{GetCharacterProbeCenter(InCharacter, InConfig)};
            FillSingleProbeRequest(OutBatch,
                                   Contacts::EShapeKind::Sphere,
                                   center,
                                   center,
                                   InConfig.ProbeRadius,
                                   0,
                                   Contacts::EQueryKind::Overlap);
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

        Physics::CanonicalStateSpec initial_spec{};
        initial_spec.PositionX = -6.0;
        initial_spec.PositionY = 0.0;
        initial_spec.PositionZ = 0.3;
        initial_spec.MassKilograms = 80.0;
        const Physics::CanonicalState initial_state{Physics::MakeCanonicalState(initial_spec)};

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
        Physics::CanonicalState state{initial_state};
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

        // 序列完全一致。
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
            batch.Role[index] = Contacts::EProbeRole::ContactProbe;
            batch.ShapeKind[index] = Contacts::EShapeKind::Sphere;
            batch.Radius[index] = HostGeometry::SaturateToInt32(ProbeRadiusRaw);
            batch.PositionX[index] = RawMeters(static_cast<std::int64_t>(index) * 2);
            batch.PositionY[index] = 0;
            batch.PositionZ[index] = RawQuarter(1);
            batch.PreviousPositionX[index] = batch.PositionX[index];
            batch.PreviousPositionY[index] = 0;
            batch.PreviousPositionZ[index] = RawQuarter(1);
            batch.QueryKind[index] = Contacts::EQueryKind::Overlap;
        }

        Contacts::CollisionSnapshot first{};
        Contacts::CollisionSnapshot second{};
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, first);
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, second);
        EXPECT_TRUE(AreBitIdentical(first, second));
        EXPECT_EQ(Contacts::ComputeContentHash(first, 0U), Contacts::ComputeContentHash(second, 0U));
    }
}  // namespace Cbl::Tests
