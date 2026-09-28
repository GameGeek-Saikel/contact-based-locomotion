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

#include <support/ContactSolveSupport.h>

#include <host/HostHarness.h>

#include <cbl/consistency/StateHash.h>

#include <gtest/gtest.h>

#include <cstring>
#include <cstdint>
#include <vector>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        /** 一条记录：本步快照 + 上一步快照 + 输入 + 结果哈希。 */
        struct RecordedStep
        {
            Contact::CollisionSnapshot Current{};
            Contact::CollisionSnapshot Previous{};
            Impulse::ImpulseVector Impulse{};
            std::uint64_t BaseHash{0U};
            std::uint64_t StateHash{0U};
            std::uint64_t ContentHash{0U};
        };

        /** 用角色当前位置装配一个单探针批。 */
        void BuildProbeBatch(const HostGeometry::ReferenceCharacter& InCharacter,
                             const HostGeometry::ReferenceCharacterConfig& InConfig,
                             Contact::ProbeRequestBatch& OutBatch) noexcept
        {
            const HostGeometry::KernelRaw3 center{GetCharacterProbeCenter(InCharacter, InConfig)};
            OutBatch = Contact::ProbeRequestBatch{};
            OutBatch.Count = 1U;
            OutBatch.ActorId[0] = 0U;
            OutBatch.ProbeIndex[0] = 0U;
            OutBatch.Role[0] = Contact::EProbeRole::ContactProbe;
            OutBatch.ShapeKind[0] = Contact::EShapeKind::Sphere;
            OutBatch.Radius[0] = static_cast<std::int32_t>(InConfig.ProbeRadius);
            OutBatch.PositionX[0] = center.X;
            OutBatch.PositionY[0] = center.Y;
            OutBatch.PositionZ[0] = center.Z;
            OutBatch.PreviousPositionX[0] = center.X;
            OutBatch.PreviousPositionY[0] = center.Y;
            OutBatch.PreviousPositionZ[0] = center.Z;
            OutBatch.QueryKind[0] = Contact::EQueryKind::Overlap;
        }
    }  // namespace

    TEST(HostReplay, RecordedContactLogReplaysToIdenticalHashSequence)
    {
        // 带凹凸地形（斜坡 + 石子）的固定世界，让接触集合每帧都在变。
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        ASSERT_TRUE(AddRamp(world, -4, 4, 2, 6, 2U, SupportCapableBit));
        for (std::uint32_t index = 0U; index < 6U; ++index)
        {
            ASSERT_TRUE(HostGeometry::AddSphere(
                world,
                Raw3(RawQuarter(static_cast<std::int64_t>(index) * 4 - 4), RawQuarter(2), RawFraction(1, 10)),
                RawFraction(1, 10),
                10U + index,
                0U,
                SupportCapableBit));
        }

        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, DefaultProbeRadiusRaw)};
        const Impulse::MediumResponse medium{HostGeometry::MakeStandardGravity()};

        HostGeometry::ReferenceCharacter character{MakeCharacterAt(-6.0, 0.0, 0.3)};
        std::vector<RecordedStep> log;
        log.reserve(90U);

        State::CanonicalStateSpec initial_spec{};
        initial_spec.PositionX = -6.0;
        initial_spec.PositionY = 0.0;
        initial_spec.PositionZ = 0.3;
        initial_spec.MassKilograms = 80.0;
        const State::CanonicalState initial_state{State::MakeCanonicalState(initial_spec)};

        for (std::uint32_t step = 0U; step < 90U; ++step)
        {
            RecordedStep record{};
            Contact::ProbeRequestBatch batch{};
            BuildProbeBatch(character, config, batch);
            (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, record.Current);
            record.Previous = character.PreviousSnapshot;
            record.Impulse = Impulse::ImpulseVector{};
            record.BaseHash = Consistency::HashState(character.State, 0U);
            record.ContentHash = Contact::ComputeContentHash(record.Current, 0U);
            const Impulse::StepResult result{
                StepFromSnapshot(record.Current,
                                 record.Previous,
                                 character.State,
                                 character.Working,
                                 config.Support,
                                 HostGeometry::MakeSupportContext(world, State::GetVelocity(character.State), true),
                                 record.Impulse,
                                 medium,
                                 1.0e9,
                                 step)};
            character.State = result.State;
            character.Working = result.Working;
            character.PreviousSnapshot = record.Current;
            record.StateHash = Consistency::HashState(character.State, 0U);
            log.push_back(record);
        }

        // 重放：不碰世界、不做几何查询，只按记录的「快照 + 输入」重新跑内核。
        State::CanonicalState state{initial_state};
        Numeric::WorkingState working{};
        std::vector<std::uint64_t> replayed;
        replayed.reserve(log.size());
        for (std::uint32_t step = 0U; step < log.size(); ++step)
        {
            const RecordedStep& record{log[step]};
            // 记录的内容哈希必须与重算一致（口径与内存布局解耦）。
            EXPECT_EQ(Contact::ComputeContentHash(record.Current, 0U), record.ContentHash);
            const Impulse::StepResult result{
                StepFromSnapshot(record.Current,
                                 record.Previous,
                                 state,
                                 working,
                                 config.Support,
                                 HostGeometry::MakeSupportContext(world, State::GetVelocity(state), true),
                                 record.Impulse,
                                 medium,
                                 1.0e9,
                                 step)};
            state = result.State;
            working = result.Working;
            replayed.push_back(Consistency::HashState(state, 0U));
        }

        // 序列完全一致。
        ASSERT_EQ(replayed.size(), log.size());
        for (std::uint32_t step = 0U; step < log.size(); ++step)
        {
            EXPECT_EQ(replayed[step], log[step].StateHash) << "step=" << step;
        }
    }

    TEST(HostReplay, RepeatedProbeQueriesProduceByteIdenticalSnapshots)
    {
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        ASSERT_TRUE(AddRamp(world, 0, 4, 4, 4, 2U, SupportCapableBit));

        Contact::ProbeRequestBatch batch{};
        batch.Count = 2U;
        for (std::uint32_t index = 0U; index < 2U; ++index)
        {
            batch.ActorId[index] = index;
            batch.ProbeIndex[index] = index;
            batch.Role[index] = Contact::EProbeRole::ContactProbe;
            batch.ShapeKind[index] = Contact::EShapeKind::Sphere;
            batch.Radius[index] = static_cast<std::int32_t>(DefaultProbeRadiusRaw);
            batch.PositionX[index] = RawMeters(static_cast<std::int64_t>(index) * 2);
            batch.PositionY[index] = 0;
            batch.PositionZ[index] = RawQuarter(1);
            batch.PreviousPositionX[index] = batch.PositionX[index];
            batch.PreviousPositionY[index] = 0;
            batch.PreviousPositionZ[index] = RawQuarter(1);
            batch.QueryKind[index] = Contact::EQueryKind::Overlap;
        }

        Contact::CollisionSnapshot first{};
        Contact::CollisionSnapshot second{};
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, first);
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, second);
        EXPECT_EQ(std::memcmp(&first, &second, sizeof(first)), 0);
        EXPECT_EQ(Contact::ComputeContentHash(first, 0U), Contact::ComputeContentHash(second, 0U));
    }
}  // namespace Cbl::Kernel::Tests
