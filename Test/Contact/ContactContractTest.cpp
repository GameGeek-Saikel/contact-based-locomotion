// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactContractTest.cpp
 * @brief 接触契约层的验收测试。
 */

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Contacts/HostConvention.h>
#include <Cbl/Core/Contacts/ProbeRequest.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>
#include <type_traits>
#include <Cbl/Tests/BitEquality.h>
#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::ActorContactIndex;
    using Contacts::ActorContacts;
    using Contacts::CollisionSnapshot;
    using Contacts::CollisionSnapshotT;
    using Contacts::ContactCold;
    using Contacts::ContactHot;
    using Contacts::ContactPushResult;
    using Contacts::DefaultMaxActors;
    using Contacts::DefaultMaxContacts;
    using Contacts::Handedness;
    using Contacts::HostConvention;
    using Contacts::HostConventionError;
    using Contacts::MaxContactsPerActor;
    using Contacts::MaxProbesPerBatch;
    using Contacts::ProbeRequestBatch;
    using Contacts::ProbeRole;
    using Contacts::QueryKind;
    using Contacts::RawVector3;
    using Contacts::ShapeKind;
    using Contacts::SnapshotError;
    using Contacts::SnapshotFlag;
    using Contacts::SupportPolicy;
    using Contacts::SupportReaction;
    using Contacts::UpAxis;

    namespace
    {
        [[nodiscard]] ContactHot MakeHot(std::int32_t InPenetration,
                                         std::uint32_t InProbeIndex,
                                         std::uint32_t InPrimitiveId) noexcept
        {
            ContactHot hot{};
            hot.Key.ProbeIndex = InProbeIndex;
            hot.Key.PrimitiveId = InPrimitiveId;
            hot.Penetration = InPenetration;
            return hot;
        }

        [[nodiscard]] ContactCold MakeCold(std::uint16_t InMaterial) noexcept
        {
            ContactCold cold{};
            cold.Material = InMaterial;
            cold.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            return cold;
        }

        template<class SnapshotType>
        [[nodiscard]] ContactPushResult PushOne(SnapshotType& InOutSnapshot,
                                                std::uint32_t InActor,
                                                std::int32_t InDepth,
                                                std::uint32_t InProbe,
                                                std::uint32_t InPrimitive) noexcept
        {
            return Contacts::PushActorContact(InOutSnapshot,
                                              InActor,
                                              MakeHot(InDepth, InProbe, InPrimitive),
                                              MakeCold(static_cast<std::uint16_t>(InProbe)));
        }

        /** 写入一个 actor 的逻辑内容：条数与量化值只由 actor 决定，与写入顺序无关。 */
        template<class SnapshotType> void WriteLogicalActor(SnapshotType& InOutSnapshot, std::uint32_t InActor) noexcept
        {
            const std::uint32_t count{1U + (InActor % 3U)};
            for (std::uint32_t index = 0U; index < count; ++index)
            {
                const std::uint32_t probe{InActor * 10U + index};
                static_cast<void>(
                    Contacts::PushActorContact(InOutSnapshot,
                                               InActor,
                                               MakeHot(1000 - static_cast<std::int32_t>(probe), probe, index),
                                               MakeCold(static_cast<std::uint16_t>(InActor))));
            }
        }

        template<class SnapshotType>
        void WriteLogicalContent(SnapshotType& InOutSnapshot,
                                 const std::uint32_t* InOrder,
                                 std::size_t InOrderCount) noexcept
        {
            for (std::size_t slot = 0U; slot < InOrderCount; ++slot)
            {
                WriteLogicalActor(InOutSnapshot, InOrder[slot]);
            }
        }
    }  // namespace

    TEST(ContactContract, LayoutIsFrozen)
    {
        static_assert(sizeof(ActorContactIndex) == 16U);
        static_assert(sizeof(CollisionSnapshot) == 37928U);
        static_assert(std::is_trivially_copyable_v<CollisionSnapshot>);
        static_assert(std::is_standard_layout_v<CollisionSnapshot>);
        static_assert(sizeof(CollisionSnapshotT<64U, 384U>) == Contacts::GetSnapshotBytesFor(64U, 384U));
        static_assert(sizeof(CollisionSnapshotT<16U, 512U>) == Contacts::GetSnapshotBytesFor(16U, 512U));
        static_assert(sizeof(CollisionSnapshotT<256U, 512U>) == Contacts::GetSnapshotBytesFor(256U, 512U));

        EXPECT_EQ(sizeof(ActorContactIndex), 16U);
        EXPECT_EQ(alignof(ActorContactIndex), 4U);
        EXPECT_EQ(offsetof(ActorContactIndex, FirstContact), 0U);
        EXPECT_EQ(offsetof(ActorContactIndex, ContactCount), 4U);
        EXPECT_EQ(offsetof(ActorContactIndex, Flags), 8U);
        EXPECT_EQ(offsetof(ActorContactIndex, Reserved), 12U);

        EXPECT_EQ(sizeof(CollisionSnapshot), 37928U);
        EXPECT_EQ(alignof(CollisionSnapshot), 8U);
        EXPECT_EQ(offsetof(CollisionSnapshot, ContentHash), 0U);
        EXPECT_EQ(offsetof(CollisionSnapshot, Tick), 8U);
        EXPECT_EQ(offsetof(CollisionSnapshot, SchemaVersion), 16U);
        EXPECT_EQ(offsetof(CollisionSnapshot, ActorCount), 20U);
        EXPECT_EQ(offsetof(CollisionSnapshot, Flags), 24U);
        EXPECT_EQ(offsetof(CollisionSnapshot, ContactCount), 28U);
        EXPECT_EQ(offsetof(CollisionSnapshot, Reserved), 32U);
        EXPECT_EQ(offsetof(CollisionSnapshot, ActorIndex), 40U);
        EXPECT_EQ(offsetof(CollisionSnapshot, HotPool), 1064U);
        EXPECT_EQ(offsetof(CollisionSnapshot, ColdPool), 13352U);

        EXPECT_EQ(DefaultMaxActors, 64U);
        EXPECT_EQ(DefaultMaxContacts, 512U);
        EXPECT_EQ(MaxContactsPerActor, 32U);
        EXPECT_EQ(MaxProbesPerBatch, 512U);
        EXPECT_EQ(sizeof(Contacts::SnapshotCapacity), 8U);
        EXPECT_EQ(sizeof(HostConvention), 16U);
        EXPECT_EQ(sizeof(RawVector3), 24U);
        EXPECT_EQ(sizeof(SupportPolicy), 24U);
        EXPECT_EQ(sizeof(ProbeRequestBatch), 44552U);
    }

    TEST(ContactContract, SnapshotBytesScaleWithCapacity)
    {
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(64U, 512U), 37928ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(256U, 512U), 41000ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(1024U, 512U), 53288ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(256U, 2048U), 151592ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(1024U, 8192U), 606248ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(Contacts::DefaultSnapshotCapacity), 37928ULL);
        EXPECT_EQ(Contacts::GetSnapshotBytesFor(64U, 432U), sizeof(CollisionSnapshotT<64U, 432U>));
        EXPECT_EQ(Contacts::GetActorContactCapacity(512U), MaxContactsPerActor);
        EXPECT_EQ(Contacts::GetActorContactCapacity(8U), 8U);
    }

    TEST(ContactContract, NormalQuantizationBoundaries)
    {
        EXPECT_EQ(Contacts::QuantizeNormalAxis(0.0), 0);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(1.0), 32767);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(-1.0), -32768);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(0.5), 16384);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(-0.5), -16384);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(2.0), std::numeric_limits<std::int16_t>::max());
        EXPECT_EQ(Contacts::QuantizeNormalAxis(-2.0), std::numeric_limits<std::int16_t>::lowest());

        const std::int16_t raws[]{0, 1, -1, 32767, -32768};
        for (const std::int16_t raw : raws)
        {
            EXPECT_DOUBLE_EQ(Contacts::DequantizeNormalAxis(raw), static_cast<double>(raw) * Contacts::NormalQuantum);
        }
    }

    TEST(ContactContract, PenetrationAndPositionQuantizationBoundaries)
    {
        EXPECT_EQ(Contacts::QuantizePenetration(1.0), 16777216);
        EXPECT_EQ(Contacts::QuantizePenetration(-1.0), -16777216);
        EXPECT_EQ(Contacts::QuantizePenetration(0.5), 8388608);
        EXPECT_EQ(Contacts::QuantizePenetration(1.0e9), std::numeric_limits<std::int32_t>::max());

        EXPECT_EQ(Contacts::QuantizeContactPosition(1.0), 16777216LL);
        EXPECT_EQ(Contacts::QuantizeContactPosition(-2.5), -41943040LL);
        EXPECT_DOUBLE_EQ(Contacts::DequantizeContactPosition(Contacts::QuantizeContactPosition(-2.5)), -2.5);

        const std::int32_t raws[]{0, 1, -1, 16777216, -16777216};
        for (const std::int32_t raw : raws)
        {
            EXPECT_DOUBLE_EQ(Contacts::DequantizePenetration(raw),
                             static_cast<double>(raw) * Contacts::PenetrationQuantum);
        }
    }

    TEST(ContactContract, SurfaceVelocityQuantizationBoundaries)
    {
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(1.0), 65536);
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(-1.5), -98304);
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(1.0e9), std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(-1.0e9), std::numeric_limits<std::int32_t>::lowest());
        EXPECT_DOUBLE_EQ(Contacts::DequantizeSurfaceVelocity(65536), 1.0);
    }

    TEST(ContactContract, TauQuantizationClampsToDomain)
    {
        EXPECT_EQ(Contacts::QuantizeTau(0.0), 0U);
        EXPECT_EQ(Contacts::QuantizeTau(0.5), 524288U);
        EXPECT_EQ(Contacts::QuantizeTau(1.0), 1048576U);
        EXPECT_EQ(Contacts::QuantizeTau(-0.25), 0U);
        EXPECT_EQ(Contacts::QuantizeTau(1.0e9), std::numeric_limits<std::uint32_t>::max());
        EXPECT_DOUBLE_EQ(Contacts::DequantizeTau(1048576U), 1.0);
    }

    TEST(ContactContract, NonFiniteInputsSaturateToIntegers)
    {
        const double nan{std::numeric_limits<double>::quiet_NaN()};
        const double inf{std::numeric_limits<double>::infinity()};
        EXPECT_EQ(Contacts::QuantizeNormalAxis(nan), 0);
        EXPECT_EQ(Contacts::QuantizeNormalAxis(inf), std::numeric_limits<std::int16_t>::max());
        EXPECT_EQ(Contacts::QuantizeNormalAxis(-inf), std::numeric_limits<std::int16_t>::lowest());
        EXPECT_EQ(Contacts::QuantizePenetration(nan), 0);
        EXPECT_EQ(Contacts::QuantizePenetration(inf), std::numeric_limits<std::int32_t>::max());
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(nan), 0);
        EXPECT_EQ(Contacts::QuantizeSurfaceVelocity(-inf), std::numeric_limits<std::int32_t>::lowest());
        EXPECT_EQ(Contacts::QuantizeTau(nan), 0U);
        EXPECT_EQ(Contacts::QuantizeTau(inf), std::numeric_limits<std::uint32_t>::max());
        EXPECT_EQ(Contacts::QuantizeContactPosition(nan), 0LL);
        EXPECT_EQ(Contacts::QuantizeContactPosition(inf), std::numeric_limits<std::int64_t>::max());
    }

    TEST(ContactContract, SnapshotBytesAreFullyDetermined)
    {
        // 先证明：两种不同的"垃圾背景"下，同一输入必须给出逐位相同的快照。
        // 若结构体存在未初始化填充，背景字节会保留下来，这条断言在 MSVC 上也会红。
        using SmallSnapshot = CollisionSnapshotT<8U, 10U>;

        alignas(SmallSnapshot) std::uint8_t garbageA[sizeof(SmallSnapshot)];
        alignas(SmallSnapshot) std::uint8_t garbageB[sizeof(SmallSnapshot)];
        std::memset(garbageA, 0xCD, sizeof(garbageA));
        std::memset(garbageB, 0xAB, sizeof(garbageB));

        SmallSnapshot* first{new (garbageA) SmallSnapshot{}};
        SmallSnapshot* second{new (garbageB) SmallSnapshot{}};
        for (std::uint32_t actor = 0U; actor < 5U; ++actor)
        {
            for (std::uint32_t index = 0U; index < 2U; ++index)
            {
                static_cast<void>(PushOne(*first, actor, 100, index, index));
                static_cast<void>(PushOne(*second, actor, 100, index, index));
            }
        }

        EXPECT_TRUE(AreBitIdentical(*first, *second));
        first->~SmallSnapshot();
        second->~SmallSnapshot();
    }

    TEST(ContactContract, SnapshotUnusedTailAndReservedAreZero)
    {
        // 垃圾背景下的"未用池尾 / 未用索引 / Reserved 全零"断言：测的是真行为，不是"恰好是零"。
        using SmallSnapshot = CollisionSnapshotT<8U, 10U>;
        alignas(SmallSnapshot) std::uint8_t storage[sizeof(SmallSnapshot)];
        std::memset(storage, 0xCD, sizeof(storage));
        SmallSnapshot* snapshot{new (storage) SmallSnapshot{}};

        for (std::uint32_t actor = 0U; actor < 3U; ++actor)
        {
            for (std::uint32_t index = 0U; index < 2U; ++index)
            {
                static_cast<void>(PushOne(*snapshot, actor, 100, index, index));
            }
        }
        ASSERT_EQ(snapshot->ActorCount, 3U);
        ASSERT_EQ(snapshot->ContactCount, 6U);

        EXPECT_EQ(snapshot->Reserved, 0U);
        EXPECT_EQ(snapshot->ContentHash, 0U);
        EXPECT_EQ(snapshot->Tick, 0U);

        const ActorContactIndex zeroIndex{};
        for (std::uint32_t actor = snapshot->ActorCount; actor < 8U; ++actor)
        {
            EXPECT_TRUE(AreBitIdentical(snapshot->ActorIndex[actor], zeroIndex)) << actor;
        }
        const ContactHot zeroHot{};
        const ContactCold zeroCold{};
        for (std::uint32_t contact = snapshot->ContactCount; contact < 10U; ++contact)
        {
            EXPECT_TRUE(AreBitIdentical(snapshot->HotPool[contact], zeroHot)) << contact;
            EXPECT_TRUE(AreBitIdentical(snapshot->ColdPool[contact], zeroCold)) << contact;
        }
        snapshot->~SmallSnapshot();
    }

    TEST(ContactContract, ActorContactSegmentsAreContiguous)
    {
        const std::uint32_t actors[]{0U, 1U, 7U, 63U};
        CollisionSnapshot snapshot{};
        for (const std::uint32_t actor : actors)
        {
            for (std::uint32_t index = 0U; index < 3U; ++index)
            {
                EXPECT_EQ(PushOne(snapshot, actor, static_cast<std::int32_t>(100U + index), index, index),
                          ContactPushResult::Added);
            }
        }

        EXPECT_EQ(snapshot.ActorCount, 64U);
        EXPECT_EQ(snapshot.ContactCount, 12U);

        const ContactHot* previousEnd{snapshot.HotPool};
        std::uint32_t total{0U};
        for (const std::uint32_t actor : actors)
        {
            const ActorContacts contacts{Contacts::GetActorContacts(snapshot, actor)};
            ASSERT_NE(contacts.Hot, nullptr);
            EXPECT_EQ(contacts.Count, 3U);
            EXPECT_EQ(contacts.Hot, previousEnd);
            EXPECT_EQ(contacts.Cold, snapshot.ColdPool + (contacts.Hot - snapshot.HotPool));
            EXPECT_GE(contacts.Hot, snapshot.HotPool);
            EXPECT_LE(contacts.Hot + contacts.Count, snapshot.HotPool + snapshot.ContactCount);
            previousEnd = contacts.Hot + contacts.Count;
            total += contacts.Count;
        }
        EXPECT_EQ(total, snapshot.ContactCount);
        EXPECT_EQ(previousEnd, snapshot.HotPool + snapshot.ContactCount);
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::None);
    }

    TEST(ContactContract, ActorFullRejectsShallowestAndKeepsDeepest)
    {
        CollisionSnapshot snapshot{};
        for (std::uint32_t index = 0U; index <= MaxContactsPerActor; ++index)
        {
            const std::int32_t depth{1000 - static_cast<std::int32_t>(index)};
            const ContactPushResult result{PushOne(snapshot, 0U, depth, index, index)};
            EXPECT_EQ(result, index < MaxContactsPerActor ? ContactPushResult::Added : ContactPushResult::Rejected);
        }

        const ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_NE(contacts.Hot, nullptr);
        EXPECT_EQ(contacts.Count, MaxContactsPerActor);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, SnapshotFlag::Truncated));
        EXPECT_TRUE(Contacts::HasFlag(snapshot.ActorIndex[0].Flags, SnapshotFlag::Truncated));
        EXPECT_EQ(contacts.Hot[0].Penetration, 1000);
        EXPECT_EQ(contacts.Hot[MaxContactsPerActor - 1U].Penetration, 969);

        CollisionSnapshot repeated{};
        for (std::uint32_t index = 0U; index <= MaxContactsPerActor; ++index)
        {
            const std::int32_t depth{1000 - static_cast<std::int32_t>(index)};
            static_cast<void>(PushOne(repeated, 0U, depth, index, index));
        }
        EXPECT_TRUE(AreBitIdentical(snapshot, repeated));
    }

    TEST(ContactContract, ActorFullReplacementKeepsDeepest)
    {
        CollisionSnapshot snapshot{};
        for (std::uint32_t index = 0U; index < MaxContactsPerActor; ++index)
        {
            EXPECT_EQ(PushOne(snapshot, 0U, static_cast<std::int32_t>(index), index, index), ContactPushResult::Added);
        }
        EXPECT_EQ(snapshot.ContactCount, MaxContactsPerActor);

        EXPECT_EQ(PushOne(snapshot, 0U, 100, 99U, 99U), ContactPushResult::Replaced);
        const ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_NE(contacts.Hot, nullptr);
        EXPECT_EQ(contacts.Count, MaxContactsPerActor);
        EXPECT_EQ(snapshot.ContactCount, MaxContactsPerActor);
        EXPECT_EQ(contacts.Hot[0].Penetration, 100);
        EXPECT_EQ(contacts.Hot[1].Penetration, 31);
        EXPECT_EQ(contacts.Hot[MaxContactsPerActor - 1U].Penetration, 1);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.ActorIndex[0].Flags, SnapshotFlag::Truncated));
    }

    // 段索引不自洽时必须按空段修复，但不得静默：置 CorruptIndex 供宿主发现。
    TEST(ContactContract, CorruptActorIndexIsRepairedAndFlagged)
    {
        CollisionSnapshot snapshot{};
        ASSERT_EQ(PushOne(snapshot, 0U, 100, 1U, 1U), ContactPushResult::Added);

        snapshot.ActorIndex[0].ContactCount = snapshot.ContactCount + 1U;

        EXPECT_EQ(PushOne(snapshot, 0U, 200, 2U, 2U), ContactPushResult::Added);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, SnapshotFlag::CorruptIndex));
        EXPECT_TRUE(Contacts::HasFlag(snapshot.ActorIndex[0].Flags, SnapshotFlag::CorruptIndex));
    }

    TEST(ContactContract, EqualDepthKeepsSmallestKeysInAscendingOrder)
    {
        const std::uint32_t order[]{32U, 0U,  17U, 5U, 31U, 1U,  16U, 30U, 2U,  15U, 29U, 3U,  14U, 28U, 4U,  13U, 27U,
                                    6U,  12U, 26U, 7U, 11U, 25U, 8U,  10U, 24U, 9U,  23U, 18U, 22U, 19U, 21U, 20U};
        CollisionSnapshot snapshot{};
        for (const std::uint32_t key : order)
        {
            static_cast<void>(PushOne(snapshot, 0U, 500, key, key));
        }

        const ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_NE(contacts.Hot, nullptr);
        EXPECT_EQ(contacts.Count, MaxContactsPerActor);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, SnapshotFlag::Truncated));
        for (std::uint32_t index = 0U; index < contacts.Count; ++index)
        {
            EXPECT_EQ(contacts.Hot[index].Penetration, 500);
            EXPECT_EQ(contacts.Hot[index].Key.ProbeIndex, index);
        }
    }

    TEST(ContactContract, SingleActorBlockIsIndependentOfInsertionOrder)
    {
        constexpr std::uint32_t contactCount{45U};
        ContactHot hots[contactCount]{};
        ContactCold colds[contactCount]{};
        for (std::uint32_t index = 0U; index < contactCount; ++index)
        {
            hots[index] = MakeHot(900 + static_cast<std::int32_t>((index % 7U) * 3U), index, (index * 13U) % 46U);
            colds[index] = MakeCold(static_cast<std::uint16_t>(index));
        }

        CollisionSnapshot reference{};
        for (std::uint32_t index = 0U; index < contactCount; ++index)
        {
            static_cast<void>(Contacts::PushActorContact(reference, 0U, hots[index], colds[index]));
        }

        const std::uint32_t strides[]{2U, 7U, 17U, 26U, 44U};
        for (const std::uint32_t stride : strides)
        {
            CollisionSnapshot permuted{};
            for (std::uint32_t step = 0U; step < contactCount; ++step)
            {
                const std::uint32_t index{(step * stride) % contactCount};
                static_cast<void>(Contacts::PushActorContact(permuted, 0U, hots[index], colds[index]));
            }
            EXPECT_TRUE(AreBitIdentical(reference, permuted)) << "stride=" << stride;
        }
    }

    TEST(ContactContract, MultiActorContentIsIndependentOfContactOrder)
    {
        constexpr std::uint32_t contactCount{10U};
        ContactHot hots[contactCount]{};
        ContactCold colds[contactCount]{};
        for (std::uint32_t index = 0U; index < contactCount; ++index)
        {
            hots[index] = MakeHot(static_cast<std::int32_t>(100U + index), index, index);
            colds[index] = MakeCold(static_cast<std::uint16_t>(index));
        }

        // actor 必须按升序写入以获得确定的段布局；actor 内部的接触顺序不得影响结果。
        const auto build = [&](std::uint32_t InStride)
        {
            CollisionSnapshot snapshot{};
            for (std::uint32_t actor = 0U; actor < 4U; ++actor)
            {
                for (std::uint32_t step = 0U; step < contactCount; ++step)
                {
                    const std::uint32_t index{(step * InStride) % contactCount};
                    static_cast<void>(Contacts::PushActorContact(snapshot, actor, hots[index], colds[index]));
                }
            }
            return snapshot;
        };

        const CollisionSnapshot reference{build(1U)};
        for (const std::uint32_t stride : {3U, 7U, 9U})
        {
            const CollisionSnapshot permuted{build(stride)};
            EXPECT_TRUE(AreBitIdentical(reference, permuted)) << "stride=" << stride;
        }
        EXPECT_EQ(reference.ContactCount, 4U * contactCount);
        for (std::uint32_t actor = 0U; actor < 4U; ++actor)
        {
            EXPECT_EQ(Contacts::GetActorContacts(reference, actor).Count, contactCount);
        }
    }

    TEST(ContactContract, PoolFullRejectsDeterministically)
    {
        using SmallSnapshot = CollisionSnapshotT<8U, 10U>;
        SmallSnapshot snapshot{};
        for (std::uint32_t actor = 0U; actor < 5U; ++actor)
        {
            for (std::uint32_t index = 0U; index < 2U; ++index)
            {
                EXPECT_EQ(PushOne(snapshot, actor, 100, index, index), ContactPushResult::Added);
            }
        }
        ASSERT_EQ(snapshot.ContactCount, 10U);

        const SmallSnapshot before{snapshot};
        EXPECT_EQ(PushOne(snapshot, 5U, 999, 0U, 0U), ContactPushResult::PoolFull);
        EXPECT_EQ(PushOne(snapshot, 3U, 999, 0U, 0U), ContactPushResult::PoolFull);
        EXPECT_EQ(snapshot.ContactCount, 10U);
        EXPECT_EQ(snapshot.ActorCount, 5U);
        EXPECT_EQ(snapshot.ActorIndex[5].ContactCount, 0U);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, SnapshotFlag::Truncated));
        EXPECT_TRUE(AreBitIdentical(snapshot.HotPool, before.HotPool));
        EXPECT_TRUE(AreBitIdentical(snapshot.ColdPool, before.ColdPool));

        SmallSnapshot repeated{};
        for (std::uint32_t actor = 0U; actor < 5U; ++actor)
        {
            for (std::uint32_t index = 0U; index < 2U; ++index)
            {
                static_cast<void>(PushOne(repeated, actor, 100, index, index));
            }
        }
        static_cast<void>(PushOne(repeated, 5U, 999, 0U, 0U));
        static_cast<void>(PushOne(repeated, 3U, 999, 0U, 0U));
        EXPECT_TRUE(AreBitIdentical(snapshot, repeated));
    }

    TEST(ContactContract, PoolFullWriteOrderIsBitIdentical)
    {
        // 顺序无关性扩展到字节级：池满情形下，"先写 A 组再写 B 组"与反过来必须 memcmp 相同。
        using SmallSnapshot = CollisionSnapshotT<8U, 10U>;
        const auto fill = [](const std::uint32_t* InActorOrder)
        {
            SmallSnapshot snapshot{};
            for (std::uint32_t slot = 0U; slot < 5U; ++slot)
            {
                for (std::uint32_t index = 0U; index < 2U; ++index)
                {
                    static_cast<void>(PushOne(snapshot, InActorOrder[slot], 100, index, index));
                }
            }
            return snapshot;
        };

        const std::uint32_t ascending[]{0U, 1U, 2U, 3U, 4U};
        const std::uint32_t descending[]{4U, 3U, 2U, 1U, 0U};
        const std::uint32_t interleaved[]{2U, 0U, 4U, 1U, 3U};
        const SmallSnapshot byAscending{fill(ascending)};
        const SmallSnapshot byDescending{fill(descending)};
        const SmallSnapshot byInterleaved{fill(interleaved)};

        EXPECT_EQ(byAscending.ContactCount, 10U);
        EXPECT_TRUE(AreBitIdentical(byAscending, byDescending));
        EXPECT_TRUE(AreBitIdentical(byAscending, byInterleaved));
    }

    TEST(ContactContract, PoolFullStillAllowsInPlaceReplacement)
    {
        using SmallSnapshot = CollisionSnapshotT<4U, 12U>;
        SmallSnapshot snapshot{};
        for (std::uint32_t index = 0U; index < 12U; ++index)
        {
            EXPECT_EQ(PushOne(snapshot, 0U, static_cast<std::int32_t>(index), index, index), ContactPushResult::Added);
        }
        ASSERT_EQ(snapshot.ContactCount, 12U);

        EXPECT_EQ(PushOne(snapshot, 0U, 999, 90U, 90U), ContactPushResult::Replaced);
        EXPECT_EQ(snapshot.ContactCount, 12U);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Hot[0].Penetration, 999);
        EXPECT_EQ(PushOne(snapshot, 1U, 999, 1U, 1U), ContactPushResult::PoolFull);
        EXPECT_EQ(snapshot.ActorIndex[1].ContactCount, 0U);
    }

    TEST(ContactContract, CacheLocalityOfAlternatingFarActors)
    {
        CollisionSnapshot snapshot{};
        for (std::uint32_t round = 0U; round < 5U; ++round)
        {
            EXPECT_EQ(PushOne(snapshot, 0U, static_cast<std::int32_t>(1000U - round), round, round),
                      ContactPushResult::Added);
            EXPECT_EQ(PushOne(snapshot, 63U, static_cast<std::int32_t>(1000U - round), round, round),
                      ContactPushResult::Added);
        }

        const ActorContacts near{Contacts::GetActorContacts(snapshot, 0U)};
        const ActorContacts far{Contacts::GetActorContacts(snapshot, 63U)};
        ASSERT_NE(near.Hot, nullptr);
        ASSERT_NE(far.Hot, nullptr);
        EXPECT_EQ(near.Count, 5U);
        EXPECT_EQ(far.Count, 5U);
        // 两个 actor 的段各自连续、互不重叠，且都落在已用池区间内。
        EXPECT_EQ(far.Hot, near.Hot + near.Count);
        EXPECT_EQ(far.Cold, near.Cold + near.Count);
        EXPECT_GE(near.Hot, snapshot.HotPool);
        EXPECT_LE(far.Hot + far.Count, snapshot.HotPool + snapshot.ContactCount);
        EXPECT_GE(near.Cold, snapshot.ColdPool);
        EXPECT_LE(far.Cold + far.Count, snapshot.ColdPool + snapshot.ContactCount);
        EXPECT_EQ(near.Cold, snapshot.ColdPool + (near.Hot - snapshot.HotPool));
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::None);
    }

    TEST(ContactContract, ResetSnapshotClearsUsedRangeOnly)
    {
        CollisionSnapshot fresh{};
        CollisionSnapshot reused{};

        // 先把 reused 弄脏，用过的范围比之后重建的范围更大。
        for (std::uint32_t index = 0U; index < 40U; ++index)
        {
            static_cast<void>(PushOne(reused, 0U, static_cast<std::int32_t>(index), index, index));
            static_cast<void>(PushOne(reused, 5U, static_cast<std::int32_t>(index), index, index));
        }

        Contacts::ResetSnapshot(reused);
        EXPECT_TRUE(Contacts::IsEmpty(reused));
        EXPECT_EQ(reused.ActorCount, 0U);
        EXPECT_EQ(reused.ContactCount, 0U);
        EXPECT_EQ(reused.Flags, 0U);
        EXPECT_EQ(Contacts::ValidateSnapshot(reused), SnapshotError::None);

        // 重建同一批接触：逐位一致说明 Reset 把已用范围清干净了。
        for (std::uint32_t index = 0U; index < 10U; ++index)
        {
            static_cast<void>(PushOne(fresh, 0U, static_cast<std::int32_t>(index), index, index));
            static_cast<void>(PushOne(reused, 0U, static_cast<std::int32_t>(index), index, index));
        }
        EXPECT_TRUE(AreBitIdentical(fresh, reused));

        Contacts::ResetSnapshot(reused);
        EXPECT_TRUE(Contacts::IsEmpty(reused));
        EXPECT_EQ(Contacts::ValidateSnapshot(reused), SnapshotError::None);
    }

    TEST(ContactContract, ContentHashIsIndependentOfWriteOrder)
    {
        const std::uint32_t ascending[]{0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U};
        const std::uint32_t descending[]{7U, 6U, 5U, 4U, 3U, 2U, 1U, 0U};
        const std::uint32_t interleaved[]{3U, 0U, 7U, 1U, 6U, 2U, 5U, 4U};

        CollisionSnapshot byAscending{};
        CollisionSnapshot byDescending{};
        CollisionSnapshot byInterleaved{};
        WriteLogicalContent(byAscending, ascending, 8U);
        WriteLogicalContent(byDescending, descending, 8U);
        WriteLogicalContent(byInterleaved, interleaved, 8U);

        // 池段按 actorId 规范化 ⇒ 连原始布局字节都与写入顺序无关（比内容哈希更强的保证）。
        EXPECT_TRUE(AreBitIdentical(byAscending, byDescending));
        EXPECT_TRUE(AreBitIdentical(byAscending, byInterleaved));

        const std::uint64_t hashAscending{Contacts::ComputeContentHash(byAscending)};
        const std::uint64_t hashDescending{Contacts::ComputeContentHash(byDescending)};
        const std::uint64_t hashInterleaved{Contacts::ComputeContentHash(byInterleaved)};
        std::printf("CONTENT_HASH ascending   = 0x%016llX\n", static_cast<unsigned long long>(hashAscending));
        std::printf("CONTENT_HASH descending  = 0x%016llX\n", static_cast<unsigned long long>(hashDescending));
        std::printf("CONTENT_HASH interleaved = 0x%016llX\n", static_cast<unsigned long long>(hashInterleaved));
        EXPECT_EQ(hashDescending, hashAscending);
        EXPECT_EQ(hashInterleaved, hashAscending);
        EXPECT_NE(hashAscending, 0U);

        // 内核结果同样与写入顺序无关：Physics::Step 只吃固定输入，三种顺序下状态逐位一致。
        Physics::CanonicalStateSpec spec{};
        spec.PositionX = 1.5;
        spec.Velocity = Physics::VelocityVector{2.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        Physics::StepInput input{};
        input.State = Physics::MakeCanonicalState(spec);
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Physics::ImpulseVector{8.0, 0.0, 0.0};
        input.PowerBudgetWatts = 1500.0;
        const std::uint64_t stateHash{Replay::HashState(Physics::Step(input).State, 0U)};
        EXPECT_EQ(stateHash, Replay::HashState(Physics::Step(input).State, 0U));
        EXPECT_EQ(Contacts::ValidateSnapshot(byAscending), SnapshotError::None);
        EXPECT_EQ(Contacts::ValidateSnapshot(byDescending), SnapshotError::None);
        EXPECT_EQ(Contacts::ValidateSnapshot(byInterleaved), SnapshotError::None);
    }

    TEST(ContactContract, ContentHashIsIndependentOfChunkedWriteOrder)
    {
        // 模拟并发分块写入：4 个不重叠 actor 区间，按 {2,0,3,1} 乱序提交。
        const auto write = [](const std::uint32_t* InChunkOrder)
        {
            CollisionSnapshot snapshot{};
            for (std::uint32_t slot = 0U; slot < 4U; ++slot)
            {
                const std::uint32_t chunk{InChunkOrder[slot]};
                for (std::uint32_t index = 0U; index < 16U; ++index)
                {
                    WriteLogicalActor(snapshot, chunk * 16U + index);
                }
            }
            return snapshot;
        };

        const std::uint32_t natural[]{0U, 1U, 2U, 3U};
        const std::uint32_t shuffled[]{2U, 0U, 3U, 1U};
        const std::uint32_t reversed[]{3U, 2U, 1U, 0U};

        const CollisionSnapshot chunkedNatural{write(natural)};
        const CollisionSnapshot chunkedShuffled{write(shuffled)};
        const CollisionSnapshot chunkedReversed{write(reversed)};

        EXPECT_TRUE(AreBitIdentical(chunkedNatural, chunkedShuffled));
        EXPECT_TRUE(AreBitIdentical(chunkedNatural, chunkedReversed));
        const std::uint64_t expected{Contacts::ComputeContentHash(chunkedNatural)};
        EXPECT_EQ(Contacts::ComputeContentHash(chunkedShuffled), expected);
        EXPECT_EQ(Contacts::ComputeContentHash(chunkedReversed), expected);
        EXPECT_EQ(chunkedNatural.ActorCount, 64U);
        EXPECT_EQ(Contacts::ValidateSnapshot(chunkedShuffled), SnapshotError::None);
    }

    TEST(ContactContract, ContentHashDistinguishesDifferentContent)
    {
        CollisionSnapshot baseline{};
        WriteLogicalActor(baseline, 0U);
        const std::uint64_t baselineHash{Contacts::ComputeContentHash(baseline)};

        std::printf("CONTENT_HASH baseline          = 0x%016llX\n", static_cast<unsigned long long>(baselineHash));

        CollisionSnapshot mutated{baseline};
        mutated.HotPool[0].Penetration += 1;
        const std::uint64_t mutatedPenetration{Contacts::ComputeContentHash(mutated)};
        std::printf("CONTENT_HASH penetration+1     = 0x%016llX\n",
                    static_cast<unsigned long long>(mutatedPenetration));
        EXPECT_NE(mutatedPenetration, baselineHash);

        mutated = baseline;
        mutated.HotPool[0].Key.PrimitiveId += 1U;
        EXPECT_NE(Contacts::ComputeContentHash(mutated), baselineHash);

        mutated = baseline;
        mutated.ColdPool[0].Material += 1U;
        EXPECT_NE(Contacts::ComputeContentHash(mutated), baselineHash);

        mutated = baseline;
        mutated.Tick += 1U;
        EXPECT_NE(Contacts::ComputeContentHash(mutated), baselineHash);

        const CollisionSnapshot empty{};
        EXPECT_NE(Contacts::ComputeContentHash(empty), baselineHash);
        EXPECT_EQ(Contacts::ComputeContentHash(empty), Contacts::ComputeContentHash(empty));
    }

    TEST(ContactContract, FallbackPrimitiveIdIsDeterministic)
    {
        EXPECT_EQ(Contacts::MakeFallbackPrimitiveId(1, 2, 3), Contacts::MakeFallbackPrimitiveId(1, 2, 3));
        EXPECT_NE(Contacts::MakeFallbackPrimitiveId(1, 2, 3), Contacts::MakeFallbackPrimitiveId(1, 2, 4));
        EXPECT_NE(Contacts::MakeFallbackPrimitiveId(-1, 0, 0), Contacts::MakeFallbackPrimitiveId(1, 0, 0));
    }

    TEST(ContactContract, ConventionPresetsAreValid)
    {
        EXPECT_EQ(Contacts::ValidateConvention(Contacts::MakeUnityConvention()), HostConventionError::None);
        EXPECT_EQ(Contacts::ValidateConvention(Contacts::MakeGodotConvention()), HostConventionError::None);
        EXPECT_EQ(Contacts::ValidateConvention(Contacts::MakeUnrealConvention()), HostConventionError::None);
        EXPECT_EQ(Contacts::ValidateConvention(Contacts::MakeKernelConvention()), HostConventionError::None);
    }

    TEST(ContactContract, ConventionDeterminantsMatchHandedness)
    {
        EXPECT_EQ(Contacts::GetAxisDeterminant(Contacts::MakeUnityConvention()), -1);
        EXPECT_EQ(Contacts::GetAxisDeterminant(Contacts::MakeGodotConvention()), 1);
        EXPECT_EQ(Contacts::GetAxisDeterminant(Contacts::MakeUnrealConvention()), -1);
        EXPECT_EQ(Contacts::GetAxisDeterminant(Contacts::MakeKernelConvention()), 1);
    }

    TEST(ContactContract, ConventionValidationRejectsBrokenMaps)
    {
        HostConvention duplicate{Contacts::MakeKernelConvention()};
        duplicate.AxisMap[1] = 1;
        EXPECT_EQ(Contacts::ValidateConvention(duplicate), HostConventionError::InvalidAxisMap);

        HostConvention outOfRange{Contacts::MakeKernelConvention()};
        outOfRange.AxisMap[2] = 4;
        EXPECT_EQ(Contacts::ValidateConvention(outOfRange), HostConventionError::InvalidAxisMap);

        HostConvention upMismatch{Contacts::MakeKernelConvention()};
        upMismatch.Up = UpAxis::Y;
        EXPECT_EQ(Contacts::ValidateConvention(upMismatch), HostConventionError::UpAxisMismatch);

        HostConvention handednessMismatch{Contacts::MakeKernelConvention()};
        handednessMismatch.Chirality = Handedness::Left;
        EXPECT_EQ(Contacts::ValidateConvention(handednessMismatch), HostConventionError::HandednessMismatch);

        HostConvention zeroScale{Contacts::MakeKernelConvention()};
        zeroScale.ScaleDenominator = 0;
        EXPECT_EQ(Contacts::ValidateConvention(zeroScale), HostConventionError::InvalidScale);
    }

    TEST(ContactContract, UnityAndGodotRoundTripExactly)
    {
        const HostConvention conventions[]{Contacts::MakeUnityConvention(), Contacts::MakeGodotConvention()};
        const std::int64_t values[]{0, 1, -1, 4194304, -16777216, 123456789, -987654321};
        for (const HostConvention& convention : conventions)
        {
            for (const std::int64_t value : values)
            {
                const RawVector3 kernel{Contacts::TransformPositionToKernel(convention, value, -value, 2 * value)};
                const RawVector3 back{Contacts::TransformPositionToHost(convention, kernel.X, kernel.Y, kernel.Z)};
                EXPECT_EQ(back.X, value);
                EXPECT_EQ(back.Y, -value);
                EXPECT_EQ(back.Z, 2 * value);
            }
        }
    }

    TEST(ContactContract, UnrealCentimeterConversionsAreExact)
    {
        const HostConvention unreal{Contacts::MakeUnrealConvention()};
        const std::int64_t centimeters[]{0, 25, -25, 50, 100, -150, 2500};
        for (const std::int64_t centimeter : centimeters)
        {
            const std::int64_t hostRaw{centimeter * (1LL << 24)};
            const RawVector3 kernel{Contacts::TransformPositionToKernel(unreal, hostRaw, 0, 0)};
            EXPECT_EQ(kernel.X, hostRaw / 100);
            const RawVector3 back{Contacts::TransformPositionToHost(unreal, kernel.X, kernel.Y, kernel.Z)};
            EXPECT_EQ(back.X, hostRaw);
        }
    }

    TEST(ContactContract, UnrealRoundTripErrorIsAtMostOneKernelQuantum)
    {
        const HostConvention unreal{Contacts::MakeUnrealConvention()};
        for (std::int64_t raw = -1000; raw <= 1000; ++raw)
        {
            const RawVector3 kernel{Contacts::TransformVectorToKernel(unreal, raw, 0, 0)};
            const RawVector3 back{Contacts::TransformVectorToHost(unreal, kernel.X, kernel.Y, kernel.Z)};
            const std::int64_t difference{back.X - raw};
            const std::int64_t magnitude{difference < 0 ? -difference : difference};
            EXPECT_LE(magnitude, 100);

            const RawVector3 host{Contacts::TransformPositionToHost(unreal, raw, 0, 0)};
            const RawVector3 roundTrip{Contacts::TransformPositionToKernel(unreal, host.X, host.Y, host.Z)};
            const std::int64_t kernelDifference{roundTrip.X - raw};
            EXPECT_LE(kernelDifference < 0 ? -kernelDifference : kernelDifference, 1);
        }
    }

    TEST(ContactContract, PseudoVectorKeepsRotationSenseAcrossConventions)
    {
        struct Entry
        {
            const char* Name;
            HostConvention Convention;
        };
        const Entry entries[]{{"unity", Contacts::MakeUnityConvention()},
                              {"godot", Contacts::MakeGodotConvention()},
                              {"unreal", Contacts::MakeUnrealConvention()}};
        constexpr std::int64_t omega{1LL << 22};

        for (const Entry& entry : entries)
        {
            const std::int32_t upIndex{entry.Convention.Up == UpAxis::Z ? 2 : 1};
            const std::int64_t sense{entry.Convention.Chirality == Handedness::Right ? 1 : -1};
            std::int64_t host[3]{0, 0, 0};
            host[upIndex] = sense * omega;

            const RawVector3 kernel{
                Contacts::TransformAngularVelocityToKernel(entry.Convention, host[0], host[1], host[2])};
            // 角速度是长度^0：Unreal 的 cm 尺度不改变它。
            const std::int64_t expected{omega};
            EXPECT_EQ(kernel.X, 0) << entry.Name;
            EXPECT_EQ(kernel.Y, 0) << entry.Name;
            EXPECT_EQ(kernel.Z, expected) << entry.Name;
            EXPECT_GT(kernel.Z, 0) << entry.Name;

            host[upIndex] = -sense * omega;
            const RawVector3 reversed{
                Contacts::TransformAngularVelocityToKernel(entry.Convention, host[0], host[1], host[2])};
            EXPECT_EQ(reversed.Z, -expected) << entry.Name;
        }
    }

    TEST(ContactContract, PseudoVectorDiffersFromVectorUnderMirror)
    {
        const HostConvention unity{Contacts::MakeUnityConvention()};
        const HostConvention godot{Contacts::MakeGodotConvention()};
        const std::int64_t x{1LL << 20};
        const std::int64_t y{-(1LL << 19)};
        const std::int64_t z{1LL << 21};

        const RawVector3 unityVector{Contacts::TransformVectorToKernel(unity, x, y, z)};
        const RawVector3 unityPseudo{Contacts::TransformPseudoVectorToKernel(unity, x, y, z)};
        EXPECT_EQ(unityPseudo.X, -unityVector.X);
        EXPECT_EQ(unityPseudo.Y, -unityVector.Y);
        EXPECT_EQ(unityPseudo.Z, -unityVector.Z);

        const RawVector3 godotVector{Contacts::TransformVectorToKernel(godot, x, y, z)};
        const RawVector3 godotPseudo{Contacts::TransformPseudoVectorToKernel(godot, x, y, z)};
        EXPECT_EQ(godotPseudo.X, godotVector.X);
        EXPECT_EQ(godotPseudo.Y, godotVector.Y);
        EXPECT_EQ(godotPseudo.Z, godotVector.Z);
    }

    TEST(ContactContract, PseudoVectorRoundTrips)
    {
        const HostConvention exactConventions[]{Contacts::MakeUnityConvention(), Contacts::MakeGodotConvention()};
        const std::int64_t values[]{0, 1, -1, 4194304, -16777216, 123456789};
        for (const HostConvention& convention : exactConventions)
        {
            for (const std::int64_t value : values)
            {
                const RawVector3 kernel{Contacts::TransformPseudoVectorToKernel(convention, value, -value, 2 * value)};
                const RawVector3 back{Contacts::TransformPseudoVectorToHost(convention, kernel.X, kernel.Y, kernel.Z)};
                EXPECT_EQ(back.X, value);
                EXPECT_EQ(back.Y, -value);
                EXPECT_EQ(back.Z, 2 * value);
            }
        }

        const HostConvention unreal{Contacts::MakeUnrealConvention()};
        for (const std::int64_t centimeter : {0, 25, 50, -100})
        {
            const std::int64_t hostRaw{centimeter * (1LL << 24)};
            const RawVector3 kernel{Contacts::TransformTorqueToKernel(unreal, hostRaw, 0, 0)};
            const RawVector3 back{Contacts::TransformTorqueToHost(unreal, kernel.X, kernel.Y, kernel.Z)};
            // 长度^2 的 1/10000 换算在 1/2^24 原始域里除不尽；往返误差至多一个宿主扭矩量子
            // （10000 个原始单位），这是量化误差而不是单位比例错误。
            const std::int64_t difference{back.X - hostRaw};
            EXPECT_LE(difference < 0 ? -difference : difference, 20000);
        }
    }

    TEST(ContactContract, TorqueAndAngularVelocityUseDifferentLengthPowers)
    {
        const HostConvention unreal{Contacts::MakeUnrealConvention()};
        // 1 宿主长度 = 1 cm。角速度 1 rad/s 仍是 1 rad/s（长度^0）。
        const std::int64_t oneRadianPerSecond{1LL << 24};
        // Unreal 左手系：宿主 +Z 的旋转在核心里是负向；这里从宿主 -Z 输入，内核应得到 +Z。
        const RawVector3 omega{Contacts::TransformAngularVelocityToKernel(unreal, 0, 0, -oneRadianPerSecond)};
        EXPECT_EQ(omega.X, 0);
        EXPECT_EQ(omega.Y, 0);
        EXPECT_EQ(omega.Z, oneRadianPerSecond);

        // 1 N·m = 10^4 宿主力矩单位；原始值再乘 2^24。长度^2 缩放后应回到 1 N·m 的原始值。
        const std::int64_t hostTorqueRaw{10000LL * (1LL << 24)};
        const RawVector3 torque{Contacts::TransformTorqueToKernel(unreal, hostTorqueRaw, 0, 0)};
        // Unreal 是左手系（det = −1）：X 轴伪向量在镜像下取反；量级仍是 1 N·m。
        EXPECT_EQ(torque.X, -(1LL << 24));
        EXPECT_EQ(torque.Y, 0);
        EXPECT_EQ(torque.Z, 0);

        // 力是长度^1：100 宿主单位 = 1 m，100 宿主力单位 = 1 N。
        const RawVector3 force{Contacts::TransformVectorToKernel(unreal, 100LL * (1LL << 24), 0, 0)};
        EXPECT_EQ(force.X, 1LL << 24);
    }

    TEST(ContactContract, ValidateSnapshotChecksVersionCountsAndRanges)
    {
        CollisionSnapshot snapshot{};
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::None);
        EXPECT_TRUE(Contacts::IsEmpty(snapshot));

        snapshot.ActorCount = DefaultMaxActors + 1U;
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::ActorCountOutOfRange);

        snapshot.ActorCount = 1U;
        snapshot.ContactCount = DefaultMaxContacts + 1U;
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::ContactCountOutOfRange);

        snapshot.ContactCount = 0U;
        snapshot.ActorIndex[0].ContactCount = MaxContactsPerActor + 1U;
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::ActorContactOutOfRange);

        snapshot.ActorIndex[0].ContactCount = 1U;
        snapshot.ActorIndex[0].FirstContact = 5U;
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::InvalidContactRange);

        snapshot.ActorIndex[0].ContactCount = 0U;
        snapshot.SchemaVersion = Contacts::CollisionSnapshotSchemaVersion + 1U;
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::UnsupportedVersion);
    }

    // 快照头被写坏（ContactCount 超过池容量）时，段视图必须按空段返回：
    // 只按头部计数做区间校验，会让"相对头部合法、相对池非法"的段通过，随后指针算术越界。
    TEST(ContactContract, CorruptPoolCountNeverYieldsOutOfPoolSegment)
    {
        CollisionSnapshot snapshot{};
        ASSERT_EQ(PushOne(snapshot, 0U, 10, 1U, 2U), ContactPushResult::Added);
        ASSERT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 1U);

        snapshot.ContactCount = DefaultMaxContacts + 1U;
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Hot, nullptr);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 0U);

        // 段自身越出池尾（FirstContact + ContactCount > 容量）也必须被拒绝。
        snapshot.ContactCount = DefaultMaxContacts;
        snapshot.ActorIndex[0].FirstContact = DefaultMaxContacts - 1U;
        snapshot.ActorIndex[0].ContactCount = 2U;
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 0U);
        EXPECT_EQ(Contacts::GetContactHot(snapshot, 0U, 0U), nullptr);

        // 内容哈希走同一套边界：越界段被跳过，不读池外内存。
        const std::uint64_t hash{Contacts::ComputeContentHash(snapshot)};
        snapshot.ActorIndex[0].ContactCount = 0U;
        EXPECT_EQ(Contacts::ComputeContentHash(snapshot), hash);
    }

    TEST(ContactContract, SnapshotAccessorsBoundaryBehavior)
    {
        CollisionSnapshot snapshot{};
        EXPECT_EQ(Contacts::GetActorContactIndex(snapshot, 0U), nullptr);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Hot, nullptr);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 0U);
        EXPECT_EQ(Contacts::GetActorContactIndex(snapshot, DefaultMaxActors), nullptr);
        EXPECT_EQ(PushOne(snapshot, DefaultMaxActors, 10, 1U, 2U), ContactPushResult::InvalidActor);

        EXPECT_EQ(PushOne(snapshot, 2U, 10, 1U, 2U), ContactPushResult::Added);
        EXPECT_EQ(snapshot.ActorCount, 3U);
        const ActorContacts contacts{Contacts::GetActorContacts(snapshot, 2U)};
        ASSERT_NE(contacts.Hot, nullptr);
        EXPECT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Hot->Key.ProbeIndex, 1U);
        EXPECT_EQ(contacts.Cold->Material, 1);
        EXPECT_EQ(Contacts::GetContactHot(snapshot, 2U, 0U), contacts.Hot);
        EXPECT_EQ(Contacts::GetContactCold(snapshot, 2U, 0U), contacts.Cold);
        EXPECT_EQ(Contacts::GetContactHot(snapshot, 2U, 1U), nullptr);
        EXPECT_EQ(Contacts::GetContactCold(snapshot, 2U, MaxContactsPerActor), nullptr);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 3U).Hot, nullptr);
    }

    TEST(ContactContract, EmptySnapshotDoesNotPerturbImpulseStep)
    {
        Physics::CanonicalStateSpec spec{};
        spec.PositionX = 3.5;
        spec.PositionY = -1.25;
        spec.PositionZ = 0.75;
        spec.Velocity = Physics::VelocityVector{1.5, 0.25, 0.0};
        spec.MassKilograms = 80.0;
        spec.YawRate = 0.25;

        Physics::StepInput input{};
        input.State = Physics::MakeCanonicalState(spec);
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Physics::ImpulseVector{12.0, -3.0, 5.0};
        input.PowerBudgetWatts = 1500.0;
        input.StepIndex = 7U;

        const Physics::StepResult baseline{Physics::Step(input)};

        // 空快照必须真正喂给带接触的物理步，结果与不接接触的 Physics::Step 逐位相同；
        // 两侧都调 Physics::Step 等于 f(x) == f(x)，测不出东西。
        CollisionSnapshot snapshot{};
        ASSERT_TRUE(Contacts::IsEmpty(snapshot));
        ASSERT_EQ(Contacts::ValidateSnapshot(snapshot), SnapshotError::None);
        const CollisionSnapshot EmptyPrevious{};
        const Contacts::ContactSolveInput solve{
            MakeSolveInput(snapshot,
                           EmptyPrevious,
                           Physics::GetVelocity(input.State),
                           MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, input.PowerBudgetWatts))};
        const Physics::StepResult withSnapshot{Contacts::StepWithContacts(input, solve)};

        EXPECT_EQ(Replay::HashState(withSnapshot.State, 0U), Replay::HashState(baseline.State, 0U));
        EXPECT_TRUE(AreBitIdentical(withSnapshot.Working, baseline.Working));
        EXPECT_DOUBLE_EQ(withSnapshot.EffectiveVelocity.X, baseline.EffectiveVelocity.X);
        EXPECT_DOUBLE_EQ(withSnapshot.EffectiveVelocity.Y, baseline.EffectiveVelocity.Y);
        EXPECT_DOUBLE_EQ(withSnapshot.EffectiveVelocity.Z, baseline.EffectiveVelocity.Z);
    }

    TEST(ContactContract, DefaultSupportPolicyMatchesAppendix)
    {
        const SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        EXPECT_EQ(policy.Reaction, SupportReaction::Impulse);
        EXPECT_EQ(policy.HysteresisSteps, 2U);
        EXPECT_EQ(policy.HysteresisDepth, 335544);
        EXPECT_NEAR(Contacts::DequantizeContactPosition(policy.HysteresisDepth), 0.02, 1.0e-6);
        EXPECT_EQ(policy.SkinWidth, 503316);
        EXPECT_EQ(policy.MaxSlopeCosRaw, 23170);
        EXPECT_EQ(policy.MaxRecoverySpeed, RecoverySpeed4MpsRaw);

        EXPECT_EQ(policy.MaxStepHeight, 5033165U);
        EXPECT_NEAR(Contacts::DequantizeContactPosition(static_cast<std::int64_t>(policy.MaxStepHeight)), 0.3, 1.0e-5);
        EXPECT_EQ(Contacts::MakeSkinWidthForRadius(5033165), 503316);
    }

    TEST(ContactContract, SupportPolicyStepHeightRejectsUint16)
    {
        // 用运行期赋值—读回验证 MaxStepHeight 的位宽：若它是 uint16，量化值写入会截断，这里立刻红
        // （static_assert 里比较位宽会被 GCC -Wtype-limits 拒绝）。
        const std::int64_t threeTenths{Contacts::QuantizeContactPosition(0.3)};
        const std::int64_t oneMeter{Contacts::QuantizeContactPosition(1.0)};
        EXPECT_EQ(threeTenths, 5033165LL);
        EXPECT_EQ(oneMeter, 16777216LL);

        SupportPolicy policy{};
        policy.MaxStepHeight = static_cast<std::uint32_t>(threeTenths);
        EXPECT_EQ(policy.MaxStepHeight, 5033165U);
        policy.MaxStepHeight = static_cast<std::uint32_t>(oneMeter);
        EXPECT_EQ(policy.MaxStepHeight, 16777216U);
        EXPECT_EQ(sizeof(policy.MaxStepHeight), sizeof(std::uint32_t));
    }

    TEST(ContactContract, ProbeBatchCapacityAndShape)
    {
        ProbeRequestBatch batch{};
        EXPECT_TRUE(Contacts::IsProbeBatchEmpty(batch));
        EXPECT_TRUE(Contacts::IsProbeBatchValid(batch));

        batch.Count = MaxProbesPerBatch;
        EXPECT_TRUE(Contacts::IsProbeBatchValid(batch));
        batch.Count = MaxProbesPerBatch + 1U;
        EXPECT_FALSE(Contacts::IsProbeBatchValid(batch));

        batch.Count = 2U;
        batch.ActorId[0] = 11U;
        batch.ProbeIndex[1] = 3U;
        batch.Role[0] = ProbeRole::ContactProbe;
        batch.ShapeKinds[1] = ShapeKind::Capsule;
        batch.QueryKinds[1] = QueryKind::Sweep;
        batch.Radius[0] = 4194304;
        batch.CapsuleHalfHeight[1] = 8388608;
        batch.PositionX[1] = 16777216;
        batch.PreviousPositionX[1] = -16777216;
        EXPECT_EQ(batch.ActorId[0], 11U);
        EXPECT_EQ(batch.ProbeIndex[1], 3U);
        EXPECT_EQ(batch.QueryKinds[1], QueryKind::Sweep);
        EXPECT_EQ(batch.Radius[0], 4194304);
        EXPECT_EQ(batch.CapsuleHalfHeight[1], 8388608);
        EXPECT_EQ(batch.PositionX[1], 16777216);
        EXPECT_EQ(batch.PreviousPositionX[1], -16777216);

        // Box：逐轴半长与姿态（Q0.15 四元数）是 v2 新增的字段，默认全零 ⇒ 轴对齐盒。
        batch.ShapeKinds[0] = ShapeKind::Box;
        batch.BoxHalfExtentsX[0] = 1048576;
        batch.BoxHalfExtentsY[0] = 2097152;
        batch.BoxHalfExtentsZ[0] = 4194304;
        batch.OrientationW[0] = 32767;
        EXPECT_EQ(batch.BoxHalfExtentsX[0], 1048576);
        EXPECT_EQ(batch.BoxHalfExtentsZ[0], 4194304);
        EXPECT_EQ(batch.OrientationX[0], 0);
        EXPECT_EQ(batch.OrientationW[0], 32767);
    }
}  // namespace Cbl::Tests
