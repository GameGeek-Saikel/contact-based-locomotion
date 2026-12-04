// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemTableTest.cpp
 * @brief 系统契约表的验收测试：自洽性、确定性，以及与注册顺序无关。
 */

#include <Cbl/Ecs/SystemContract.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Ecs::SystemDescriptor;
    using Ecs::SystemId;
    using Ecs::SystemTable;
    using Ecs::SystemTableError;
    using Ecs::ValidateSystemTable;
    using Ecs::ValidateSystemTableEntries;

    TEST(SystemTable, TableIsSelfConsistent)
    {
        EXPECT_EQ(ValidateSystemTable(), SystemTableError::None);
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            EXPECT_TRUE(descriptor.Deterministic);
            EXPECT_LT(static_cast<std::uint8_t>(descriptor.Phase), static_cast<std::uint8_t>(Ecs::Stage::Count));
        }
    }

    TEST(SystemTable, DescriptorLookupWorks)
    {
        const SystemDescriptor* integrate{Ecs::FindSystemDescriptor(SystemId::IntegrateMomentum)};
        ASSERT_NE(integrate, nullptr);
        EXPECT_EQ(integrate->Phase, Ecs::Stage::Impulse);
        EXPECT_NE(integrate->Writes, 0U);

        const SystemDescriptor* resolve{Ecs::FindSystemDescriptor(SystemId::ResolveIntent)};
        ASSERT_NE(resolve, nullptr);
        EXPECT_EQ(resolve->Phase, Ecs::Stage::Intent);
        EXPECT_NE(resolve->Writes, 0U);

        EXPECT_EQ(Ecs::FindSystemDescriptor(SystemId::None), nullptr);
    }

    TEST(SystemTable, DuplicateOrderKeyIsRejected)
    {
        std::array<SystemDescriptor, 2U> entries{SystemTable[0], SystemTable[1]};
        entries[1].Phase = entries[0].Phase;
        entries[1].OrderKey = entries[0].OrderKey;
        entries[1].Id = SystemId::MergeInputSnapshot;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), SystemTableError::DuplicateOrderKey);
    }

    TEST(SystemTable, UnknownComponentIsRejected)
    {
        std::array<SystemDescriptor, 1U> entries{SystemTable[0]};
        entries[0].Reads = static_cast<Ecs::AccessMask>(1) << 40U;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), SystemTableError::UnknownComponent);
    }

    TEST(SystemTable, NonDeterministicSystemIsRejected)
    {
        std::array<SystemDescriptor, 1U> entries{SystemTable[0]};
        entries[0].Deterministic = false;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), SystemTableError::NonDeterministic);
    }

    // 执行顺序只由 (Stage, OrderKey) 决定，与注册顺序无关。
    TEST(SystemTable, ScheduleIsIndependentOfRegistrationOrder)
    {
        constexpr std::size_t EntryCount{SystemTable.size()};
        const std::array<std::uint32_t, EntryCount> orders[]{
            []
            {
                std::array<std::uint32_t, EntryCount> forward{};
                for (std::size_t index = 0U; index < EntryCount; ++index)
                {
                    forward[index] = static_cast<std::uint32_t>(index);
                }
                return forward;
            }(),
            []
            {
                std::array<std::uint32_t, EntryCount> reverse{};
                for (std::size_t index = 0U; index < EntryCount; ++index)
                {
                    reverse[index] = static_cast<std::uint32_t>(EntryCount - 1U - index);
                }
                return reverse;
            }(),
            []
            {
                std::array<std::uint32_t, EntryCount> interleaved{};
                for (std::size_t index = 0U; index < EntryCount; ++index)
                {
                    interleaved[index] = static_cast<std::uint32_t>((index * 5U) % EntryCount);
                }
                return interleaved;
            }()};

        std::array<SystemId, EntryCount> expected{};
        std::array<SystemDescriptor, EntryCount> sorted{SystemTable};
        Ecs::SortBySchedule(sorted.data(), sorted.size());
        for (std::size_t index = 0U; index < sorted.size(); ++index)
        {
            expected[index] = sorted[index].Id;
        }

        for (const auto& order : orders)
        {
            std::array<SystemDescriptor, EntryCount> shuffled{};
            for (std::size_t index = 0U; index < order.size(); ++index)
            {
                shuffled[index] = SystemTable[order[index]];
            }
            Ecs::SortBySchedule(shuffled.data(), shuffled.size());
            for (std::size_t index = 0U; index < shuffled.size(); ++index)
            {
                EXPECT_EQ(shuffled[index].Id, expected[index]);
            }
            EXPECT_EQ(ValidateSystemTableEntries(shuffled.data(), shuffled.size()), SystemTableError::None);
        }
    }

    // Impulse 阶段的系统按 OrderKey 串行：植物、驱动解析、朝向、积分、重锁。
    TEST(SystemTable, ImpulseStageRunsInOrderKeySequence)
    {
        std::array<SystemDescriptor, 5U> ImpulseStage{};
        std::size_t count{0U};
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            if ((descriptor.Phase == Ecs::Stage::Impulse) && (count < ImpulseStage.size()))
            {
                ImpulseStage[count] = descriptor;
                ++count;
            }
        }
        ASSERT_EQ(count, ImpulseStage.size());
        Ecs::SortBySchedule(ImpulseStage.data(), ImpulseStage.size());
        for (std::size_t index = 1U; index < ImpulseStage.size(); ++index)
        {
            EXPECT_LT(ImpulseStage[index - 1U].OrderKey, ImpulseStage[index].OrderKey);
        }
        EXPECT_EQ(ImpulseStage[0].Id, SystemId::AdvancePlants);
        EXPECT_EQ(ImpulseStage[1].Id, SystemId::ResolveDrive);
        EXPECT_EQ(ImpulseStage[2].Id, SystemId::AdvanceFacing);
        EXPECT_EQ(ImpulseStage[3].Id, SystemId::IntegrateMomentum);
        EXPECT_EQ(ImpulseStage[4].Id, SystemId::RelockQuantizedState);
    }
}  // namespace Cbl::Tests
