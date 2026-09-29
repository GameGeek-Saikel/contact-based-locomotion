// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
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
        const std::array<std::uint32_t, 5U> orders[]{std::array<std::uint32_t, 5U>{0U, 1U, 2U, 3U, 4U},
                                                     std::array<std::uint32_t, 5U>{4U, 3U, 2U, 1U, 0U},
                                                     std::array<std::uint32_t, 5U>{1U, 4U, 0U, 3U, 2U},
                                                     std::array<std::uint32_t, 5U>{2U, 0U, 4U, 1U, 3U}};

        std::array<SystemId, 5U> expected{};
        std::array<SystemDescriptor, 5U> sorted{SystemTable};
        Ecs::SortBySchedule(sorted.data(), sorted.size());
        for (std::size_t index = 0U; index < sorted.size(); ++index)
        {
            expected[index] = sorted[index].Id;
        }

        for (const auto& order : orders)
        {
            std::array<SystemDescriptor, 5U> shuffled{};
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

    // Impulse 阶段的系统按 OrderKey 串行。
    TEST(SystemTable, ImpulseStageRunsInOrderKeySequence)
    {
        std::array<SystemDescriptor, 3U> ImpulseStage{};
        std::size_t count{0U};
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            if (descriptor.Phase == Ecs::Stage::Impulse)
            {
                ImpulseStage[count] = descriptor;
                ++count;
            }
        }
        ASSERT_EQ(count, 3U);
        EXPECT_LT(ImpulseStage[0].OrderKey, ImpulseStage[1].OrderKey);
        EXPECT_LT(ImpulseStage[1].OrderKey, ImpulseStage[2].OrderKey);
        EXPECT_EQ(ImpulseStage[0].Id, SystemId::ProjectEnergyBudget);
        EXPECT_EQ(ImpulseStage[1].Id, SystemId::IntegrateMomentum);
        EXPECT_EQ(ImpulseStage[2].Id, SystemId::RelockQuantizedState);
    }
}  // namespace Cbl::Tests
