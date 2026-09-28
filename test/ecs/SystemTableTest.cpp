// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemTableTest.cpp
 * @brief 系统契约表的验收测试：自洽性、确定性，以及与注册顺序无关（规范 §5.2 D4）。
 */

#include <Cbl/Ecs/SystemContract.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Ecs::ESystemId;
    using Ecs::ESystemTableError;
    using Ecs::SystemDescriptor;
    using Ecs::SystemTable;
    using Ecs::ValidateSystemTable;
    using Ecs::ValidateSystemTableEntries;

    TEST(SystemTable, TableIsSelfConsistent)
    {
        EXPECT_EQ(ValidateSystemTable(), ESystemTableError::None);
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            EXPECT_TRUE(descriptor.bDeterministic);
            EXPECT_LT(static_cast<std::uint8_t>(descriptor.Stage), static_cast<std::uint8_t>(Ecs::EStage::Count));
        }
    }

    TEST(SystemTable, DescriptorLookupWorks)
    {
        const SystemDescriptor* integrate{Ecs::FindSystemDescriptor(ESystemId::IntegrateMomentum)};
        ASSERT_NE(integrate, nullptr);
        EXPECT_EQ(integrate->Stage, Ecs::EStage::Impulse);
        EXPECT_NE(integrate->Writes, 0U);
        EXPECT_EQ(Ecs::FindSystemDescriptor(ESystemId::None), nullptr);
    }

    TEST(SystemTable, DuplicateOrderKeyIsRejected)
    {
        std::array<SystemDescriptor, 2U> entries{SystemTable[0], SystemTable[1]};
        entries[1].Stage = entries[0].Stage;
        entries[1].OrderKey = entries[0].OrderKey;
        entries[1].Id = ESystemId::MergeInputSnapshot;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), ESystemTableError::DuplicateOrderKey);
    }

    TEST(SystemTable, UnknownComponentIsRejected)
    {
        std::array<SystemDescriptor, 1U> entries{SystemTable[0]};
        entries[0].Reads = static_cast<Ecs::TAccessMask>(1) << 40U;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), ESystemTableError::UnknownComponent);
    }

    TEST(SystemTable, NonDeterministicSystemIsRejected)
    {
        std::array<SystemDescriptor, 1U> entries{SystemTable[0]};
        entries[0].bDeterministic = false;
        EXPECT_EQ(ValidateSystemTableEntries(entries.data(), entries.size()), ESystemTableError::NonDeterministic);
    }

    // 规范 §5.2 D4：执行顺序只由 (Stage, OrderKey) 决定，与注册顺序无关。
    TEST(SystemTable, ScheduleIsIndependentOfRegistrationOrder)
    {
        const std::array<std::uint32_t, 4U> orders[]{std::array<std::uint32_t, 4U>{0U, 1U, 2U, 3U},
                                                     std::array<std::uint32_t, 4U>{3U, 2U, 1U, 0U},
                                                     std::array<std::uint32_t, 4U>{1U, 3U, 0U, 2U},
                                                     std::array<std::uint32_t, 4U>{2U, 0U, 3U, 1U}};

        std::array<ESystemId, 4U> expected{};
        std::array<SystemDescriptor, 4U> sorted{SystemTable};
        Ecs::SortBySchedule(sorted.data(), sorted.size());
        for (std::size_t index = 0U; index < sorted.size(); ++index)
        {
            expected[index] = sorted[index].Id;
        }

        for (const auto& order : orders)
        {
            std::array<SystemDescriptor, 4U> shuffled{};
            for (std::size_t index = 0U; index < order.size(); ++index)
            {
                shuffled[index] = SystemTable[order[index]];
            }
            Ecs::SortBySchedule(shuffled.data(), shuffled.size());
            for (std::size_t index = 0U; index < shuffled.size(); ++index)
            {
                EXPECT_EQ(shuffled[index].Id, expected[index]);
            }
            EXPECT_EQ(ValidateSystemTableEntries(shuffled.data(), shuffled.size()), ESystemTableError::None);
        }
    }

    // 应用层用到的规格：同为 Impulse 阶段的系统按 OrderKey 串行。
    TEST(SystemTable, ImpulseStageRunsInOrderKeySequence)
    {
        std::array<SystemDescriptor, 3U> impulse_stage{};
        std::size_t count{0U};
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            if (descriptor.Stage == Ecs::EStage::Impulse)
            {
                impulse_stage[count] = descriptor;
                ++count;
            }
        }
        ASSERT_EQ(count, 3U);
        EXPECT_LT(impulse_stage[0].OrderKey, impulse_stage[1].OrderKey);
        EXPECT_LT(impulse_stage[1].OrderKey, impulse_stage[2].OrderKey);
        EXPECT_EQ(impulse_stage[0].Id, ESystemId::ProjectEnergyBudget);
        EXPECT_EQ(impulse_stage[1].Id, ESystemId::IntegrateMomentum);
        EXPECT_EQ(impulse_stage[2].Id, ESystemId::RelockQuantizedState);
    }
}  // namespace Cbl::Tests
