// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ComponentSchemaTest.cpp
 * @brief 组件契约表的验收测试。
 */

#include <Cbl/Ecs/ComponentContract.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Ecs::ComponentId;
    using Ecs::ComponentSchemaError;
    using Ecs::ComponentSchemas;
    using Ecs::FindComponentSchema;
    using Ecs::ToAccessBit;
    using Ecs::ValidateComponentSchemas;

    TEST(ComponentSchema, TableIsSelfConsistent)
    {
        EXPECT_EQ(ValidateComponentSchemas(), ComponentSchemaError::None);
        EXPECT_EQ(ComponentSchemas.size(), 2U);
    }

    TEST(ComponentSchema, IdsAreAppendOnlyAndOrdered)
    {
        EXPECT_LT(static_cast<std::uint16_t>(ComponentId::CanonicalState),
                  static_cast<std::uint16_t>(ComponentId::InputSnapshot));
        EXPECT_LT(static_cast<std::uint16_t>(ComponentId::InputSnapshot),
                  static_cast<std::uint16_t>(ComponentId::Count));
    }

    TEST(ComponentSchema, LayoutMatchesFrozenSizes)
    {
        const Ecs::ComponentSchema* state{FindComponentSchema(ComponentId::CanonicalState)};
        ASSERT_NE(state, nullptr);
        EXPECT_EQ(state->SizeBytes, 48U);
        EXPECT_EQ(state->AlignBytes, 8U);
        EXPECT_TRUE(state->TriviallyCopyable);
        EXPECT_TRUE(state->StandardLayout);
        EXPECT_TRUE(state->CanonicalSerializable);

        const Ecs::ComponentSchema* input{FindComponentSchema(ComponentId::InputSnapshot)};
        ASSERT_NE(input, nullptr);
        EXPECT_EQ(input->SizeBytes, 8U);
        EXPECT_EQ(input->AlignBytes, 2U);

        EXPECT_EQ(FindComponentSchema(ComponentId::None), nullptr);
    }

    TEST(ComponentSchema, AccessBitsAreDistinct)
    {
        const Ecs::AccessMask canonical{ToAccessBit(ComponentId::CanonicalState)};
        const Ecs::AccessMask input{ToAccessBit(ComponentId::InputSnapshot)};
        EXPECT_NE(canonical, input);
        EXPECT_EQ(canonical & input, 0U);
    }
}  // namespace Cbl::Tests
