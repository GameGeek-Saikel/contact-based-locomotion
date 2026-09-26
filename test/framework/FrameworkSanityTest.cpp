// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FrameworkSanityTest.cpp
 * @brief 工程框架健全性检查。
 *
 * 本文件不测试任何 locomotion 逻辑，只固定工具链与规范门禁：
 * 语言标准、固定宽度类型、可平凡复制数据布局，以及不使用异常时的错误通道。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>

namespace Cbl::Tests
{
    namespace
    {
        /** 纯数据块，用于验证数据导向架构要求的紧凑布局。 */
        struct SampleDataBlock
        {
            double Position[3]{0.0, 0.0, 0.0};
            double Speed{0.0};
            int32_t Flags{0};
        };

        static_assert(std::is_trivially_copyable_v<SampleDataBlock>, "数据块必须可平凡复制，以支持快照与回滚");
        static_assert(std::is_trivially_destructible_v<SampleDataBlock>, "数据块必须可平凡析构");
    }  // namespace

    // 手册 2.1：以 ISO/IEC 14882:2020 为准。MSVC 需 /Zc:__cplusplus 才会报告 202002L。
    TEST(Framework, LanguageStandardIsCxx20)
    {
        EXPECT_GE(__cplusplus, 202002L);
    }

    // 手册 4.4：整数一律使用固定宽度类型，禁止平台相关的 int/long。
    TEST(Framework, FixedWidthIntegerTypesHaveExpectedSize)
    {
        EXPECT_EQ(sizeof(int8_t), 1U);
        EXPECT_EQ(sizeof(uint8_t), 1U);
        EXPECT_EQ(sizeof(int16_t), 2U);
        EXPECT_EQ(sizeof(uint16_t), 2U);
        EXPECT_EQ(sizeof(int32_t), 4U);
        EXPECT_EQ(sizeof(uint32_t), 4U);
        EXPECT_EQ(sizeof(int64_t), 8U);
        EXPECT_EQ(sizeof(uint64_t), 8U);
    }

    // 手册 4.5：浮点只用 float 与 double。
    TEST(Framework, FloatingPointTypesHaveExpectedSize)
    {
        EXPECT_EQ(sizeof(float), 4U);
        EXPECT_EQ(sizeof(double), 8U);
    }

    // 数据导向约束：热数据块必须紧凑，以便按存储顺序连续遍历。
    TEST(Framework, DataBlockLayoutIsCompact)
    {
        EXPECT_EQ(sizeof(SampleDataBlock), 40U);
        EXPECT_LE(sizeof(SampleDataBlock), 64U);
        EXPECT_EQ(alignof(SampleDataBlock), alignof(double));
    }

    // 手册 5.1：不使用异常，可恢复错误走 std::optional 或返回值。
    TEST(Framework, OptionalIsTheRecoverableErrorChannel)
    {
        const auto FindValue = [](int32_t InKey) -> std::optional<int32_t>
        {
            if (InKey == 7)
            {
                return 42;
            }
            return std::nullopt;
        };

        EXPECT_EQ(FindValue(7).value_or(-1), 42);
        EXPECT_FALSE(FindValue(8).has_value());
    }

    // 手册 3.3：枚举一律使用 enum class 并显式指定底层类型。
    TEST(Framework, EnumClassHasExplicitUnderlyingType)
    {
        enum class ESampleState : uint8_t
        {
            Idle = 0,
            Active = 1,
        };

        static_assert(sizeof(ESampleState) == 1U, "枚举底层类型必须可控");
        EXPECT_EQ(static_cast<uint8_t>(ESampleState::Active), 1U);
    }
}  // namespace Cbl::Tests
