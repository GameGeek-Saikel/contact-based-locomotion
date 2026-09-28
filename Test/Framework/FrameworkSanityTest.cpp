// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FrameworkSanityTest.cpp
 * @brief 工程框架健全性检查。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <type_traits>

namespace
{
    /** 验证数据导向架构要求的紧凑布局。 */
    struct SampleDataBlock
    {
        double Position[3]{0.0, 0.0, 0.0};
        double Speed{0.0};
        int32_t Flags{0};
    };

    static_assert(std::is_trivially_copyable_v<SampleDataBlock>, "数据块必须可平凡复制，以支持快照与回滚");
    static_assert(std::is_trivially_destructible_v<SampleDataBlock>, "数据块必须可平凡析构");
}  // namespace

namespace Cbl::Tests
{

    // 以 ISO/IEC 14882:2020 为准；MSVC 需 /Zc:__cplusplus 才会报告 202002L。
    TEST(Framework, LanguageStandardIsCxx20)
    {
        EXPECT_GE(__cplusplus, 202002L);
    }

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

    TEST(Framework, FloatingPointTypesHaveExpectedSize)
    {
        EXPECT_EQ(sizeof(float), 4U);
        EXPECT_EQ(sizeof(double), 8U);
    }

    // 热数据块必须紧凑，便于按存储顺序连续遍历。
    TEST(Framework, DataBlockLayoutIsCompact)
    {
        EXPECT_EQ(sizeof(SampleDataBlock), 40U);
        EXPECT_LE(sizeof(SampleDataBlock), 64U);
        EXPECT_EQ(alignof(SampleDataBlock), alignof(double));
    }

    // 不使用异常；可恢复错误走 std::optional 或返回值。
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

    TEST(Framework, EnumClassHasExplicitUnderlyingType)
    {
        enum class SampleState : uint8_t
        {
            Idle = 0,
            Active = 1,
        };

        static_assert(sizeof(SampleState) == 1U, "枚举底层类型必须可控");
        EXPECT_EQ(static_cast<uint8_t>(SampleState::Active), 1U);
    }
}  // namespace Cbl::Tests
