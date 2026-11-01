// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LdfTest.cpp
 * @brief **M4**：LDF（规范 §15.4）的加载期校验与二进制烘焙。
 */

#include <Cbl/Core/Data/Ldf.h>

#include <Cbl/Tests/KernelAliases.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace Cbl::Tests
{
    using Data::HasLdfFlag;
    using Data::LdfDocument;
    using Data::LdfFlag;
    using Data::LdfHeaderBytes;
    using Data::LdfSchemaVersion;
    using Data::MeasureLdfDocument;
    using Data::ReadLdfDocument;
    using Data::ValidateLdfDocument;
    using Data::WriteLdfDocument;

    namespace
    {
        /** @return 一份通过全部加载期校验的文档：人形 + 六足两条模式、一个介质、一个冲量档。 */
        [[nodiscard]] LdfDocument MakeValidDocument() noexcept
        {
            LdfDocument document{};
            document.SchemaVersion = LdfSchemaVersion;
            document.MassKilograms = 80.0;
            document.PatternCount = 2U;
            document.Patterns[0] = Locomotion::MakeHumanoidGroundPattern(80.0);
            document.Patterns[1] = Locomotion::MakeHexapodPattern(80.0);
            document.MediumCount = 1U;
            document.Media[0].Gravity = 9.81;
            document.Media[0].Density = 1.2;
            document.ProfileCount = 1U;
            document.Profiles[0].Id = 1U;
            document.Profiles[0].FMaxNewtons = 1200.0;
            return document;
        }
    }  // namespace

    // §15.4 保证 4：加载期校验全部通过时 Flags == 0。
    TEST(Ldf, ValidDocumentPassesLoadTimeValidation)
    {
        EXPECT_EQ(ValidateLdfDocument(MakeValidDocument()).Flags, 0U);
    }

    // 版本字段：不认识的 schemaVersion **必须拒绝**（不是"尽力解析"）。
    TEST(Ldf, UnknownSchemaVersionIsRejected)
    {
        LdfDocument document{MakeValidDocument()};
        document.SchemaVersion = static_cast<std::uint16_t>(LdfSchemaVersion + 1U);
        const Data::LdfValidation validation{ValidateLdfDocument(document)};
        EXPECT_TRUE(HasLdfFlag(validation.Flags, LdfFlag::VersionMismatch));
    }

    // 容量：超过上限即报错，**不静默截断**。
    TEST(Ldf, OverCapacityCountIsRejected)
    {
        LdfDocument document{MakeValidDocument()};
        document.PatternCount = Data::MaxLdfPatterns + 1U;
        EXPECT_TRUE(HasLdfFlag(ValidateLdfDocument(document).Flags, LdfFlag::PatternCountOutOfRange));

        LdfDocument profiles{MakeValidDocument()};
        profiles.ProfileCount = Data::MaxLdfProfiles + 1U;
        EXPECT_TRUE(HasLdfFlag(ValidateLdfDocument(profiles).Flags, LdfFlag::ProfileCountOutOfRange));
    }

    // 介质参数非法（NaN 重力 / 负密度）被挡在加载期。
    TEST(Ldf, NonFiniteOrNegativeMediumIsRejected)
    {
        LdfDocument nonFinite{MakeValidDocument()};
        nonFinite.Media[0].Gravity = std::numeric_limits<double>::quiet_NaN();
        const Data::LdfValidation validation{ValidateLdfDocument(nonFinite)};
        EXPECT_TRUE(HasLdfFlag(validation.Flags, LdfFlag::MediumInvalid));
        EXPECT_EQ(validation.Index, 0U);

        LdfDocument negative{MakeValidDocument()};
        negative.Media[0].Density = -1.0;
        EXPECT_TRUE(HasLdfFlag(ValidateLdfDocument(negative).Flags, LdfFlag::MediumInvalid));
    }

    // 二进制烘焙：写入 → 读回 → **逐位相同**；头部长度与 Measure 一致。
    TEST(Ldf, BinaryRoundTripIsBitIdentical)
    {
        const LdfDocument document{MakeValidDocument()};
        const std::size_t total{MeasureLdfDocument(document)};
        EXPECT_EQ(total, LdfHeaderBytes + sizeof(LdfDocument));

        std::vector<std::uint8_t> bytes(total, 0U);
        ASSERT_TRUE(WriteLdfDocument(document, bytes.data(), bytes.size()));

        LdfDocument loaded{};
        ASSERT_TRUE(ReadLdfDocument(bytes.data(), bytes.size(), loaded));
        // 逐成员比较：结构体的 padding 不属于逻辑内容，不能要求 memcmp 整块相同；
        // 写入端已经用零化副本保证同一逻辑文档产生同一字节流（见 Ldf.cpp）。
        EXPECT_EQ(loaded.SchemaVersion, document.SchemaVersion);
        EXPECT_EQ(loaded.Reserved0, document.Reserved0);
        EXPECT_EQ(loaded.PatternCount, document.PatternCount);
        EXPECT_EQ(loaded.TurnCount, document.TurnCount);
        EXPECT_EQ(loaded.ProfileCount, document.ProfileCount);
        EXPECT_EQ(loaded.MediumCount, document.MediumCount);
        EXPECT_EQ(loaded.MassKilograms, document.MassKilograms);
        EXPECT_EQ(loaded.ThrustSumNewtons, document.ThrustSumNewtons);
        EXPECT_EQ(std::memcmp(loaded.Turns, document.Turns, sizeof(document.Turns)), 0);
        EXPECT_EQ(std::memcmp(loaded.Profiles, document.Profiles, sizeof(document.Profiles)), 0);
        EXPECT_EQ(std::memcmp(loaded.Patterns, document.Patterns, sizeof(document.Patterns)), 0);
        EXPECT_EQ(std::memcmp(loaded.Media, document.Media, sizeof(document.Media)), 0);
        EXPECT_EQ(loaded.Reserved1, document.Reserved1);
    }

    // 任一载荷字节被改动 ⇒ XXH64 不符 ⇒ 读取失败（烘焙块的完整性保证）。
    TEST(Ldf, CorruptedPayloadFailsToRead)
    {
        const LdfDocument document{MakeValidDocument()};
        std::vector<std::uint8_t> bytes(MeasureLdfDocument(document), 0U);
        ASSERT_TRUE(WriteLdfDocument(document, bytes.data(), bytes.size()));
        bytes[LdfHeaderBytes + 3U] ^= 0x5AU;

        LdfDocument loaded{};
        EXPECT_FALSE(ReadLdfDocument(bytes.data(), bytes.size(), loaded));
    }

    // 截断 / 魔数错误 / 容量不足都失败。
    TEST(Ldf, TruncatedOrWrongMagicFailsToRead)
    {
        const LdfDocument document{MakeValidDocument()};
        std::vector<std::uint8_t> bytes(MeasureLdfDocument(document), 0U);
        ASSERT_TRUE(WriteLdfDocument(document, bytes.data(), bytes.size()));

        LdfDocument loaded{};
        EXPECT_FALSE(ReadLdfDocument(bytes.data(), LdfHeaderBytes - 1U, loaded));
        EXPECT_FALSE(ReadLdfDocument(bytes.data(), LdfHeaderBytes + 1U, loaded));

        bytes[0] = 0x00U;
        EXPECT_FALSE(ReadLdfDocument(bytes.data(), bytes.size(), loaded));

        // 容量不足时写入失败且不产生半截块。
        std::vector<std::uint8_t> small(LdfHeaderBytes, 0U);
        EXPECT_FALSE(WriteLdfDocument(document, small.data(), small.size()));
    }
}  // namespace Cbl::Tests
