// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelDependencyTest.cpp
 * @brief 内核依赖白名单的可用性门禁。
 *
 * 只验证「依赖可用且语义符合预期」：CNL 的定标整数、xxHash 的 XXH64 稳定性。
 * 量子语义与量化误差的完整验证在 test/fixed/ 下。
 */

#include <cbl/consistency/HashBytes.h>
#include <cbl/numeric/Cnl.h>

#include <gtest/gtest.h>

#include <cstdint>

namespace Cbl::Kernel::Tests
{
    // CNL 的定标整数必须是可平凡复制的纯数据，才能作为 ECS 组件与快照载荷。
    TEST(KernelDependencies, CnlScalarsAreTrivialData)
    {
        static_assert(std::is_trivially_copyable_v<Numeric::PositionScalar>);
        static_assert(std::is_trivially_copyable_v<Numeric::SpeedScalar>);
        static_assert(std::is_trivially_copyable_v<Numeric::DirectionAxisScalar>);
        EXPECT_EQ(sizeof(Numeric::PositionScalar), 8U);
        EXPECT_EQ(sizeof(Numeric::SpeedScalar), 4U);
        EXPECT_EQ(sizeof(Numeric::YawRateScalar), 4U);
        EXPECT_EQ(sizeof(Numeric::MassScalar), 4U);
    }

    // 定点加减保持值语义；这是换算与残差补偿的基础。
    TEST(KernelDependencies, CnlArithmeticKeepsValueSemantics)
    {
        Numeric::SpeedScalar value{5};
        value += Numeric::SpeedScalar{7};
        EXPECT_TRUE(value == Numeric::SpeedScalar{12});
    }

    // 量化与反量化的换算必须精确：反量化只是 2 的幂缩放，不产生舍入。
    TEST(KernelDependencies, CnlScaledScalarRoundTripsExactly)
    {
        constexpr std::int32_t raw_quantum{7};
        const Numeric::SpeedScalar quantized{cnl::from_rep<Numeric::SpeedScalar, std::int32_t>{}(raw_quantum)};
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(quantized), raw_quantum);

        constexpr double expected{7.0 / 65536.0};
        const double dequantized{static_cast<double>(cnl::to_rep<Numeric::SpeedScalar>{}(quantized)) / 65536.0};
        EXPECT_DOUBLE_EQ(dequantized, expected);
    }

    // XXH64 必须是确定函数：同输入同种子恒定，不同输入不同。
    TEST(KernelDependencies, XxHashIsDeterministicAndDiscriminating)
    {
        const std::uint64_t bytes_a[]{0x0102030405060708ULL, 0x1112131415161718ULL};
        const std::uint64_t bytes_b[]{0x0102030405060708ULL, 0x1112131415161719ULL};

        const std::uint64_t hash_a1{Consistency::HashBytes(bytes_a, sizeof(bytes_a), 0U)};
        const std::uint64_t hash_a2{Consistency::HashBytes(bytes_a, sizeof(bytes_a), 0U)};
        const std::uint64_t hash_b{Consistency::HashBytes(bytes_b, sizeof(bytes_b), 0U)};
        const std::uint64_t hash_a_other_seed{Consistency::HashBytes(bytes_a, sizeof(bytes_a), 1U)};

        EXPECT_EQ(hash_a1, hash_a2);
        EXPECT_NE(hash_a1, hash_b);
        EXPECT_NE(hash_a1, hash_a_other_seed);
    }

    // 空输入必须被定义为有效输入，不能崩溃或调用未定义行为。
    TEST(KernelDependencies, XxHashAcceptsEmptyInput)
    {
        EXPECT_EQ(Consistency::HashBytes(nullptr, 0U, 0U), Consistency::HashBytes(nullptr, 0U, 0U));
    }
}  // namespace Cbl::Kernel::Tests
