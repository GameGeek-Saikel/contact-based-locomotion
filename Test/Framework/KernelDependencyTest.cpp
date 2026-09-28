// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelDependencyTest.cpp
 * @brief 内核依赖白名单的可用性门禁。
 *
 * 只验证「依赖可用且语义符合预期」：CNL 的定标整数、xxHash 的 XXH64 稳定性。
 * 量子语义与量化误差的完整验证在 Test/Fixed/ 下。
 */

#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Math/Scalars.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    // CNL 的定标整数必须是可平凡复制的纯数据，才能作为 ECS 组件与快照载荷。
    TEST(KernelDependencies, CnlScalarsAreTrivialData)
    {
        static_assert(std::is_trivially_copyable_v<Math::PositionScalar>);
        static_assert(std::is_trivially_copyable_v<Math::SpeedScalar>);
        static_assert(std::is_trivially_copyable_v<Math::DirectionAxisScalar>);
        EXPECT_EQ(sizeof(Math::PositionScalar), 8U);
        EXPECT_EQ(sizeof(Math::SpeedScalar), 4U);
        EXPECT_EQ(sizeof(Math::YawRateScalar), 4U);
        EXPECT_EQ(sizeof(Math::MassScalar), 4U);
    }

    // 定点加减保持值语义；这是换算与残差补偿的基础。
    TEST(KernelDependencies, CnlArithmeticKeepsValueSemantics)
    {
        Math::SpeedScalar value{5};
        value += Math::SpeedScalar{7};
        EXPECT_TRUE(value == Math::SpeedScalar{12});
    }

    // 量化与反量化的换算必须精确：反量化只是 2 的幂缩放，不产生舍入。
    TEST(KernelDependencies, CnlScaledScalarRoundTripsExactly)
    {
        constexpr std::int32_t raw_quantum{7};
        const Math::SpeedScalar quantized{cnl::from_rep<Math::SpeedScalar, std::int32_t>{}(raw_quantum)};
        EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(quantized), raw_quantum);

        constexpr double expected{7.0 / 65536.0};
        const double dequantized{static_cast<double>(cnl::to_rep<Math::SpeedScalar>{}(quantized)) / 65536.0};
        EXPECT_DOUBLE_EQ(dequantized, expected);
    }

    // XXH64 必须是确定函数：同输入同种子恒定，不同输入不同。
    TEST(KernelDependencies, XxHashIsDeterministicAndDiscriminating)
    {
        const std::uint64_t bytes_a[]{0x0102030405060708ULL, 0x1112131415161718ULL};
        const std::uint64_t bytes_b[]{0x0102030405060708ULL, 0x1112131415161719ULL};

        const std::uint64_t hash_a1{Replay::HashBytes(bytes_a, sizeof(bytes_a), 0U)};
        const std::uint64_t hash_a2{Replay::HashBytes(bytes_a, sizeof(bytes_a), 0U)};
        const std::uint64_t hash_b{Replay::HashBytes(bytes_b, sizeof(bytes_b), 0U)};
        const std::uint64_t hash_a_other_seed{Replay::HashBytes(bytes_a, sizeof(bytes_a), 1U)};

        EXPECT_EQ(hash_a1, hash_a2);
        EXPECT_NE(hash_a1, hash_b);
        EXPECT_NE(hash_a1, hash_a_other_seed);
    }

    // 空输入必须被定义为有效输入，且给出**记录在案的**哈希值：只比较两次调用的结果等于
    // 比较一次调用与自己，任何值（包括未初始化内存读出来的值）都能通过。
    // 0xEF46DB3751D8E999 是 XXH64 在「空输入 + 种子 0」下的公开标准值，换实现或换种子都会红。
    TEST(KernelDependencies, XxHashAcceptsEmptyInput)
    {
        constexpr std::uint64_t expected_empty_xxh64{0xEF46DB3751D8E999ULL};
        EXPECT_EQ(Replay::HashBytes(nullptr, 0U, 0U), expected_empty_xxh64);
        EXPECT_EQ(Replay::HashBytes("", 0U, 0U), expected_empty_xxh64);
    }

    // §5.2 D5 的可失败形式：内核测试二进制里不得出现引擎 / 图形库。
    // 编译期判定而不是运行期：这些头文件一旦被包含就会定义对应的版本宏，此处立刻编译失败。
    // 运行期无法观测「没链接某个库」，因此本用例是 D5 在测试侧能做到的最强形式；
    // 链接层的白名单断言在 Test/CMakeLists.txt 的配置期检查里。
    TEST(KernelDependencies, KernelTestBinaryHasNoEngineDependency)
    {
#if defined(SDL_h_) || defined(SDL_H_) || defined(SDL3_SDL_H_) || defined(__glad_h_) || defined(GLAD_GL_H_) ||         \
    defined(GLFW_VERSION_MAJOR) || defined(IMGUI_VERSION) || defined(GLM_VERSION) || defined(VK_VERSION_1_0) ||        \
    defined(__ANDROID__) || defined(UE_BUILD_DEBUG) || defined(UNREAL_ENGINE_API)
#error "内核测试二进制里出现了引擎或图形库头文件：内核不得依赖任何引擎（规范 §5.2 D5）。"
#endif
        // 能编译到这里即为「没有引擎头文件」的证据；再断言一次内核自身的纯函数语义，
        // 使这条用例在只有内核链接的情况下确实跑完一次真实调用。
        const std::uint64_t hash{Replay::HashBytes(nullptr, 0U, 0U)};
        EXPECT_NE(hash, 0U);
    }
}  // namespace Cbl::Tests
