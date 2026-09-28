// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelDependencyTest.cpp
 * @brief 内核依赖白名单的可用性门禁。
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
        constexpr std::int32_t RawQuantum{7};
        const Math::SpeedScalar quantized{cnl::from_rep<Math::SpeedScalar, std::int32_t>{}(RawQuantum)};
        EXPECT_EQ(cnl::to_rep<Math::SpeedScalar>{}(quantized), RawQuantum);

        constexpr double expected{7.0 / 65536.0};
        const double dequantized{static_cast<double>(cnl::to_rep<Math::SpeedScalar>{}(quantized)) / 65536.0};
        EXPECT_DOUBLE_EQ(dequantized, expected);
    }

    TEST(KernelDependencies, XxHashIsDeterministicAndDiscriminating)
    {
        const std::uint64_t BytesA[]{0x0102030405060708ULL, 0x1112131415161718ULL};
        const std::uint64_t BytesB[]{0x0102030405060708ULL, 0x1112131415161719ULL};

        const std::uint64_t HashA1{Replay::HashBytes(BytesA, sizeof(BytesA), 0U)};
        const std::uint64_t HashA2{Replay::HashBytes(BytesA, sizeof(BytesA), 0U)};
        const std::uint64_t HashB{Replay::HashBytes(BytesB, sizeof(BytesB), 0U)};
        const std::uint64_t HashAOtherSeed{Replay::HashBytes(BytesA, sizeof(BytesA), 1U)};

        EXPECT_EQ(HashA1, HashA2);
        EXPECT_NE(HashA1, HashB);
        EXPECT_NE(HashA1, HashAOtherSeed);
    }

    // 空输入必须合法且结果与标准值一致：只比较两次调用等于自己比自己，
    // 任何值（包括未初始化内存读出来的值）都能通过。0xEF46DB3751D8E999 是
    // XXH64 在「空输入 + 种子 0」下的公开标准值，换实现或换种子都会红。
    TEST(KernelDependencies, XxHashAcceptsEmptyInput)
    {
        constexpr std::uint64_t ExpectedEmptyXxh64{0xEF46DB3751D8E999ULL};
        EXPECT_EQ(Replay::HashBytes(nullptr, 0U, 0U), ExpectedEmptyXxh64);
        EXPECT_EQ(Replay::HashBytes("", 0U, 0U), ExpectedEmptyXxh64);
    }

    // 内核测试二进制里不得出现引擎 / 图形库头文件。编译期判定而非运行期：
    // 这些头文件一旦被包含就会定义对应版本宏，此处立刻编译失败。运行期无法观测
    // 「没链接某个库」，故这是测试侧能做到的最强形式；链接层白名单在
    // Test/CMakeLists.txt 的配置期检查里。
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
