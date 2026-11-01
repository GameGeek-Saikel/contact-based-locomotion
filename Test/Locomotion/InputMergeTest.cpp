// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputMergeTest.cpp
 * @brief 输入归并的验收测试：确定性、量化与饱和、死区与归一。
 *
 * 判据来自规范 §11.1 L4、§11.5 ①② 与 §11.7；本套件只锁「归并」这一件事，不涉及意图解析。
 */

#include <Cbl/Core/Locomotion/InputMerge.h>
#include <Cbl/Core/Locomotion/InputSnapshot.h>

#include <Cbl/Tests/KernelAliases.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace Cbl::Tests
{
    using Locomotion::HasInputMergeFlag;
    using Locomotion::InputMergeConfig;
    using Locomotion::InputMergeFlag;
    using Locomotion::InputMergeResult;
    using Locomotion::InputSnapshot;
    using Locomotion::MergeInputSnapshot;
    using Locomotion::RawInputSample;
    using Locomotion::SnapshotCharge;
    using Locomotion::SnapshotMoveX;
    using Locomotion::SnapshotMoveY;

    namespace
    {
        /** 采样轴与快照轴之间的刻度：快照轴是 [-127, 127]，对应 [-1, 1]。 */
        constexpr double SnapshotScale{127.0};

        /** 关闭死区的配置：本套件的绝大多数用例都在验归并本身，而不是死区。 */
        [[nodiscard]] InputMergeConfig NoDeadZoneConfig() noexcept
        {
            InputMergeConfig config{};
            config.RadialDeadZone = 0.0;
            return config;
        }

        [[nodiscard]] std::int32_t AxisRaw(double InUnit) noexcept
        {
            return static_cast<std::int32_t>(std::round(InUnit * SnapshotScale));
        }

        /** 位域比较：尺寸相同的前提下逐字节相等。 */
        [[nodiscard]] bool BytesEqual(const InputSnapshot& InLeft, const InputSnapshot& InRight) noexcept
        {
            return std::memcmp(&InLeft, &InRight, sizeof(InputSnapshot)) == 0;
        }

        [[nodiscard]] std::uint32_t SampleFlags(const InputMergeResult& InResult) noexcept
        {
            return InResult.Flags;
        }
    }  // namespace

    TEST(InputMerge, EmptyWindowProducesZeroSnapshotAndFlag)
    {
        const RawInputSample sample{};
        const InputMergeResult result{MergeInputSnapshot(&sample, 0U, NoDeadZoneConfig())};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::EmptyWindow));
        EXPECT_EQ(result.SampleCount, 0U);
        EXPECT_EQ(result.Snapshot.MoveX, 0);
        EXPECT_EQ(result.Snapshot.MoveY, 0);
        EXPECT_EQ(result.Snapshot.LookYaw, 0);
        EXPECT_EQ(result.Snapshot.Charge, 0U);
        EXPECT_EQ(result.Snapshot.Buttons, 0U);
    }

    TEST(InputMerge, NullSamplesIsAnEmptyWindow)
    {
        const InputMergeResult result{MergeInputSnapshot(nullptr, 4U, NoDeadZoneConfig())};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::EmptyWindow));
        EXPECT_EQ(result.SampleCount, 0U);
    }

    TEST(InputMerge, RadialDeadZoneZeroesSmallMagnitudes)
    {
        InputMergeConfig config{};
        config.RadialDeadZone = 0.2;

        const RawInputSample sample{0.15, 0.0, 0.0, 0.0, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, config)};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::DeadZoneApplied));
        EXPECT_EQ(result.Snapshot.MoveX, 0);
        EXPECT_EQ(result.Snapshot.MoveY, 0);
    }

    TEST(InputMerge, RadialDeadZoneKeepsExactlyAtThreshold)
    {
        InputMergeConfig config{};
        config.RadialDeadZone = 0.2;

        const RawInputSample sample{0.2, 0.0, 0.0, 0.0, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, config)};

        // 判定是「模长 <= 死区」，因此恰好等于阈值的输入被保留。
        EXPECT_FALSE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::DeadZoneApplied));
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveX), AxisRaw(0.2));
    }

    TEST(InputMerge, NegativeDeadZoneIsReportedAndTreatedAsZero)
    {
        InputMergeConfig config{};
        config.RadialDeadZone = -1.0;

        const RawInputSample sample{0.1, 0.0, 0.0, 0.0, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, config)};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::InvalidDeadZone));
        EXPECT_NE(result.Snapshot.MoveX, 0);
    }

    TEST(InputMerge, MagnitudeAboveOneIsClampedToUnitLength)
    {
        const RawInputSample sample{3.0, 4.0, 0.0, 0.0, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, NoDeadZoneConfig())};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::MagnitudeClamped));
        // 3-4-5 三角形归一后是 (0.6, 0.8) => (76, 102)。
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveX), 76);
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveY), 102);
        EXPECT_NEAR(std::sqrt((SnapshotMoveX(result.Snapshot) * SnapshotMoveX(result.Snapshot)) +
                              (SnapshotMoveY(result.Snapshot) * SnapshotMoveY(result.Snapshot))),
                    1.0,
                    1.0 / SnapshotScale);
    }

    TEST(InputMerge, AxisSumsRoundToNearestAndSaturate)
    {
        const RawInputSample samples[]{RawInputSample{0.6, 0.0, 0.0, 0.0, 0U, 0U},
                                       RawInputSample{0.5, -2.0, 0.0, 0.0, 0U, 0U}};
        const InputMergeResult result{MergeInputSnapshot(samples, 2U, NoDeadZoneConfig())};

        // 模长 2.282 被归一到 1：0.482 × 127 ≈ 61、−0.876 × 127 ≈ −111（量化后无饱和）。
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveX), 61);
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveY), -111);
        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::MagnitudeClamped));
    }

    TEST(InputMerge, MagnitudeIsClampedBeforeDeadZoneIsEvaluated)
    {
        InputMergeConfig config{};
        config.RadialDeadZone = 0.9;

        // 归一之后模长恰好是 1，因此不该被死区吃掉。
        const RawInputSample sample{10.0, 0.0, 0.0, 0.0, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, config)};

        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::MagnitudeClamped));
        EXPECT_FALSE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::DeadZoneApplied));
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveX), 127);
    }

    TEST(InputMerge, ButtonsAreBitwiseOrAndOrderIndependent)
    {
        const std::uint16_t jump{1U};
        const std::uint16_t sprint{2U};
        const RawInputSample forward[]{RawInputSample{0.5, 0.0, 0.0, 0.0, jump, 0U},
                                       RawInputSample{0.5, 0.0, 0.0, 0.0, sprint, 0U}};
        const RawInputSample reversed[]{forward[1], forward[0]};

        const InputMergeResult first{MergeInputSnapshot(forward, 2U, NoDeadZoneConfig())};
        const InputMergeResult second{MergeInputSnapshot(reversed, 2U, NoDeadZoneConfig())};

        EXPECT_EQ(first.Snapshot.Buttons, static_cast<std::uint16_t>(jump | sprint));
        EXPECT_TRUE(BytesEqual(first.Snapshot, second.Snapshot));
    }

    TEST(InputMerge, LookYawSaturatesAtInt16Bounds)
    {
        const RawInputSample high{0.0, 0.0, 40000.0, 0.0, 0U, 0U};
        const RawInputSample low{0.0, 0.0, -40000.0, 0.0, 0U, 0U};

        const InputMergeResult highResult{MergeInputSnapshot(&high, 1U, NoDeadZoneConfig())};
        const InputMergeResult lowResult{MergeInputSnapshot(&low, 1U, NoDeadZoneConfig())};

        // 量化到 int16 量程即视为饱和：直接窄化会把 40000 回绕成 −25536。
        EXPECT_EQ(highResult.Snapshot.LookYaw, 32767);
        EXPECT_EQ(lowResult.Snapshot.LookYaw, -32768);
        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(highResult), InputMergeFlag::LookSaturated));
        EXPECT_TRUE(HasInputMergeFlag(SampleFlags(lowResult), InputMergeFlag::LookSaturated));
    }

    TEST(InputMerge, ChargeTakesWindowMaximumAndClampsToConfig)
    {
        const RawInputSample samples[]{RawInputSample{0.0, 0.0, 0.0, 0.25, 0U, 0U},
                                       RawInputSample{0.0, 0.0, 0.0, 4.0, 0U, 0U}};
        InputMergeConfig config{};
        config.MaxCharge = 4.0;

        const InputMergeResult result{MergeInputSnapshot(samples, 2U, config)};

        EXPECT_FALSE(HasInputMergeFlag(SampleFlags(result), InputMergeFlag::ChargeClamped));
        EXPECT_EQ(result.Snapshot.Charge, 255U);
        EXPECT_NEAR(SnapshotCharge(result.Snapshot), 1.0, 1.0 / 255.0);
    }

    TEST(InputMerge, SameBatchProducesBitIdenticalSnapshots)
    {
        const RawInputSample samples[]{RawInputSample{0.4, -0.2, 12.0, 0.3, 1U, 0U},
                                       RawInputSample{0.35, -0.1, -4.0, 0.9, 2U, 0U}};
        const InputMergeResult first{MergeInputSnapshot(samples, 2U, NoDeadZoneConfig())};
        const InputMergeResult second{MergeInputSnapshot(samples, 2U, NoDeadZoneConfig())};

        EXPECT_TRUE(BytesEqual(first.Snapshot, second.Snapshot));
        EXPECT_EQ(first.SampleCount, second.SampleCount);
        EXPECT_EQ(SampleFlags(first), SampleFlags(second));
    }

    TEST(InputMerge, PermutingSamplesDoesNotChangeTheSnapshot)
    {
        InputMergeConfig config{};
        config.RadialDeadZone = 0.05;

        const RawInputSample samples[]{RawInputSample{0.35, -0.1, 11.0, 0.2, 1U, 0U},
                                       RawInputSample{-0.2, 0.4, -3.0, 0.6, 4U, 0U},
                                       RawInputSample{0.5, 0.25, 2.0, 0.1, 8U, 0U}};
        const RawInputSample permuted[]{samples[2], samples[0], samples[1]};

        const InputMergeResult first{MergeInputSnapshot(samples, 3U, config)};
        const InputMergeResult second{MergeInputSnapshot(permuted, 3U, config)};

        EXPECT_TRUE(BytesEqual(first.Snapshot, second.Snapshot));
        EXPECT_EQ(SampleFlags(first), SampleFlags(second));
    }

    // 浮点加法不满足结合律：旧实现里 (-1, -0.437, 0.937) 的不同排列会让 X 轴在 1/127 边界
    // 差一个 LSB。固定点整数累加后，排列必须逐位一致。这个元组是实际反例，不是随机样例。
    TEST(InputMerge, FixedPointSumIsPermutationIndependentAtQuantizationBoundary)
    {
        const RawInputSample samples[]{RawInputSample{-1.0, 0.0, 0.0, 0.0, 0U, 0U},
                                       RawInputSample{-0.437, 0.0, 0.0, 0.0, 0U, 0U},
                                       RawInputSample{0.937, 0.0, 0.0, 0.0, 0U, 0U}};
        const RawInputSample permuted[]{samples[1], samples[2], samples[0]};

        InputMergeConfig config{};
        config.RadialDeadZone = 0.05;
        const InputMergeResult first{MergeInputSnapshot(samples, 3U, config)};
        const InputMergeResult second{MergeInputSnapshot(permuted, 3U, config)};
        EXPECT_TRUE(BytesEqual(first.Snapshot, second.Snapshot));
        EXPECT_EQ(static_cast<std::int32_t>(first.Snapshot.MoveX), -64);
    }

    TEST(InputMerge, SplittingTheWindowDoesNotChangeQuantization)
    {
        const RawInputSample samples[]{RawInputSample{0.2, 0.1, 7.0, 0.4, 1U, 0U},
                                       RawInputSample{0.45, -0.2, -2.0, 2.0, 2U, 0U}};
        const InputMergeResult whole{MergeInputSnapshot(samples, 2U, NoDeadZoneConfig())};
        const InputMergeResult half{MergeInputSnapshot(&samples[1], 1U, NoDeadZoneConfig())};

        // 整窗的和是 (0.65, −0.1) → (83, −13)。
        //
        // 注意：这不是「两行各自量化后相加」（25+57 = 82）——量化只在**归并之后发生一次**
        // （规范 §11.7 规则 2），因此分窗与整窗在整数域上本来就会差一个量化步长。这里锁的是
        // 「量化只发生一次」这个事实本身，而不是逐行量化的可加性。
        EXPECT_EQ(static_cast<std::int32_t>(whole.Snapshot.MoveX), 83);
        EXPECT_EQ(static_cast<std::int32_t>(whole.Snapshot.MoveY), -13);
        EXPECT_EQ(static_cast<std::int32_t>(half.Snapshot.MoveX), 57);
        EXPECT_EQ(static_cast<std::int32_t>(half.Snapshot.MoveY), -25);
        EXPECT_EQ(whole.Snapshot.LookYaw, static_cast<std::int16_t>(half.Snapshot.LookYaw + 7));
    }

    TEST(InputMerge, NonFiniteAxesAreTreatedAsZero)
    {
        const double nan{std::nan("")};
        const double infinity{std::numeric_limits<double>::infinity()};
        const RawInputSample samples[]{RawInputSample{nan, infinity, nan, nan, 5U, 0U}};

        const InputMergeResult result{MergeInputSnapshot(samples, 1U, NoDeadZoneConfig())};

        EXPECT_EQ(result.Snapshot.MoveX, 0);
        EXPECT_EQ(result.Snapshot.MoveY, 0);
        EXPECT_EQ(result.Snapshot.LookYaw, 0);
        EXPECT_EQ(result.Snapshot.Charge, 0U);
        EXPECT_EQ(result.Snapshot.Buttons, 5U);
    }

    TEST(InputMerge, SnapshotAccessorsRoundTrip)
    {
        const RawInputSample sample{0.6, -0.25, 0.0, 0.135, 0U, 0U};
        const InputMergeResult result{MergeInputSnapshot(&sample, 1U, NoDeadZoneConfig())};

        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveX), 76);
        EXPECT_EQ(static_cast<std::int32_t>(result.Snapshot.MoveY), -32);
        EXPECT_EQ(result.Snapshot.Charge, 34U);
        EXPECT_DOUBLE_EQ(SnapshotMoveX(result.Snapshot), 76.0 / 127.0);
        EXPECT_DOUBLE_EQ(SnapshotMoveY(result.Snapshot), -32.0 / 127.0);
        EXPECT_DOUBLE_EQ(SnapshotCharge(result.Snapshot), 34.0 / 255.0);
    }
}  // namespace Cbl::Tests
