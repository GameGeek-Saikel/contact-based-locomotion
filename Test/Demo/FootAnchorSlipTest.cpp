// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootAnchorSlipTest.cpp
 * @brief 支撑脚绝对滑移判据的验收：距离而非速率、传送不计、换脚重建锚点。
 */

#include <Demo/Reference/Host/Backend/FootAnchorSlip.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace Cbl::Tests
{
    using Host::Backend::FootAnchorSlip;
    using Host::Backend::FootAnchorSlipConfig;
    using Host::Backend::FootAnchorSlipDerateFactor;
    using Host::Backend::FootAnchorSlipSample;

    namespace
    {
        constexpr double Tick60{1.0 / 60.0};

        /** 单元测试固定用 4 cm 门限；生产逐腿门限来自内核设置。 */
        constexpr double TestLimitMeters{0.04};

        [[nodiscard]] FootAnchorSlipConfig MakeConfig(std::uint32_t InGraceTicks = 2U) noexcept
        {
            FootAnchorSlipConfig config{};
            config.TeleportMeters = 0.30;
            config.GraceTicks = InGraceTicks;
            return config;
        }

        [[nodiscard]] FootAnchorSlipSample FirstSample(FootAnchorSlip& InOutTracker,
                                                       const FootAnchorSlipConfig& InConfig,
                                                       double InX = 0.0,
                                                       double InZ = 0.0) noexcept
        {
            return InOutTracker.Update(InX, InZ, true, Tick60, InConfig);
        }
    }  // namespace

    TEST(FootAnchorSlip, OneTickSpikeUsesDistanceNotRate)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        const FootAnchorSlipSample first{FirstSample(tracker, config)};
        ASSERT_TRUE(first.Valid);
        EXPECT_DOUBLE_EQ(first.SlipMeters, 0.0);

        // 一个 tick 内修正 2 cm：60 Hz 下速率 1.2 m/s，但绝对滑移只有 2 cm。
        const FootAnchorSlipSample spike{tracker.Update(0.02, 0.0, true, Tick60, config)};
        ASSERT_TRUE(spike.Valid);
        EXPECT_NEAR(spike.SlipMeters, 0.02, 1.0e-12);
        EXPECT_NEAR(spike.RateMps, 1.2, 1.0e-9);
        EXPECT_NEAR(spike.PeakMeters, 0.02, 1.0e-12);
        EXPECT_FALSE(spike.Teleported);
        EXPECT_EQ(spike.TeleportCount, 0U);
        // 4 cm 门限内不衰减；同样 2 cm 若按速度门禁（0.30 m/s）会被误杀。
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(spike.SlipMeters, TestLimitMeters), 1.0);
    }

    TEST(FootAnchorSlip, SlowDragAccumulatesPastTheLimit)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        (void)FirstSample(tracker, config);
        FootAnchorSlipSample sample{};
        for (std::uint32_t tick{1U}; tick <= 50U; ++tick)
        {
            sample = tracker.Update(static_cast<double>(tick) * 0.001, 0.0, true, Tick60, config);
        }
        ASSERT_TRUE(sample.Valid);
        EXPECT_NEAR(sample.SlipMeters, 0.05, 1.0e-12);
        EXPECT_NEAR(sample.PeakMeters, 0.05, 1.0e-12);
        // 1 mm/tick 的速率只有 0.06 m/s，旧速度门禁会放过 5 cm 的真实拖拽。
        EXPECT_NEAR(sample.RateMps, 0.06, 1.0e-9);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(sample.SlipMeters, TestLimitMeters), 0.75);
        EXPECT_EQ(sample.PlantTicks, 51U);
        EXPECT_EQ(sample.TeleportCount, 0U);
    }

    TEST(FootAnchorSlip, OscillationKeepsPeakNotAccumulatedDistance)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        (void)FirstSample(tracker, config);
        (void)tracker.Update(0.02, 0.0, true, Tick60, config);
        const FootAnchorSlipSample back{tracker.Update(0.0, 0.0, true, Tick60, config)};
        EXPECT_NEAR(back.SlipMeters, 0.0, 1.0e-12);
        EXPECT_NEAR(back.PeakMeters, 0.02, 1.0e-12);
        EXPECT_NEAR(back.RateMps, 1.2, 1.0e-9);
        EXPECT_EQ(back.TeleportCount, 0U);
    }

    TEST(FootAnchorSlip, TeleportReanchorsWithoutCountingTheJump)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        (void)FirstSample(tracker, config);
        const FootAnchorSlipSample jump{tracker.Update(0.35, 0.0, true, Tick60, config)};
        ASSERT_TRUE(jump.Valid);
        EXPECT_TRUE(jump.Teleported);
        EXPECT_DOUBLE_EQ(jump.SlipMeters, 0.0);
        EXPECT_DOUBLE_EQ(jump.PeakMeters, 0.0);
        EXPECT_EQ(jump.TeleportCount, 1U);

        const FootAnchorSlipSample after{tracker.Update(0.36, 0.0, true, Tick60, config)};
        EXPECT_NEAR(after.SlipMeters, 0.01, 1.0e-12);
        EXPECT_EQ(after.TeleportCount, 1U);
    }

    TEST(FootAnchorSlip, SupportLossStartsANewPlantAndKeepsThePreviousPeak)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        (void)FirstSample(tracker, config);
        (void)tracker.Update(0.03, 0.0, true, Tick60, config);

        const FootAnchorSlipSample lifted{tracker.Update(0.03, 0.0, false, Tick60, config)};
        EXPECT_FALSE(lifted.Valid);
        EXPECT_FALSE(lifted.HasAnchor);
        EXPECT_NEAR(tracker.LastPlantPeakMeters(), 0.03, 1.0e-12);
        EXPECT_EQ(tracker.PlantCount(), 1U);

        const FootAnchorSlipSample nextPlant{tracker.Update(10.0, 5.0, true, Tick60, config)};
        ASSERT_TRUE(nextPlant.Valid);
        EXPECT_DOUBLE_EQ(nextPlant.SlipMeters, 0.0);
        EXPECT_NEAR(tracker.MaxPlantPeakMeters(), 0.03, 1.0e-12);
        EXPECT_EQ(tracker.PlantCount(), 1U);
    }

    TEST(FootAnchorSlip, GraceTicksDelayTheGateButStillMeasure)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig(2U)};
        const FootAnchorSlipSample first{FirstSample(tracker, config)};
        EXPECT_FALSE(first.GateEligible);
        const FootAnchorSlipSample second{tracker.Update(0.02, 0.0, true, Tick60, config)};
        EXPECT_FALSE(second.GateEligible);
        EXPECT_NEAR(second.SlipMeters, 0.02, 1.0e-12);
        const FootAnchorSlipSample third{tracker.Update(0.02, 0.0, true, Tick60, config)};
        EXPECT_TRUE(third.GateEligible);
        EXPECT_NEAR(third.SlipMeters, 0.02, 1.0e-12);
    }

    TEST(FootAnchorSlip, AbsoluteVerdictIsIndependentOfTickRate)
    {
        FootAnchorSlip at30{};
        FootAnchorSlip at60{};
        FootAnchorSlip at120{};
        const FootAnchorSlipConfig config{MakeConfig(0U)};
        (void)at30.Update(0.0, 0.0, true, 1.0 / 30.0, config);
        (void)at60.Update(0.0, 0.0, true, 1.0 / 60.0, config);
        (void)at120.Update(0.0, 0.0, true, 1.0 / 120.0, config);
        const FootAnchorSlipSample sample30{at30.Update(0.01, 0.0, true, 1.0 / 30.0, config)};
        const FootAnchorSlipSample sample60{at60.Update(0.01, 0.0, true, 1.0 / 60.0, config)};
        const FootAnchorSlipSample sample120{at120.Update(0.01, 0.0, true, 1.0 / 120.0, config)};
        EXPECT_NEAR(sample30.SlipMeters, sample60.SlipMeters, 1.0e-12);
        EXPECT_NEAR(sample60.SlipMeters, sample120.SlipMeters, 1.0e-12);
        EXPECT_NEAR(sample30.RateMps, 0.30, 1.0e-9);
        EXPECT_NEAR(sample60.RateMps, 0.60, 1.0e-9);
        EXPECT_NEAR(sample120.RateMps, 1.20, 1.0e-9);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(sample30.SlipMeters, TestLimitMeters), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(sample60.SlipMeters, TestLimitMeters), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(sample120.SlipMeters, TestLimitMeters), 1.0);
    }

    TEST(FootAnchorSlip, ReanchorForToeRollDoesNotCountAsSlip)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig(0U)};
        (void)FirstSample(tracker, config);
        (void)tracker.Update(0.03, 0.0, true, Tick60, config);
        // 脚掌从跟滚到趾：接触点换了 12 cm，但这不是脚在地上的滑移。
        tracker.Reanchor(0.15, 0.0);
        EXPECT_NEAR(tracker.AnchorX(), 0.15, 1.0e-12);
        EXPECT_NEAR(tracker.AnchorZ(), 0.0, 1.0e-12);
        const FootAnchorSlipSample afterRoll{tracker.Update(0.16, 0.0, true, Tick60, config)};
        EXPECT_NEAR(afterRoll.SlipMeters, 0.01, 1.0e-12);
        EXPECT_NEAR(afterRoll.PeakMeters, 0.03, 1.0e-12);
        EXPECT_EQ(afterRoll.TeleportCount, 0U);
        EXPECT_EQ(afterRoll.PlantTicks, 3U);
    }

    TEST(FootAnchorSlip, DerateShapeMatchesTheAbsoluteLimit)
    {
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.0, 0.04), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.02, 0.04), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.04, 0.04), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.05, 0.04), 0.75);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.08, 0.04), 0.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.20, 0.04), 0.0);
        // 非正门限 = 关闭门控；非有限值不得产生 NaN 力。
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.20, 0.0), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.20, -0.04), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(0.20, std::numeric_limits<double>::quiet_NaN()), 1.0);
        EXPECT_DOUBLE_EQ(FootAnchorSlipDerateFactor(std::numeric_limits<double>::infinity(), 0.04), 0.0);
    }

    TEST(FootAnchorSlip, NonFiniteInputEndsThePlant)
    {
        FootAnchorSlip tracker{};
        const FootAnchorSlipConfig config{MakeConfig()};
        (void)FirstSample(tracker, config);
        (void)tracker.Update(0.02, 0.0, true, Tick60, config);
        const FootAnchorSlipSample invalid{
            tracker.Update(std::numeric_limits<double>::quiet_NaN(), 0.0, true, Tick60, config)};
        EXPECT_FALSE(invalid.Valid);
        EXPECT_FALSE(tracker.HasAnchor());
        EXPECT_NEAR(tracker.LastPlantPeakMeters(), 0.02, 1.0e-12);
    }
}  // namespace Cbl::Tests
