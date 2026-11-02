// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CouplingTest.cpp
 * @brief 协同层（Stage 3）的验收测试：通道容量、POD 契约、1 帧闩锁与姿态偏移账。
 */

#include <Cbl/Core/Contacts/ProbeRequest.h>
#include <Cbl/Core/Coupling/Coupling.h>
#include <Cbl/Core/Coupling/FootSlip.h>

#include <gtest/gtest.h>

#include <type_traits>

#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Coupling::AnimGaitState;
    using Coupling::CouplingLatch;
    using Coupling::CouplingTick;
    using Coupling::FootPhase;
    using Coupling::FootSlipAccumulator;
    using Coupling::FootSlipExceedsTolerance;
    using Coupling::FootSlipFlag;
    using Coupling::FootSlipSample;
    using Coupling::FootSlipTick;
    using Coupling::HasFootSlipFlag;
    using Coupling::MaxCouplingChannels;
    using Coupling::PoseOffset;
    using Coupling::PoseOffsetLedger;

    TEST(CouplingContract, ChannelCapacityMatchesProbeBatch)
    {
        EXPECT_EQ(MaxCouplingChannels, Contacts::MaxProbesPerActor);
    }

    TEST(CouplingContract, AnimGaitStateIsTriviallyCopyableAndFrozen)
    {
        EXPECT_TRUE(std::is_trivially_copyable_v<AnimGaitState>);
        EXPECT_EQ(sizeof(AnimGaitState), 392U);
        EXPECT_TRUE(std::is_trivially_copyable_v<CouplingLatch>);
    }

    // 规范 §2.3 D4：上行量**延迟 1 帧**。首 tick 没有上一帧 ⇒ 交付全零（求解器看到"无感知量"）。
    TEST(Coupling, LatchDelaysUpStateByOneTick)
    {
        CouplingLatch latch{};
        AnimGaitState first{};
        first.ChannelCount = 4U;
        first.Phases[0] = FootPhase::Support;
        const AnimGaitState& served0{CouplingTick(first, latch)};
        EXPECT_EQ(served0.ChannelCount, 0U);

        AnimGaitState second{};
        second.ChannelCount = 4U;
        second.Phases[0] = FootPhase::Swing;
        const AnimGaitState& served1{CouplingTick(second, latch)};
        EXPECT_EQ(served1.ChannelCount, 4U);
        EXPECT_EQ(served1.Phases[0], FootPhase::Support);  // 读到的是**上一** tick 的产出

        AnimGaitState third{};
        third.ChannelCount = 2U;
        const AnimGaitState& served2{CouplingTick(third, latch)};
        EXPECT_EQ(served2.ChannelCount, 4U);
        EXPECT_EQ(served2.Phases[0], FootPhase::Swing);
    }

    // 规范 §2.1：偏移账半衰期 0.2 s。
    TEST(Coupling, PoseOffsetHalvesInTwoHundredMilliseconds)
    {
        PoseOffsetLedger ledger{};
        ledger.Accumulate(0.4, 0.0, 0.0);
        ledger.Interpolate(PoseOffsetLedger::HalfLifeSeconds);
        EXPECT_NEAR(ledger.Pending().X, 0.2, 1.0e-12);
        ledger.Interpolate(PoseOffsetLedger::HalfLifeSeconds);
        EXPECT_NEAR(ledger.Pending().X, 0.1, 1.0e-12);
        EXPECT_NEAR(ledger.AccumulatedMeters(), 0.4, 1.0e-12);
    }

    TEST(Coupling, PoseOffsetLockAndConsumeClearsPending)
    {
        PoseOffsetLedger ledger{};
        ledger.Accumulate(0.1, 0.2, 0.3);
        const PoseOffset consumed{ledger.LockAndConsume()};
        EXPECT_DOUBLE_EQ(consumed.X, 0.1);
        EXPECT_DOUBLE_EQ(consumed.Y, 0.2);
        EXPECT_DOUBLE_EQ(consumed.Z, 0.3);
        EXPECT_TRUE(ledger.IsLocked());
        EXPECT_DOUBLE_EQ(ledger.Pending().X, 0.0);
        // 锁定期间：累加被忽略、插值不衰减。
        ledger.Accumulate(1.0, 0.0, 0.0);
        ledger.Interpolate(1.0);
        EXPECT_DOUBLE_EQ(ledger.Pending().X, 0.0);
        ledger.Release();
        EXPECT_FALSE(ledger.IsLocked());
    }

    // ===== 规范 §13.6：脚滑健康度 = 代码累计位移 / 动画距离曲线累计推进，±5% / 每秒一次 =====

    TEST(FootSlip, RatioInsideFivePercentIsOk)
    {
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            sample = FootSlipTick(accumulator, 0.05, 0.05, 1.0 / 60.0);
        }
        EXPECT_EQ(sample.WindowClosed, 1U);
        EXPECT_NEAR(sample.Ratio, 1.0, 1.0e-12);
        EXPECT_TRUE(HasFootSlipFlag(sample.Flags, FootSlipFlag::Ok));
        EXPECT_FALSE(FootSlipExceedsTolerance(sample.Ratio));
    }

    TEST(FootSlip, SlowAnimationRaisesHighAlarm)
    {
        // 规范 §13.6 的表：代码 6 m/s、动画曲线 5.5 m/s ⇒ 比值 1.091 ⇒ 报警。
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            sample = FootSlipTick(accumulator, 6.0 / 60.0, 5.5 / 60.0, 1.0 / 60.0);
        }
        EXPECT_NEAR(sample.Ratio, 6.0 / 5.5, 1.0e-12);
        EXPECT_TRUE(HasFootSlipFlag(sample.Flags, FootSlipFlag::AlarmHigh));
        EXPECT_TRUE(FootSlipExceedsTolerance(sample.Ratio));
    }

    TEST(FootSlip, FastAnimationRaisesLowAlarm)
    {
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            sample = FootSlipTick(accumulator, 5.0 / 60.0, 6.0 / 60.0, 1.0 / 60.0);
        }
        EXPECT_NEAR(sample.Ratio, 5.0 / 6.0, 1.0e-12);
        EXPECT_TRUE(HasFootSlipFlag(sample.Flags, FootSlipFlag::AlarmLow));
    }

    TEST(FootSlip, IdleReportsNoAnimationAdvance)
    {
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            sample = FootSlipTick(accumulator, 0.0, 0.0, 1.0 / 60.0);
        }
        EXPECT_EQ(sample.WindowClosed, 1U);
        EXPECT_TRUE(HasFootSlipFlag(sample.Flags, FootSlipFlag::NoAnimationAdvance));
        EXPECT_FALSE(FootSlipExceedsTolerance(sample.Ratio));
    }

    TEST(FootSlip, TinyAnimationAdvanceRaisesAlarmInsteadOfOk)
    {
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            // 代码位移正常、动画推进小到比值溢出为 Inf；旧逻辑会因 !isfinite 判 Ok。
            sample = FootSlipTick(accumulator, 1.0 / 60.0, 1.0e-320, 1.0 / 60.0);
        }
        EXPECT_EQ(sample.WindowClosed, 1U);
        EXPECT_TRUE(HasFootSlipFlag(sample.Flags, FootSlipFlag::AlarmHigh));
    }

    // 标志位是互斥的位而不是顺序号：取顺序号时 AlarmLow(=3) 含 Ok 位(=1)，
    // 一次"动画偏快"的告警会同时被判成 Ok 与 AlarmHigh。
    TEST(FootSlip, FlagsAreMutuallyExclusiveBits)
    {
        FootSlipAccumulator lowAccumulator{};
        FootSlipSample low{};
        for (int step = 0; step < 60; ++step)
        {
            low = FootSlipTick(lowAccumulator, 5.0 / 60.0, 6.0 / 60.0, 1.0 / 60.0);
        }
        EXPECT_TRUE(HasFootSlipFlag(low.Flags, FootSlipFlag::AlarmLow));
        EXPECT_FALSE(HasFootSlipFlag(low.Flags, FootSlipFlag::Ok));
        EXPECT_FALSE(HasFootSlipFlag(low.Flags, FootSlipFlag::AlarmHigh));

        FootSlipAccumulator okAccumulator{};
        FootSlipSample ok{};
        for (int step = 0; step < 60; ++step)
        {
            ok = FootSlipTick(okAccumulator, 0.05, 0.05, 1.0 / 60.0);
        }
        EXPECT_TRUE(HasFootSlipFlag(ok.Flags, FootSlipFlag::Ok));
        EXPECT_FALSE(HasFootSlipFlag(ok.Flags, FootSlipFlag::AlarmLow));
        EXPECT_FALSE(HasFootSlipFlag(ok.Flags, FootSlipFlag::AlarmHigh));
        EXPECT_FALSE(HasFootSlipFlag(ok.Flags, FootSlipFlag::NoAnimationAdvance));
    }

    TEST(FootSlip, WindowResetsAfterEverySample)
    {
        FootSlipAccumulator accumulator{};
        FootSlipSample sample{};
        for (int step = 0; step < 60; ++step)
        {
            sample = FootSlipTick(accumulator, 0.1, 0.1, 1.0 / 60.0);
        }
        EXPECT_EQ(sample.WindowClosed, 1U);
        EXPECT_DOUBLE_EQ(accumulator.CodeMeters, 0.0);
        EXPECT_DOUBLE_EQ(accumulator.AnimationMeters, 0.0);
        EXPECT_DOUBLE_EQ(accumulator.ElapsedSeconds, 0.0);
    }

    TEST(Coupling, PoseOffsetLockAndIgnoreKeepsPending)
    {
        PoseOffsetLedger ledger{};
        ledger.Accumulate(0.5, 0.0, 0.0);
        const PoseOffset held{ledger.LockAndIgnore()};
        EXPECT_DOUBLE_EQ(held.X, 0.5);
        EXPECT_TRUE(ledger.IsLocked());
        EXPECT_DOUBLE_EQ(ledger.Pending().X, 0.5);
    }
}  // namespace Cbl::Tests
