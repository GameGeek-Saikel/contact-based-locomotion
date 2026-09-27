// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SlideTest.cpp
 * @brief M0-B / B4 包含层 collide-and-slide 与 TeleportEvent 的验收测试。
 *
 * 覆盖：布局冻结、无命中直行、单面投影滑行、双面楔形两次滑动、深角落超限裁剪、τ 语义（前半段按 τ、
 * 后半段按 1−τ）、薄墙高速无隧穿、台阶抬升成功与超限拒绝（沿斜面滑走）、去穿透有界收敛、确定性逐位一致、
 * MaxSlides 边界、扫掠次数与账本一致（A-2），以及 Teleport 的置位 / 重钳制 / 拒绝 / speedPolicy。
 */

#include <cbl/consistency/HashBytes.h>
#include <cbl/contact/Slide.h>
#include <cbl/contact/SupportPolicy.h>
#include <cbl/state/CanonicalState.h>
#include <cbl/state/StateOps.h>

#include <support/GeometryGenerators.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace Cbl::Kernel::Tests
{
    using Contact::ApplyTeleport;
    using Contact::BeginSlide;
    using Contact::ContinueSlide;
    using Contact::DisplacementLedger;
    using Contact::ESlideFlag;
    using Contact::ETeleportEndpoint;
    using Contact::ETeleportFlag;
    using Contact::ETeleportSpeedPolicy;
    using Contact::FullTauRaw;
    using Contact::GetNextSlideCommand;
    using Contact::HasSlideFlag;
    using Contact::HasTeleportFlag;
    using Contact::IsSlideDone;
    using Contact::MakeSlideConfigFromSupportPolicy;
    using Contact::MakeSlideState;
    using Contact::MaxSlideIterations;
    using Contact::RawVector3;
    using Contact::ResolveTeleport;
    using Contact::SlideCommand;
    using Contact::SlideConfig;
    using Contact::SlideResult;
    using Contact::SlideState;
    using Contact::SweepHit;
    using Contact::TeleportEvent;
    using Contact::TeleportResult;

    namespace
    {
        /** 4 m/s 的去穿透速率上限（1/2^24 m/s）。 */
        constexpr std::int32_t RecoverySpeed4Mps{67108864};

        /** @return 米 → 1/2^24 m 的定标整数。 */
        [[nodiscard]] std::int64_t Raw(double InMeters) noexcept
        {
            return Contact::QuantizeContactPosition(InMeters);
        }

        /** @return 米制三分量 → 1/2^24 m 向量。 */
        [[nodiscard]] RawVector3 Vec(double InX, double InY, double InZ) noexcept
        {
            return RawVector3{Raw(InX), Raw(InY), Raw(InZ)};
        }

        /** @return 命中：单位法线、步内分数 τ、穿透深度（米）。 */
        [[nodiscard]] SweepHit Hit(
            double InNormalX, double InNormalY, double InNormalZ, double InTau, double InPenetrationMeters) noexcept
        {
            SweepHit hit{};
            hit.HasHit = 1U;
            hit.NormalX = Contact::QuantizeNormalAxis(InNormalX);
            hit.NormalY = Contact::QuantizeNormalAxis(InNormalY);
            hit.NormalZ = Contact::QuantizeNormalAxis(InNormalZ);
            hit.Tau = Contact::QuantizeTau(InTau);
            hit.Penetration = Contact::QuantizePenetration(InPenetrationMeters);
            return hit;
        }

        /** @return 未命中。 */
        [[nodiscard]] SweepHit Miss() noexcept
        {
            return SweepHit{};
        }

        /** @return 测试默认配置：无皮肤、4 次滑动、关闭台阶、4 m/s 去穿透、60 Hz 恒定物理步长。 */
        [[nodiscard]] SlideConfig MakeConfig() noexcept
        {
            SlideConfig config{};
            config.SkinWidth = 0;
            config.MaxSlides = 4U;
            config.MaxStepHeight = 0U;
            config.MaxRecoverySpeed = RecoverySpeed4Mps;
            config.Delta = Time::TickDelta{1U, 60U, 0U};
            config.UpX = 0;
            config.UpY = 0;
            config.UpZ = 0;
            return config;
        }

        struct RunOutcome
        {
            SlideResult Result{};
            SlideState State{};
            std::uint32_t HostSweeps{0U};
        };

        /** @brief 按固定命中序列驱动状态机；序列用尽后一律按未命中。 */
        [[nodiscard]] RunOutcome DriveSlide(const SlideConfig& InConfig,
                                            const RawVector3& InStart,
                                            const RawVector3& InDisplacement,
                                            const SweepHit* InHits,
                                            std::uint32_t InHitCount) noexcept
        {
            RunOutcome outcome{};
            outcome.State = MakeSlideState(InConfig, InStart, InDisplacement);
            std::uint32_t index{0U};
            std::uint32_t guard{0U};
            while ((!IsSlideDone(outcome.State)) && (guard < 64U))
            {
                const SweepHit hit{index < InHitCount ? InHits[index] : SweepHit{}};
                outcome.Result = ContinueSlide(outcome.State, hit);
                ++outcome.HostSweeps;
                ++index;
                ++guard;
                if (outcome.Result.Done != 0U)
                {
                    break;
                }
            }
            return outcome;
        }

        /** @return 状态字节哈希，用于确定性比较。 */
        [[nodiscard]] std::uint64_t HashState(const SlideState& InState) noexcept
        {
            return Consistency::HashBytes(&InState, sizeof(SlideState), 0U);
        }

        /** @return 构造规范化状态。 */
        [[nodiscard]] State::CanonicalState MakeState(
            double InX, double InY, double InZ, double InVx, double InVy, double InVz) noexcept
        {
            State::CanonicalStateSpec spec{};
            spec.PositionX = InX;
            spec.PositionY = InY;
            spec.PositionZ = InZ;
            spec.Velocity = State::VelocityVector{InVx, InVy, InVz};
            spec.MassKilograms = 70.0;
            return State::MakeCanonicalState(spec);
        }
    }  // namespace

    // 布局冻结：尺寸、对齐、可平凡复制与标准布局（偏移断言在头文件里）。
    TEST(Slide, LayoutIsFrozen)
    {
        static_assert(sizeof(SlideConfig) == 36U);
        static_assert(sizeof(SlideCommand) == 64U);
        static_assert(sizeof(SweepHit) == 48U);
        static_assert(sizeof(DisplacementLedger) == 768U);
        static_assert(sizeof(SlideState) == 1008U);
        static_assert(sizeof(SlideResult) == 152U);
        static_assert(sizeof(TeleportEvent) == 96U);
        static_assert(sizeof(TeleportResult) == 56U);
        static_assert(std::is_trivially_copyable_v<SlideState>);
        static_assert(std::is_standard_layout_v<SlideState>);
        static_assert(std::is_trivially_copyable_v<TeleportEvent>);
        EXPECT_EQ(FullTauRaw, 1048576U);
        EXPECT_EQ(MaxSlideIterations, 8U);
    }

    // 无命中：一条命令走到终点，账本一条记录，无裁剪。
    TEST(Slide, NoHitGoesToEndpoint)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.08, 0.0, 0.0)};

        const SlideCommand command{BeginSlide(config, start, displacement)};
        EXPECT_EQ(command.From.X, start.X);
        EXPECT_EQ(command.To.X, start.X + displacement.X);
        EXPECT_EQ(command.RemainingTau, FullTauRaw);

        const SweepHit hits[]{Miss()};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 1U)};
        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_EQ(outcome.Result.Position.X, start.X + displacement.X);
        EXPECT_EQ(outcome.Result.SweepCount, 1U);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, 1U);
        EXPECT_EQ(outcome.State.Ledger.SweepCount, 1U);
        EXPECT_EQ(outcome.State.Ledger.ClippedMagnitude, 0);
        EXPECT_EQ(outcome.State.Ledger.AppliedMagnitude, displacement.X);
        EXPECT_EQ(HasSlideFlag(outcome.State.Flags, ESlideFlag::Hit), false);
    }

    // 单面滑行：斜向下撞地板，法线投影把垂直分量裁掉，只留水平位移。
    TEST(Slide, SingleFaceProjectsNormal)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.25, 0.0, -0.25)};

        const SweepHit hits[]{Hit(0.0, 0.0, 1.0, 0.0, 0.0), Miss()};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_EQ(outcome.Result.Position.X, displacement.X);
        EXPECT_EQ(outcome.Result.Position.Y, 0);
        EXPECT_EQ(outcome.Result.Position.Z, 0);
        EXPECT_EQ(outcome.State.Ledger.ClippedMagnitude, -displacement.Z);
        EXPECT_EQ(outcome.Result.SweepCount, 2U);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, 2U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Flags, ESlideFlag::Clipped));
    }

    // 双面楔形：先撞地板再撞墙，两次滑动、两次扫掠。
    TEST(Slide, WedgeTakesTwoSlides)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.25, 0.0, -0.25)};

        const SweepHit hits[]{
            Hit(0.0, 0.0, 1.0, 0.5, 0.0),
            Hit(-1.0, 0.0, 0.0, 0.5, 0.0),
        };
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_EQ(outcome.Result.SweepCount, 2U);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, 2U);
        EXPECT_EQ(outcome.State.Ledger.SweepCount, outcome.Result.SweepCount);
        // 第一段 τ=0.5 沿斜向下，第二段 τ=0.5 沿水平：净 x = 0.5d + 0.25d = 0.75d，z = -0.5d。
        EXPECT_EQ(outcome.Result.Position.X, (displacement.X * 3) / 4);
        EXPECT_EQ(outcome.Result.Position.Z, displacement.Z / 2);
        EXPECT_GT(outcome.State.Ledger.ClippedMagnitude, 0);
        EXPECT_FALSE(HasSlideFlag(outcome.State.Flags, ESlideFlag::SlideLimitReached));
    }

    // 深角落：两次命中后剩余仍非零，MaxSlides=2 触发裁剪与 SlideLimitReached。
    TEST(Slide, DeepCornerHitsSlideLimit)
    {
        SlideConfig config{MakeConfig()};
        config.MaxSlides = 2U;
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.25, 0.0, 0.0)};

        const SweepHit hits[]{
            Hit(0.0, 0.0, 1.0, 0.0, 0.0),
            Hit(-0.70710678, 0.0, 0.70710678, 0.0, 0.0),
        };
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Flags, ESlideFlag::SlideLimitReached));
        EXPECT_EQ(outcome.Result.SweepCount, 2U);
        EXPECT_EQ(outcome.State.Ledger.SweepCount, 2U);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, 3U);  // 2 次扫掠 + 1 条超限残留
        EXPECT_GT(outcome.State.Ledger.ClippedMagnitude, 0);
        EXPECT_GT(outcome.Result.Unapplied.X, 0);
        EXPECT_GT(outcome.Result.Unapplied.Z, 0);
        EXPECT_EQ(outcome.Result.Unapplied.X + outcome.Result.Unapplied.Z, displacement.X);
    }

    // τ 语义：命中在 τ=1/4，前半段距离按 τ 计，剩余按 (1−τ) 计。
    TEST(Slide, TauSplitsTimeFraction)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        // 4,194,304 = 0.25 m，能被 4 整除，便于逐位断言。
        const RawVector3 displacement{RawVector3{4194304, 0, -4194304}};
        const std::uint32_t quarterTau{FullTauRaw / 4U};

        const SweepHit hits[]{Hit(0.0, 0.0, 1.0, 0.25, 0.0), Miss()};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        ASSERT_EQ(outcome.State.Ledger.EntryCount, 2U);
        // 第一条：φ=1/4，施加 (D/4, 0, −D/4)，τ 记录为 1/4。
        EXPECT_EQ(outcome.State.Ledger.Entries[0].Tau, quarterTau);
        EXPECT_EQ(outcome.State.Ledger.Entries[0].Applied.X, 1048576);
        EXPECT_EQ(outcome.State.Ledger.Entries[0].Applied.Z, -1048576);
        // 投影掉剩余的垂直分量 3D/4，水平 3D/4 由第二条扫掠按 (1−τ) 施加。
        EXPECT_EQ(outcome.State.Ledger.Entries[0].Clipped, 3145728);
        EXPECT_EQ(outcome.State.Ledger.Entries[1].Requested.X, 3145728);
        EXPECT_EQ(outcome.State.Ledger.Entries[1].Applied.X, 3145728);
        EXPECT_EQ(outcome.Result.Position.X, 4194304);
        EXPECT_EQ(outcome.Result.Position.Z, -1048576);
    }

    // 无隧穿：薄墙 + 8 m/s @60 Hz（约 13.3 cm/帧）+ τ 命中 + 皮肤厚度 ⇒ 停在墙前，账本记录裁剪。
    TEST(Slide, ThinWallHighSpeedDoesNotTunnel)
    {
        SlideConfig config{MakeConfig()};
        config.SkinWidth = static_cast<std::int32_t>(Raw(0.034));
        config.MaxSlides = 4U;

        const RawVector3 start{};
        // 8 m/s @60 Hz ≈ 13.33 cm/帧；取偶数便于 τ=1/2 的逐位断言。
        const std::int64_t frameRaw{2236960};
        const RawVector3 displacement{RawVector3{frameRaw, 0, 0}};
        const std::int64_t wallX{frameRaw / 2};

        const SweepHit hits[]{Hit(-1.0, 0.0, 0.0, 0.5, 0.0)};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 1U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Flags, ESlideFlag::Clipped));
        EXPECT_EQ(outcome.Result.SweepCount, 1U);
        // 位置 = τ 命中点 − 皮肤，必须在墙的同一侧（不穿透）。
        EXPECT_LT(outcome.Result.Position.X, wallX);
        EXPECT_EQ(outcome.Result.Position.X, wallX - static_cast<std::int64_t>(config.SkinWidth));
        EXPECT_GT(outcome.State.Ledger.ClippedMagnitude, 0);
        // 被裁剪量 = 剩余 (1−τ) 的整段。
        EXPECT_EQ(outcome.State.Ledger.ClippedMagnitude, frameRaw - wallX);
    }

    // 台阶：命中竖直面且 MaxStepHeight 内 ⇒ 抬升一次并重试成功。
    TEST(Slide, StepUpWithinHeightSucceeds)
    {
        SlideConfig config{MakeConfig()};
        config.MaxStepHeight = static_cast<std::uint32_t>(Raw(0.3));
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.1, 0.0, 0.0)};

        const SweepHit hits[]{Hit(-1.0, 0.0, 0.0, 0.0, 0.0), Miss()};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Flags, ESlideFlag::StepUp));
        EXPECT_FALSE(HasSlideFlag(outcome.State.Flags, ESlideFlag::StepRejected));
        EXPECT_EQ(outcome.State.StepAttempted, 1U);
        EXPECT_EQ(outcome.Result.Position.Z, static_cast<std::int64_t>(config.MaxStepHeight));
        EXPECT_EQ(outcome.Result.Position.X, displacement.X);
        EXPECT_EQ(outcome.Result.SweepCount, 2U);
        ASSERT_EQ(outcome.State.Ledger.EntryCount, 2U);
        // 第一条记录抬升量，第二条记录重试结果。
        EXPECT_EQ(outcome.State.Ledger.Entries[0].Applied.Z, static_cast<std::int64_t>(config.MaxStepHeight));
        EXPECT_TRUE(HasSlideFlag(outcome.State.Ledger.Entries[1].Flags, ESlideFlag::StepUp));
    }

    // 台阶超限：重试仍命中 ⇒ 回退抬升、沿斜面滑走，且只尝试一次。
    TEST(Slide, StepTooTallSlidesOnSlope)
    {
        SlideConfig config{MakeConfig()};
        config.MaxStepHeight = static_cast<std::uint32_t>(Raw(0.3));
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.1, 0.0, 0.0)};

        const SweepHit steep{Hit(-0.86602540, 0.0, 0.5, 0.0, 0.0)};
        const SweepHit hits[]{steep, steep, Miss()};
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 3U)};

        ASSERT_EQ(outcome.Result.Done, 1U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Flags, ESlideFlag::StepRejected));
        EXPECT_FALSE(HasSlideFlag(outcome.State.Flags, ESlideFlag::StepUp));
        EXPECT_EQ(outcome.State.StepAttempted, 1U);
        // 不抬升：z 由斜面投影给出，远小于 MaxStepHeight。
        EXPECT_GT(outcome.Result.Position.Z, 0);
        EXPECT_LT(outcome.Result.Position.Z, static_cast<std::int64_t>(config.MaxStepHeight));
        EXPECT_GT(outcome.Result.Position.X, 0);
        EXPECT_EQ(outcome.Result.SweepCount, 3U);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, 3U);
        EXPECT_TRUE(HasSlideFlag(outcome.State.Ledger.Entries[1].Flags, ESlideFlag::StepRejected));
    }

    // 去穿透：10 cm 深穿透在多个 tick 内以 ≤ MaxRecoverySpeed·dt 收敛，不超调。
    TEST(Slide, PenetrationRecoveryConvergesBounded)
    {
        SlideConfig config{MakeConfig()};
        config.SkinWidth = 0;
        config.MaxSlides = 2U;

        const std::int64_t budget{static_cast<std::int64_t>(config.MaxRecoverySpeed) * 1 /
                                  60};  // 1118481（向下取整的参考）
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.05, 0.0, 0.0)};

        std::int64_t remaining{Contact::QuantizePenetration(0.10)};
        std::uint32_t ticks{0U};
        std::int64_t recoveredFirst{0};
        std::int64_t recoveredSecond{0};

        while ((remaining > 0) && (ticks < 16U))
        {
            SlideState state{MakeSlideState(config, start, displacement)};
            const SweepHit hit{
                Hit(0.0, 0.0, 1.0, 0.0, Contact::DequantizePenetration(static_cast<std::int32_t>(remaining)))};
            (void)ContinueSlide(state, hit);
            const std::int64_t recovered{state.Ledger.RecoveredMagnitude};
            EXPECT_LE(recovered, budget + 1);
            EXPECT_LE(recovered, remaining);
            EXPECT_TRUE(HasSlideFlag(state.Flags, ESlideFlag::PenetrationRecovered));
            remaining -= recovered;
            if (ticks == 0U)
            {
                recoveredFirst = recovered;
            }
            else if (ticks == 1U)
            {
                recoveredSecond = recovered;
            }
            ++ticks;
        }

        EXPECT_EQ(remaining, 0);
        EXPECT_EQ(ticks, 2U);
        EXPECT_EQ(recoveredFirst, 1118481);
        EXPECT_EQ(recoveredSecond, Contact::QuantizePenetration(0.10) - 1118481);
        EXPECT_EQ(recoveredFirst + recoveredSecond, Contact::QuantizePenetration(0.10));
    }

    // 确定性：同一命中序列两次运行逐位一致。
    TEST(Slide, DeterministicRunIsBitIdentical)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{Vec(0.01, -0.02, 0.03)};
        const RawVector3 displacement{Vec(0.25, 0.0, -0.25)};

        const SweepHit hits[]{
            Hit(0.0, 0.0, 1.0, 0.25, 0.0),
            Hit(-0.70710678, 0.0, 0.70710678, 0.5, 0.0),
            Miss(),
        };
        const RunOutcome first{DriveSlide(config, start, displacement, hits, 3U)};
        const RunOutcome second{DriveSlide(config, start, displacement, hits, 3U)};

        EXPECT_EQ(std::memcmp(&first.State, &second.State, sizeof(SlideState)), 0);
        EXPECT_EQ(HashState(first.State), HashState(second.State));
        EXPECT_EQ(first.Result.Position.X, second.Result.Position.X);
        EXPECT_EQ(first.Result.Position.Z, second.Result.Position.Z);
        EXPECT_EQ(first.HostSweeps, second.HostSweeps);
    }

    // MaxSlides 边界：0 ⇒ 不扫掠全部裁剪；1 ⇒ 一次扫掠后裁剪；超过容量 ⇒ 钳制。
    TEST(Slide, MaxSlidesBoundaries)
    {
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.1, 0.0, 0.0)};

        SlideConfig zero{MakeConfig()};
        zero.MaxSlides = 0U;
        SlideState zeroState{MakeSlideState(zero, start, displacement)};
        EXPECT_TRUE(IsSlideDone(zeroState));
        EXPECT_TRUE(HasSlideFlag(zeroState.Flags, ESlideFlag::SlideLimitReached));
        EXPECT_EQ(zeroState.SweepCount, 0U);
        EXPECT_EQ(zeroState.Ledger.EntryCount, 1U);
        EXPECT_EQ(zeroState.Ledger.ClippedMagnitude, displacement.X);

        SlideConfig one{MakeConfig()};
        one.MaxSlides = 1U;
        const SweepHit hits[]{Hit(0.0, 0.0, 1.0, 0.0, 0.0), Miss()};
        const RunOutcome oneOutcome{DriveSlide(one, start, displacement, hits, 2U)};
        ASSERT_EQ(oneOutcome.Result.Done, 1U);
        EXPECT_EQ(oneOutcome.Result.SweepCount, 1U);
        EXPECT_TRUE(HasSlideFlag(oneOutcome.State.Flags, ESlideFlag::SlideLimitReached));

        SlideConfig oversized{MakeConfig()};
        oversized.MaxSlides = MaxSlideIterations + 3U;
        SlideState oversizedState{MakeSlideState(oversized, start, displacement)};
        EXPECT_TRUE(HasSlideFlag(oversizedState.Flags, ESlideFlag::MaxSlidesClamped));
        EXPECT_FALSE(IsSlideDone(oversizedState));
        EXPECT_EQ(GetNextSlideCommand(oversizedState).SweepIndex, 0U);
    }

    // A-2：扫掠次数等于账本计数；正常结束 EntryCount == SweepCount，超限多一条残留。
    TEST(Slide, SweepCountMatchesLedger)
    {
        SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.25, 0.0, -0.25)};
        const SweepHit hits[]{
            Hit(0.0, 0.0, 1.0, 0.5, 0.0),
            Hit(-1.0, 0.0, 0.0, 0.5, 0.0),
        };
        const RunOutcome outcome{DriveSlide(config, start, displacement, hits, 2U)};
        EXPECT_EQ(outcome.Result.SweepCount, outcome.State.Ledger.SweepCount);
        EXPECT_EQ(outcome.Result.SweepCount, outcome.HostSweeps);
        EXPECT_EQ(outcome.State.Ledger.EntryCount, outcome.State.Ledger.SweepCount);

        // 深角落超限时残留条目让 EntryCount 正好多 1。
        config.MaxSlides = 2U;
        const SweepHit corner[]{
            Hit(0.0, 0.0, 1.0, 0.0, 0.0),
            Hit(-0.70710678, 0.0, 0.70710678, 0.0, 0.0),
        };
        const RunOutcome limited{DriveSlide(config, start, displacement, corner, 2U)};
        EXPECT_EQ(limited.State.Ledger.EntryCount, limited.State.Ledger.SweepCount + 1U);
    }

    // 结束后再次推进是幂等的，不改动状态与账本。
    TEST(Slide, ContinueAfterDoneIsIdempotent)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{};
        const RawVector3 displacement{Vec(0.05, 0.0, 0.0)};
        const SweepHit hits[]{Miss()};
        RunOutcome outcome{DriveSlide(config, start, displacement, hits, 1U)};
        ASSERT_EQ(outcome.Result.Done, 1U);

        const SlideState before{outcome.State};
        const SlideResult again{ContinueSlide(outcome.State, Hit(-1.0, 0.0, 0.0, 0.0, 0.0))};
        EXPECT_EQ(again.Done, 1U);
        EXPECT_EQ(std::memcmp(&before, &outcome.State, sizeof(SlideState)), 0);
    }

    // 配置装配：复用 SupportPolicy 的皮肤 / 台阶 / 去穿透速率。
    TEST(Slide, ConfigFromSupportPolicyReusesPolicyFields)
    {
        const Contact::SupportPolicy policy{Contact::MakeDefaultSupportPolicy()};
        const SlideConfig config{MakeSlideConfigFromSupportPolicy(policy)};
        EXPECT_EQ(config.SkinWidth, policy.SkinWidth);
        EXPECT_EQ(config.MaxStepHeight, policy.MaxStepHeight);
        EXPECT_EQ(config.MaxRecoverySpeed, policy.MaxRecoverySpeed);
        EXPECT_EQ(config.MaxSlides, 4U);
        EXPECT_EQ(config.Delta.Numerator, 1U);
        EXPECT_EQ(config.Delta.Denominator, 60U);
    }

    // 生成器复用：随机法线序列下两次运行仍逐位一致（确定性贯穿恶意几何）。
    TEST(Slide, RandomNormalSequenceStaysDeterministic)
    {
        const SlideConfig config{MakeConfig()};
        const RawVector3 start{Vec(0.0, 0.0, 0.1)};
        const RawVector3 displacement{Vec(0.2, 0.05, -0.2)};

        SweepHit hits[MaxSlideIterations]{};
        Lcg lcg{0xC0FFEEULL};
        for (std::uint32_t index = 0U; index < MaxSlideIterations; ++index)
        {
            double nx{static_cast<double>(lcg.Range(1000)) / 1000.0};
            double ny{static_cast<double>(lcg.Range(1000)) / 1000.0};
            double nz{static_cast<double>(lcg.Range(1000)) / 1000.0};
            NormalizeGeneratorVector(nx, ny, nz);
            hits[index].HasHit = 1U;
            hits[index].NormalX = Contact::QuantizeNormalAxis(nx);
            hits[index].NormalY = Contact::QuantizeNormalAxis(ny);
            hits[index].NormalZ = Contact::QuantizeNormalAxis(nz);
            hits[index].Tau = static_cast<std::uint32_t>(lcg.Next() % (FullTauRaw + 1U));
        }

        const RunOutcome first{DriveSlide(config, start, displacement, hits, MaxSlideIterations)};
        const RunOutcome second{DriveSlide(config, start, displacement, hits, MaxSlideIterations)};
        EXPECT_EQ(std::memcmp(&first.State, &second.State, sizeof(SlideState)), 0);
        EXPECT_EQ(first.State.Ledger.SweepCount, first.Result.SweepCount);
    }

    // Teleport：Clear ⇒ 置位到 To，speedPolicy=Keep 保持速率。
    TEST(Slide, TeleportClearSetsPositionAndKeepsSpeed)
    {
        const State::CanonicalState before{MakeState(1.0, 2.0, 3.0, 3.0, 4.0, 0.0)};
        TeleportEvent event{};
        event.From = Vec(1.0, 2.0, 3.0);
        event.To = Vec(5.0, 6.0, 7.0);
        event.Endpoint = static_cast<std::uint8_t>(ETeleportEndpoint::Clear);
        event.SpeedPolicy = static_cast<std::uint32_t>(ETeleportSpeedPolicy::Keep);

        const TeleportResult result{ResolveTeleport(before, event)};
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::Applied));
        EXPECT_FALSE(HasTeleportFlag(result.Flags, ETeleportFlag::Rejected));
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::SpeedKept));
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionX), 5.0);
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionY), 6.0);
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionZ), 7.0);
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(result.State.Speed),
                  cnl::to_rep<Numeric::SpeedScalar>{}(before.Speed));
        EXPECT_EQ(cnl::to_rep<Numeric::DirectionAxisScalar>{}(result.State.DirectionX),
                  cnl::to_rep<Numeric::DirectionAxisScalar>{}(before.DirectionX));
    }

    // Teleport：Blocked ⇒ 不静默传送，状态逐位不变，置 Rejected。
    TEST(Slide, TeleportBlockedKeepsState)
    {
        const State::CanonicalState before{MakeState(1.0, 2.0, 3.0, 3.0, 4.0, 0.0)};
        TeleportEvent event{};
        event.From = Vec(1.0, 2.0, 3.0);
        event.To = Vec(50.0, 0.0, 0.0);
        event.Endpoint = static_cast<std::uint8_t>(ETeleportEndpoint::Blocked);

        const TeleportResult result{ResolveTeleport(before, event)};
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::Rejected));
        EXPECT_FALSE(HasTeleportFlag(result.Flags, ETeleportFlag::Applied));
        EXPECT_EQ(result.Applied, 0U);
        const State::CanonicalState applied{ApplyTeleport(before, event)};
        EXPECT_EQ(std::memcmp(&result.State, &before, sizeof(State::CanonicalState)), 0);
        EXPECT_EQ(std::memcmp(&applied, &before, sizeof(State::CanonicalState)), 0);
    }

    // Teleport：Clamped ⇒ 使用宿主重钳制终点，内核不再二次插值。
    TEST(Slide, TeleportClampedUsesHostTarget)
    {
        const State::CanonicalState before{MakeState(1.0, 2.0, 3.0, 5.0, 0.0, 0.0)};
        TeleportEvent event{};
        event.From = Vec(1.0, 2.0, 3.0);
        event.To = Vec(100.0, 0.0, 0.0);
        event.ClampedTo = Vec(9.5, 2.0, 3.0);
        event.Endpoint = static_cast<std::uint8_t>(ETeleportEndpoint::Clamped);

        const TeleportResult result{ResolveTeleport(before, event)};
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::Clamped));
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionX), 9.5);
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionY), 2.0);
        EXPECT_EQ(ApplyTeleport(before, event).PositionX, result.State.PositionX);
    }

    // Teleport：speedPolicy=Reset ⇒ 速率清零并规范化回写，方向保持合法。
    TEST(Slide, TeleportResetZeroesSpeed)
    {
        const State::CanonicalState before{MakeState(0.0, 0.0, 0.0, 3.0, 4.0, 0.0)};
        TeleportEvent event{};
        event.From = Vec(0.0, 0.0, 0.0);
        event.To = Vec(2.0, 0.0, 0.0);
        event.Endpoint = static_cast<std::uint8_t>(ETeleportEndpoint::Clear);
        event.SpeedPolicy = static_cast<std::uint32_t>(ETeleportSpeedPolicy::Reset);

        const TeleportResult result{ResolveTeleport(before, event)};
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::SpeedReset));
        EXPECT_EQ(cnl::to_rep<Numeric::SpeedScalar>{}(result.State.Speed), 0);
        EXPECT_GT(State::GetDirectionLengthSquared(result.State), 0);
        EXPECT_GT(cnl::to_rep<Numeric::PositionScalar>{}(result.State.PositionX), 0);
    }

    // Teleport：From 与当前位置不一致只置诊断位，不拒绝。
    TEST(Slide, TeleportFromMismatchIsDiagnosticOnly)
    {
        const State::CanonicalState before{MakeState(1.0, 2.0, 3.0, 0.0, 0.0, 0.0)};
        TeleportEvent event{};
        event.From = Vec(99.0, 99.0, 99.0);
        event.To = Vec(4.0, 5.0, 6.0);
        event.Endpoint = static_cast<std::uint8_t>(ETeleportEndpoint::Clear);

        const TeleportResult result{ResolveTeleport(before, event)};
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::FromMismatch));
        EXPECT_TRUE(HasTeleportFlag(result.Flags, ETeleportFlag::Applied));
        EXPECT_EQ(Fixed::DequantizePosition(result.State.PositionX), 4.0);
    }
}  // namespace Cbl::Kernel::Tests
