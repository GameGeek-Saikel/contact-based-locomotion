// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnalyticScenariosTest.cpp
 * @brief M0-B / B6b 宿主一致性套件：**解析场景**（每个场景都有闭式期望值）。
 *
 * 覆盖：平地、斜坡（含恰好 45° 边界与超限拒绝）、楼梯（MaxStepHeight 内 / 外）、
 * 深角（90° 内角）、薄墙 + 8 m/s 高速（不隧穿）、移动平台（匀速 / 加速）、
 * 天花板 / 悬垂（顶撞）、窄缝、碎块场。
 *
 * 期望值的来源都是闭式几何（距离 / τ / 法线），断言容差取一个量化量子：
 * 法线 2^−15、τ 2^−20、穿透与位置 2^−24。
 */

#include <Cbl/Tests/GeometryGenerators.h>
#include <Cbl/Tests/ContactSolveSupport.h>

#include <Cbl/Tests/HostHarness.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        /** 法线容差：一个 Q0.15 量子。 */
        constexpr double NormalTolerance{3.1e-5};

        /** τ 容差：一个 1/2^20 量子。 */
        constexpr double TauTolerance{1.0e-6};

        /** 穿透 / 位置容差：一个 1/2^24 量子。 */
        constexpr double LengthTolerance{6.0e-8};

        /** 速度容差，单位 m/s。 */
        constexpr double SpeedTolerance{0.05};
    }  // namespace

    // ===== 平地 =====

    TEST(HostAnalytic, FlatGroundOverlapIsAnalytic)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::RefContactBuffer contacts{};
        HostGeometry::OverlapSphere(world, Raw3(0, 0, RawQuarter(1)), ProbeRadiusRaw, contacts);

        ASSERT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Contacts[0].PrimitiveId, 1U);
        // 球心 z = 0.25 m、半径 0.3 m、地面顶 z = 0 ⇒ 穿透 = 0.05 m，法线 = +Z。
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalZ), 1.0, NormalTolerance);
        EXPECT_EQ(contacts.Contacts[0].NormalX, 0);
        EXPECT_EQ(contacts.Contacts[0].NormalY, 0);
        EXPECT_NEAR(Contacts::DequantizePenetration(static_cast<std::int32_t>(contacts.Contacts[0].Penetration)),
                    0.05,
                    LengthTolerance);
        EXPECT_NEAR(Contacts::DequantizeContactPosition(contacts.Contacts[0].Point.Z), 0.0, LengthTolerance);
    }

    TEST(HostAnalytic, FlatGroundProbeBatchMatchesAnalytic)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        // 装配走测试替身的单探针装配；这里刻意给非零探针下标，
        // 以便下面断言「下标确实被带进了接触键」而不是断言默认值 0。
        Contacts::ProbeRequestBatch batch{};
        FillSingleProbeRequest(batch,
                               Contacts::EShapeKind::Sphere,
                               Raw3(0, 0, RawQuarter(1)),
                               Raw3(0, 0, RawQuarter(1)),
                               ProbeRadiusRaw,
                               0,
                               Contacts::EQueryKind::Overlap,
                               3U);

        Contacts::CollisionSnapshot snapshot{};
        const HostGeometry::ProbeQueryReport report{HostGeometry::FillSnapshotFromProbeBatch(world, batch, snapshot)};

        EXPECT_EQ(report.Requests, 1U);
        EXPECT_EQ(report.ContactsWritten, 1U);
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::ESnapshotError::None);
        EXPECT_EQ(snapshot.ContactCount, 1U);
        const Contacts::ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Hot[0].Key.ProbeIndex, 3U);
        EXPECT_EQ(contacts.Hot[0].Key.PrimitiveId, 1U);
        EXPECT_EQ(contacts.Hot[0].Tau, 1U << Contacts::TauFractionBits);
        EXPECT_GT(contacts.Cold[0].Flags & FlagSupportCapable, 0U);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, Contacts::ESnapshotFlag::HasStableIds));
    }

    TEST(HostAnalytic, FlatGroundSweepTauIsAnalytic)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        const Contacts::SweepHit hit{
            HostGeometry::SweepSphere(world, Raw3(0, 0, RawMeters(1)), Raw3(0, 0, RawQuarter(1)), ProbeRadiusRaw)};

        ASSERT_EQ(hit.HasHit, 1U);
        // 解析：球心进入「地面向上膨胀 r」的平板处 z = +0.3 m。
        const double expected{(0.3 - 1.0) / (0.25 - 1.0)};
        EXPECT_NEAR(TauOf(hit), expected, TauTolerance);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[2], 1.0, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizePenetration(hit.Penetration), 0.0, LengthTolerance);
    }

    // ===== 斜坡：恰好 45° 边界 =====

    TEST(HostAnalytic, RampExactly45DegreesIsAccepted)
    {
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(AddRamp(world, 0, 4, 4, 4, 1U, FlagSupportCapable));

        // 球心落在 z = x 平面上，穿透 = r，法线 ∝ (-1, 0, 1)。
        HostGeometry::RefContactBuffer contacts{};
        HostGeometry::OverlapSphere(world, Raw3(RawMeters(2), 0, RawMeters(2)), RawFraction(1, 10), contacts);
        ASSERT_EQ(contacts.Count, 1U);
        const double inverse_root_two{1.0 / std::sqrt(2.0)};
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalX), -inverse_root_two, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalZ), inverse_root_two, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizePenetration(static_cast<std::int32_t>(contacts.Contacts[0].Penetration)),
                    0.1,
                    LengthTolerance);

        // 恰好 45° 的聚合法线余弦 = 23170，与策略阈值相等 ⇒ **不得**判为应滑落。
        const Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        EXPECT_EQ(policy.MaxSlopeCosRaw, 23170);
        Contacts::CollisionSnapshot snapshot{};
        ASSERT_EQ(PushRefContact(snapshot, 0U, contacts.Contacts[0], 0U), Contacts::EContactPushResult::Added);
        Contacts::SupportFrame frame{};
        const Contacts::SupportContext context{
            HostGeometry::MakeSupportContext(world, Physics::VelocityVector{}, true)};
        // 默认策略 HysteresisSteps = 2：首帧接触要「两帧确认」，因此同一段同时作为 current 与 previous。
        const Contacts::ActorContacts segment{Contacts::GetActorContacts(snapshot, 0U)};
        (void)Contacts::AggregateSupport(segment, segment, policy, frame, context);
        EXPECT_EQ(frame.MaxSlopeCosRaw, 23170);
        EXPECT_FALSE(Contacts::HasSupportFlag(frame.Flags, Contacts::ESupportFlag::SlopeRejected));

        // 扫掠命中法线同样等于坡面法线（解析面命中，不走细分回退）。
        const Contacts::SweepHit hit{HostGeometry::SweepSphere(
            world, Raw3(RawMeters(2), 0, RawMeters(3)), Raw3(RawMeters(2), 0, RawMeters(2)), RawFraction(1, 10))};
        ASSERT_EQ(hit.HasHit, 1U);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[0], -inverse_root_two, NormalTolerance);
        EXPECT_NEAR(normal[2], inverse_root_two, NormalTolerance);
    }

    TEST(HostAnalytic, SteepRampIsSlopeRejected)
    {
        HostGeometry::ReferenceWorld world{};
        // 法线 ∝ (-8, 0, 4) ⇒ 斜坡 63.43°，余弦 ≈ 0.4472 ⇒ Q0.15 ≈ 14654 < 23170。
        ASSERT_TRUE(AddRamp(world, 0, 4, 8, 4, 1U, FlagSupportCapable));
        HostGeometry::RefContactBuffer contacts{};
        HostGeometry::OverlapSphere(world, Raw3(RawMeters(2), 0, RawMeters(4)), RawFraction(1, 10), contacts);
        ASSERT_EQ(contacts.Count, 1U);

        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, RawFraction(1, 10))};
        Contacts::CollisionSnapshot snapshot{};
        ASSERT_EQ(PushRefContact(snapshot, 0U, contacts.Contacts[0], 0U), Contacts::EContactPushResult::Added);
        Contacts::SupportFrame frame{};
        const Contacts::SupportContext context{
            HostGeometry::MakeSupportContext(world, Physics::VelocityVector{}, true)};
        const Contacts::ActorContacts segment{Contacts::GetActorContacts(snapshot, 0U)};
        (void)Contacts::AggregateSupport(segment, segment, config.Support, frame, context);
        EXPECT_LT(frame.MaxSlopeCosRaw, config.Support.MaxSlopeCosRaw);
        EXPECT_TRUE(Contacts::HasSupportFlag(frame.Flags, Contacts::ESupportFlag::SlopeRejected));
    }

    // ===== 楼梯：MaxStepHeight 内 / 外 =====

    TEST(HostAnalytic, StairsWithinMaxStepHeightLiftOnce)
    {
        HostGeometry::ReferenceWorld world{MakeFlatGround(12)};
        ASSERT_TRUE(AddStep(world, 2, RawFraction(2, 10), 2U));  // 0.2 m 台阶，阈值 0.3 m

        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        // 球心高度 = 0.3 m（站在 z = 0 地面上）。
        const Contacts::SlideResult result{
            RunSlide(world, config, Raw3(0, 0, RawFraction(3, 10)), Raw3(RawMeters(4), 0, 0), ProbeRadiusRaw)};

        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::ESlideFlag::StepUp));
        EXPECT_FALSE(Contacts::HasSlideFlag(result.Flags, Contacts::ESlideFlag::StepRejected));
        std::printf("HOSTSCENARIO stairs_in.final_x_measured=%.6f sweeps=%u\n",
                    Contacts::DequantizeContactPosition(result.Position.X),
                    static_cast<unsigned>(result.SweepCount));
        EXPECT_NEAR(Contacts::DequantizeContactPosition(result.Position.X), 4.0, 1.0e-3);
        EXPECT_GT(result.SweepCount, 1U);
    }

    TEST(HostAnalytic, StairsBeyondMaxStepHeightAreRejected)
    {
        HostGeometry::ReferenceWorld world{MakeFlatGround(12)};
        ASSERT_TRUE(AddStep(world, 2, RawFraction(6, 10), 2U));  // 0.6 m 台阶 > 0.3 m 阈值

        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        const Contacts::SlideResult result{
            RunSlide(world, config, Raw3(0, 0, RawFraction(3, 10)), Raw3(RawMeters(4), 0, 0), ProbeRadiusRaw)};

        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::ESlideFlag::StepRejected));
        EXPECT_FALSE(Contacts::HasSlideFlag(result.Flags, Contacts::ESlideFlag::StepUp));
        // 回退后沿原始命中滑走：立面法线 (-1,0,0) 把剩余位移全裁掉。
        EXPECT_LT(Contacts::DequantizeContactPosition(result.Position.X), 1.8);
    }

    // ===== 薄墙 + 8 m/s 高速：必须不隧穿 =====

    TEST(HostAnalytic, ThinWallAtEightMetersPerSecondDoesNotTunnel)
    {
        HostGeometry::ReferenceWorld world{};
        // 0.02 m 薄墙；小球半径 0.05 m ⇒ 一帧 8 m/s 走 0.133 m > 墙厚 + 直径 0.12 m。
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(2), -RawMeters(5), -RawMeters(1)),
                                         Raw3(RawMeters(2) + RawFraction(2, 100), RawMeters(5), RawMeters(5)),
                                         1U,
                                         0U,
                                         0U));

        // ① 解析扫掠：一次 8 m 的位移（≈ 60 帧 @8 m/s）必须命中。
        const Contacts::SweepHit hit{HostGeometry::SweepSphere(
            world, Raw3(RawMeters(1), 0, RawMeters(1)), Raw3(RawMeters(9), 0, RawMeters(1)), RawFraction(5, 100))};
        ASSERT_EQ(hit.HasHit, 1U);
        const double expected{(1.95 - 1.0) / 8.0};
        EXPECT_NEAR(TauOf(hit), expected, 1.0e-5);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[0], -1.0, NormalTolerance);

        // ② 走 collide-and-slide：终点必须停在墙前，绝不穿透。
        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        const Contacts::SlideResult result{RunSlide(
            world, config, Raw3(RawMeters(1), 0, RawMeters(1)), Raw3(RawMeters(8), 0, 0), RawFraction(5, 100))};
        const double final_x{Contacts::DequantizeContactPosition(result.Position.X)};
        std::printf("HOSTSCENARIO thin_wall.final_x_measured=%.6f wall_x=2.000000\n", final_x);
        EXPECT_LT(final_x, 1.96);
        EXPECT_GT(final_x, 1.80);
        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::ESlideFlag::Clipped));
    }

    TEST(HostAnalytic, EightMetresPerSecondPerFrameDoesNotTunnel)
    {
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(2), -RawMeters(5), -RawMeters(1)),
                                         Raw3(RawMeters(2) + RawFraction(2, 100), RawMeters(5), RawMeters(5)),
                                         1U,
                                         0U,
                                         0U));
        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        // 每帧 8/60 m；60 帧共 8 m。若宿主只做末端重叠，0.133 m 的步长会直接跳过 0.02 m 薄墙。
        HostGeometry::KernelRaw3 position{RawMeters(1), 0, RawMeters(1)};
        const HostGeometry::KernelRaw3 step{RawFraction(8, 60), 0, 0};
        double max_x{0.0};
        for (std::uint32_t frame = 0U; frame < 60U; ++frame)
        {
            const Contacts::SlideResult result{RunSlide(world, config, position, step, RawFraction(5, 100))};
            position = result.Position;
            const double x{Contacts::DequantizeContactPosition(position.X)};
            if (x > max_x)
            {
                max_x = x;
            }
        }
        EXPECT_LT(max_x, 2.0);
        EXPECT_NEAR(Contacts::DequantizeContactPosition(position.X), 1.92, 0.05);
    }

    // ===== 深角（90° 内角） =====

    TEST(HostAnalytic, DeepCornerStopsWithoutTunnelling)
    {
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(2), -RawMeters(5), -RawMeters(1)),
                                         Raw3(RawMeters(5), RawMeters(5), RawMeters(3)),
                                         1U,
                                         0U,
                                         0U));
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(-RawMeters(5), RawMeters(2), -RawMeters(1)),
                                         Raw3(RawMeters(5), RawMeters(5), RawMeters(3)),
                                         2U,
                                         0U,
                                         0U));

        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        const Contacts::SlideResult result{
            RunSlide(world, config, Raw3(0, 0, RawMeters(1)), Raw3(RawMeters(4), RawMeters(4), 0), ProbeRadiusRaw)};
        const double x{Contacts::DequantizeContactPosition(result.Position.X)};
        const double y{Contacts::DequantizeContactPosition(result.Position.Y)};
        EXPECT_LT(x, 1.75);
        EXPECT_LT(y, 1.75);
        EXPECT_GT(result.SweepCount, 1U);
    }

    // ===== 移动平台 =====

    TEST(HostAnalytic, MovingPlatformCarriesTheCharacter)
    {
        HostGeometry::ReferenceWorld world{};
        // 表面速度 0.25 m/s = 16384 个 1/2^16 量子。
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                                         Raw3(RawMeters(10), RawMeters(10), 0),
                                         1U,
                                         0U,
                                         static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic),
                                         Raw3(16384, 0, 0)));
        Physics::VelocityVector surface{};
        ASSERT_TRUE(HostGeometry::GetPrimitiveSurfaceVelocity(world, 1U, surface));
        EXPECT_NEAR(surface.X, 0.25, SpeedTolerance);

        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const CharacterRunReport report{RunCharacter(
            character, world, config, 60U, Physics::ImpulseVector{}, HostGeometry::MakeStandardGravity(), 1.0e9)};
        std::printf("HOSTSCENARIO moving_platform.final_vx_measured=%.6f platform_vx=0.250000\n",
                    report.FinalVelocity.X);
        EXPECT_NEAR(report.FinalVelocity.X, 0.25, SpeedTolerance);
        EXPECT_NEAR(report.FinalVelocity.Y, 0.0, SpeedTolerance);
    }

    TEST(HostAnalytic, AcceleratingPlatformCarriesTheCharacter)
    {
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};
        const Physics::ImpulseVector no_impulse{};
        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const double acceleration{1.0};  // 1 m/s²
        double surface_velocity{0.0};
        double final_velocity{0.0};
        for (std::uint32_t frame = 0U; frame < 30U; ++frame)
        {
            surface_velocity = acceleration * static_cast<double>(frame + 1U) / 60.0;
            HostGeometry::ReferenceWorld world{};
            ASSERT_TRUE(HostGeometry::AddBox(world,
                                             Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                                             Raw3(RawMeters(10), RawMeters(10), 0),
                                             1U,
                                             0U,
                                             static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic),
                                             Raw3(static_cast<std::int64_t>(surface_velocity * 65536.0), 0, 0)));
            (void)HostGeometry::StepReferenceCharacter(character, world, config, no_impulse, medium, 1.0e9);
            final_velocity = Physics::GetVelocity(character.State).X;
        }
        // 摩擦把角色带向表面速度；30 帧（0.5 s）足够追上 0.5 m/s。
        EXPECT_NEAR(final_velocity, surface_velocity, 0.06);
    }

    // ===== 天花板 / 悬垂 =====

    TEST(HostAnalytic, CeilingOverhangSweepPointsDown)
    {
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(-RawMeters(1), -RawMeters(1), RawMeters(2)),
                                         Raw3(RawMeters(1), RawMeters(1), RawMeters(2) + RawFraction(1, 2)),
                                         1U,
                                         0U,
                                         0U));
        const Contacts::SweepHit hit{
            HostGeometry::SweepSphere(world, Raw3(0, 0, RawMeters(1)), Raw3(0, 0, RawMeters(3)), ProbeRadiusRaw)};
        ASSERT_EQ(hit.HasHit, 1U);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[0], 0.0, NormalTolerance);
        EXPECT_NEAR(normal[1], 0.0, NormalTolerance);
        EXPECT_NEAR(normal[2], -1.0, NormalTolerance);
        // 球心进入「天花板向下膨胀 r」的平板处 z = 2 − 0.3 = 1.7。
        EXPECT_NEAR(TauOf(hit), (1.7 - 1.0) / 2.0, TauTolerance);

        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        const Contacts::SlideResult result{
            RunSlide(world, config, Raw3(0, 0, RawMeters(1)), Raw3(0, 0, RawMeters(2)), ProbeRadiusRaw)};
        EXPECT_NEAR(Contacts::DequantizeContactPosition(result.Position.Z), 1.67, 0.02);
    }

    // ===== 窄缝 =====

    TEST(HostAnalytic, NarrowGapBlocksOversizedProbe)
    {
        HostGeometry::ReferenceWorld world{};
        // 0.5 m 的缝，探针直径 0.6 m ⇒ 钻不过去。
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(1), -RawMeters(5), -RawMeters(1)),
                                         Raw3(RawMeters(4), -RawFraction(1, 4), RawMeters(3)),
                                         1U,
                                         0U,
                                         0U));
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(1), RawFraction(1, 4), -RawMeters(1)),
                                         Raw3(RawMeters(4), RawMeters(5), RawMeters(3)),
                                         2U,
                                         0U,
                                         0U));

        const Contacts::SlideConfig config{
            Contacts::MakeSlideConfigFromSupportPolicy(Contacts::MakeDefaultSupportPolicy())};
        const Contacts::SlideResult result{
            RunSlide(world, config, Raw3(0, 0, RawMeters(1)), Raw3(RawMeters(3), 0, 0), ProbeRadiusRaw)};
        const double x{Contacts::DequantizeContactPosition(result.Position.X)};
        EXPECT_LT(x, 1.0);
        EXPECT_GT(x, 0.7);
    }

    // ===== 碎块场 =====

    TEST(HostAnalytic, PebbleFieldDoesNotFallThrough)
    {
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        for (std::uint32_t index = 0U; index < 8U; ++index)
        {
            const std::int64_t x{RawQuarter(static_cast<std::int64_t>(index) - 4)};
            ASSERT_TRUE(HostGeometry::AddSphere(
                world, Raw3(x, 0, RawFraction(1, 10)), RawFraction(1, 10), 100U + index, 0U, FlagSupportCapable));
        }

        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const CharacterRunReport report{RunCharacter(character, world, config, 120U)};
        // 球心不得低于地面（穿透最多一个探针半径 + 皮肤量级），且至少有一帧支撑。
        EXPECT_GT(report.MinPositionZ, -0.05);
        EXPECT_GT(report.GroundedFrames, 0U);
    }
}  // namespace Cbl::Tests
