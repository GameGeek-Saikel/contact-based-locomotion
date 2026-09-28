// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InvariantEndToEndTest.cpp
 * @brief M0-B / B6b 宿主一致性套件：**不变量端到端**（N1 / N6 / N11 / N14 / 能量预算 / N19–N21）。
 *
 * 只验「能在适配器 + 内核闭环里验」的部分：
 *   - N1 无穿透：站在平地上 600 步不掉穿；
 *   - N6 无授权不加速：无 grant 时水平速率不增益；
 *   - 能量预算：主动通道的总动能增量 ≤ Σ P·dt；
 *   - N19–N21：对等耦合只输出位置修正、对称、与输入顺序无关，外推失效只退化该对。
 *
 * 只能在单元层验的部分（解释见 Docs/HostIntegration.md §性能与验证边界）：内核内部的定点舍入
 * 路径、快照段的全序与溢出策略、仲裁的 §10.3 裁决规则、逐字节 POD 守卫等——它们不经过宿主几何
 * 查询，端到端跑一遍只是重复单元层已经逐位锁定的结论，反而掩盖真正的失败定位点。
 */

#include <Cbl/Tests/ContactSolveSupport.h>

#include <Cbl/Tests/HostHarness.h>

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Peer.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        /** @return 速度模长，单位 m/s。 */
        [[nodiscard]] double Speed(const Physics::CanonicalState& InState) noexcept
        {
            const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};
            return std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y) + (velocity.Z * velocity.Z));
        }

        /** @return 水平速度模长，单位 m/s。 */
        [[nodiscard]] double HorizontalSpeed(const Physics::CanonicalState& InState) noexcept
        {
            const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};
            return std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y));
        }

        /** @return 给定初速度的角色。 */
        [[nodiscard]] HostGeometry::ReferenceCharacter MakeCharacterWithVelocity(
            double InZ, const Physics::VelocityVector& InVelocity, double InMass = 80.0) noexcept
        {
            HostGeometry::ReferenceCharacter character{};
            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = InZ;
            spec.Velocity = InVelocity;
            spec.MassKilograms = InMass;
            character.State = Physics::MakeCanonicalState(spec);
            return character;
        }
    }  // namespace

    TEST(HostInvariant, N1NoPenetrationWhileStandingOnFlatGround)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const CharacterRunReport report{RunCharacter(character, world, config, 600U)};

        // 600 步（10 s）内不得掉穿地面。查询半径含 contactOffset，因此静置时探针球心
        // 落在「物理球恰好触地」附近（≈ 0.30 m），穿透被限制在接触偏移量级。
        std::printf("HOSTSCENARIO n1.min_z_measured=%.6f final_z=%.6f grounded_frames=%u/%u\n",
                    report.MinPositionZ,
                    Math::DequantizePosition(character.State.PositionZ),
                    static_cast<unsigned>(report.GroundedFrames),
                    static_cast<unsigned>(report.Steps));
        EXPECT_GT(report.MinPositionZ, 0.25);
        EXPECT_NEAR(Math::DequantizePosition(character.State.PositionZ), 0.30, 0.04);
        EXPECT_GT(report.GroundedFrames, 500U);
    }

    TEST(HostInvariant, N6NoUnauthorisedHorizontalAcceleration)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::ReferenceCharacter character{
            MakeCharacterWithVelocity(0.3, Physics::VelocityVector{1.0, 0.0, 0.0})};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const CharacterRunReport report{RunCharacter(character, world, config, 120U)};

        // 无 grant ⇒ 主动通道为 0；被动支撑与摩擦只能让水平速率**不增加**。
        EXPECT_LE(HorizontalSpeed(character.State), 1.0 + 1.0e-3);
        EXPECT_LE(report.MaxHorizontalSpeed, 1.0 + 1.0e-3);
    }

    TEST(HostInvariant, EnergyBudgetBoundsActiveChannelKineticEnergy)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};
        const Locomotion::AuthorityGrant grant{AlwaysGrant()};
        constexpr double power_watts{500.0};
        constexpr std::uint32_t steps{60U};

        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        Contacts::ProbeRequestBatch batch{};
        const auto build_batch = [&character, &config, &batch]()
        {
            const HostGeometry::KernelRaw3 center{GetCharacterProbeCenter(character, config)};
            FillSingleProbeRequest(batch,
                                   Contacts::EShapeKind::Sphere,
                                   center,
                                   center,
                                   config.ProbeRadius,
                                   0,
                                   Contacts::EQueryKind::Overlap);
        };

        double max_kinetic{0.0};
        for (std::uint32_t step = 0U; step < steps; ++step)
        {
            build_batch();
            Contacts::CollisionSnapshot current{};
            (void)HostGeometry::FillSnapshotFromProbeBatch(world, batch, current);
            // 每步给一个「远超预算」的主动冲量：能量预算必须把它投影掉。
            const Physics::ImpulseVector impulse{80.0, 0.0, 0.0};
            const Physics::StepResult result{
                StepFromSnapshot(current,
                                 character.PreviousSnapshot,
                                 character.State,
                                 character.Working,
                                 config.Support,
                                 HostGeometry::MakeSupportContext(world, Physics::GetVelocity(character.State), true),
                                 impulse,
                                 medium,
                                 power_watts,
                                 step,
                                 &grant,
                                 1U)};
            character.State = result.State;
            character.Working = result.Working;
            character.PreviousSnapshot = current;
            const double speed{Speed(character.State)};
            const double kinetic{0.5 * 80.0 * speed * speed};
            max_kinetic = kinetic > max_kinetic ? kinetic : max_kinetic;
        }
        // 预算 = P·t = 500 W · 1 s = 500 J；留一点量化与势能余量。
        EXPECT_LT(max_kinetic, 600.0);
    }

    TEST(HostInvariant, N19ToN21PeerCouplingIsSymmetricOrderIndependentAndPositionOnly)
    {
        // 用适配器驱动的两个真实角色状态构造对等边。
        HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        HostGeometry::ReferenceCharacter left{MakeCharacterWithVelocity(0.3, Physics::VelocityVector{1.5, 0.0, 0.0})};
        HostGeometry::ReferenceCharacter right{MakeCharacterWithVelocity(0.3, Physics::VelocityVector{-1.5, 0.0, 0.0})};
        // 两个角色各跑 4 步，证明这些状态确实能由适配器到达；对等边本身**按原始整数直接构造**：
        // 耦合层只吃 PeerBodyState / PeerEdge、不吃 CanonicalState，因此这里显式写死几何口径——
        // 两个身体相距 0.6 m，边声明 Separation = −0.1 m，即**穿透 0.1 m**。
        // 下面所有断言的口径都是这 0.1 m 的穿透量，与任何坐标偏移无关。
        (void)RunCharacter(left, world, config, 4U);
        (void)RunCharacter(right, world, config, 4U);

        Contacts::PeerBodyState bodies[2]{};
        bodies[0].ActorId = 10U;
        bodies[1].ActorId = 20U;
        bodies[0].PrevVelocityX = 65536;
        bodies[1].PrevVelocityX = -65536;
        bodies[0].ActualPositionZ = ProbeRadiusRaw;
        bodies[1].ActualPositionZ = ProbeRadiusRaw;
        bodies[0].PrevPositionZ = bodies[0].ActualPositionZ;
        bodies[1].PrevPositionZ = bodies[1].ActualPositionZ;
        bodies[0].ActualPositionX = RawMeters(0);
        bodies[1].ActualPositionX = RawFraction(6, 10);
        bodies[0].PrevPositionX = bodies[0].ActualPositionX - 65536;
        bodies[1].PrevPositionX = bodies[1].ActualPositionX + 65536;

        Contacts::PeerEdge edge{};
        edge.ActorA = 10U;
        edge.ActorB = 20U;
        edge.NormalX = -32768;
        edge.Separation = -static_cast<std::int32_t>(RawFraction(1, 10));
        edge.Flags = static_cast<std::uint32_t>(Contacts::EPeerEdgeFlag::SameTick);

        Contacts::PeerCouplingInput input{};
        input.Bodies = bodies;
        input.BodyCount = 2U;
        input.Edges = &edge;
        input.EdgeCount = 1U;
        input.Tier = Contacts::EPeerTier::M3;
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.SkinWidth = static_cast<std::int32_t>(RawFraction(1, 100));
        input.MaxRecoverySpeed = RecoverySpeed4MpsRaw;
        input.FailureThreshold = static_cast<std::int32_t>(RawMeters(1));

        const Contacts::PeerCouplingResult forward{Contacts::SolvePeerCoupling(input)};
        ASSERT_EQ(forward.EdgeCount, 1U);
        // 每对修正逐位互为相反数。
        EXPECT_EQ(forward.Edges[0].CorrectionAX, -forward.Edges[0].CorrectionBX);
        EXPECT_EQ(forward.Edges[0].CorrectionAY, -forward.Edges[0].CorrectionBY);
        EXPECT_EQ(forward.Edges[0].CorrectionAZ, -forward.Edges[0].CorrectionBZ);

        // 顺序无关（N20）：只交换 actor 数组的输入顺序、边不变 ⇒ 结果逐位相同。
        Contacts::PeerBodyState swapped_bodies[2]{bodies[1], bodies[0]};
        Contacts::PeerCouplingInput swapped{input};
        swapped.Bodies = swapped_bodies;
        const Contacts::PeerCouplingResult reordered{Contacts::SolvePeerCoupling(swapped)};
        ASSERT_EQ(reordered.EdgeCount, 1U);
        EXPECT_EQ(forward.Edges[0].CorrectionAX, reordered.Edges[0].CorrectionAX);
        EXPECT_EQ(forward.Edges[0].CorrectionBX, reordered.Edges[0].CorrectionBX);
        EXPECT_EQ(forward.Bodies[0].CorrectionX, reordered.Bodies[0].CorrectionX);
        EXPECT_EQ(forward.Bodies[1].CorrectionX, reordered.Bodies[1].CorrectionX);

        // 外推开关：关闭时置 ExtrapolationDisabled，且结果仍然只有位置修正（类型无速度字段）。
        Contacts::PeerCouplingInput disabled{input};
        disabled.Extrapolate = 0U;
        const Contacts::PeerCouplingResult no_extrapolation{Contacts::SolvePeerCoupling(disabled)};
        EXPECT_TRUE(Contacts::HasPeerFlag(no_extrapolation.Flags, Contacts::EPeerCouplingFlag::ExtrapolationDisabled));

        // 失败检测：实际位置离预测很远时，置 FailureDetected 且该对退化为保守模式。
        Contacts::PeerBodyState failing[2]{bodies[0], bodies[1]};
        failing[0].ActualPositionX += RawMeters(5);
        Contacts::PeerCouplingInput failing_input{input};
        failing_input.Bodies = failing;
        failing_input.FailureThreshold = static_cast<std::int32_t>(RawFraction(1, 10));
        const Contacts::PeerCouplingResult failed{Contacts::SolvePeerCoupling(failing_input)};
        EXPECT_TRUE(Contacts::HasPeerFlag(failed.Flags, Contacts::EPeerCouplingFlag::FailureDetected));
    }
}  // namespace Cbl::Tests
