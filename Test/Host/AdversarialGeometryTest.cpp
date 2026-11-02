// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AdversarialGeometryTest.cpp
 * @brief 恶意几何的端到端版本：不产生净加速、不抖动、法线不越锥。
 *
 * 复用 GeometryGenerators.h 的生成器，但把它们从单元层接触列表推进到「快照 → 求解 → 积分」的闭环。
 */

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/GeometryGenerators.h>
#include <Cbl/Tests/TestSimulation.h>

#include <Cbl/Tests/HostHarness.h>

#include <Cbl/Core/Replay/StateHash.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        struct AdversarialReport
        {
            Physics::CanonicalState State{};

            /** 单步位移峰值，单位 m。 */
            double MaxStepDelta{0.0};

            /** 水平速率峰值，单位 m/s。 */
            double MaxHorizontalSpeed{0.0};

            /** 结束水平速率，单位 m/s。 */
            double FinalHorizontalSpeed{0.0};

            /** 聚合帧法线 Z 与参与接触法线 Z 的锥内性是否始终成立。 */
            bool NormalWithinCone{true};

            /** 见到的最大聚合法线 Z（Q0.15）。 */
            std::int16_t MaxFrameNormalZ{0};
        };

        void WriteList(const ContactList& InList, Contacts::CollisionSnapshot& InOutSnapshot) noexcept
        {
            InOutSnapshot = Contacts::CollisionSnapshot{};
            WriteSnapshotSegment(InOutSnapshot, 0U, InList);
        }

        /** @return 在一串脊状坡面接触上跑 @p InSteps 步的汇总（标准重力：让法向力预算非零）。 */
        [[nodiscard]] AdversarialReport RunRidgedSlope(double InAmplitude,
                                                       std::uint32_t InSteps,
                                                       std::uint64_t InPhaseStep) noexcept
        {
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(80.0, RawFraction(1, 10))};
            // 关闭两帧迟滞：聚合只含本帧接触，锥内性才能直接用本帧接触法线核对。
            config.Support.HysteresisSteps = 1U;
            const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};
            Physics::CanonicalStateSpec spec{};
            spec.PositionX = 0.0;
            spec.PositionY = 0.0;
            spec.PositionZ = 0.0;
            spec.MassKilograms = 80.0;
            Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
            Physics::WorkingState working{};
            Contacts::CollisionSnapshot previous{};

            AdversarialReport report{};
            double PreviousX{0.0};
            double PreviousY{0.0};
            for (std::uint32_t step = 0U; step < InSteps; ++step)
            {
                Contacts::CollisionSnapshot current{};
                WriteList(MakeRidgedSlope(static_cast<double>(step) * 0.25, 10U, InAmplitude, 4194304), current);
                const Contacts::SupportContext context{HostGeometry::MakeSupportContext(
                    HostGeometry::ReferenceWorld{}, Physics::GetVelocity(state), true)};
                const Physics::StepResult result{StepFromSnapshot(current,
                                                                  previous,
                                                                  state,
                                                                  working,
                                                                  config.Support,
                                                                  context,
                                                                  Physics::ImpulseVector{},
                                                                  medium,
                                                                  1.0e9,
                                                                  InPhaseStep + step)};
                // 支撑帧是纯函数，StepFromSnapshot 内部与这里用同一份输入，聚合一次即得到逐位相同的帧。
                const Contacts::SupportFrame frame{
                    MakeSupportFrame(current, previous, HarnessActor, config.Support, context)};
                state = result.State;
                working = result.Working;
                previous = current;

                // 聚合法线是单位化后接触法线的严格凸组合，其 Z 分量必落在单位法线 Z 的
                // [min, max] 内（容差取一个 Q0.15 量子量级）。
                double MinZ{1.0};
                double MaxZ{-1.0};
                const Contacts::ActorContacts contacts{Contacts::GetActorContacts(current, 0U)};
                for (std::uint32_t index = 0U; index < contacts.Count; ++index)
                {
                    const double nx{Contacts::DequantizeNormalAxis(contacts.Hot[index].NormalX)};
                    const double ny{Contacts::DequantizeNormalAxis(contacts.Hot[index].NormalY)};
                    const double nz{Contacts::DequantizeNormalAxis(contacts.Hot[index].NormalZ)};
                    const double length{std::sqrt((nx * nx) + (ny * ny) + (nz * nz))};
                    if (!(length > 0.0))
                    {
                        continue;
                    }
                    const double UnitZ{nz / length};
                    MinZ = UnitZ < MinZ ? UnitZ : MinZ;
                    MaxZ = UnitZ > MaxZ ? UnitZ : MaxZ;
                }
                if (contacts.Count > 0U)
                {
                    const double FrameZ{Contacts::DequantizeNormalAxis(frame.NormalZ)};
                    constexpr double ConeTolerance{3.0e-4};
                    if ((FrameZ < (MinZ - ConeTolerance)) || (FrameZ > (MaxZ + ConeTolerance)))
                    {
                        report.NormalWithinCone = false;
                    }
                }
                report.MaxFrameNormalZ =
                    frame.NormalZ > report.MaxFrameNormalZ ? frame.NormalZ : report.MaxFrameNormalZ;

                const Physics::VelocityVector velocity{Physics::GetVelocity(state)};
                const double x{Math::DequantizePosition(state.PositionX)};
                const double y{Math::DequantizePosition(state.PositionY)};
                const double delta{
                    std::sqrt(((x - PreviousX) * (x - PreviousX)) + ((y - PreviousY) * (y - PreviousY)))};
                report.MaxStepDelta = delta > report.MaxStepDelta ? delta : report.MaxStepDelta;
                const double horizontal{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
                report.MaxHorizontalSpeed =
                    horizontal > report.MaxHorizontalSpeed ? horizontal : report.MaxHorizontalSpeed;
                report.FinalHorizontalSpeed = horizontal;
                PreviousX = x;
                PreviousY = y;
            }
            report.State = state;
            return report;
        }
    }  // namespace

    TEST(HostAdversarial, RidgedSlopeDoesNotAccelerateOrJitter)
    {
        const AdversarialReport report{RunRidgedSlope(0.14, 300U, 0U)};
        // 法线始终在接触锥内（凸组合）。
        EXPECT_TRUE(report.NormalWithinCone);
        EXPECT_GT(report.MaxFrameNormalZ, 0);
        // 高频法线噪声不得被放大成净加速；位移必须逐帧有界（不抖动）。
        EXPECT_LT(report.MaxHorizontalSpeed, 2.0);
        std::printf("HOSTSCENARIO ridged.max_h_speed=%.6f final_h_speed=%.6f max_step_delta=%.6f\n",
                    report.MaxHorizontalSpeed,
                    report.FinalHorizontalSpeed,
                    report.MaxStepDelta);
        EXPECT_LT(report.FinalHorizontalSpeed, 2.0);
        EXPECT_LT(report.MaxStepDelta, 0.2);
    }

    TEST(HostAdversarial, MicroNormalNoiseDoesNotProduceNetAcceleration)
    {
        // 幅度是弧度：ε = 1e-4 rad ≈ 3 个 Q0.15 法线量子（量子 = 1/32768 ≈ 3.05e-5 rad）。
        // 再小就会被量化吞掉——扰动根本没进到输入里，测试会退化成「自己和自己比」。
        constexpr double NominalAmplitude{0.0100001};
        constexpr double epsilon{1.0e-4};

        // ① 先证明扰动确实改变了输入，否则后面的「有界」断言是空的。
        const ContactList NominalList{MakeRidgedSlope(0.0, 10U, NominalAmplitude, 4194304)};
        const ContactList PlusList{MakeRidgedSlope(0.0, 10U, NominalAmplitude + epsilon, 4194304)};
        ASSERT_EQ(NominalList.Count, PlusList.Count);
        std::uint32_t ChangedNormals{0U};
        for (std::uint32_t index = 0U; index < NominalList.Count; ++index)
        {
            if ((NominalList.Hot[index].NormalX != PlusList.Hot[index].NormalX) ||
                (NominalList.Hot[index].NormalZ != PlusList.Hot[index].NormalZ))
            {
                ++ChangedNormals;
            }
        }
        ASSERT_GT(ChangedNormals, 0U);

        const AdversarialReport baseline{RunRidgedSlope(NominalAmplitude, 300U, 1000U)};
        const AdversarialReport plus{RunRidgedSlope(NominalAmplitude + epsilon, 300U, 1000U)};
        const AdversarialReport minus{RunRidgedSlope(NominalAmplitude - epsilon, 300U, 1000U)};

        // ② 同输入 ⇒ 同结果（确定性），与扰动无关。
        const AdversarialReport repeat{RunRidgedSlope(NominalAmplitude, 300U, 1000U)};
        EXPECT_EQ(Replay::HashState(baseline.State, 0U), Replay::HashState(repeat.State, 0U));

        const auto HorizontalGap = [](const AdversarialReport& InLeft, const AdversarialReport& InRight)
        {
            const double dx{Math::DequantizePosition(InLeft.State.PositionX) -
                            Math::DequantizePosition(InRight.State.PositionX)};
            const double dy{Math::DequantizePosition(InLeft.State.PositionY) -
                            Math::DequantizePosition(InRight.State.PositionY)};
            return std::sqrt((dx * dx) + (dy * dy));
        };
        const double PlusGap{HorizontalGap(plus, baseline)};
        const double MinusGap{HorizontalGap(minus, baseline)};
        std::printf("HOSTSCENARIO micro_noise.plus_gap=%.6f minus_gap=%.6f changed_normals=%u\n",
                    PlusGap,
                    MinusGap,
                    ChangedNormals);

        // ③ ±ε 不得被放大成净加速：三条轨迹的结束位移差落在扰动本身的量级上（容差 5 cm，
        // 300 步内法线量子级的扰动即便逐步累积也只有这个量级，而任何「加速」都远超它）。
        EXPECT_LT(PlusGap, 0.05);
        EXPECT_LT(MinusGap, 0.05);
        EXPECT_LT(baseline.MaxHorizontalSpeed, 1.0);
        EXPECT_LT(plus.MaxHorizontalSpeed, 1.0);
        EXPECT_LT(minus.MaxHorizontalSpeed, 1.0);
        EXPECT_LT(plus.FinalHorizontalSpeed, 1.0);
        EXPECT_LT(minus.FinalHorizontalSpeed, 1.0);
    }

    TEST(HostAdversarial, PebbleFieldEpsilonNoiseIsLipschitzStable)
    {
        HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, RawFraction(1, 10))};
        config.Support.HysteresisSteps = 1U;
        const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};

        const auto run = [&config, &medium](double InEpsilon, std::uint64_t InNoiseSeed)
        {
            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = 0.0;
            spec.MassKilograms = 80.0;
            Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
            Physics::WorkingState working{};
            Contacts::CollisionSnapshot previous{};
            double MaxSpeed{0.0};
            for (std::uint32_t step = 0U; step < 200U; ++step)
            {
                Contacts::CollisionSnapshot current{};
                WriteList(MakePebbleField(0x1234U, 10U, InEpsilon, InNoiseSeed + step), current);
                const Physics::StepResult result{StepFromSnapshot(
                    current,
                    previous,
                    state,
                    working,
                    config.Support,
                    HostGeometry::MakeSupportContext(HostGeometry::ReferenceWorld{}, Physics::GetVelocity(state), true),
                    Physics::ImpulseVector{},
                    medium,
                    1.0e9,
                    step)};
                state = result.State;
                working = result.Working;
                previous = current;
                const Physics::VelocityVector velocity{Physics::GetVelocity(state)};
                const double speed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
                MaxSpeed = speed > MaxSpeed ? speed : MaxSpeed;
            }
            return std::pair<Physics::CanonicalState, double>{state, MaxSpeed};
        };

        const auto plus{run(0.02, 7U)};
        const auto minus{run(-0.02, 7U)};
        // ±ε 噪声下不得产生净加速。
        EXPECT_LT(plus.second, 2.0);
        EXPECT_LT(minus.second, 2.0);
        // 两条轨迹的偏差有界（Lipschitz 稳定），而不是发散。
        const double dx{Math::DequantizePosition(plus.first.PositionX) -
                        Math::DequantizePosition(minus.first.PositionX)};
        const double dy{Math::DequantizePosition(plus.first.PositionY) -
                        Math::DequantizePosition(minus.first.PositionY)};
        std::printf("HOSTSCENARIO pebble.epsilon_pair_displacement=%.6f max_speed_plus=%.6f minus=%.6f\n",
                    std::sqrt((dx * dx) + (dy * dy)),
                    plus.second,
                    minus.second);
        EXPECT_LT(std::sqrt((dx * dx) + (dy * dy)), 0.5);
    }

    TEST(HostAdversarial, SinkingMovingSupportDoesNotSwallowTheCharacter)
    {
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        const Physics::MediumResponse medium{HostGeometry::MakeStandardGravity()};
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 0.3;
        spec.MassKilograms = 80.0;
        Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
        Physics::WorkingState working{};
        Contacts::CollisionSnapshot previous{};
        double MaxZ{0.0};
        for (std::uint32_t step = 0U; step < 120U; ++step)
        {
            Contacts::CollisionSnapshot current{};
            WriteList(MakeMovingSupport(16384, 0, 0, 26214, step, 6U), current);
            const Physics::StepResult result{StepFromSnapshot(
                current,
                previous,
                state,
                working,
                config.Support,
                HostGeometry::MakeSupportContext(HostGeometry::ReferenceWorld{}, Physics::GetVelocity(state), true),
                Physics::ImpulseVector{},
                medium,
                1.0e9,
                step)};
            state = result.State;
            working = result.Working;
            previous = current;
            const double z{Math::DequantizePosition(state.PositionZ)};
            MaxZ = z > MaxZ ? z : MaxZ;
        }
        // 支撑面在平移 + 下沉，但角色不得被吞掉（速度有界、位置有界）。
        const Physics::VelocityVector velocity{Physics::GetVelocity(state)};
        EXPECT_LT(std::fabs(velocity.X), 1.0);
        EXPECT_LT(std::fabs(velocity.Z), 2.0);
        EXPECT_LT(std::fabs(MaxZ), 1.0);
        // 表面速度确实被带进了接触（被带走而非吸附）。
        const ContactList probe{MakeMovingSupport(16384, 0, 0, 26214, 0U, 1U)};
        EXPECT_EQ(probe.Cold[0].SurfaceVelocityX, 16384);
    }
    TEST(HostAdversarial, CapsuleSweepFallbackHonoursTheProbeShape)
    {
        // 薄墙（x ∈ [1.0, 1.02]、z ∈ [0.75, 1.25]）只覆盖竖直胶囊的轴线上端：
        // 末端位置 x = 1.3 不重叠 ⇒ 只有「起点 → 终点」的扫掠补写能看见它，而按球（只扫轴线
        // 中点 z = 0.5）扫会完全漏掉——这正是「胶囊扫掠退化成球」缺陷的判别场景。
        constexpr std::uint32_t WallId{7U};
        constexpr std::uint16_t WallMaterial{3U};
        constexpr std::uint16_t WallFlags{static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic)};
        constexpr std::int32_t WallVelocityX{65536};
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(1), -RawMeters(2), RawQuarter(3)),
                                         Raw3(RawFraction(51, 50), RawMeters(2), RawQuarter(5)),
                                         WallId,
                                         WallMaterial,
                                         WallFlags,
                                         HostGeometry::MakeKernelSurfaceVelocity(WallVelocityX, 0, 0)));

        const std::int64_t radius{RawFraction(1, 10)};
        const std::int64_t HalfHeight{RawQuarter(2)};
        const HostGeometry::KernelRaw3 from{Raw3(RawFraction(1, 2), 0, RawQuarter(2))};
        const HostGeometry::KernelRaw3 to{Raw3(RawFraction(13, 10), 0, RawQuarter(2))};

        HostGeometry::Contacts::ProbeRequestBatch batch{};
        FillSingleProbeRequest(batch,
                               HostGeometry::Contacts::ShapeKind::Capsule,
                               from,
                               to,
                               radius,
                               HalfHeight,
                               HostGeometry::Contacts::QueryKind::Sweep);
        Contacts::CollisionSnapshot snapshot{};
        const HostGeometry::ProbeQueryReport report{HostGeometry::FillSnapshotFromProbeBatch(world, batch, snapshot)};
        ASSERT_EQ(report.ContactsWritten, 1U) << "胶囊扫掠补写必须命中只覆盖轴线上端的薄墙";

        const Contacts::ContactHot* SweptHot{FindActorContactHotByPrimitive(snapshot, WallId)};
        const Contacts::ContactCold* SweptCold{FindActorContactColdByPrimitive(snapshot, WallId)};
        ASSERT_NE(SweptHot, nullptr);
        ASSERT_NE(SweptCold, nullptr);
        EXPECT_EQ(SweptHot->Key.PrimitiveId, WallId);
        // 法线离开墙面、指向角色（−X）。
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(SweptHot->NormalX), -1.0, 1.0e-3);
        EXPECT_EQ(SweptHot->NormalZ, 0);

        // 同一基本操作的重叠路径：胶囊轴线压在墙面 x = 1.0 上。
        HostGeometry::Contacts::ProbeRequestBatch OverlapBatch{};
        FillSingleProbeRequest(OverlapBatch,
                               HostGeometry::Contacts::ShapeKind::Capsule,
                               Raw3(RawMeters(1), 0, RawQuarter(2)),
                               Raw3(RawMeters(1), 0, RawQuarter(2)),
                               radius,
                               HalfHeight,
                               HostGeometry::Contacts::QueryKind::Overlap);
        Contacts::CollisionSnapshot OverlapSnapshot{};
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, OverlapBatch, OverlapSnapshot);
        const Contacts::ContactCold* OverlapCold{FindActorContactColdByPrimitive(OverlapSnapshot, WallId)};
        ASSERT_NE(OverlapCold, nullptr);

        // 两条路径对同一基本操作必须给出同一份冷区数据（材质 / 标志位 / 表面速度）。
        EXPECT_EQ(SweptCold->Material, OverlapCold->Material);
        EXPECT_EQ(SweptCold->Flags, OverlapCold->Flags);
        EXPECT_EQ(SweptCold->SurfaceVelocityX, OverlapCold->SurfaceVelocityX);
        EXPECT_EQ(SweptCold->SurfaceVelocityY, OverlapCold->SurfaceVelocityY);
        EXPECT_EQ(SweptCold->SurfaceVelocityZ, OverlapCold->SurfaceVelocityZ);
        EXPECT_EQ(SweptCold->Flags & FlagSupportCapable, FlagSupportCapable);
        EXPECT_EQ(SweptCold->Flags & FlagDynamic, FlagDynamic);
        EXPECT_EQ(SweptCold->Material, WallMaterial);
        EXPECT_EQ(SweptCold->SurfaceVelocityX, WallVelocityX);
        EXPECT_EQ(OverlapCold->SurfaceVelocityX, WallVelocityX);
    }

    TEST(HostAdversarial, SweptFallbackCarriesMovingSurfaceData)
    {
        // 5 mm 薄平台：角色高速下落时末端位置已经在平台下方（不重叠），只有扫掠能看见它。
        // 平台带 +x 表面速度（1 m/s = 65536 个 1/2^16 量子），补写的接触必须带上标志位与
        // 表面速度，否则「被平台带走」的语义会在这一帧静默丢失。
        constexpr std::uint32_t PlatformId{11U};
        constexpr std::uint16_t PlatformMaterial{5U};
        constexpr std::uint16_t PlatformFlags{static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic)};
        constexpr std::int32_t PlatformVelocityX{65536};
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(1), -RawMeters(2), 0),
                                         Raw3(RawMeters(3), RawMeters(2), RawFraction(1, 200)),
                                         PlatformId,
                                         PlatformMaterial,
                                         PlatformFlags,
                                         HostGeometry::MakeKernelSurfaceVelocity(PlatformVelocityX, 0, 0)));

        const std::int64_t radius{RawFraction(1, 10)};
        HostGeometry::Contacts::ProbeRequestBatch batch{};
        FillSingleProbeRequest(batch,
                               HostGeometry::Contacts::ShapeKind::Sphere,
                               Raw3(RawMeters(2), 0, RawQuarter(2)),
                               Raw3(RawMeters(2), 0, -RawFraction(1, 5)),
                               radius,
                               0,
                               HostGeometry::Contacts::QueryKind::Sweep);
        Contacts::CollisionSnapshot snapshot{};
        const HostGeometry::ProbeQueryReport report{HostGeometry::FillSnapshotFromProbeBatch(world, batch, snapshot)};
        ASSERT_EQ(report.ContactsWritten, 1U) << "末端已穿过薄平台，扫掠补写必须命中";

        const Contacts::ContactHot* SweptHot{FindActorContactHotByPrimitive(snapshot, PlatformId)};
        const Contacts::ContactCold* SweptCold{FindActorContactColdByPrimitive(snapshot, PlatformId)};
        ASSERT_NE(SweptHot, nullptr);
        ASSERT_NE(SweptCold, nullptr);
        // 平台顶面法线朝上（+Z ⇒ Q0.15 的 32767）。
        EXPECT_GT(SweptHot->NormalZ, 32000);

        // 重叠路径：球心落在平台上方 1 cm（半径 10 cm ⇒ 重叠）。
        HostGeometry::Contacts::ProbeRequestBatch OverlapBatch{};
        FillSingleProbeRequest(OverlapBatch,
                               HostGeometry::Contacts::ShapeKind::Sphere,
                               Raw3(RawMeters(2), 0, RawFraction(1, 100)),
                               Raw3(RawMeters(2), 0, RawFraction(1, 100)),
                               radius,
                               0,
                               HostGeometry::Contacts::QueryKind::Overlap);
        Contacts::CollisionSnapshot OverlapSnapshot{};
        (void)HostGeometry::FillSnapshotFromProbeBatch(world, OverlapBatch, OverlapSnapshot);
        const Contacts::ContactCold* OverlapCold{FindActorContactColdByPrimitive(OverlapSnapshot, PlatformId)};
        ASSERT_NE(OverlapCold, nullptr);

        EXPECT_EQ(SweptCold->Material, OverlapCold->Material);
        EXPECT_EQ(SweptCold->Flags, OverlapCold->Flags);
        EXPECT_EQ(SweptCold->SurfaceVelocityX, OverlapCold->SurfaceVelocityX);
        EXPECT_EQ(SweptCold->SurfaceVelocityY, OverlapCold->SurfaceVelocityY);
        EXPECT_EQ(SweptCold->SurfaceVelocityZ, OverlapCold->SurfaceVelocityZ);
        EXPECT_EQ(SweptCold->Flags & FlagSupportCapable, FlagSupportCapable);
        EXPECT_EQ(SweptCold->Flags & FlagDynamic, FlagDynamic);
        EXPECT_EQ(SweptCold->SurfaceVelocityX, PlatformVelocityX);
    }

    TEST(HostAdversarial, DegenerateProbeRadiusDoesNotDisableTheProbe)
    {
        // 半径非正是无意义输入：内核把半径 ≤ 0 的探针当作「不产生接触」直接跳过，角色会静默
        // 穿地。配置层把半径夹到文档化的下限，这里断言退化输入不再让探针失效。
        const HostGeometry::ReferenceCharacterConfig NegativeRadius{
            HostGeometry::MakeReferenceCharacterConfig(80.0, -1000000)};
        EXPECT_EQ(NegativeRadius.ProbeRadius, HostGeometry::MinProbeRadiusRaw);
        EXPECT_LT(NegativeRadius.Support.SkinWidth, NegativeRadius.ProbeRadius);

        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const CharacterRunReport report{RunCharacter(character, world, NegativeRadius, 180U)};
        // 探针仍在工作：角色停在约 1 mm 的高度，而不是自由落体约 44 m 掉出世界。
        EXPECT_GT(report.GroundedFrames, 0U);
        EXPECT_GT(report.MinPositionZ, -0.5);

        // 皮肤大于物理半径的手工配置也不能把扫掠半径压成 0（@ref SweepSphere 会把 ≤ 0 当成未命中）。
        HostGeometry::ReferenceCharacterConfig SkinHeavy{HostGeometry::MakeReferenceCharacterConfig(80.0, 100000)};
        SkinHeavy.Support.SkinWidth = 200000;
        HostGeometry::ReferenceCharacter SkinCharacter{MakeCharacterAt(0.0, 0.0, 0.3)};
        const CharacterRunReport SkinReport{RunCharacter(SkinCharacter, world, SkinHeavy, 180U)};
        EXPECT_GT(SkinReport.MinPositionZ, -0.5);
    }

    // A == B 的零面积三角形没有法线，也没有可用的最近点。重叠查询必须直接拒绝：否则
    // ClosestPointOnTriangle 的边分支算出 d1/(d1-d3) = 0/0 = NaN，而 "NaN > r²" 恒为假，
    // 于是任意远处的球都会得到一条「穿透 = 半径、法线 = 0」的幻影接触。
    TEST(HostAdversarial, DegenerateTriangleYieldsNoPhantomContact)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 7U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, Raw3(0, 0, 0), Raw3(0, 0, 0), Raw3(RawMeters(1), 0, 0)));

        HostGeometry::RefContactBuffer contacts{};
        HostGeometry::OverlapSphere(world, Raw3(RawMeters(1000), 0, RawMeters(1000)), RawMeters(1), contacts);
        EXPECT_EQ(contacts.Count, 0U);
    }
}  // namespace Cbl::Tests
