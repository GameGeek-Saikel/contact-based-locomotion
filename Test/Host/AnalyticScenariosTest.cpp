// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnalyticScenariosTest.cpp
 * @brief 解析场景测试：每个场景都有闭式期望值。
 *
 * 期望值来自闭式几何（距离 / τ / 法线），断言容差取一个量化量子：法线 2^−15、τ 2^−20、穿透与位置 2^−24。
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
                               Contacts::ShapeKind::Sphere,
                               Raw3(0, 0, RawQuarter(1)),
                               Raw3(0, 0, RawQuarter(1)),
                               ProbeRadiusRaw,
                               0,
                               Contacts::QueryKind::Overlap,
                               3U);

        Contacts::CollisionSnapshot snapshot{};
        const HostGeometry::ProbeQueryReport report{HostGeometry::FillSnapshotFromProbeBatch(world, batch, snapshot)};

        EXPECT_EQ(report.Requests, 1U);
        EXPECT_EQ(report.ContactsWritten, 1U);
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::SnapshotError::None);
        EXPECT_EQ(snapshot.ContactCount, 1U);
        const Contacts::ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Hot[0].Key.ProbeIndex, 3U);
        EXPECT_EQ(contacts.Hot[0].Key.PrimitiveId, 1U);
        EXPECT_EQ(contacts.Hot[0].Tau, 1U << Contacts::TauFractionBits);
        EXPECT_GT(contacts.Cold[0].Flags & FlagSupportCapable, 0U);
        EXPECT_TRUE(Contacts::HasFlag(snapshot.Flags, Contacts::SnapshotFlag::HasStableIds));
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

    // ===== 定向盒（OBB） =====

    TEST(HostAnalytic, OrientedBoxOnFlatGroundIsAnalytic)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::RefOrientedBox box{};
        box.Center = Raw3(0, 0, RawFraction(1, 8));                           // z = 0.125 m
        box.HalfExtents = Raw3(RawQuarter(1), RawQuarter(1), RawQuarter(1));  // 半长 0.25 m
        box.OrientationW = 32767;                                             // 单位四元数

        HostGeometry::RefContactBuffer contacts{};
        HostGeometry::OverlapOrientedBox(world, box, contacts);

        ASSERT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Contacts[0].PrimitiveId, 1U);
        // 盒底 = 0.125 − 0.25 = −0.125 ⇒ 穿透 0.125，法线 +Z，接触点落在地面 z = 0。
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalZ), 1.0, NormalTolerance);
        EXPECT_EQ(contacts.Contacts[0].NormalX, 0);
        EXPECT_EQ(contacts.Contacts[0].NormalY, 0);
        EXPECT_NEAR(Contacts::DequantizePenetration(static_cast<std::int32_t>(contacts.Contacts[0].Penetration)),
                    0.125,
                    LengthTolerance);
        EXPECT_NEAR(Contacts::DequantizeContactPosition(contacts.Contacts[0].Point.Z), 0.0, LengthTolerance);
    }

    TEST(HostAnalytic, OrientedBoxOrientationChangesTheVerticalExtent)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        HostGeometry::RefOrientedBox flat{};
        flat.Center = Raw3(0, 0, RawQuarter(1));                                    // z = 0.25 m
        flat.HalfExtents = Raw3(RawQuarter(2), RawQuarter(2), RawFraction(1, 16));  // 0.5 × 0.5 × 0.0625
        flat.OrientationW = 32767;  // 薄板平放：z 向半长 0.0625 ⇒ 底面 0.1875，悬空

        HostGeometry::RefContactBuffer flatContacts{};
        HostGeometry::OverlapOrientedBox(world, flat, flatContacts);
        EXPECT_EQ(flatContacts.Count, 0U);

        // 绕内核 X 轴转 90°：局部 Z（薄）转到 −Y，局部 Y（0.5）转到 +Z ⇒ 底面 −0.25，穿透 0.25。
        HostGeometry::RefOrientedBox turned{flat};
        turned.OrientationX = 23170;  // sin45° Q0.15
        turned.OrientationW = 23170;  // cos45° Q0.15
        HostGeometry::RefContactBuffer turnedContacts{};
        HostGeometry::OverlapOrientedBox(world, turned, turnedContacts);

        ASSERT_EQ(turnedContacts.Count, 1U);
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(turnedContacts.Contacts[0].NormalZ), 1.0, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizePenetration(static_cast<std::int32_t>(turnedContacts.Contacts[0].Penetration)),
                    0.25,
                    LengthTolerance);
    }

    TEST(HostAnalytic, OrientedBoxProbeBatchWritesContact)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        Contacts::ProbeRequestBatch batch{};
        batch.Count = 1U;
        batch.ActorId[0] = 0U;
        batch.ProbeIndex[0] = 2U;
        batch.Role[0] = Contacts::ProbeRole::ContactProbe;
        batch.ShapeKinds[0] = Contacts::ShapeKind::Box;
        batch.BoxHalfExtentsX[0] = static_cast<std::int32_t>(RawQuarter(1));
        batch.BoxHalfExtentsY[0] = static_cast<std::int32_t>(RawQuarter(1));
        batch.BoxHalfExtentsZ[0] = static_cast<std::int32_t>(RawQuarter(1));
        batch.OrientationW[0] = 32767;
        batch.PositionZ[0] = RawFraction(1, 8);
        batch.PreviousPositionZ[0] = batch.PositionZ[0];
        batch.QueryKinds[0] = Contacts::QueryKind::Overlap;

        Contacts::CollisionSnapshot snapshot{};
        const HostGeometry::ProbeQueryReport report{HostGeometry::FillSnapshotFromProbeBatch(world, batch, snapshot)};

        EXPECT_EQ(report.Requests, 1U);
        EXPECT_EQ(report.ContactsWritten, 1U);
        const Contacts::ActorContacts contacts{Contacts::GetActorContacts(snapshot, 0U)};
        ASSERT_EQ(contacts.Count, 1U);
        EXPECT_EQ(contacts.Hot[0].Key.ProbeIndex, 2U);
        EXPECT_NEAR(Contacts::DequantizePenetration(contacts.Hot[0].Penetration), 0.125, LengthTolerance);
    }

    // 精确盒扫掠 vs 外接球扫掠：脚盒的竖直半厚只有 0.055 m，而外接球半径 ≈0.136 m，用球代盒会在
    // 竖直方向早停约 0.081 m——角色被托到地面上方 8 cm。这条用例把「精确」这个词钉成数字。
    TEST(HostAnalytic, ExactBoxSweepStopsLaterThanTheCircumscribedSphere)
    {
        const HostGeometry::ReferenceWorld world{MakeFlatGround(10)};
        // 脚盒（内核系）：X 宽 0.056、Y 长 0.111、Z（竖直）半厚 0.055，单位 m。
        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(111, 1000), RawFraction(55, 1000)};

        HostGeometry::RefOrientedBox box{};
        box.Center = Raw3(0, 0, RawFraction(1, 2));  // z = 0.5 m
        box.HalfExtents = half;
        box.OrientationW = 32767;  // 单位四元数：轴对齐盒

        const Contacts::SweepHit exact{HostGeometry::SweepOrientedBox(world, box, Raw3(0, 0, 0))};
        const std::int64_t sphereRadiusRaw{HostGeometry::BoxCircumscribedSphereRadiusRaw(half)};
        const Contacts::SweepHit conservative{
            HostGeometry::SweepSphere(world, box.Center, Raw3(0, 0, 0), sphereRadiusRaw)};

        ASSERT_EQ(exact.HasHit, 1U);
        ASSERT_EQ(conservative.HasHit, 1U);

        // 从 τ 反推命中时的盒心高度：整段下落 0.5 m，z(t) = 0.5 − 0.5·t。
        const double exactStop{0.5 - (0.5 * TauOf(exact))};
        const double conservativeStop{0.5 - (0.5 * TauOf(conservative))};
        const double sphereRadius{Contacts::DequantizeContactPosition(sphereRadiusRaw)};
        const double verticalHalf{Contacts::DequantizeContactPosition(half.Z)};

        // 精确解：盒底正好落在地面平面上（盒心 = 竖直半厚）。
        EXPECT_NEAR(exactStop, verticalHalf, 1.0e-4);
        // 保守解更早停：盒心停在"外接球半径"处，绝不低于它。
        EXPECT_NEAR(conservativeStop, sphereRadius, 1.0e-4);
        EXPECT_LT(exactStop, conservativeStop);
        // 差值 = 外接球半径 − 竖直半厚 ≈ 0.081 m；0.136 是 sqrt(0.056² + 0.111² + 0.055²)。
        EXPECT_NEAR(conservativeStop - exactStop, sphereRadius - verticalHalf, 2.0e-3);
        EXPECT_NEAR(sphereRadius - verticalHalf, 0.081, 2.0e-3);
        const std::array<double, 3U> normal{NormalOf(exact)};
        EXPECT_NEAR(normal[2], 1.0, NormalTolerance);
        std::printf("HOSTSCENARIO exact_box_sweep.exact_stop=%.6f sphere_stop=%.6f delta=%.6f "
                    "sphere_radius=%.6f vertical_half=%.6f\n",
                    exactStop,
                    conservativeStop,
                    conservativeStop - exactStop,
                    sphereRadius,
                    verticalHalf);
    }
    // **vNext Stage 4（D-7）**：盒对**三角面**的扫掠必须精确。
    //
    // 修复前 `SweepOrientedBoxDetailed` 对三角面回落**外接球**：脚趾盒（半长 0.056 / 0.0555 / 0.024 m）
    // 的外接球半径 0.0824 m，会在 45° 坡面上方约 **36.5 mm** 处就接住盒，把角色托在坡面之上；而接触层的
    // 重叠查询是精确的，于是永远拿不到接触点（实测 `pointCount == 0` ⇒ 溜坡）。
    //
    // 这条用例把「精确」钉成闭式数字：45° 平面 z = x 上，轴对齐盒的最低点判据是 min(z − x) = 0，
    // 即盒心 z = x0 + hx + hz。
    TEST(HostAnalytic, ExactBoxSweepAgainstATriangleStopsAtTheAnalyticDepth)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        const std::int64_t run{RawMeters(4)};
        const std::int64_t rise{RawMeters(4)};  // 45°
        const std::int64_t y1{RawMeters(4)};
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, Raw3(0, 0, 0), Raw3(run, 0, rise), Raw3(run, y1, rise)));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, Raw3(0, 0, 0), Raw3(run, y1, rise), Raw3(0, y1, 0)));

        // 脚趾盒：竖直半厚最小 ⇒ 外接球最"胖"，保守回退的误差也最大。
        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(555, 10000), RawFraction(24, 1000)};
        constexpr double hx{0.056};
        constexpr double hz{0.024};
        constexpr double x0{2.0};

        HostGeometry::RefOrientedBox box{};
        box.Center = Raw3(RawFraction(2, 1), RawFraction(2, 1), RawFraction(3, 1));  // (2, 2, 3) m
        box.HalfExtents = half;
        box.OrientationW = 32767;  // 轴对齐
        const HostGeometry::KernelRaw3 to{RawFraction(2, 1), RawFraction(2, 1), RawFraction(1, 1)};

        const Contacts::SweepHit exact{HostGeometry::SweepOrientedBox(world, box, to)};
        ASSERT_EQ(exact.HasHit, 1U);

        // 位移 3 → 1 m（向下 2 m）。精确停点 z = x0 + hx + hz = 2.080 m ⇒ τ = (3 − 2.080) / 2。
        const double exactStop{3.0 - (2.0 * TauOf(exact))};
        EXPECT_NEAR(exactStop, x0 + hx + hz, 2.0e-3);

        // 法线：45° 平面 z = x 的外法线 ∝ (−1, 0, 1)。
        const std::array<double, 3U> normal{NormalOf(exact)};
        EXPECT_NEAR(normal[0], -0.70710678, NormalTolerance);
        EXPECT_NEAR(normal[1], 0.0, NormalTolerance);
        EXPECT_NEAR(normal[2], 0.70710678, NormalTolerance);

        // **反例锁**：外接球解会停在高处约 36.5 mm。修复前本用例拿到的正是这个值 ⇒ 该断言使本用例
        // 对「三角面回落外接球」必然失败。
        const std::int64_t sphereRadiusRaw{HostGeometry::BoxCircumscribedSphereRadiusRaw(half)};
        const Contacts::SweepHit conservative{HostGeometry::SweepSphere(world, box.Center, to, sphereRadiusRaw)};
        ASSERT_EQ(conservative.HasHit, 1U);
        const double sphereStop{3.0 - (2.0 * TauOf(conservative))};
        const double sphereRadius{Contacts::DequantizeContactPosition(sphereRadiusRaw)};
        EXPECT_NEAR(sphereStop, x0 + (sphereRadius * 1.41421356), 3.0e-3);
        EXPECT_GT(sphereStop - exactStop, 0.03) << "精确解必须显著低于外接球解（约 36.5 mm）";
        std::printf("HOSTSCENARIO exact_triangle_sweep.exact_stop=%.6f sphere_stop=%.6f delta=%.6f\n",
                    exactStop,
                    sphereStop,
                    sphereStop - exactStop);
    }

    // **诊断用例**：同样的 45° 三角面坡，但盒子**绕内核 Y 轴旋转 20°**——demo 的脚盒是跟骨骼的，
    // 必定带旋转。轴对齐能过，不代表旋转能过。
    TEST(HostAnalytic, RotatedBoxSweepAgainstATriangleStillHits)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        const std::int64_t run{RawMeters(4)};
        const std::int64_t rise{RawMeters(4)};
        const std::int64_t y1{RawMeters(4)};
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, Raw3(0, 0, 0), Raw3(run, 0, rise), Raw3(run, y1, rise)));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, Raw3(0, 0, 0), Raw3(run, y1, rise), Raw3(0, y1, 0)));

        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(555, 10000), RawFraction(24, 1000)};
        HostGeometry::RefOrientedBox box{};
        box.Center = Raw3(RawFraction(2, 1), RawFraction(2, 1), RawFraction(3, 1));
        box.HalfExtents = half;
        // 绕内核 Y 轴 20°：q = (0, sin10°, 0, cos10°)。
        box.OrientationX = 0;
        box.OrientationY = Contacts::QuantizeNormalAxis(0.17364817766693033);
        box.OrientationZ = 0;
        box.OrientationW = Contacts::QuantizeNormalAxis(0.984807753012208);

        const Contacts::SweepHit hit{
            HostGeometry::SweepOrientedBox(world, box, Raw3(RawFraction(2, 1), RawFraction(2, 1), RawFraction(1, 1)))};
        const std::array<double, 3U> normal{NormalOf(hit)};
        std::printf("DIAG rotated_box_sweep.has_hit=%u tau=%.6f n=(%.4f, %.4f, %.4f)\n",
                    static_cast<unsigned int>(hit.HasHit),
                    TauOf(hit),
                    normal[0],
                    normal[1],
                    normal[2]);
        EXPECT_EQ(hit.HasHit, 1U) << "旋转盒对三角面的扫掠必须命中";
        // 45° 坡面 z = x 的外法线 ∝ (−1, 0, 1) ⇒ 归一后 (−0.70710678, 0, 0.70710678)。
        // 修复前这里拿到的 nz 是 0.4226（坡面法线的**局部分量**），本断言把它钉死。
        EXPECT_NEAR(normal[0], -0.70710678, 2.0e-4) << "法线必须转回世界系";
        EXPECT_NEAR(normal[1], 0.0, 2.0e-4);
        EXPECT_NEAR(normal[2], 0.70710678, 2.0e-4) << "法线必须转回世界系";
    }

    // **忠实复现**：用 Demo TestScene 的真实坡面顶点（内核系，由 Demo(x,y,z)→内核(x,z,y) 置换：
    // (6,0,∓2.4)→(6,∓2.4,0)、(14,1.4,∓2.4)→(14,∓2.4,1.4)），脚盒**贴在坡面上方约 5 mm**，
    // 行程 0.775 m（StepDown 实测值）。用来判定"盒探针在真实坡上不命中"是否可复现。
    TEST(HostAnalytic, DemoRampBoxSweepWithSmallGapReproduces)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        // **单位陷阱（本用例第一次写错的地方）**：`KernelRaw3` 收的是**原始量子**（1/2^24 m），
        // 不是米。直接写 `{6, -2400, 0}` 会得到 3.6e-7 m 的退化薄片，扫掠必然不命中。
        const auto M = [](double InMeters) -> std::int64_t
        { return RawFraction(static_cast<std::int64_t>(InMeters * 1000.0), 1000); };
        const HostGeometry::KernelRaw3 a0{M(6), M(-2.4), M(0)};
        const HostGeometry::KernelRaw3 a1{M(6), M(2.4), M(0)};
        const HostGeometry::KernelRaw3 b0{M(14), M(-2.4), M(1.4)};
        const HostGeometry::KernelRaw3 b1{M(14), M(2.4), M(1.4)};
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, a0, b1, b0));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, a0, a1, b1));
        std::printf("DIAG demo_ramp triangles=%u\n", static_cast<unsigned int>(world.TriangleCount));

        // 坡面在 x=10 处的高度 = (10−6)/8 × 1.4 = 0.700 m。盒底放到 0.705（贴面 5 mm）。
        const double surfaceZ{0.700};
        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(555, 10000), RawFraction(24, 1000)};
        for (int rotated = 0; rotated < 2; ++rotated)
        {
            HostGeometry::RefOrientedBox box{};
            box.Center = Raw3(M(10), M(0), M(0.705));
            box.HalfExtents = half;
            box.OrientationX = 0;
            box.OrientationY = (rotated == 0) ? 0 : Contacts::QuantizeNormalAxis(0.17364817766693033);
            box.OrientationZ = 0;
            box.OrientationW = (rotated == 0) ? 32767 : Contacts::QuantizeNormalAxis(0.984807753012208);
            const Contacts::SweepHit hit{
                HostGeometry::SweepOrientedBox(world, box, Raw3(M(10), M(0), M(0.705 - 0.775)))};
            // 盒贴在坡面上方 5 mm，且竖直半厚 24 mm ⇒ 起点已互穿，命中时刻 τ = 0、落点即坡面。
            EXPECT_EQ(hit.HasHit, 1U) << "rotated=" << rotated;
            // **法线必须是世界系**（Stage 4 的第二次修复）：坡面外法线 ∝ (−0.175, 0, 1)/|·| ⇒ nz = 0.98503。
            // 修复前 rotated=0 档（单位阵，局部系 == 世界系）恰好逐位相同，rotated=1 档返回的却是**局部**
            // 法线的 Z 分量（实测 0.8667）⇒ 本断言就是"旋转盒是否忘了转回世界系"的判定。
            EXPECT_NEAR(NormalOf(hit)[2], 0.98503, 2.0e-4) << "rotated=" << rotated;
            EXPECT_NEAR(NormalOf(hit)[0], -0.17237, 2.0e-4) << "rotated=" << rotated;
            EXPECT_NEAR(Contacts::DequantizeContactPosition(hit.HitPoint.Z), surfaceZ, 0.02) << "rotated=" << rotated;
            std::printf("HOSTSCENARIO demo_ramp_sweep rotated=%d has_hit=%u hitZ=%.5f nz=%.4f (surface=%.3f)\n",
                        rotated,
                        static_cast<unsigned int>(hit.HasHit),
                        Contacts::DequantizeContactPosition(hit.HitPoint.Z),
                        NormalOf(hit)[2],
                        surfaceZ);
        }
    }

    // 隔离实验：demo 坡面平移到原点（坐标量级 0–8 而非 6–14），其余完全不变。
    TEST(HostAnalytic, DemoRampSweepIsolated)
    {
        const auto probe = [](double InShiftX) -> Contacts::SweepHit
        {
            HostGeometry::ReferenceWorld world{};
            const std::uint32_t mesh{HostGeometry::AddMesh(
                world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
            if (mesh >= HostGeometry::MaxGeometryMeshes)
            {
                return Contacts::SweepHit{};
            }
            const auto X = [&](double InMeters) -> std::int64_t
            { return RawFraction(static_cast<std::int64_t>((InMeters - InShiftX) * 1000.0), 1000); };
            const auto Y = [](double InMeters) -> std::int64_t
            { return RawFraction(static_cast<std::int64_t>(InMeters * 1000.0), 1000); };
            const auto Z = [](double InMeters) -> std::int64_t
            { return RawFraction(static_cast<std::int64_t>(InMeters * 1000.0), 1000); };
            const HostGeometry::KernelRaw3 a0{X(6), Y(-2.4), Z(0)};
            const HostGeometry::KernelRaw3 a1{X(6), Y(2.4), Z(0)};
            const HostGeometry::KernelRaw3 b0{X(14), Y(-2.4), Z(1.4)};
            const HostGeometry::KernelRaw3 b1{X(14), Y(2.4), Z(1.4)};
            if (!HostGeometry::AddMeshTriangle(world, mesh, a0, b1, b0))
            {
                return Contacts::SweepHit{};
            }
            if (!HostGeometry::AddMeshTriangle(world, mesh, a0, a1, b1))
            {
                return Contacts::SweepHit{};
            }
            HostGeometry::RefOrientedBox box{};
            box.Center = HostGeometry::KernelRaw3{X(10), Y(0), Z(0.705)};
            box.HalfExtents =
                HostGeometry::KernelRaw3{RawFraction(56, 1000), RawFraction(555, 10000), RawFraction(24, 1000)};
            box.OrientationW = 32767;
            return HostGeometry::SweepOrientedBox(world, box, HostGeometry::KernelRaw3{X(10), Y(0), Z(-0.07)});
        };
        // 平移不变性与坐标量级无关性：两种原点下都必须命中坡面 0.700 m。
        for (const double shift : {0.0, 6.0})
        {
            const Contacts::SweepHit hit{probe(shift)};
            EXPECT_EQ(hit.HasHit, 1U) << "shift=" << shift;
            EXPECT_NEAR(Contacts::DequantizeContactPosition(hit.HitPoint.Z), 0.700, 0.02) << "shift=" << shift;
            std::printf("HOSTSCENARIO demo_ramp_isolate shift=%.1f has_hit=%u hitZ=%.5f\n",
                        shift,
                        static_cast<unsigned int>(hit.HasHit),
                        Contacts::DequantizeContactPosition(hit.HitPoint.Z));
        }
    }

    // **自由下扫（起点有间隙）**：上面几条用例的盒**起点就与坡面互穿**（τ = 0 的分支），而 §9.7 的
    // 逐子体下扫在实机上几乎总是"盒底离面若干毫米再自由下落"——走的是 τ > 0 的分支。本用例把这一分支
    // 钉死，并覆盖间隙量级从 0 到 0.2 m。
    //
    // @note 本用例的盒**轴对齐**，因此"局部系 = 世界系"，对下面那条法线 bug **天然免疫**——它只锁
    // τ > 0 的区间裁剪分支；法线的世界系问题由 @ref RotatedFootBoxOnTheRealDemoWorldReportsTheWorldNormal
    // 用**旋转盒**锁。这也正是那个 bug 能活下来的原因：全绿的三条三角面用例清一色用了轴对齐盒。
    TEST(HostAnalytic, FreeDownwardBoxSweepWithAGapHitsTheDemoRamp)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        const auto M = [](double InMeters) -> std::int64_t
        { return RawFraction(static_cast<std::int64_t>(InMeters * 1000.0), 1000); };
        const HostGeometry::KernelRaw3 a0{M(6), M(-2.4), M(0)};
        const HostGeometry::KernelRaw3 a1{M(6), M(2.4), M(0)};
        const HostGeometry::KernelRaw3 b0{M(14), M(-2.4), M(1.4)};
        const HostGeometry::KernelRaw3 b1{M(14), M(2.4), M(1.4)};
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, a0, b1, b0));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(world, mesh, a0, a1, b1));

        // 实测的脚趾盒读数（@c --trace-contacts 一帧）：盒心内核 x = 10.13125、盒底 = 0.73908 m、
        // 竖直半厚 = 0.024 m ⇒ 盒心 z = 0.76308 m；盒正下方最低的坡面在 x = 10.07525 处 = 0.71317 m。
        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(555, 10000), RawFraction(24, 1000)};
        constexpr double boxCenterX{10.13125};
        const double surfaceUnderBox{(boxCenterX - 0.056 - 6.0) * 0.175};
        const double claimedBottom{0.73908};
        const double gap{claimedBottom - surfaceUnderBox};
        EXPECT_NEAR(gap, 0.026, 2.0e-3) << "实测间隙应约 26 mm（盒底 0.73908 − 坡面 0.71317）";

        for (const double extra : {0.0, 0.016, 0.1, 0.2})
        {
            HostGeometry::RefOrientedBox box{};
            box.Center = HostGeometry::KernelRaw3{M(boxCenterX), M(0.0), M(claimedBottom + extra + 0.024)};
            box.HalfExtents = half;
            box.OrientationX = 0;
            box.OrientationY = 0;
            box.OrientationZ = 0;
            box.OrientationW = 32767;  // 轴对齐
            const HostGeometry::KernelRaw3 to{M(boxCenterX), M(0.0), M(claimedBottom + extra + 0.024 - 0.775)};
            const Contacts::SweepHit hit{HostGeometry::SweepOrientedBox(world, box, to)};
            std::printf("DIAG free_gap extra=%.3f has_hit=%u tau=%.6f hitZ=%.5f nz=%.4f\n",
                        extra,
                        static_cast<unsigned int>(hit.HasHit),
                        TauOf(hit),
                        Contacts::DequantizeContactPosition(hit.HitPoint.Z),
                        NormalOf(hit)[2]);
            EXPECT_EQ(hit.HasHit, 1U) << "起点间隙 " << gap + extra << " m 的自由下扫必须命中坡面";
            // 命中点必须落在坡面平面上：z = (x − 6)·0.175。与法线无关，是最强的独立几何判据。
            EXPECT_NEAR(Contacts::DequantizeContactPosition(hit.HitPoint.Z),
                        (Contacts::DequantizeContactPosition(hit.HitPoint.X) - 6.0) * 0.175,
                        3.0e-3)
                << "extra=" << extra;
            EXPECT_NEAR(NormalOf(hit)[2], 0.98503, 2.0e-4) << "extra=" << extra;
        }
    }

    // **实机复现（vNext Stage 4 回归锁 / D-7 的第二次修复）**：轴对齐盒对三角面是**逐位正确**的，但
    // demo 的脚盒是**跟骨骼**的——实测四元数 (21509, 8617, 8617, 21509)/32768 ≈ 绕内核 X 轴 90°。
    // 修复前 @ref SweepOrientedBoxTriangle 整段在**盒局部系**里算完，就把局部轴当世界法线返回
    // （漏掉了 @ref OrientedBoxTriangleOverlap 第 501 行的 @c ToBoxWorld）；坡面法线
    // n = (−0.172372, 0, 0.985029) 的**局部分量**于是被当成世界法线，实测 nz = −0.0171（已互穿档）
    // / −0.1190（自由档）。后果：§9.7 支撑表的 `hit.NormalZ > 0` 门把命中的坡面判成"不可站立"，
    // 双脚**永不接地**（@c --trace-contacts 实测 @c 命中=否、@c 余量 = @c 盒底），
    // Step() 的去穿透也按错法线推（台阶 / 坡上来回横跳）。
    //
    // 输入取自 @c --trace-contacts 的**原始量子**（半长 / 四元数逐位照抄），世界带上 demo 的**全部
    // 4 个三角面**（坡 2 + 楔 2），与实机逐位同构。
    TEST(HostAnalytic, RotatedFootBoxOnTheRealDemoWorldReportsTheWorldNormal)
    {
        HostGeometry::ReferenceWorld world{};
        const std::uint32_t mesh{
            HostGeometry::AddMesh(world, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
        ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
        const auto M = [](double InMeters) -> std::int64_t
        { return RawFraction(static_cast<std::int64_t>(InMeters * 1000.0), 1000); };
        // 坡（9.93°，x∈[6,14]、|y|≤2.4）与楔（26.57°，x∈[18,22]、|y|≤3）都是 2 个三角面。
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(
            world, mesh, Raw3(M(6), M(-2.4), M(0)), Raw3(M(14), M(2.4), M(1.4)), Raw3(M(14), M(-2.4), M(1.4))));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(
            world, mesh, Raw3(M(6), M(-2.4), M(0)), Raw3(M(6), M(2.4), M(0)), Raw3(M(14), M(2.4), M(1.4))));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(
            world, mesh, Raw3(M(18), M(-3), M(0)), Raw3(M(22), M(3), M(2)), Raw3(M(22), M(-3), M(2))));
        ASSERT_TRUE(HostGeometry::AddMeshTriangle(
            world, mesh, Raw3(M(18), M(-3), M(0)), Raw3(M(18), M(3), M(0)), Raw3(M(22), M(3), M(2))));
        ASSERT_EQ(world.TriangleCount, 4U) << "实机世界就是这 4 个三角面";

        // 坡面外法线 ∝ (−0.175, 0, 1)（坡升高 / 水平 = 1.4/8），归一并指向角色（法线 Z > 0）。
        const double rampNx{-0.175 / std::sqrt(1.0 + (0.175 * 0.175))};
        const double rampNz{1.0 / std::sqrt(1.0 + (0.175 * 0.175))};

        // 实机脚趾盒（@c --trace-contacts）：半长 = 0.056 / 0.024 / 0.045 m，四元数 = (21509, 8617, 8617, 21509)。
        const HostGeometry::KernelRaw3 half{RawFraction(56, 1000), RawFraction(24, 1000), RawFraction(45, 1000)};
        constexpr std::int16_t qx{21509};
        constexpr std::int16_t qy{8617};
        constexpr std::int16_t qz{8617};
        constexpr std::int16_t qw{21509};
        // 实机盒心（自由档，@c --trace-contacts 一帧）：(9.63164, −0.13246, 0.75111) m。
        const double originX{9.63164};
        const double originY{-0.13246};
        const double originZ{0.75111};
        // 盒心到坡面的**有符号法线距离**（P0 = (6, 0, 0) 在坡面上 ⇒ 只用法线投影即可）。
        // 盒沿法线方向的半厚 ≈ 0.0360 m（半长 + 上面的四元数），所以自由档的间隙 ≈ 0.078 m。
        const double planeValue{(rampNx * (originX - 6.0)) + (rampNz * originZ)};
        constexpr double depthAlongNormal{0.036};
        const double gapAlongNormal{planeValue - depthAlongNormal};
        EXPECT_NEAR(gapAlongNormal, 0.0778, 2.0e-3) << "自由档：最深点离坡面 ≈ 77.8 mm（与手算一致）";
        // 已互穿档：沿法线把盒心再压到坡面下 5 mm。竖直下移 = 法线下移 / nz。
        const double centerZEmbedded{originZ - ((gapAlongNormal + 0.005) / rampNz)};

        struct Scenario
        {
            const char* Name;
            double CenterZ;
            bool ExpectPenetration;
        };
        for (const Scenario& scenario : {Scenario{"free", originZ, false}, Scenario{"embedded", centerZEmbedded, true}})
        {
            HostGeometry::RefOrientedBox box{};
            box.Center = HostGeometry::KernelRaw3{M(originX), M(originY), M(scenario.CenterZ)};
            box.HalfExtents = half;
            box.OrientationX = qx;
            box.OrientationY = qy;
            box.OrientationZ = qz;
            box.OrientationW = qw;
            const HostGeometry::KernelRaw3 to{M(originX), M(originY), M(scenario.CenterZ - 0.8)};
            const Contacts::SweepHit hit{HostGeometry::SweepOrientedBox(world, box, to)};
            const std::array<double, 3U> normal{NormalOf(hit)};
            const double dotRamp{(normal[0] * rampNx) + (normal[2] * rampNz)};
            std::printf("DIAG rotated_foot_box case=%s has_hit=%u tau=%.6f n=(%.4f, %.4f, %.4f) pen=%.5f "
                        "dot_ramp=%.4f\n",
                        scenario.Name,
                        static_cast<unsigned int>(hit.HasHit),
                        TauOf(hit),
                        normal[0],
                        normal[1],
                        normal[2],
                        Contacts::DequantizePenetration(hit.Penetration),
                        dotRamp);
            EXPECT_EQ(hit.HasHit, 1U) << scenario.Name;
            // 法线必须**指向坡面外侧（朝上）**：修复前它把坡面法线的局部分量当世界法线，nz 为负。
            EXPECT_NEAR(normal[2], rampNz, 2.0e-4) << scenario.Name;
            EXPECT_NEAR(normal[0], rampNx, 2.0e-4) << scenario.Name;
            EXPECT_GT(dotRamp, 0.999) << scenario.Name;
            // 命中点必须落在坡面平面上。
            EXPECT_NEAR(Contacts::DequantizeContactPosition(hit.HitPoint.Z),
                        (Contacts::DequantizeContactPosition(hit.HitPoint.X) - 6.0) * 0.175,
                        3.0e-3)
                << scenario.Name;
            if (scenario.ExpectPenetration)
            {
                EXPECT_GT(hit.Penetration, 0) << scenario.Name;
                EXPECT_EQ(hit.Tau, 0U) << scenario.Name;
            }
            else
            {
                EXPECT_GT(hit.Tau, 0U) << scenario.Name;
                EXPECT_EQ(hit.Penetration, 0) << scenario.Name;
            }
        }
    }

    // 盒正对墙面横向扫掠：命中时刻有闭式值——盒心进到墙面外一个半长处。
    TEST(HostAnalytic, ExactBoxSweepAgainstAWallMatchesAnalytic)
    {
        HostGeometry::ReferenceWorld world{};
        ASSERT_TRUE(HostGeometry::AddBox(world,
                                         Raw3(RawMeters(2), -RawMeters(5), -RawMeters(1)),
                                         Raw3(RawMeters(3), RawMeters(5), RawMeters(3)),
                                         7U,
                                         0U,
                                         FlagSupportCapable));

        HostGeometry::RefOrientedBox box{};
        box.Center = Raw3(0, 0, RawMeters(1));
        box.HalfExtents = Raw3(RawQuarter(2), RawQuarter(2), RawQuarter(2));  // 0.5³
        box.OrientationW = 32767;

        const Contacts::SweepHit hit{HostGeometry::SweepOrientedBox(world, box, Raw3(RawMeters(4), 0, RawMeters(1)))};
        ASSERT_EQ(hit.HasHit, 1U);
        // 解析：盒心 x 到达 2 − 0.5 = 1.5 m 时接触，位移 4 m ⇒ τ = 1.5 / 4 = 0.375。
        EXPECT_NEAR(TauOf(hit), 0.375, TauTolerance);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[0], -1.0, NormalTolerance);
        EXPECT_NEAR(normal[1], 0.0, NormalTolerance);
        EXPECT_NEAR(normal[2], 0.0, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizePenetration(hit.Penetration), 0.0, LengthTolerance);
        // 命中点落在墙面上（x = 2 m）。
        EXPECT_NEAR(Contacts::DequantizeContactPosition(hit.HitPoint.X), 2.0, 1.0e-6);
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
        const double InverseRootTwo{1.0 / std::sqrt(2.0)};
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalX), -InverseRootTwo, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizeNormalAxis(contacts.Contacts[0].NormalZ), InverseRootTwo, NormalTolerance);
        EXPECT_NEAR(Contacts::DequantizePenetration(static_cast<std::int32_t>(contacts.Contacts[0].Penetration)),
                    0.1,
                    LengthTolerance);

        // 恰好 45° 的聚合法线余弦 = 23170，与策略阈值相等，不得判为应滑落。
        const Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        EXPECT_EQ(policy.MaxSlopeCosRaw, 23170);
        Contacts::CollisionSnapshot snapshot{};
        ASSERT_EQ(PushRefContact(snapshot, 0U, contacts.Contacts[0], 0U), Contacts::ContactPushResult::Added);
        Contacts::SupportFrame frame{};
        const Contacts::SupportContext context{
            HostGeometry::MakeSupportContext(world, Physics::VelocityVector{}, true)};
        // 默认策略 HysteresisSteps = 2：首帧接触要「两帧确认」，因此同一段同时作为 current 与 previous。
        const Contacts::ActorContacts segment{Contacts::GetActorContacts(snapshot, 0U)};
        (void)Contacts::AggregateSupport(segment, segment, policy, frame, context);
        EXPECT_EQ(frame.MaxSlopeCosRaw, 23170);
        EXPECT_FALSE(Contacts::HasSupportFlag(frame.Flags, Contacts::SupportFlag::SlopeRejected));

        // 扫掠命中法线同样等于坡面法线（解析面命中，不走细分回退）。
        const Contacts::SweepHit hit{HostGeometry::SweepSphere(
            world, Raw3(RawMeters(2), 0, RawMeters(3)), Raw3(RawMeters(2), 0, RawMeters(2)), RawFraction(1, 10))};
        ASSERT_EQ(hit.HasHit, 1U);
        const std::array<double, 3U> normal{NormalOf(hit)};
        EXPECT_NEAR(normal[0], -InverseRootTwo, NormalTolerance);
        EXPECT_NEAR(normal[2], InverseRootTwo, NormalTolerance);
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
        ASSERT_EQ(PushRefContact(snapshot, 0U, contacts.Contacts[0], 0U), Contacts::ContactPushResult::Added);
        Contacts::SupportFrame frame{};
        const Contacts::SupportContext context{
            HostGeometry::MakeSupportContext(world, Physics::VelocityVector{}, true)};
        const Contacts::ActorContacts segment{Contacts::GetActorContacts(snapshot, 0U)};
        (void)Contacts::AggregateSupport(segment, segment, config.Support, frame, context);
        EXPECT_LT(frame.MaxSlopeCosRaw, config.Support.MaxSlopeCosRaw);
        EXPECT_TRUE(Contacts::HasSupportFlag(frame.Flags, Contacts::SupportFlag::SlopeRejected));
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

        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::SlideFlag::StepUp));
        EXPECT_FALSE(Contacts::HasSlideFlag(result.Flags, Contacts::SlideFlag::StepRejected));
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

        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::SlideFlag::StepRejected));
        EXPECT_FALSE(Contacts::HasSlideFlag(result.Flags, Contacts::SlideFlag::StepUp));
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
        const double FinalX{Contacts::DequantizeContactPosition(result.Position.X)};
        std::printf("HOSTSCENARIO thin_wall.final_x_measured=%.6f wall_x=2.000000\n", FinalX);
        EXPECT_LT(FinalX, 1.96);
        EXPECT_GT(FinalX, 1.80);
        EXPECT_TRUE(Contacts::HasSlideFlag(result.Flags, Contacts::SlideFlag::Clipped));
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
        double MaxX{0.0};
        for (std::uint32_t frame = 0U; frame < 60U; ++frame)
        {
            const Contacts::SlideResult result{RunSlide(world, config, position, step, RawFraction(5, 100))};
            position = result.Position;
            const double x{Contacts::DequantizeContactPosition(position.X)};
            if (x > MaxX)
            {
                MaxX = x;
            }
        }
        EXPECT_LT(MaxX, 2.0);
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
        const Physics::ImpulseVector NoImpulse{};
        HostGeometry::ReferenceCharacter character{MakeCharacterAt(0.0, 0.0, 0.3)};
        const double acceleration{1.0};  // 1 m/s²
        double SurfaceVelocity{0.0};
        double FinalVelocity{0.0};
        for (std::uint32_t frame = 0U; frame < 30U; ++frame)
        {
            SurfaceVelocity = acceleration * static_cast<double>(frame + 1U) / 60.0;
            HostGeometry::ReferenceWorld world{};
            ASSERT_TRUE(HostGeometry::AddBox(world,
                                             Raw3(-RawMeters(10), -RawMeters(10), -RawMeters(1)),
                                             Raw3(RawMeters(10), RawMeters(10), 0),
                                             1U,
                                             0U,
                                             static_cast<std::uint16_t>(FlagSupportCapable | FlagDynamic),
                                             Raw3(static_cast<std::int64_t>(SurfaceVelocity * 65536.0), 0, 0)));
            (void)HostGeometry::StepReferenceCharacter(character, world, config, NoImpulse, medium, 1.0e9);
            FinalVelocity = Physics::GetVelocity(character.State).X;
        }
        // 摩擦把角色带向表面速度；30 帧（0.5 s）足够追上 0.5 m/s。
        EXPECT_NEAR(FinalVelocity, SurfaceVelocity, 0.06);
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
