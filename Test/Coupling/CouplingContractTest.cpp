// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CouplingContractTest.cpp
 * @brief 协同层契约的验收测试：POD 布局、校验、1 tick 闩锁、对账、模式下迟滞与高度请求。
 */

#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/Scheduler.h>
#include <Cbl/Math/Quantization.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstring>
#include <new>
#include <type_traits>

namespace Cbl::Tests
{
    namespace Coupling = Cbl::Kernel::Coupling;
    namespace Math = Cbl::Kernel::Math;

    namespace
    {
        [[nodiscard]] Coupling::MotionQuery MakeQuery(std::uint64_t InTick, double InX, double InY, double InZ) noexcept
        {
            Coupling::MotionQuery query{};
            query.Tick = InTick;
            query.PositionX = Math::QuantizePosition(InX);
            query.PositionY = Math::QuantizePosition(InY);
            query.PositionZ = Math::QuantizePosition(InZ);
            return query;
        }

        [[nodiscard]] Coupling::MotionReport MakeReport(std::uint64_t InTick, double InLocalX, double InLocalY) noexcept
        {
            Coupling::MotionReport report{};
            report.Tick = InTick;
            report.RootDeltaX = Math::QuantizePosition(InLocalX);
            report.RootDeltaY = Math::QuantizePosition(InLocalY);
            return report;
        }

        [[nodiscard]] std::int16_t AxisRaw(double InUnitComponent) noexcept
        {
            return static_cast<std::int16_t>(
                cnl::to_rep<Math::DirectionAxisScalar>{}(Math::QuantizeDirectionAxis(InUnitComponent)));
        }

        void SetFacing(Coupling::MotionQuery& InOutQuery, double InX, double InY) noexcept
        {
            const double length{std::sqrt((InX * InX) + (InY * InY))};
            InOutQuery.FacingX = AxisRaw(InX / length);
            InOutQuery.FacingY = AxisRaw(InY / length);
        }

        void AddSupport(Coupling::MotionQuery& InOutQuery, double InHeight, bool InConfirmed) noexcept
        {
            ASSERT_LT(InOutQuery.SupportCount, Coupling::MaxSupportPlanes);
            Coupling::SupportPlane& plane{InOutQuery.Supports[InOutQuery.SupportCount]};
            plane = Coupling::SupportPlane{};
            plane.PointZ = Math::QuantizePosition(InHeight);
            plane.Flags = InConfirmed ? static_cast<std::uint32_t>(Coupling::SupportPlaneFlag::Confirmed) : 0U;
            ++InOutQuery.SupportCount;
        }

        /**
         * @brief 报告默认初始化后仍保留垃圾背景的填充字节偏移。
         *
         * 用默认初始化（不带 @c {}）而不是值初始化：值初始化可能把填充清零，掩盖隐式空洞。返回
         * @c sizeof(T) 表示没有隐式填充。契约对象跨边界逐位传递，任何隐式空洞都会让相同内容比较不等。
         */
        template<class T> [[nodiscard]] std::size_t FirstImplicitPaddingByte() noexcept
        {
            alignas(T) unsigned char left[sizeof(T)];
            alignas(T) unsigned char right[sizeof(T)];
            std::memset(left, 0xCD, sizeof(T));
            std::memset(right, 0xAB, sizeof(T));
            ::new (static_cast<void*>(left)) T;
            ::new (static_cast<void*>(right)) T;
            for (std::size_t index{0U}; index < sizeof(T); ++index)
            {
                if (left[index] != right[index])
                {
                    return index;
                }
            }
            return sizeof(T);
        }

        /** @brief 断言 @p T 没有隐式填充。 */
        template<class T> void ExpectNoImplicitPadding(const char* InTypeName)
        {
            EXPECT_EQ(FirstImplicitPaddingByte<T>(), sizeof(T)) << InTypeName << "：隐式填充会让逐位比较与哈希不稳定";
        }
    }  // namespace

    // ===== 契约布局 =====

    TEST(CouplingContract, ContractTypesAreTriviallyCopyable)
    {
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::MotionQuery>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::MotionReport>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::MotionLedger>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::HeightRequest>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::MotionReportLatch>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::CouplingConfig>);
        EXPECT_TRUE(std::is_trivially_copyable_v<Coupling::ReconcileResult>);
    }

    TEST(CouplingContract, MotionContractsHaveNoImplicitPadding)
    {
        ExpectNoImplicitPadding<Coupling::MotionQuery>("MotionQuery");
        ExpectNoImplicitPadding<Coupling::MotionReport>("MotionReport");
        ExpectNoImplicitPadding<Coupling::ContactPlan>("ContactPlan");
        ExpectNoImplicitPadding<Coupling::MotionLimbPlan>("MotionLimbPlan");
        ExpectNoImplicitPadding<Coupling::MotionFootholdCandidate>("MotionFootholdCandidate");
        ExpectNoImplicitPadding<Coupling::MotionTrajectorySample>("MotionTrajectorySample");
        ExpectNoImplicitPadding<Coupling::MotionLimb>("MotionLimb");
        ExpectNoImplicitPadding<Coupling::MotionSupport>("MotionSupport");
        ExpectNoImplicitPadding<Coupling::MotionContactPoint>("MotionContactPoint");
        ExpectNoImplicitPadding<Coupling::MotionContactFrame>("MotionContactFrame");
        ExpectNoImplicitPadding<Coupling::SupportPlane>("SupportPlane");
        ExpectNoImplicitPadding<Coupling::TrajectorySample>("TrajectorySample");
        ExpectNoImplicitPadding<Coupling::EnvironmentProxy>("EnvironmentProxy");
        ExpectNoImplicitPadding<Coupling::FootChannel>("FootChannel");
        ExpectNoImplicitPadding<Coupling::MotionEnergySummary>("MotionEnergySummary");
        ExpectNoImplicitPadding<Coupling::MotionAngularSummary>("MotionAngularSummary");
        ExpectNoImplicitPadding<Coupling::MotionForceResponse>("MotionForceResponse");
        ExpectNoImplicitPadding<Coupling::MotionContactHole>("MotionContactHole");
        ExpectNoImplicitPadding<Coupling::MotionLedgerState>("MotionLedgerState");
        ExpectNoImplicitPadding<Coupling::PredictedLimb>("PredictedLimb");
        ExpectNoImplicitPadding<Coupling::PredictedReport>("PredictedReport");
        ExpectNoImplicitPadding<Coupling::MotionPoseBuffer>("MotionPoseBuffer");
        ExpectNoImplicitPadding<Coupling::MotionPoseJoint>("MotionPoseJoint");
        ExpectNoImplicitPadding<Coupling::MotionAnchor>("MotionAnchor");
        ExpectNoImplicitPadding<Coupling::MotionDisplayRoot>("MotionDisplayRoot");
    }

    TEST(CouplingContract, CapacityMatchesProbeContract)
    {
        EXPECT_EQ(Coupling::MaxSupportPlanes, Coupling::MaxCouplingChannels);
        EXPECT_GE(Coupling::MaxTrajectorySamples, 2U);
    }

    TEST(CouplingContract, ValidationRejectsBadVersionsAndCounts)
    {
        Coupling::MotionQuery query{};
        EXPECT_EQ(Coupling::ValidateMotionQuery(query), Coupling::ContractError::None);
        query.SchemaVersion = 99U;
        EXPECT_EQ(Coupling::ValidateMotionQuery(query), Coupling::ContractError::UnsupportedVersion);

        Coupling::MotionQuery counts{};
        counts.SupportCount = Coupling::MaxSupportPlanes + 1U;
        EXPECT_EQ(Coupling::ValidateMotionQuery(counts), Coupling::ContractError::SupportCountOutOfRange);

        Coupling::MotionReport report{};
        EXPECT_EQ(Coupling::ValidateMotionReport(report), Coupling::ContractError::None);
        report.ChannelCount = Coupling::MaxCouplingChannels + 1U;
        EXPECT_EQ(Coupling::ValidateMotionReport(report), Coupling::ContractError::ChannelCountOutOfRange);
    }

    TEST(CouplingContract, InvalidInputLeavesStateUntouched)
    {
        Coupling::CouplingScheduler scheduler{};
        Coupling::MotionQuery query{MakeQuery(0U, 0.0, 0.0, 0.0)};
        scheduler.Prime(query);

        Coupling::MotionQuery invalid{MakeQuery(1U, 0.1, 0.0, 0.0)};
        invalid.SchemaVersion = 7U;
        const Coupling::PoseAdjustment before{scheduler.GetPoseAdjustment()};
        const Coupling::ReconcileResult result{
            scheduler.Reconcile(invalid, MakeReport(1U, 0.0, 0.0), Coupling::MakeCouplingConfig())};
        EXPECT_EQ(result.Error, Coupling::ContractError::UnsupportedVersion);
        EXPECT_DOUBLE_EQ(scheduler.GetPoseAdjustment().Translation.X, before.Translation.X);
    }

    // ===== 朝向与旋转 =====

    TEST(CouplingContract, FacingRotationRoundTrips)
    {
        constexpr double facings[][2]{{0.0, 1.0}, {1.0, 0.0}, {-1.0, 0.0}, {0.0, -1.0}, {0.70710678, 0.70710678}};
        for (const auto& facing : facings)
        {
            Coupling::MotionQuery query{};
            SetFacing(query, facing[0], facing[1]);
            std::int64_t worldX{0};
            std::int64_t worldY{0};
            const std::int64_t oneMeter{
                static_cast<std::int64_t>(cnl::to_rep<Math::PositionScalar>{}(Math::QuantizePosition(1.0)))};
            Coupling::RotateLocalToWorld(0, oneMeter, query.FacingX, query.FacingY, worldX, worldY);
            EXPECT_NEAR(Math::DequantizePosition(cnl::from_rep<Math::PositionScalar, std::int64_t>{}(worldX)),
                        facing[0],
                        2.0e-4);
            EXPECT_NEAR(Math::DequantizePosition(cnl::from_rep<Math::PositionScalar, std::int64_t>{}(worldY)),
                        facing[1],
                        2.0e-4);

            std::int64_t localX{0};
            std::int64_t localY{0};
            Coupling::RotateWorldToLocal(worldX, worldY, query.FacingX, query.FacingY, localX, localY);
            EXPECT_NEAR(
                Math::DequantizePosition(cnl::from_rep<Math::PositionScalar, std::int64_t>{}(localX)), 0.0, 2.0e-4);
            EXPECT_NEAR(
                Math::DequantizePosition(cnl::from_rep<Math::PositionScalar, std::int64_t>{}(localY)), 1.0, 2.0e-4);
        }
    }

    TEST(CouplingContract, ZeroFacingFallsBackToForward)
    {
        std::int16_t x{12};
        std::int16_t y{0};
        Coupling::NormalizeFacing(0, 0, x, y);
        EXPECT_EQ(x, 0);
        EXPECT_EQ(y, Coupling::UnitFraction);
    }

    // ===== 1 tick 闩锁 =====

    TEST(CouplingContract, LatchDelaysReportByOneTick)
    {
        Coupling::CouplingScheduler scheduler{};
        EXPECT_EQ(scheduler.Serve().Tick, 0U);

        Coupling::MotionReport first{MakeReport(1U, 0.1, 0.0)};
        const Coupling::MotionReport& servedFirst{scheduler.Latch(first)};
        EXPECT_EQ(servedFirst.Tick, 0U);  // 首 tick 没有上一帧
        // 求解层在 tick 2 读到的就是 tick 1 的产出。
        EXPECT_EQ(scheduler.Serve().Tick, 1U);

        Coupling::MotionReport second{MakeReport(2U, 0.2, 0.0)};
        const Coupling::MotionReport& servedSecond{scheduler.Latch(second)};
        EXPECT_EQ(servedSecond.Tick, 1U);
        EXPECT_NEAR(Math::DequantizePosition(servedSecond.RootDeltaX), 0.1, 1.0e-3);
        EXPECT_EQ(scheduler.Serve().Tick, 2U);
    }

    // ===== 对账 =====

    TEST(CouplingContract, MatchingDeltasProduceNoResidual)
    {
        Coupling::CouplingScheduler scheduler{};
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::MotionQuery base{MakeQuery(0U, 0.0, 0.0, 0.0)};
        scheduler.Prime(base);

        Coupling::MotionQuery next{MakeQuery(1U, 0.0, 0.1, 0.0)};
        const Coupling::ReconcileResult result{scheduler.Reconcile(next, MakeReport(1U, 0.0, 0.1), config)};
        EXPECT_EQ(result.Error, Coupling::ContractError::None);
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualY), 0.0, 1.0e-4);
        EXPECT_NEAR(result.Pose.Translation.Y, 0.0, 1.0e-4);
        EXPECT_FALSE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ResidualClamped));
    }

    TEST(CouplingContract, ResidualIsRotatedByFacing)
    {
        Coupling::CouplingScheduler scheduler{};
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        // 朝向 +X（内核系）；动画在局部"前"走了 0.1 m ⇒ 世界 +X。
        Coupling::MotionQuery base{MakeQuery(0U, 0.0, 0.0, 0.0)};
        SetFacing(base, 1.0, 0.0);
        scheduler.Prime(base);

        Coupling::MotionQuery next{MakeQuery(1U, 0.0, 0.0, 0.0)};
        SetFacing(next, 1.0, 0.0);
        const Coupling::ReconcileResult result{scheduler.Reconcile(next, MakeReport(1U, 0.0, 0.1), config)};
        // 内核没动、动画走了 0.1 m：残差在世界 +X，换回局部后落在"前"轴上。
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualX), 0.1, 1.0e-3);
        EXPECT_NEAR(result.Pose.Translation.X, 0.0, 1.0e-3);
        EXPECT_NEAR(result.Pose.Translation.Y, 0.1, 1.0e-3);
    }

    TEST(CouplingContract, ResidualIsClampedAndRequestsLockRelease)
    {
        Coupling::CouplingScheduler scheduler{};
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::MotionQuery base{MakeQuery(0U, 0.0, 0.0, 0.0)};
        scheduler.Prime(base);
        const Coupling::ReconcileResult result{
            scheduler.Reconcile(MakeQuery(1U, 0.0, 0.0, 0.0), MakeReport(1U, 0.0, 1.0), config)};

        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ResidualClamped));
        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ReleaseFootLocks));
        // 账本保留未裁剪残差，姿势偏移被夹到上限。
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualY), 1.0, 1.0e-3);
        EXPECT_NEAR(result.Pose.Translation.Y, 0.25, 2.0e-4);
    }

    TEST(CouplingContract, BlendedModeLowPassesTowardResidual)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Blended;
        config.ModeHysteresisTicks = 1U;

        // 衰减 0 ⇒ 一 tick 到目标；衰减满 ⇒ 完全不动。
        config.ResidualDecay = 0U;
        Coupling::CouplingScheduler immediate{};
        immediate.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        const Coupling::ReconcileResult fast{
            immediate.Reconcile(MakeQuery(1U, 0.0, 0.0, 0.0), MakeReport(1U, 0.0, 0.1), config)};
        EXPECT_NEAR(fast.Pose.Translation.Y, 0.1, 1.0e-3);

        config.ResidualDecay = Coupling::UnitFraction;
        Coupling::CouplingScheduler frozen{};
        frozen.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        const Coupling::ReconcileResult slow{
            frozen.Reconcile(MakeQuery(1U, 0.0, 0.0, 0.0), MakeReport(1U, 0.0, 0.1), config)};
        EXPECT_NEAR(slow.Pose.Translation.Y, 0.0, 1.0e-6);
    }

    TEST(CouplingContract, CoupledModeEmitsRequestWithoutPoseOffset)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Coupled;
        config.ModeHysteresisTicks = 1U;

        Coupling::CouplingScheduler scheduler{};
        scheduler.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        const Coupling::ReconcileResult result{
            scheduler.Reconcile(MakeQuery(1U, 0.0, 0.0, 0.0), MakeReport(1U, 0.0, 0.2), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::CoupledRequest));
        EXPECT_NEAR(result.Pose.Translation.X, 0.0, 1.0e-6);
        EXPECT_NEAR(result.Pose.Translation.Y, 0.0, 1.0e-6);
        EXPECT_NEAR(result.Pose.Translation.Z, 0.0, 1.0e-6);
        EXPECT_FLOAT_EQ(result.Pose.Yaw, 0.0F);
    }

    TEST(CouplingContract, ModeSwitchWaitsForHysteresis)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 3U;

        Coupling::CouplingScheduler scheduler{};
        scheduler.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        Coupling::MotionQuery query{MakeQuery(1U, 0.0, 0.0, 0.0)};
        Coupling::MotionReport report{MakeReport(1U, 0.0, 0.0)};

        for (std::uint64_t tick{1U}; tick <= 2U; ++tick)
        {
            query.Tick = tick;
            report.Tick = tick;
            const Coupling::ReconcileResult result{scheduler.Reconcile(query, report, config)};
            EXPECT_FALSE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ModeSwitched));
        }
        query.Tick = 3U;
        report.Tick = 3U;
        const Coupling::ReconcileResult result{scheduler.Reconcile(query, report, config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ModeSwitched));
        EXPECT_EQ(scheduler.GetLedger().Mode, Coupling::AuthorityMode::Kernel);
        EXPECT_EQ(scheduler.GetLedger().ModeTicks, 0U);
    }

    TEST(CouplingContract, TeleportResetsLedgerAndOffset)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::CouplingScheduler scheduler{};
        scheduler.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        const Coupling::ReconcileResult moved{
            scheduler.Reconcile(MakeQuery(1U, 0.0, 0.0, 0.0), MakeReport(1U, 0.0, 0.2), config)};
        EXPECT_GT(moved.Pose.Translation.Y, 0.05);

        Coupling::MotionQuery teleported{MakeQuery(2U, 5.0, 0.0, 0.0)};
        teleported.Flags = static_cast<std::uint32_t>(Coupling::QueryFlag::Teleport);
        const Coupling::ReconcileResult reset{scheduler.Reconcile(teleported, MakeReport(2U, 0.0, 0.2), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(reset.Events, Coupling::CouplingEvent::LedgerReset));
        EXPECT_NEAR(reset.Pose.Translation.Y, 0.0, 1.0e-6);
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualY), 0.0, 1.0e-6);
    }

    TEST(CouplingContract, DistanceSourceReconcilesHorizontalOnly)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        // 身体中心在 0.85 m；一 tick 后沿内核 +Y 前进 1 cm、竖直抬高 5 cm。
        Coupling::MotionQuery base{MakeQuery(0U, 0.0, 0.0, 0.85)};
        Coupling::CouplingScheduler scheduler{};
        scheduler.Prime(base);

        Coupling::MotionQuery next{MakeQuery(1U, 0.0, 0.01, 0.90)};
        Coupling::MotionReport report{MakeReport(1U, 0.0, 0.0)};
        report.DeltaSource = static_cast<std::uint8_t>(Coupling::MotionDeltaSource::DistanceCurve);
        report.DistanceDelta = Math::QuantizePosition(0.01);
        const Coupling::ReconcileResult aligned{scheduler.Reconcile(next, report, config)};
        // 距离曲线解释水平推进；竖直由地面重基负责，不进残差。
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualY), 0.0, 1.0e-3);
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualZ), 0.0, 1.0e-6);
        EXPECT_NEAR(aligned.Pose.Translation.Y, 0.0, 1.0e-3);

        // 曲线比代码位移少 2 cm：残差是“动画偏慢”，落在局部前向轴上。
        Coupling::MotionQuery fast{MakeQuery(2U, 0.0, 0.03, 0.90)};
        Coupling::MotionReport slow{MakeReport(2U, 0.0, 0.0)};
        slow.DeltaSource = static_cast<std::uint8_t>(Coupling::MotionDeltaSource::DistanceCurve);
        slow.DistanceDelta = Math::QuantizePosition(0.01);
        const Coupling::ReconcileResult lagging{scheduler.Reconcile(fast, slow, config)};
        // 内核这一 tick 走了 2 cm（0.01 → 0.03），曲线只给 1 cm ⇒ 残差 −1 cm。
        EXPECT_NEAR(Math::DequantizePosition(scheduler.GetLedger().RootResidualY), -0.01, 1.0e-3);
        EXPECT_NEAR(lagging.Pose.Translation.Y, -0.01, 2.0e-3);
    }
    TEST(CouplingContract, StaleReportReleasesLocks)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::CouplingScheduler scheduler{};
        scheduler.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
        Coupling::MotionQuery query{MakeQuery(5U, 0.0, 0.0, 0.0)};
        const Coupling::ReconcileResult result{scheduler.Reconcile(query, MakeReport(2U, 0.0, 0.3), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::StaleReport));
        EXPECT_TRUE(Coupling::HasCouplingEvent(result.Events, Coupling::CouplingEvent::ReleaseFootLocks));
        EXPECT_NEAR(result.Pose.Translation.Y, 0.0, 1.0e-6);
    }

    // ===== 高度请求 =====

    TEST(CouplingContract, HeightRequestTracksConfirmedSupport)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::CouplingScheduler scheduler{};
        // 身体代理中心在 0.875 m ⇒ 下包络正好在地面 0。
        Coupling::MotionQuery query{MakeQuery(1U, 0.0, 0.0, 0.875)};
        AddSupport(query, 0.0, true);
        const Coupling::ReconcileResult flat{scheduler.Reconcile(query, MakeReport(1U, 0.0, 0.0), config)};
        EXPECT_NEAR(Math::DequantizePosition(flat.Height.Delta), 0.0, 1.0e-4);
        EXPECT_FALSE(Coupling::HasCouplingEvent(flat.Events, Coupling::CouplingEvent::NoSupport));

        Coupling::MotionQuery raised{MakeQuery(2U, 0.0, 0.0, 0.875)};
        AddSupport(raised, 0.10, true);
        const Coupling::ReconcileResult up{scheduler.Reconcile(raised, MakeReport(2U, 0.0, 0.0), config)};
        EXPECT_NEAR(Math::DequantizePosition(up.Height.Delta), 0.10, 2.0e-3);
        EXPECT_EQ(up.Height.Priority, config.HeightPriority);

        // 未确认的支撑平面不参与高度。
        Coupling::MotionQuery unconfirmed{MakeQuery(3U, 0.0, 0.0, 0.875)};
        AddSupport(unconfirmed, 0.20, false);
        const Coupling::ReconcileResult none{scheduler.Reconcile(unconfirmed, MakeReport(3U, 0.0, 0.0), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(none.Events, Coupling::CouplingEvent::NoSupport));
        EXPECT_NEAR(Math::DequantizePosition(none.Height.Delta), 0.0, 1.0e-6);
    }

    TEST(CouplingContract, HeightRequestClampsToStepAndDropLimits)
    {
        Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
        config.RequestedMode = Coupling::AuthorityMode::Kernel;
        config.ModeHysteresisTicks = 1U;

        Coupling::CouplingScheduler scheduler{};
        Coupling::MotionQuery high{MakeQuery(1U, 0.0, 0.0, 0.875)};
        AddSupport(high, 2.0, true);
        const Coupling::ReconcileResult up{scheduler.Reconcile(high, MakeReport(1U, 0.0, 0.0), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(up.Events, Coupling::CouplingEvent::HeightClamped));
        EXPECT_NEAR(Math::DequantizePosition(up.Height.Delta), 0.30, 2.0e-3);

        Coupling::MotionQuery low{MakeQuery(2U, 0.0, 0.0, 5.0)};
        AddSupport(low, 0.0, true);
        const Coupling::ReconcileResult down{scheduler.Reconcile(low, MakeReport(2U, 0.0, 0.0), config)};
        EXPECT_TRUE(Coupling::HasCouplingEvent(down.Events, Coupling::CouplingEvent::HeightClamped));
        EXPECT_NEAR(Math::DequantizePosition(down.Height.Delta), -1.0, 2.0e-3);
    }

    // ===== 确定性 =====

    TEST(CouplingContract, ReconcileIsBitDeterministic)
    {
        const auto run = []() noexcept
        {
            Coupling::CouplingConfig config{Coupling::MakeCouplingConfig()};
            config.RequestedMode = Coupling::AuthorityMode::Blended;
            config.ModeHysteresisTicks = 4U;
            Coupling::CouplingScheduler scheduler{};
            scheduler.Prime(MakeQuery(0U, 0.0, 0.0, 0.0));
            for (std::uint64_t tick{1U}; tick <= 120U; ++tick)
            {
                Coupling::MotionQuery query{MakeQuery(tick, 0.02 * static_cast<double>(tick), 0.0, 0.0)};
                SetFacing(query, 0.0, 1.0);
                AddSupport(query, 0.0, true);
                (void)scheduler.Reconcile(query, MakeReport(tick, 0.0, 0.021), config);
            }
            return scheduler.GetLedger();
        };

        const Coupling::MotionLedger first{run()};
        const Coupling::MotionLedger second{run()};
        EXPECT_EQ(std::memcmp(&first, &second, sizeof(Coupling::MotionLedger)), 0);
    }
}  // namespace Cbl::Tests
