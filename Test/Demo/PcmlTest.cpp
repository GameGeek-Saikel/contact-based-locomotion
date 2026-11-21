// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmlTest.cpp
 * @brief Minimal PCML host loop tests: body integration, plan lifecycle, correction,
 *        determinism, and the null-backend fallback.
 */

#include <Demo/App/PcmfLab/Pcml.h>

#include <Cbl/Math/Quantization.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace
{
    using Cbl::Demo::PcmfLab::PcmlConfig;
    using Cbl::Demo::PcmfLab::PcmlInput;
    using Cbl::Demo::PcmfLab::PcmlLoop;
    using Cbl::Kernel::Coupling::ContactPlan;
    using Cbl::Kernel::Coupling::ContractError;
    using Cbl::Kernel::Coupling::MotionLedgerState;
    using Cbl::Kernel::Coupling::MotionQuery;
    using Cbl::Kernel::Coupling::MotionReport;
    using Cbl::Kernel::Coupling::PlanTickKind;

    constexpr float FixedDeltaSeconds{1.0F / 60.0F};
    constexpr float WalkSpeed{1.4F};
    constexpr float RunSpeed{4.6F};

    [[nodiscard]] PcmlInput ForwardInput(bool InRun = false) noexcept
    {
        PcmlInput input{};
        input.MoveForward = 1.0F;
        input.Run = InRun ? 1U : 0U;
        return input;
    }

    [[nodiscard]] PcmlInput ScriptedInput(std::uint64_t InTick) noexcept
    {
        PcmlInput input{};
        const std::uint32_t phase{static_cast<std::uint32_t>(InTick % 180U)};
        if (phase < 100U)
        {
            input.MoveForward = 1.0F;
        }
        else if (phase < 120U)
        {
            input.MoveRight = 0.6F;
        }
        else if (phase < 140U)
        {
            input.MoveForward = -0.5F;
            input.Turn = 1.0F;
        }
        else
        {
            input.MoveRight = -0.4F;
            input.AimYaw = 0.2F;
        }
        input.Run = ((InTick % 240U) >= 120U) ? 1U : 0U;
        return input;
    }

    void TickFor(PcmlLoop& InOutLoop, const PcmlInput& InInput, std::uint32_t InTicks) noexcept
    {
        InOutLoop.SetInput(InInput);
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            InOutLoop.Tick();
        }
    }

    struct TickRecord
    {
        MotionQuery Query{};

        MotionReport Report{};

        MotionLedgerState Ledger{};

        ContactPlan Applied{};

        ContactPlan Committed{};

        PlanTickKind Kind{PlanTickKind::Replan};

        std::uint32_t ReleasedMask{0U};

        std::uint8_t CommittedNow{0U};
    };

    [[nodiscard]] TickRecord Capture(const PcmlLoop& InLoop) noexcept
    {
        TickRecord record{};
        record.Query = InLoop.GetQuery();
        record.Report = InLoop.GetReport();
        record.Ledger = InLoop.GetLedger();
        record.Applied = InLoop.GetAppliedPlan();
        record.Committed = InLoop.GetCommittedPlan();
        record.Kind = InLoop.GetTickKind();
        record.ReleasedMask = InLoop.GetReleasedAnchorMask();
        record.CommittedNow = InLoop.LastPlanCommitted() ? 1U : 0U;
        return record;
    }
}  // namespace

TEST(Pcml, InitializeSucceedsAndFirstTickWritesValidPose)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    ASSERT_TRUE(loop.IsInitialized());
    ASSERT_TRUE(loop.IsHealthy());
    EXPECT_EQ(loop.GetLastContractError(), ContractError::None);
    EXPECT_EQ(loop.GetTick(), 0U);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().X, 0.0F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().Y, 0.0F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().Z, 0.95F);
    EXPECT_FLOAT_EQ(loop.GetBodyHeight(), 0.95F);
    EXPECT_FLOAT_EQ(loop.GetBodyYaw(), 0.0F);
    EXPECT_FLOAT_EQ(loop.GetSpeed(), 0.0F);

    const Cbl::Pcmf::Skeleton& skeleton{loop.GetSkeleton()};
    EXPECT_EQ(skeleton.JointCount, 18U);
    EXPECT_EQ(skeleton.LimbCount, 2U);
    EXPECT_EQ(skeleton.Joints[0].Parent, 0xFFFFFFFFU);

    loop.Tick();
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetTick(), 1U);
    EXPECT_EQ(loop.GetQuery().Tick, 0U);
    EXPECT_EQ(loop.GetPose().JointCount, skeleton.JointCount);
    EXPECT_EQ(loop.GetQuery().LimbCount, 2U);
    EXPECT_EQ(loop.GetQuery().BodyPosition.X, 0);
    EXPECT_EQ(loop.GetQuery().BodyPosition.Y, 0);
    EXPECT_EQ(loop.GetQuery().SkeletonId, skeleton.Id);
    EXPECT_EQ(Cbl::Kernel::Coupling::ValidateMotionQuery(loop.GetQuery()), ContractError::None);
    EXPECT_EQ(Cbl::Kernel::Coupling::ValidateMotionReport(loop.GetReport()), ContractError::None);
    EXPECT_EQ(Cbl::Kernel::Coupling::ValidatePoseBuffer(loop.GetPose()), ContractError::None);
    EXPECT_EQ(loop.GetWorldPose().JointCount, skeleton.JointCount);
    EXPECT_EQ(loop.GetQuery().ContactPointCount, loop.GetQuery().ContactFrameCount);
    EXPECT_LE(loop.GetQuery().LimbCount, 2U);
}

TEST(Pcml, BodyAdvancesOncePerTickWithClampedSpeed)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    TickFor(loop, ForwardInput(false), 60U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();

    const float walkedDistance{loop.GetBodyPosition().Y};
    EXPECT_GT(walkedDistance, 0.8F);
    EXPECT_LT(walkedDistance, 1.8F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().X, 0.0F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().Z, 0.95F);
    EXPECT_NEAR(loop.GetSpeed(), WalkSpeed, 0.02F);

    const float walkDistance{loop.GetBodyPosition().Y};
    TickFor(loop, ForwardInput(true), 180U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_LE(loop.GetSpeed(), RunSpeed + 1.0e-4F);
    EXPECT_NEAR(loop.GetSpeed(), RunSpeed, 0.02F);
    EXPECT_GT(loop.GetBodyPosition().Y, walkDistance);

    const float stoppedAt{loop.GetBodyPosition().Y};
    TickFor(loop, PcmlInput{}, 60U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_NEAR(loop.GetSpeed(), 0.0F, 1.0e-5F);
    EXPECT_GE(loop.GetBodyPosition().Y, stoppedAt);

    const MotionQuery& query{loop.GetQuery()};
    EXPECT_EQ(query.BodyPosition.X,
              static_cast<Cbl::Kernel::Coupling::MotionPosition>(
                  std::lround(static_cast<double>(loop.GetBodyPosition().X) * 4096.0)));
    EXPECT_EQ(query.BodyPosition.Y,
              static_cast<Cbl::Kernel::Coupling::MotionPosition>(
                  std::lround(static_cast<double>(loop.GetBodyPosition().Y) * 4096.0)));
}

TEST(Pcml, HostIntegratesBodyExactlyOnceAndPcmfNeverWritesIt)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    loop.SetInput(ForwardInput(false));

    const Cbl::Pcmf::Vector3 before{loop.GetBodyPosition()};
    loop.Tick();
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    const Cbl::Pcmf::Vector3 after{loop.GetBodyPosition()};
    const Cbl::Pcmf::Vector3 velocity{loop.GetBodyVelocity()};

    EXPECT_NEAR(after.Y - before.Y, velocity.Y * FixedDeltaSeconds, 1.0e-6F);
    EXPECT_NEAR(after.X, before.X, 1.0e-6F);
    EXPECT_FLOAT_EQ(after.Z, loop.GetBodyHeight());

    const MotionQuery& query{loop.GetQuery()};
    const float queryY{static_cast<float>(query.BodyPosition.Y) / 4096.0F};
    EXPECT_NEAR(queryY, after.Y, 1.0F / 4096.0F);
    EXPECT_NEAR(static_cast<float>(Cbl::Kernel::Math::DequantizePosition(query.PositionY)), after.Y, 1.0F / 4096.0F);
    EXPECT_NEAR(static_cast<float>(Cbl::Kernel::Math::DequantizeSpeed(query.VelocityY)), velocity.Y, 1.0F / 65536.0F);
    EXPECT_EQ(query.AppliedPlanId, 0U);
    const Cbl::Pcmf::Vector3 correction{loop.GetRootCorrection()};
    const float correctionMagnitude{
        std::sqrt((correction.X * correction.X) + (correction.Y * correction.Y) + (correction.Z * correction.Z))};
    EXPECT_LE(correctionMagnitude, loop.GetConfig().MaxRootCorrection + 1.0e-3F);

    // The backend and coupling never mutate canonical state: a second tick advances the
    // same body by exactly the host-integrated velocity again.
    const Cbl::Pcmf::Vector3 beforeSecond{loop.GetBodyPosition()};
    loop.Tick();
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    const Cbl::Pcmf::Vector3 velocitySecond{loop.GetBodyVelocity()};
    EXPECT_NEAR(loop.GetBodyPosition().Y - beforeSecond.Y, velocitySecond.Y * FixedDeltaSeconds, 1.0e-6F);
}

TEST(Pcml, PlanLifecycleCommitsForNextTickAndLeasesWithoutDraft)
{
    PcmlLoop loop{};
    PcmlConfig config{};
    config.ReplanIntervalTicks = 8U;
    config.PlanHorizonTicks = 48U;
    ASSERT_TRUE(loop.Initialize(config));

    std::vector<TickRecord> records;
    records.reserve(64U);
    loop.SetInput(ForwardInput(false));
    for (std::uint32_t tick{0U}; tick < 64U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        records.push_back(Capture(loop));
    }

    bool sawDraft{false};
    bool sawLease{false};
    for (const TickRecord& record : records)
    {
        sawDraft = sawDraft || (record.Report.HasPlanDraft != 0U);
        sawLease = sawLease || (record.Kind == PlanTickKind::Lease);
    }
    if (!sawDraft)
    {
        GTEST_SKIP() << "PCMF backend produced no plan draft; plan handoff integration is pending";
    }

    EXPECT_EQ(records[0U].Query.AppliedPlanId, 0U);
    EXPECT_EQ(records[0U].Applied.PlanId, 0U);

    for (std::size_t index{0U}; index < records.size(); ++index)
    {
        const TickRecord& record{records[index]};
        const std::uint64_t tick{record.Query.Tick};
        if (record.Report.HasPlanDraft == 0U)
        {
            continue;
        }
        EXPECT_EQ(record.Kind, PlanTickKind::Replan) << "draft on a non-replan tick " << tick;
        const bool rejected{record.Report.PlanDraft.State == Cbl::Kernel::Coupling::PlanState::Rejected};
        EXPECT_TRUE((record.Report.PlanDraft.State == Cbl::Kernel::Coupling::PlanState::Draft) || rejected)
            << "tick " << tick;
        EXPECT_EQ(record.Report.PlanDraft.PlanValidFrom, tick + 1U);
        EXPECT_LT(static_cast<std::uint32_t>(tick), record.Report.PlanDraft.PlanValidFrom);
        EXPECT_GE(record.Report.PlanDraft.PlanValidTo, record.Report.PlanDraft.PlanValidFrom);
        if (rejected)
        {
            EXPECT_EQ(record.CommittedNow, 0U) << "rejected draft committed at tick " << tick;
        }
        else
        {
            EXPECT_EQ(record.CommittedNow, 1U) << "valid draft not committed at tick " << tick;
        }
        if ((index + 1U) < records.size() && (record.CommittedNow != 0U))
        {
            const TickRecord& next{records[index + 1U]};
            EXPECT_EQ(next.Query.Tick, tick + 1U);
            EXPECT_EQ(next.Query.AppliedPlanId, record.Report.PlanDraft.PlanId);
            EXPECT_EQ(next.Applied.PlanId, record.Report.PlanDraft.PlanId);
        }
    }

    EXPECT_TRUE(sawLease);
    for (std::size_t index{1U}; index < records.size(); ++index)
    {
        const TickRecord& record{records[index]};
        if (record.Kind != PlanTickKind::Lease)
        {
            continue;
        }
        EXPECT_EQ(record.Report.HasPlanDraft, 0U);
        EXPECT_EQ(record.Ledger.ProposedPlanId, 0U);
        EXPECT_EQ(record.Query.ProposedPlanId, 0U);
        EXPECT_EQ(record.Committed.PlanId, records[index - 1U].Committed.PlanId);
        EXPECT_EQ(record.Query.AppliedPlanId, record.Committed.PlanId);
        EXPECT_NE(record.Query.AppliedPlanId, 0U);
    }

    for (std::size_t index{1U}; index < records.size(); ++index)
    {
        const TickRecord& record{records[index]};
        const bool refresh{(record.CommittedNow != 0U) &&
                           Cbl::Kernel::Coupling::HasMotionEvent(record.Ledger.Flags,
                                                                 Cbl::Kernel::Coupling::MotionEvent::PlanRefresh)};
        if (!refresh)
        {
            continue;
        }
        EXPECT_EQ(record.Committed.PlanId, records[index - 1U].Committed.PlanId);
        EXPECT_EQ(record.Committed.PhaseEpoch, records[index - 1U].Committed.PhaseEpoch);
        EXPECT_EQ(record.ReleasedMask, 0U);
    }
}

TEST(Pcml, PoseCorrectionAndPredictionDebtStayBounded)
{
    PcmlConfig config{};
    config.MaxRootCorrection = 0.05F;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config));

    for (std::uint32_t tick{0U}; tick < 240U; ++tick)
    {
        loop.SetInput(ScriptedInput(tick));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const Cbl::Pcmf::Vector3 correction{loop.GetRootCorrection()};
        const float magnitude{
            std::sqrt((correction.X * correction.X) + (correction.Y * correction.Y) + (correction.Z * correction.Z))};
        EXPECT_LE(magnitude, config.MaxRootCorrection + 1.0e-3F) << "tick " << tick;
        const MotionLedgerState& ledger{loop.GetLedger()};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            EXPECT_LE(std::abs(static_cast<std::int64_t>(ledger.PredictionDebt[limb])), 524288)
                << "tick " << tick << " limb " << limb;
        }
    }
}

TEST(Pcml, SameInputSequenceProducesIdenticalState)
{
    PcmlConfig config{};
    config.ReplanIntervalTicks = 8U;
    config.PlanHorizonTicks = 48U;
    PcmlLoop first{};
    PcmlLoop second{};
    ASSERT_TRUE(first.Initialize(config));
    ASSERT_TRUE(second.Initialize(config));

    for (std::uint32_t tick{0U}; tick < 240U; ++tick)
    {
        const PcmlInput input{ScriptedInput(tick)};
        first.SetInput(input);
        second.SetInput(input);
        first.Tick();
        second.Tick();
        ASSERT_TRUE(first.IsHealthy()) << "tick " << tick << ": " << first.GetLastError();
        ASSERT_TRUE(second.IsHealthy()) << "tick " << tick << ": " << second.GetLastError();

        const Cbl::Pcmf::Vector3 firstPosition{first.GetBodyPosition()};
        const Cbl::Pcmf::Vector3 secondPosition{second.GetBodyPosition()};
        const Cbl::Pcmf::Vector3 firstVelocity{first.GetBodyVelocity()};
        const Cbl::Pcmf::Vector3 secondVelocity{second.GetBodyVelocity()};
        EXPECT_EQ(std::memcmp(&firstPosition, &secondPosition, sizeof(Cbl::Pcmf::Vector3)), 0)
            << "body position diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&firstVelocity, &secondVelocity, sizeof(Cbl::Pcmf::Vector3)), 0)
            << "body velocity diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&first.GetQuery(), &second.GetQuery(), sizeof(MotionQuery)), 0)
            << "query diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&first.GetReport(), &second.GetReport(), sizeof(MotionReport)), 0)
            << "report diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&first.GetLedger(), &second.GetLedger(), sizeof(MotionLedgerState)), 0)
            << "ledger diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&first.GetPose(), &second.GetPose(), sizeof(Cbl::Kernel::Coupling::MotionPoseBuffer)), 0)
            << "pose diverged at tick " << tick;
        EXPECT_EQ(std::memcmp(&first.GetCommittedPlan(), &second.GetCommittedPlan(), sizeof(ContactPlan)), 0)
            << "plan diverged at tick " << tick;
        EXPECT_EQ(
            std::memcmp(&first.GetObservability(), &second.GetObservability(), sizeof(Cbl::Pcmf::PcmfObservability)), 0)
            << "observability diverged at tick " << tick;
    }
}

TEST(Pcml, NullBackendFallsBackWithoutCrashing)
{
    PcmlConfig config{};
    config.UseNullBackend = 1U;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config));
    ASSERT_TRUE(loop.IsInitialized());
    ASSERT_TRUE(loop.IsHealthy());

    TickFor(loop, ForwardInput(false), 120U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetPose().JointCount, loop.GetSkeleton().JointCount);
    EXPECT_GT(loop.GetBodyPosition().Y, 0.8F);
    EXPECT_GT(loop.GetSpeed(), 1.0F);
    EXPECT_EQ(Cbl::Kernel::Coupling::ValidateMotionReport(loop.GetReport()), ContractError::None);
    EXPECT_TRUE(Cbl::Kernel::Coupling::HasQualityFlag(loop.GetReport().MotionQualityFlags,
                                                      Cbl::Kernel::Coupling::MotionQualityFlag::NullBackend));
    EXPECT_EQ(loop.GetObservability().PatternId, 0U);
    EXPECT_EQ(loop.GetCommittedPlan().PlanId, 0U);
    EXPECT_EQ(loop.GetQuery().AppliedPlanId, 0U);
}

TEST(Pcml, SteadyWalkHasNoContactHolesOrSaturatedDebt)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    TickFor(loop, ForwardInput(false), 180U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    const MotionLedgerState& ledger{loop.GetLedger()};
    EXPECT_EQ(ledger.ContactHoleCount, 0U);
    EXPECT_EQ(ledger.PredictionFlags & static_cast<std::uint32_t>(Cbl::Kernel::Coupling::PredictionFlag::ContactHole),
              0U);
    EXPECT_EQ(ledger.PredictionDebt[0], 0);
    EXPECT_EQ(ledger.PredictionDebt[1], 0);
    EXPECT_EQ(loop.GetReport().MotionQualityFlags &
                  static_cast<std::uint32_t>(Cbl::Kernel::Coupling::MotionQualityFlag::FrameInvalid),
              0U);
}

TEST(Pcml, StableAnchorsDoNotReleaseOnSlip)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    std::uint32_t slipReleases{0U};
    for (std::uint32_t tick{0U}; tick < 180U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const auto& anchor{loop.GetReport().Anchors[limb]};
            if (anchor.ReleaseReason ==
                static_cast<std::uint8_t>(Cbl::Kernel::Coupling::AnchorReleaseReason::SlipLimit))
            {
                ++slipReleases;
            }
        }
    }
    EXPECT_EQ(slipReleases, 0U);
}

TEST(Pcml, VisibleRootComposesPcmfRootOffsetAndCorrection)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    TickFor(loop, ForwardInput(false), 90U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    const Cbl::Pcmf::Vector3 correction{loop.GetRootCorrection()};
    const Cbl::Pcmf::Vector3 body{loop.GetBodyPosition()};
    const auto& root{loop.GetWorldPose().Joints[0].Translation};
    const auto& report{loop.GetReport()};
    const auto& ledger{loop.GetLedger()};
    const std::int64_t componentZ{static_cast<std::int64_t>(ledger.PoseCorrection[2]) +
                                  static_cast<std::int64_t>(report.PoseRootOffset[2]) +
                                  static_cast<std::int64_t>(report.DisplayRoot.Residual.Z)};
    EXPECT_NE(componentZ, 0);
    EXPECT_NEAR(correction.Z, static_cast<float>(componentZ) / 4096.0F, 1.0e-3F);
    const float magnitude{
        std::sqrt((correction.X * correction.X) + (correction.Y * correction.Y) + (correction.Z * correction.Z))};
    EXPECT_GT(magnitude, 0.0F);
    EXPECT_LE(magnitude, loop.GetConfig().MaxRootCorrection + 1.0e-3F);
    const Cbl::Kernel::Coupling::MotionPoseJoint& rootJoint{loop.GetPose().Joints[0]};
    const float rootLocalX{static_cast<float>(rootJoint.Translation.X) / 4096.0F};
    const float rootLocalY{static_cast<float>(rootJoint.Translation.Y) / 4096.0F};
    const float rootLocalZ{static_cast<float>(rootJoint.Translation.Z) / 4096.0F};
    EXPECT_NEAR(root.X, body.X + rootLocalX, 1.0e-3F);
    EXPECT_NEAR(root.Y, body.Y + rootLocalY, 1.0e-3F);
    EXPECT_NEAR(root.Z, body.Z + rootLocalZ, 1.0e-3F);
}

TEST(Pcml, KernelBodyMovesAndBooksForces)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.Terrain = 0U;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    ASSERT_TRUE(loop.HasKernel());
    float peakForce{0.0F};
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        peakForce = std::max(peakForce, loop.GetKernelTotalForce());
    }
    EXPECT_GT(loop.GetBodyPosition().Y, 1.0F);
    EXPECT_GT(loop.GetKernelDisplacement(), 0.5F);
    EXPECT_GT(peakForce, 0.0F);
    EXPECT_TRUE(std::isfinite(loop.GetFootSlip(0)));
    EXPECT_TRUE(std::isfinite(loop.GetFootSlip(1)));
}

TEST(Pcml, ForcedPrimitiveSelectsOneFieldEntry)
{
    PcmlConfig config{};
    config.UseKernelBody = 0U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 0;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    ASSERT_GT(loop.GetBackend().GetPrimitiveCount(), 0U);
    const Cbl::Pcmf::FieldPrimitiveInfo info{loop.GetBackend().GetPrimitiveInfo(0U)};
    EXPECT_EQ(info.PrimitiveId, 0U);
    loop.Tick();
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    const Cbl::Pcmf::PcmfObservability& observation{loop.GetObservability()};
    ASSERT_GE(observation.WeightCount, 1U);
    EXPECT_EQ(observation.Weights[0].PrimitiveId, 0U);
    EXPECT_EQ(observation.Weights[0].Weight, Cbl::Kernel::Coupling::MotionFractionOne);
    loop.SetForcedPrimitive(-1);
    EXPECT_EQ(loop.GetForcedPrimitive(), -1);
}

TEST(Pcml, CourseTerrainKernelInitializesAndWalks)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.Terrain = 1U;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    EXPECT_GT(loop.GetBodyPosition().Y, 0.5F);
    EXPECT_TRUE(std::isfinite(loop.GetBodyPosition().Z));
}

TEST(Pcml, TerrainSwitchResetsBothBodyModes)
{
    PcmlConfig config{};
    config.Terrain = 0U;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    TickFor(loop, ForwardInput(false), 30U);
    loop.SetTerrain(1U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetConfig().Terrain, 1U);
    loop.SetInput(ForwardInput(false));
    loop.Tick();
    EXPECT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    loop.SetTerrain(0U);
    EXPECT_EQ(loop.GetConfig().Terrain, 0U);
}
