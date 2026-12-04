// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionSchedulerTest.cpp
 * @brief Coupling-layer tests: plan slots, prediction, correction, leases, and debt.
 */

#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/MotionScheduler.h>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace
{
    using namespace Cbl::Kernel::Coupling;

    constexpr MotionPosition Meters(float InMeters)
    {
        return static_cast<MotionPosition>(static_cast<int>(InMeters * 4096.0F));
    }

    ContactPlan MakeDraft(std::uint32_t InTick,
                          std::uint32_t InPattern,
                          MotionPosition InLeftFootholdX,
                          std::uint32_t InSupportMask = 0x3U)
    {
        ContactPlan plan{};
        plan.PlanId = 0U;
        plan.TickKind = PlanTickKind::Replan;
        plan.State = PlanState::Draft;
        plan.PlanValidFrom = InTick + 1U;
        plan.PlanValidTo = InTick + 13U;
        plan.PatternId = InPattern;
        plan.PhaseEpoch = 1U;
        plan.SupportScheduleCount = 12U;
        plan.MaxLeaseTicks = MaxPlanHorizon;
        for (std::uint32_t step{0U}; step < plan.SupportScheduleCount; ++step)
        {
            plan.SupportSchedule[step] = static_cast<std::uint8_t>(InSupportMask);
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                plan.ExpectedNormalImpulse[limb][step] = 1000;
                plan.ExpectedLoadShare[limb][step] = 16383U;
            }
        }
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            plan.Limbs[limb].PlantTick = InTick;
            plan.Limbs[limb].ReleaseTick = InTick + 8U;
            plan.Limbs[limb].Foothold =
                MotionVector{(limb == 0U) ? InLeftFootholdX : Meters(0.12F), Meters(0.0F), Meters(0.0F)};
            plan.Limbs[limb].SupportPlaneId = static_cast<std::uint8_t>(limb);
            plan.Limbs[limb].Confidence = 30000U;
        }
        return plan;
    }

    MotionQuery MakeQuery(std::uint32_t InTick,
                          const ContactPlan* InAppliedPlan,
                          PlanTickKind InKind,
                          bool InTeleport = false)
    {
        MotionQuery query{};
        query.Tick = InTick;
        query.DeltaMicroseconds = 16667U;
        query.TickKind = InKind;
        query.LimbCount = 2U;
        query.PhaseEpoch = 3U;
        query.BodyPhase = 1000U;
        query.LimbPhase[0] = 1000U;
        query.LimbPhase[1] = 26000U;
        query.PhaseConfidence[0] = 25000U;
        query.PhaseConfidence[1] = 25000U;
        query.PhaseRate = 500U;
        query.PatternId = 1U;
        query.FieldEpoch = 2U;
        query.SkeletonId = 7U;
        if (InTeleport)
        {
            query.Flags |= static_cast<std::uint32_t>(QueryFlag::Teleport);
        }
        if (InAppliedPlan != nullptr)
        {
            query.AppliedPlan = *InAppliedPlan;
            query.AppliedPlanId = InAppliedPlan->PlanId;
            query.AppliedPlan.TickKind = InKind;
        }
        return query;
    }

    MotionReport MakeReport(std::uint32_t InTick,
                            ContactState InLeft,
                            ContactState InRight,
                            MotionForce InLeftLoad = 0,
                            MotionForce InRightLoad = 0)
    {
        MotionReport report{};
        report.Tick = InTick;
        report.SkeletonId = 7U;
        report.FieldEpoch = 2U;
        report.PoseJointCount = 18U;
        report.LimbCount = 2U;
        report.Limbs[0].Contact = InLeft;
        report.Limbs[1].Contact = InRight;
        report.Limbs[0].NormalLoad = InLeftLoad;
        report.Limbs[1].NormalLoad = InRightLoad;
        report.Anchors[0].Valid = (InLeft == ContactState::Confirmed) ? 1U : 0U;
        report.Anchors[0].Point = MotionVector{Meters(0.0F), Meters(0.0F), Meters(0.0F)};
        report.Anchors[0].Age = 2U;
        report.Anchors[1].Valid = (InRight == ContactState::Confirmed) ? 1U : 0U;
        report.Anchors[1].Point = MotionVector{Meters(0.12F), Meters(0.0F), Meters(0.0F)};
        report.Anchors[1].Age = 2U;
        return report;
    }

    void AttachDraft(MotionReport& InOutReport, const ContactPlan& InPlan)
    {
        InOutReport.PlanDraft = InPlan;
        InOutReport.HasPlanDraft = 1U;
    }

    /** Hold the committed plant/release windows on a refresh draft. */
    void HoldWindows(ContactPlan& InOutPlan, const ContactPlan& InCommitted)
    {
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            InOutPlan.Limbs[limb].PlantTick = InCommitted.Limbs[limb].PlantTick;
            InOutPlan.Limbs[limb].ReleaseTick = InCommitted.Limbs[limb].ReleaseTick;
        }
    }
}  // namespace

TEST(MotionContract, PlanValidationRequiresExpectedLoadForStanceTicks)
{
    ContactPlan plan{MakeDraft(0U, 1U, Meters(0.0F))};
    EXPECT_EQ(ValidateContactPlan(plan), ContractError::None);

    plan.ExpectedLoadShare[0][0] = 0U;
    plan.ExpectedNormalImpulse[0][0] = 0;
    EXPECT_EQ(ValidateContactPlan(plan), ContractError::InvalidPlan);

    plan = MakeDraft(0U, 1U, Meters(0.0F));
    plan.PlanValidTo = plan.PlanValidFrom - 1U;
    EXPECT_EQ(ValidateContactPlan(plan), ContractError::InvalidPlan);
}

TEST(MotionContract, PoseBufferCapacityIsValidated)
{
    MotionPoseBuffer buffer{};
    buffer.Capacity = MaxPoseJoints;
    buffer.JointCount = 18U;
    EXPECT_EQ(ValidatePoseBuffer(buffer), ContractError::None);
    buffer.JointCount = MaxPoseJoints + 1U;
    EXPECT_EQ(ValidatePoseBuffer(buffer), ContractError::InvalidPose);
}

TEST(MotionScheduler, FirstTickPredictionFallsBackAndPlanIsNotApplied)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    const MotionStep step{scheduler.BeginTick(0U)};
    EXPECT_EQ(step.TickKind, PlanTickKind::Replan);
    EXPECT_FALSE(scheduler.HasAppliedPlan());

    const MotionQuery query{MakeQuery(0U, nullptr, step.TickKind)};
    const PredictedReport& predicted{scheduler.Predict(query)};
    EXPECT_EQ(predicted.Valid, 0U);
    EXPECT_EQ(predicted.Limbs[0].Validity, PredictionValidity::Fallback);
}

TEST(MotionScheduler, CommittedPlanAppliesOnLaterTicksAndLeaseDoesNotCommit)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.ReplanIntervalTicks = 4U;
    config.PlanHorizonTicks = 12U;
    scheduler.SetConfig(config);

    (void)scheduler.BeginTick(0U);
    MotionQuery query{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    AttachDraft(report, draft);
    (void)scheduler.Predict(query);
    (void)scheduler.Reconcile(query, report);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    EXPECT_EQ(lease.TickKind, PlanTickKind::Lease);
    ASSERT_TRUE(scheduler.HasAppliedPlan());
    EXPECT_EQ(scheduler.GetAppliedPlan().PlanId, scheduler.GetCommittedPlan().PlanId);

    query = MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind);
    report = MakeReport(1U, ContactState::Swing, ContactState::Swing);
    (void)scheduler.Predict(query);
    (void)scheduler.Reconcile(query, report);
    EXPECT_TRUE(scheduler.CarryLease(1U));
    EXPECT_EQ(scheduler.GetCommittedPlan().PlanId, scheduler.GetAppliedPlan().PlanId);
    EXPECT_EQ(scheduler.GetCommittedPlan().PhaseEpoch, 1U);
}

TEST(MotionScheduler, RefreshKeepsPlanIdAndPhaseEpochAndChangeAdvancesBoth)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan draft0{MakeDraft(0U, 1U, Meters(0.0F))};
    AttachDraft(report0, draft0);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft0, 0U));
    const std::uint32_t firstId{scheduler.GetCommittedPlan().PlanId};
    const std::uint32_t firstEpoch{scheduler.GetCommittedPlan().PhaseEpoch};

    const MotionStep replan{scheduler.BeginTick(8U)};
    ASSERT_EQ(replan.TickKind, PlanTickKind::Replan);
    const MotionQuery query8{MakeQuery(8U, &scheduler.GetAppliedPlan(), replan.TickKind)};
    MotionReport report8{MakeReport(8U, ContactState::Swing, ContactState::Swing)};
    // A refresh keeps a plant's release tick: hold the committed windows.
    ContactPlan refresh{MakeDraft(8U, 1U, Meters(0.0F))};
    HoldWindows(refresh, scheduler.GetCommittedPlan());
    AttachDraft(report8, refresh);
    (void)scheduler.Predict(query8);
    (void)scheduler.Reconcile(query8, report8);
    ASSERT_TRUE(scheduler.CommitPlan(refresh, 8U));
    EXPECT_EQ(scheduler.GetCommittedPlan().PlanId, firstId);
    EXPECT_EQ(scheduler.GetCommittedPlan().PhaseEpoch, firstEpoch);

    const MotionStep changeReplan{scheduler.BeginTick(16U)};
    const MotionQuery query16{MakeQuery(16U, &scheduler.GetAppliedPlan(), changeReplan.TickKind)};
    MotionReport report16{MakeReport(16U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan changed{MakeDraft(16U, 2U, Meters(0.35F))};
    AttachDraft(report16, changed);
    (void)scheduler.Predict(query16);
    (void)scheduler.Reconcile(query16, report16);
    ASSERT_TRUE(scheduler.CommitPlan(changed, 16U));
    EXPECT_NE(scheduler.GetCommittedPlan().PlanId, firstId);
    EXPECT_EQ(scheduler.GetCommittedPlan().PhaseEpoch, firstEpoch + 1U);
    EXPECT_NE(scheduler.GetLedger().ReleasedAnchorMask, 0U);
}

TEST(MotionScheduler, InvalidDraftIsRejectedAndCurrentPlanStays)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    const ContactPlan invalid{MakeDraft(0U, 1U, Meters(0.0F))};
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));
    const std::uint32_t id{scheduler.GetCommittedPlan().PlanId};

    ContactPlan badTick{MakeDraft(0U, 1U, Meters(0.0F))};
    badTick.PlanValidFrom = 3U;
    EXPECT_FALSE(scheduler.CommitPlan(badTick, 0U));

    ContactPlan badLoad{MakeDraft(4U, 1U, Meters(0.0F))};
    badLoad.ExpectedNormalImpulse[0][0] = 0;
    badLoad.ExpectedLoadShare[0][0] = 0U;
    EXPECT_FALSE(scheduler.CommitPlan(badLoad, 4U));
    EXPECT_EQ(scheduler.GetCommittedPlan().PlanId, id);
    (void)invalid;
}

TEST(MotionScheduler, PredictorUsesCommittedPlanForSpeculativeAndConfirmedContact)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.ReplanIntervalTicks = 8U;
    config.MaxPreContactImpulse = 512;
    scheduler.SetConfig(config);

    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    draft.Limbs[0].PlantTick = 1U;
    draft.Limbs[1].PlantTick = 1U;
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    const MotionQuery query1{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    const PredictedReport& predicted{scheduler.Predict(query1)};
    ASSERT_EQ(predicted.Valid, 1U);
    EXPECT_EQ(predicted.Limbs[0].State, ContactState::PlanConfirmedSpeculative);
    EXPECT_GT(scheduler.GetPreContactImpulse()[0], 0);
    EXPECT_LE(scheduler.GetPreContactImpulse()[0], config.MaxPreContactImpulse);

    MotionReport report1{MakeReport(1U, ContactState::Confirmed, ContactState::Confirmed)};
    report1.Anchors[0].Point = draft.Limbs[0].Foothold;
    report1.Anchors[1].Point = draft.Limbs[1].Foothold;
    (void)scheduler.Reconcile(query1, report1);

    const MotionStep lease2{scheduler.BeginTick(2U)};
    const MotionQuery query2{MakeQuery(2U, &scheduler.GetAppliedPlan(), lease2.TickKind)};
    const PredictedReport& predicted2{scheduler.Predict(query2)};
    EXPECT_EQ(predicted2.Limbs[0].State, ContactState::Confirmed);
    EXPECT_EQ(predicted2.Limbs[0].Validity, PredictionValidity::Stable);
}

TEST(MotionScheduler, ReconcileBoundsPoseCorrectionAndRecordsMismatchHole)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.MaxPoseCorrection = 64;
    config.CorrectionDecay = 0U;
    config.RecordContactHoles = 1U;
    scheduler.SetConfig(config);

    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    const MotionQuery query1{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    (void)scheduler.Predict(query1);

    MotionReport report1{MakeReport(1U, ContactState::Swing, ContactState::Swing)};
    report1.Anchors[0].Point = MotionVector{Meters(1.0F), Meters(0.0F), Meters(0.0F)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query1, report1)};
    EXPECT_EQ(ledger.PredictionFlags & static_cast<std::uint32_t>(PredictionFlag::ContactHole),
              static_cast<std::uint32_t>(PredictionFlag::ContactHole));
    EXPECT_GT(ledger.ContactHoleCount, 0U);
    for (std::uint32_t axis{0U}; axis < 3U; ++axis)
    {
        EXPECT_LE(std::abs(ledger.PoseCorrection[axis]), config.MaxPoseCorrection);
    }
}

TEST(MotionScheduler, TeleportResetsDebtAndReleasedAnchors)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const MotionQuery query{MakeQuery(0U, nullptr, PlanTickKind::Replan, true)};
    MotionReport report{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query, report)};
    EXPECT_EQ(ledger.PredictionDebt[0], 0);
    EXPECT_EQ(ledger.PredictionDebt[1], 0);
}

TEST(MotionScheduler, SameInputSequenceProducesSameLedgerAndPlan)
{
    const auto run = []()
    {
        MotionScheduler scheduler{};
        scheduler.SetConfig(MakeMotionSchedulerConfig());
        (void)scheduler.BeginTick(0U);
        const MotionQuery query{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
        MotionReport report{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
        const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
        AttachDraft(report, draft);
        (void)scheduler.Predict(query);
        (void)scheduler.Reconcile(query, report);
        (void)scheduler.CommitPlan(draft, 0U);
        return scheduler.GetCommittedPlan();
    };
    const ContactPlan first{run()};
    const ContactPlan second{run()};
    EXPECT_EQ(std::memcmp(&first, &second, sizeof(ContactPlan)), 0);
}

TEST(MotionScheduler, ConfirmedStanceDoesNotAccrueDebtOrHole)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    MotionQuery query{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    query.Limbs[0].Contact = ContactState::Confirmed;
    query.Limbs[1].Contact = ContactState::Confirmed;
    (void)scheduler.Predict(query);
    const MotionReport report{MakeReport(1U, ContactState::Confirmed, ContactState::Confirmed, 401817, 401817)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query, report)};
    EXPECT_EQ(ledger.PredictionDebt[0], 0);
    EXPECT_EQ(ledger.PredictionDebt[1], 0);
    EXPECT_EQ(ledger.ContactCorrection[0], 0);
    EXPECT_EQ(ledger.ContactCorrection[1], 0);
    EXPECT_EQ(ledger.ContactHoleCount, 0U);
    EXPECT_EQ(ledger.PredictionFlags & static_cast<std::uint32_t>(PredictionFlag::ContactHole), 0U);
}

TEST(MotionScheduler, SpeculativeLandingIsNotAContactHole)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.MaxPreContactImpulse = 262144;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    draft.Limbs[0].PlantTick = 1U;
    draft.Limbs[1].PlantTick = 1U;
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    const MotionQuery query{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    const PredictedReport& predicted{scheduler.Predict(query)};
    EXPECT_EQ(predicted.Limbs[0].State, ContactState::PlanConfirmedSpeculative);
    const MotionReport report{MakeReport(1U, ContactState::Confirmed, ContactState::Confirmed, 1000, 1000)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query, report)};
    EXPECT_EQ(ledger.ContactHoleCount, 0U);
    EXPECT_EQ(ledger.PredictionFlags & static_cast<std::uint32_t>(PredictionFlag::ContactHole), 0U);
}

TEST(MotionScheduler, StaleReportFallsBack)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(2U)};
    const MotionQuery query{MakeQuery(2U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    const PredictedReport& predicted{scheduler.Predict(query)};
    EXPECT_EQ(predicted.Valid, 0U);
    EXPECT_EQ(predicted.Limbs[0].Validity, PredictionValidity::Fallback);
}

TEST(MotionScheduler, CommitRejectsDraftBeyondConfiguredLeaseCap)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.PlanHorizonTicks = 64U;
    config.MaxLeaseTicks = 8U;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    const ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    EXPECT_FALSE(scheduler.CommitPlan(draft, 0U));
}

TEST(MotionContract, QueryPlanIdMustMatchCommittedPlan)
{
    ContactPlan plan{MakeDraft(0U, 1U, Meters(0.0F))};
    plan.PlanId = 7U;
    plan.State = PlanState::Committed;
    plan.PlanValidFrom = 1U;
    plan.PlanValidTo = 9U;
    MotionQuery query{MakeQuery(1U, &plan, PlanTickKind::Lease)};
    query.AppliedPlan.PlanId = 6U;
    EXPECT_EQ(ValidateMotionQuery(query), ContractError::PlanNotExecutable);
}

TEST(MotionScheduler, SpeculativeLandingBooksBoundedDebtAndCorrection)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.MaxPreContactImpulse = 262144;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    draft.Limbs[0].PlantTick = 1U;
    draft.Limbs[1].PlantTick = 1U;
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    const MotionQuery query{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    (void)scheduler.Predict(query);
    const MotionReport report{MakeReport(1U, ContactState::Confirmed, ContactState::Confirmed, 401817, 401817)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query, report)};
    EXPECT_LT(ledger.PredictionDebt[0], 0);
    EXPECT_LE(std::abs(static_cast<std::int64_t>(ledger.PredictionDebt[0])), config.MaxPredictionDebt);
    EXPECT_EQ(ledger.ContactCorrection[0], static_cast<MotionImpulse>(-ledger.PredictionRepay[0]));
}

TEST(MotionScheduler, DebtWithoutAbsorptionBudgetIsCarried)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.MaxPreContactImpulse = 262144;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    const MotionQuery query0{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    MotionReport report0{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    ContactPlan draft{MakeDraft(0U, 1U, Meters(0.0F))};
    draft.Limbs[0].PlantTick = 1U;
    draft.Limbs[1].PlantTick = 1U;
    AttachDraft(report0, draft);
    (void)scheduler.Predict(query0);
    (void)scheduler.Reconcile(query0, report0);
    ASSERT_TRUE(scheduler.CommitPlan(draft, 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    MotionQuery query{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind)};
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        query.Limbs[limb].Contact = ContactState::PlanConfirmedSpeculative;
    }
    const PredictedReport& predicted{scheduler.Predict(query)};
    ASSERT_EQ(predicted.Limbs[0].State, ContactState::PlanConfirmedSpeculative);
    const MotionReport report{MakeReport(1U, ContactState::Confirmed, ContactState::Confirmed, 401817, 401817)};
    const MotionLedgerState& ledger{scheduler.Reconcile(query, report)};
    EXPECT_LT(ledger.PredictionDebt[0], 0);
    EXPECT_EQ(ledger.PredictionRepay[0], 0);
    EXPECT_EQ(ledger.ContactCorrection[0], 0);
    EXPECT_NE(ledger.PredictionFlags & static_cast<std::uint32_t>(PredictionFlag::DebtUnrepaid), 0U);
}

TEST(MotionContract, MotionStepKeepsItsFrozenLayout)
{
    EXPECT_EQ(sizeof(MotionStep), 20U);
    EXPECT_EQ(offsetof(MotionStep, AppliedPlanId), 4U);
    EXPECT_EQ(offsetof(MotionStep, ReleasedAnchorMask), 12U);
}

TEST(MotionScheduler, LeaseExpiryReleasesPlannedAnchors)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.ReplanIntervalTicks = 8U;
    config.PlanHorizonTicks = 12U;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    ASSERT_TRUE(scheduler.CommitPlan(MakeDraft(0U, 1U, Meters(0.0F)), 0U));
    const std::uint32_t plannedMask{MakeDrivePlanView(scheduler.GetCommittedPlan()).LimbMask};
    ASSERT_EQ(plannedMask, 0x3U);

    // The window is [1, 13); tick 13 has no applied plan and must release its anchors.
    const MotionStep expired{scheduler.BeginTick(13U)};
    EXPECT_NE(expired.LeaseExpired, 0U);
    EXPECT_EQ(expired.TickKind, PlanTickKind::Replan);
    EXPECT_EQ(expired.ReleasedAnchorMask, plannedMask);
    EXPECT_TRUE(HasMotionEvent(expired.Flags, MotionEvent::LeaseExpired));
    EXPECT_TRUE(HasMotionEvent(expired.Flags, MotionEvent::AnchorsReleased));
    EXPECT_EQ(scheduler.GetLedger().ReleasedAnchorMask, plannedMask);
    EXPECT_FALSE(scheduler.HasAppliedPlan());
    EXPECT_EQ(scheduler.GetDrivePlanView().LimbMask, 0U);
}

TEST(MotionScheduler, TeleportReleasesEveryAnchor)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    ASSERT_TRUE(scheduler.CommitPlan(MakeDraft(0U, 1U, Meters(0.0F)), 0U));

    const MotionStep lease{scheduler.BeginTick(1U)};
    const MotionQuery query{MakeQuery(1U, &scheduler.GetAppliedPlan(), lease.TickKind, true)};
    (void)scheduler.Predict(query);
    const MotionLedgerState& ledger{
        scheduler.Reconcile(query, MakeReport(1U, ContactState::Swing, ContactState::Swing))};
    EXPECT_EQ(ledger.ReleasedAnchorMask, MotionAllLimbsMask);
    EXPECT_TRUE(HasMotionEvent(ledger.Flags, MotionEvent::AnchorsReleased));
}

TEST(MotionScheduler, RefreshThatMovesAnInForceWindowIsAChange)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    ASSERT_TRUE(scheduler.CommitPlan(MakeDraft(0U, 1U, Meters(0.0F)), 0U));
    const std::uint32_t firstId{scheduler.GetCommittedPlan().PlanId};
    const std::uint32_t firstEpoch{scheduler.GetCommittedPlan().PhaseEpoch};

    (void)scheduler.BeginTick(8U);
    ContactPlan moved{MakeDraft(8U, 1U, Meters(0.0F))};
    HoldWindows(moved, scheduler.GetCommittedPlan());
    // Extend limb 0's release tick into the overlapping applied span; limb 1 stays held.
    moved.Limbs[0].PlantTick = 0U;
    moved.Limbs[0].ReleaseTick = 13U;
    ASSERT_TRUE(scheduler.CommitPlan(moved, 8U));
    EXPECT_NE(scheduler.GetCommittedPlan().PlanId, firstId);
    EXPECT_EQ(scheduler.GetCommittedPlan().PhaseEpoch, firstEpoch + 1U);
    EXPECT_EQ(scheduler.GetLedger().ReleasedAnchorMask, 0x1U);
}

TEST(MotionScheduler, DrivePlanViewFollowsTheAppliedPlan)
{
    MotionScheduler scheduler{};
    MotionSchedulerConfig config{MakeMotionSchedulerConfig()};
    config.ReplanIntervalTicks = 4U;
    config.PlanHorizonTicks = 12U;
    scheduler.SetConfig(config);
    (void)scheduler.BeginTick(0U);
    EXPECT_EQ(scheduler.GetDrivePlanView().PlanId, 0U);
    ASSERT_TRUE(scheduler.CommitPlan(MakeDraft(0U, 1U, Meters(0.0F)), 0U));
    EXPECT_EQ(scheduler.GetDrivePlanView().PlanId, 0U);  // the committed plan starts next tick

    const MotionStep lease{scheduler.BeginTick(1U)};
    ASSERT_EQ(lease.TickKind, PlanTickKind::Lease);
    const DrivePlanView& view{scheduler.GetDrivePlanView()};
    EXPECT_EQ(view.PlanId, scheduler.GetCommittedPlan().PlanId);
    EXPECT_EQ(view.ValidFrom, scheduler.GetCommittedPlan().PlanValidFrom);
    EXPECT_EQ(view.ValidTo, scheduler.GetCommittedPlan().PlanValidTo);
    EXPECT_EQ(view.LimbMask, 0x3U);
    EXPECT_EQ(view.PlantTick[0], scheduler.GetCommittedPlan().Limbs[0].PlantTick);
    EXPECT_EQ(view.ReleaseTick[1], scheduler.GetCommittedPlan().Limbs[1].ReleaseTick);
    EXPECT_EQ(ValidateDrivePlanView(view), ContractError::None);

    ASSERT_TRUE(scheduler.CarryLease(1U));
    EXPECT_EQ(scheduler.GetDrivePlanView().ValidTo, scheduler.GetCommittedPlan().PlanValidTo);
    EXPECT_EQ(ValidateDrivePlanView(scheduler.GetDrivePlanView()), ContractError::None);
}

TEST(MotionScheduler, InvalidReportFallsBackWithoutPlanCommitEvent)
{
    MotionScheduler scheduler{};
    scheduler.SetConfig(MakeMotionSchedulerConfig());
    (void)scheduler.BeginTick(0U);
    const MotionQuery query{MakeQuery(0U, nullptr, PlanTickKind::Replan)};
    (void)scheduler.Predict(query);
    MotionReport invalid{MakeReport(0U, ContactState::Swing, ContactState::Swing)};
    invalid.LimbCount = MaxMotionLimbs + 1U;
    const MotionLedgerState& ledger{scheduler.Reconcile(query, invalid)};
    EXPECT_TRUE(HasPredictionFlag(ledger.PredictionFlags, PredictionFlag::Fallback));
    EXPECT_TRUE(HasMotionEvent(ledger.Flags, MotionEvent::PredictionFallback));
    EXPECT_FALSE(HasMotionEvent(ledger.Flags, MotionEvent::PlanCommitted));
}
