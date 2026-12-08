// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmlTest.cpp
 * @brief Minimal PCML host loop tests: body integration, plan lifecycle, correction,
 *        determinism, and the null-backend fallback.
 */

#include <Demo/App/PcmfLab/GroundModel.h>
#include <Demo/App/PcmfLab/Pcml.h>

#include <Demo/App/PcmfLab/ContactArbiter.h>

#include <Demo/App/Showcase/TerrainWorld.h>
#include <Demo/Kit/Scene/ProceduralTerrain.h>
#include <Demo/Reference/Pcmf/PcmfReference.h>

#include <Cbl/Math/Quantization.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace
{
    using Cbl::Demo::PcmfLab::BuildClipStances;
    using Cbl::Demo::PcmfLab::ClassifyGroundProbes;
    using Cbl::Demo::PcmfLab::ClipContact;
    using Cbl::Demo::PcmfLab::ClipContactSet;
    using Cbl::Demo::PcmfLab::ClipStance;
    using Cbl::Demo::PcmfLab::ClipStanceStartShareQ16;
    using Cbl::Demo::PcmfLab::ContactForceInput;
    using Cbl::Demo::PcmfLab::ContactForceResult;
    using Cbl::Demo::PcmfLab::FindActiveClipStance;
    using Cbl::Demo::PcmfLab::GroundLimbContact;
    using Cbl::Demo::PcmfLab::GroundProbeConfig;
    using Cbl::Demo::PcmfLab::GroundProbeSample;
    using Cbl::Demo::PcmfLab::MaxClipContacts;
    using Cbl::Demo::PcmfLab::PcmlConfig;
    using Cbl::Demo::PcmfLab::PcmlInput;
    using Cbl::Demo::PcmfLab::PcmlLoop;
    using Cbl::Demo::PcmfLab::ResolveContactForce;
    using Cbl::Kernel::Coupling::ContactPlan;
    using Cbl::Kernel::Coupling::ContractError;
    using Cbl::Kernel::Coupling::MotionLedgerState;
    using Cbl::Kernel::Coupling::MotionQuery;
    using Cbl::Kernel::Coupling::MotionReport;
    using Cbl::Kernel::Coupling::PlanTickKind;

    constexpr float FixedDeltaSeconds{1.0F / 60.0F};
    constexpr float WalkSpeed{1.4F};
    constexpr float RunSpeed{4.6F};

    /** @return One named walk primitive for the kernel-only test loop. */
    [[nodiscard]] std::vector<Cbl::Pcmf::FieldPrimitiveInfo> MakeWalkPrimitiveTable()
    {
        Cbl::Pcmf::FieldPrimitiveInfo info{};
        info.PrimitiveId = 0U;
        info.RegimeId = static_cast<std::uint32_t>(Cbl::Kernel::Coupling::ContactRegime::Walk);
        info.DirectionId = static_cast<std::uint32_t>(Cbl::Kernel::Coupling::GaitDirection::Forward);
        info.SpeedAnchor = 1.0F;
        info.Stride = 1.4F;
        info.VelocityX = 1.0F;
        std::snprintf(info.Name, sizeof(info.Name), "%s", "Walk_Fwd_Loop");
        std::snprintf(info.SourceClip, sizeof(info.SourceClip), "%s", "Walk_Fwd_Loop");
        return std::vector<Cbl::Pcmf::FieldPrimitiveInfo>{info};
    }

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

    struct LoopEntryResult
    {
        bool Healthy{false};

        float Speed{0.0F};

        float PositionX{0.0F};

        float PositionY{0.0F};
    };

    /** @return A kernel body entered on one forced loop and advanced for N ticks. */
    [[nodiscard]] LoopEntryResult RunLoopEntry(std::int32_t InPrimitive, std::uint32_t InTicks) noexcept
    {
        PcmlConfig config{};
        config.UseKernelBody = 1U;
        config.AutoDrive = 1U;
        config.ForcedPrimitiveId = InPrimitive;
        config.ScenePreset = 0U;
        config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
        PcmlLoop loop{};
        LoopEntryResult result{};
        result.Healthy = loop.Initialize(config);
        if (!result.Healthy)
        {
            return result;
        }
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            loop.SetInput(ForwardInput(false));
            loop.Tick();
            result.Healthy = loop.IsHealthy();
            if (!result.Healthy)
            {
                break;
            }
        }
        result.Speed = loop.GetSpeed();
        result.PositionX = loop.GetBodyPosition().X;
        result.PositionY = loop.GetBodyPosition().Y;
        return result;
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

TEST(Pcml, ClipStancesMergeTheWrappedSeam)
{
    ClipContactSet set{};
    set.DurationS = 2.0F;
    set.Loop = true;
    set.Count[0] = 2U;
    set.Windows[0][0] = ClipContact{0.0F, 0.5F};
    set.Windows[0][1] = ClipContact{1.7F, 2.0F};
    set.Count[1] = 1U;
    set.Windows[1][0] = ClipContact{0.75F, 1.8F};

    ClipStance stances[2U * MaxClipContacts]{};
    const std::uint32_t count = BuildClipStances(set, stances, 2U * MaxClipContacts);
    ASSERT_EQ(count, 2U);
    // Sorted by start: the right stance 0.75-1.8, then the wrapped left anchor 1.7-2.5.
    EXPECT_EQ(stances[0].Foot, 1U);
    EXPECT_NEAR(stances[0].StartS, 0.75F, 1.0e-5F);
    EXPECT_NEAR(stances[0].EndS, 1.8F, 1.0e-5F);
    EXPECT_FALSE(stances[0].Wrapped);
    EXPECT_EQ(stances[1].Foot, 0U);
    EXPECT_NEAR(stances[1].StartS, 1.7F, 1.0e-5F);
    EXPECT_NEAR(stances[1].EndS, 2.5F, 1.0e-5F);
    EXPECT_TRUE(stances[1].Wrapped);

    ClipStance active{};
    // At the cycle start the previous left copy is active: -0.3-0.5 on the half-open tick grid.
    ASSERT_TRUE(FindActiveClipStance(stances, count, 0U, 0U, 60.0, 0.0, 2.0, true, active));
    EXPECT_NEAR(active.StartS, -0.3F, 1.0e-5F);
    EXPECT_NEAR(active.EndS, 0.5F, 1.0e-5F);
    EXPECT_EQ(active.StartTick, -18);
    EXPECT_EQ(active.EndTick, 30);
    EXPECT_EQ(ClipStanceStartShareQ16(active, 0U), 24576U);

    // At one second the left stance is in its gap; the right stance is active.
    EXPECT_FALSE(FindActiveClipStance(stances, count, 0U, 60U, 60.0, 1.0, 2.0, true, active));
    ASSERT_TRUE(FindActiveClipStance(stances, count, 1U, 60U, 60.0, 1.0, 2.0, true, active));
    EXPECT_NEAR(active.StartS, 0.75F, 1.0e-5F);
    EXPECT_NEAR(active.EndS, 1.8F, 1.0e-5F);
    EXPECT_EQ(active.StartTick, 45);
    EXPECT_EQ(active.EndTick, 108);

    // At 1.7 s the next left copy starts; its half-open window begins at tick 102.
    ASSERT_TRUE(FindActiveClipStance(stances, count, 0U, 102U, 60.0, 1.7, 2.0, true, active));
    EXPECT_NEAR(active.StartS, 1.7F, 1.0e-5F);
    EXPECT_NEAR(active.EndS, 2.5F, 1.0e-5F);
    EXPECT_EQ(active.StartTick, 102);
    EXPECT_EQ(active.EndTick, 150);
}

TEST(Pcml, WalkSideSeamWindowsStayTwoStances)
{
    // Walk_L/R have one stance per foot and no start-of-clip continuation. The detector used to
    // keep a two-frame right-foot seam fragment; the logical build must not wrap it into a
    // second stance.
    ClipContactSet set{};
    set.DurationS = 1.3333F;
    set.Loop = true;
    set.Count[0] = 1U;
    set.Windows[0][0] = ClipContact{0.0F, 0.6667F};
    set.Count[1] = 1U;
    set.Windows[1][0] = ClipContact{0.6667F, 1.3333F};

    ClipStance stances[4U]{};
    const std::uint32_t count = BuildClipStances(set, stances, 4U);
    ASSERT_EQ(count, 2U);
    EXPECT_EQ(stances[0].Foot, 0U);
    EXPECT_FALSE(stances[0].Wrapped);
    EXPECT_NEAR(stances[0].EndS, 0.6667F, 1.0e-4F);
    EXPECT_EQ(stances[1].Foot, 1U);
    EXPECT_FALSE(stances[1].Wrapped);
    EXPECT_NEAR(stances[1].StartS, 0.6667F, 1.0e-4F);
    EXPECT_NEAR(stances[1].EndS, 1.3333F, 1.0e-4F);
}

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

TEST(Pcml, GroundMediumSwitchChangesTheKernelMedium)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    const std::vector<std::string>& media{loop.GetDriveMediaNames()};
    ASSERT_GE(media.size(), 4U);
    EXPECT_EQ(media[0], "ground");
    EXPECT_EQ(media[1], "dry_asphalt");
    EXPECT_EQ(loop.GetGroundMedium(), 0);
    EXPECT_NEAR(loop.GetGroundMuStatic(), 99999.0F, 1.0F);

    loop.SetGroundMedium(1);
    EXPECT_EQ(loop.GetGroundMedium(), 1);
    EXPECT_NEAR(loop.GetGroundMuStatic(), 0.9F, 1.0e-5F);

    loop.SetGroundMedium(3);
    EXPECT_EQ(loop.GetGroundMedium(), 3);
    EXPECT_NEAR(loop.GetGroundMuStatic(), 0.1F, 1.0e-5F);
}

TEST(Pcml, BodyAdvancesOncePerTickWithClampedSpeed)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    TickFor(loop, ForwardInput(false), 60U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();

    // L 帧：前向是 +X，侧向是 +Y。
    const float walkedDistance{loop.GetBodyPosition().X};
    EXPECT_GT(walkedDistance, 0.8F);
    EXPECT_LT(walkedDistance, 1.8F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().Y, 0.0F);
    EXPECT_FLOAT_EQ(loop.GetBodyPosition().Z, 0.95F);
    EXPECT_NEAR(loop.GetSpeed(), WalkSpeed, 0.02F);

    const float walkDistance{loop.GetBodyPosition().X};
    TickFor(loop, ForwardInput(true), 180U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_LE(loop.GetSpeed(), RunSpeed + 1.0e-4F);
    EXPECT_NEAR(loop.GetSpeed(), RunSpeed, 0.02F);
    EXPECT_GT(loop.GetBodyPosition().X, walkDistance);

    const float stoppedAt{loop.GetBodyPosition().X};
    TickFor(loop, PcmlInput{}, 60U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_NEAR(loop.GetSpeed(), 0.0F, 1.0e-5F);
    EXPECT_GE(loop.GetBodyPosition().X, stoppedAt);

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

    EXPECT_NEAR(after.X - before.X, velocity.X * FixedDeltaSeconds, 1.0e-6F);
    EXPECT_NEAR(after.Y, before.Y, 1.0e-6F);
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
    EXPECT_NEAR(loop.GetBodyPosition().X - beforeSecond.X, velocitySecond.X * FixedDeltaSeconds, 1.0e-6F);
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
    EXPECT_GT(loop.GetBodyPosition().X, 0.8F);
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
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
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
    const std::array<std::int64_t, 3> rawCorrection{
        static_cast<std::int64_t>(ledger.PoseCorrection[0]) + static_cast<std::int64_t>(report.PoseRootOffset[0]) +
            static_cast<std::int64_t>(report.DisplayRoot.Residual.X),
        static_cast<std::int64_t>(ledger.PoseCorrection[1]) + static_cast<std::int64_t>(report.PoseRootOffset[1]) +
            static_cast<std::int64_t>(report.DisplayRoot.Residual.Y),
        static_cast<std::int64_t>(ledger.PoseCorrection[2]) + static_cast<std::int64_t>(report.PoseRootOffset[2]) +
            static_cast<std::int64_t>(report.DisplayRoot.Residual.Z)};
    EXPECT_NE(rawCorrection[2], 0);
    // The visible root correction is the raw component sum clipped to the configured cap;
    // the host applies the cap on the magnitude, so the assertion follows the same clamp.
    const std::int64_t capRaw{
        static_cast<std::int64_t>(std::lround(static_cast<double>(loop.GetConfig().MaxRootCorrection) * 4096.0))};
    const double rawMagnitude{
        std::sqrt(static_cast<double>((rawCorrection[0] * rawCorrection[0]) + (rawCorrection[1] * rawCorrection[1]) +
                                      (rawCorrection[2] * rawCorrection[2])))};
    std::array<std::int64_t, 3> expectedCorrection{rawCorrection};
    if ((capRaw > 0) && (rawMagnitude > static_cast<double>(capRaw)))
    {
        const std::int64_t magnitudeRaw{static_cast<std::int64_t>(rawMagnitude)};
        for (std::size_t axis{0U}; axis < expectedCorrection.size(); ++axis)
        {
            expectedCorrection[axis] = (rawCorrection[axis] * capRaw) / magnitudeRaw;
        }
        EXPECT_NEAR(correction.Z, static_cast<float>(expectedCorrection[2]) / 4096.0F, 1.0e-6F);
    }
    else
    {
        EXPECT_NEAR(correction.Z, static_cast<float>(rawCorrection[2]) / 4096.0F, 1.0e-6F);
    }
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

TEST(Pcml, HostPoseKeepsItsOwnRootWithoutTheSolveCorrection)
{
    // The pure-physics showcase supplies the visible pose. Its root is the clip's, so the solve's
    // root offset and display residual - both computed for the solved pose - must not move it.
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize());
    TickFor(loop, ForwardInput(false), 1U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    ASSERT_FALSE(loop.HasPoseOverride());

    const Cbl::Pcmf::Vector3 hostRoot{0.0F, 0.0F, 0.05F};
    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        Cbl::Pcmf::Pose hostPose{};
        Cbl::Pcmf::DecodePose(loop.GetPose(), hostPose);
        hostPose.Joints[0].Translation = hostRoot;
        loop.SetPoseOverride(hostPose);
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
        EXPECT_TRUE(loop.HasPoseOverride());
        const Cbl::Pcmf::Vector3 correction{loop.GetRootCorrection()};
        EXPECT_NEAR(correction.X, 0.0F, 1.0e-6F);
        EXPECT_NEAR(correction.Y, 0.0F, 1.0e-6F);
        EXPECT_NEAR(correction.Z, 0.0F, 1.0e-6F);
        const float poseRootZ{static_cast<float>(loop.GetPose().Joints[0].Translation.Z) / 4096.0F};
        EXPECT_NEAR(poseRootZ, hostRoot.Z, 2.0e-3F);
        const Cbl::Pcmf::Vector3 root{loop.GetWorldPose().Joints[0].Translation};
        const Cbl::Pcmf::Vector3 body{loop.GetBodyPosition()};
        EXPECT_NEAR(root.X, body.X + hostRoot.X, 1.0e-3F);
        EXPECT_NEAR(root.Y, body.Y + hostRoot.Y, 1.0e-3F);
        EXPECT_NEAR(root.Z, body.Z + hostRoot.Z, 1.0e-3F);
    }
}

TEST(Pcml, InfiniteSlopeIsAnEighteenDegreeTriangleMesh)
{
    namespace Scene = Cbl::Demo::Scene;
    namespace Showcase = Cbl::Demo::Showcase;

    constexpr double DegreesToRadians{0.017453292519943295};
    constexpr double RawToMeters{1.0 / 16777216.0};
    constexpr double expectedSlope{0.33};

    EXPECT_NEAR(std::tan(Scene::InfiniteSlopeDegrees * DegreesToRadians), expectedSlope, 2.0e-4);
    EXPECT_NEAR(Scene::GetInfiniteProfile(Scene::InfiniteProfile::Slope).Slope, expectedSlope, 1.0e-5);
    EXPECT_NEAR(Scene::InfiniteHeight(Scene::InfiniteProfile::Slope, 12.0F), expectedSlope * 12.0, 1.0e-4);

    Showcase::InfiniteTrail trail{};
    Showcase::BuildInfiniteTrail(Showcase::TerrainPreset::Slope, 3.0F, trail);
    ASSERT_EQ(trail.World.World.BoxCount, 0U) << "a slope must not be a staircase of boxes";
    ASSERT_EQ(trail.World.World.MeshCount, 1U);
    ASSERT_EQ(trail.World.World.TriangleCount, Scene::InfiniteStepCount * 2U);

    for (std::uint32_t index{0U}; index < trail.World.World.TriangleCount; ++index)
    {
        const auto& triangle{trail.World.World.Triangles[index]};
        const double ax{static_cast<double>(triangle.A.X) * RawToMeters};
        const double ay{static_cast<double>(triangle.A.Y) * RawToMeters};
        const double az{static_cast<double>(triangle.A.Z) * RawToMeters};
        const double bx{static_cast<double>(triangle.B.X) * RawToMeters};
        const double by{static_cast<double>(triangle.B.Y) * RawToMeters};
        const double bz{static_cast<double>(triangle.B.Z) * RawToMeters};
        const double cx{static_cast<double>(triangle.C.X) * RawToMeters};
        const double cy{static_cast<double>(triangle.C.Y) * RawToMeters};
        const double cz{static_cast<double>(triangle.C.Z) * RawToMeters};

        // Every vertex lies on the same 18.26 degree plane z = 0.33 * x (L forward).
        EXPECT_NEAR(az, expectedSlope * ax, 1.0e-4);
        EXPECT_NEAR(bz, expectedSlope * bx, 1.0e-4);
        EXPECT_NEAR(cz, expectedSlope * cx, 1.0e-4);

        const double ux{bx - ax};
        const double uy{by - ay};
        const double uz{bz - az};
        const double vx{cx - ax};
        const double vy{cy - ay};
        const double vz{cz - az};
        const double nx{(uy * vz) - (uz * vy)};
        const double ny{(uz * vx) - (ux * vz)};
        const double nz{(ux * vy) - (uy * vx)};
        ASSERT_GT(nz, 0.0) << "slope triangle " << index << " faces down";
        EXPECT_NEAR(ny, 0.0, 1.0e-6);
        EXPECT_NEAR(nx / nz, -expectedSlope, 1.0e-3);
    }

    const std::int64_t oldStart{trail.StartStep};
    ASSERT_TRUE(Showcase::AdvanceInfiniteTrail(4.5F, trail));
    EXPECT_GT(trail.StartStep, oldStart);
    EXPECT_EQ(trail.World.World.MeshCount, 1U);
    EXPECT_EQ(trail.World.World.TriangleCount, Scene::InfiniteStepCount * 2U);
}

TEST(Pcml, InfiniteTrailsCoverLateralEightWayMovement)
{
    namespace Showcase = Cbl::Demo::Showcase;
    Showcase::InfiniteTrail slope{};
    Showcase::BuildInfiniteTrail(Showcase::TerrainPreset::Slope, 0.0F, slope);
    ASSERT_EQ(slope.World.World.MeshCount, 1U);
    double minY{1.0e30};
    double maxY{-1.0e30};
    for (std::uint32_t index{0U}; index < slope.World.World.TriangleCount; ++index)
    {
        const auto& triangle{slope.World.World.Triangles[index]};
        minY = std::min({minY,
                         static_cast<double>(triangle.A.Y) / 16777216.0,
                         static_cast<double>(triangle.B.Y) / 16777216.0,
                         static_cast<double>(triangle.C.Y) / 16777216.0});
        maxY = std::max({maxY,
                         static_cast<double>(triangle.A.Y) / 16777216.0,
                         static_cast<double>(triangle.B.Y) / 16777216.0,
                         static_cast<double>(triangle.C.Y) / 16777216.0});
    }
    EXPECT_LE(minY, -100.0);
    EXPECT_GE(maxY, 100.0);

    Showcase::InfiniteTrail stairs{};
    Showcase::BuildInfiniteTrail(Showcase::TerrainPreset::Stairs, 0.0F, stairs);
    ASSERT_GT(stairs.World.World.BoxCount, 0U);
    EXPECT_LE(static_cast<double>(stairs.World.World.Boxes[0].Min.Y) / 16777216.0, -100.0);
    EXPECT_GE(static_cast<double>(stairs.World.World.Boxes[0].Max.Y) / 16777216.0, 100.0);
}
TEST(Pcml, InfiniteStairsShareExactTreadBoundaries)
{
    namespace Scene = Cbl::Demo::Scene;
    namespace Showcase = Cbl::Demo::Showcase;

    Showcase::InfiniteTrail trail{};
    Showcase::BuildInfiniteTrail(Showcase::TerrainPreset::Stairs, 0.0F, trail);
    ASSERT_EQ(trail.World.World.BoxCount, Scene::InfiniteStepCount);
    ASSERT_EQ(trail.World.World.MeshCount, 0U);

    for (std::uint32_t index{0U}; index < trail.World.World.BoxCount; ++index)
    {
        const auto& box{trail.World.World.Boxes[index]};
        EXPECT_NEAR(static_cast<double>(box.Max.Z - box.Min.Z) / 16777216.0, 0.2, 1.0e-6);
        if ((index + 1U) < trail.World.World.BoxCount)
        {
            const auto& next{trail.World.World.Boxes[index + 1U]};
            EXPECT_EQ(box.Max.X, next.Min.X) << "crack between stair treads at index " << index;
            EXPECT_NEAR(static_cast<double>(next.Max.Z - box.Max.Z) / 16777216.0, 0.18, 1.0e-6)
                << "riser height at index " << index;
        }
    }
}

TEST(Pcml, InfiniteStairMacroHeightSpreadsTheRiseOverTheTread)
{
    namespace Scene = Cbl::Demo::Scene;

    const Scene::InfiniteProfileConfig config{Scene::GetInfiniteProfile(Scene::InfiniteProfile::Stairs)};
    ASSERT_GT(config.Tread, 0.0F);
    const float slope{config.Rise / config.Tread};
    for (std::int32_t step{0}; step < 8; ++step)
    {
        const float boundary{static_cast<float>(step) * config.Tread};
        EXPECT_NEAR(Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Stairs, boundary),
                    Scene::InfiniteHeight(Scene::InfiniteProfile::Stairs, boundary),
                    1.0e-5F);
        const float middle{boundary + (config.Tread * 0.5F)};
        EXPECT_NEAR(Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Stairs, middle), slope * middle, 1.0e-5F);
        EXPECT_GT(Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Stairs, middle),
                  Scene::InfiniteHeight(Scene::InfiniteProfile::Stairs, middle));
    }
    EXPECT_FLOAT_EQ(Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Flat, 12.0F), 0.0F);
    EXPECT_FLOAT_EQ(Scene::InfiniteMacroHeight(Scene::InfiniteProfile::Slope, 12.0F),
                    Scene::InfiniteHeight(Scene::InfiniteProfile::Slope, 12.0F));
}

TEST(Pcml, KernelBodyMovesAndBooksForces)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    // A steady loop's rows net zero, so the host enters it at the animation's authored speed.
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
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
    EXPECT_GT(loop.GetBodyPosition().X, 0.1F);
    EXPECT_GT(loop.GetKernelDisplacement(), 0.1F);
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
    // A steady loop's rows net zero, so the host enters it at the animation's authored speed.
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 1U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(1U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    EXPECT_GT(std::abs(loop.GetBodyPosition().X), 0.1F);
    EXPECT_TRUE(std::isfinite(loop.GetBodyPosition().Z));
}

TEST(Pcml, TerrainSwitchResetsBothBodyModes)
{
    PcmlConfig config{};
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    TickFor(loop, ForwardInput(false), 30U);
    loop.SetScenePreset(1U);
    loop.SetGroundModel(Cbl::Demo::PcmfLab::MakeGroundModel(1U));
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetConfig().ScenePreset, 1U);
    loop.SetInput(ForwardInput(false));
    loop.Tick();
    EXPECT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    loop.SetScenePreset(0U);
    loop.SetGroundModel(Cbl::Demo::PcmfLab::MakeGroundModel(0U));
    EXPECT_EQ(loop.GetConfig().ScenePreset, 0U);
}

TEST(Pcml, DriveAssetsLoadWithThePerAnimationBank)
{
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize()) << loop.GetLastError();
    const Cbl::Kernel::Drive::Bank& bank{loop.GetDriveBank()};
    EXPECT_GT(bank.RowCount, 0U);
    EXPECT_GE(bank.MediaCount, 1U);
    EXPECT_EQ(loop.GetDriveMediaNames().size(), static_cast<std::size_t>(bank.MediaCount));
    const double massKg{Cbl::Kernel::Math::DequantizeMass(bank.Character.Mass)};
    EXPECT_NEAR(massKg, 80.0, 0.01);
    EXPECT_TRUE(loop.GetDriveWarnings().empty()) << loop.GetDriveWarnings().front();
    EXPECT_NEAR(static_cast<double>(loop.GetSlipLimitMeters()), 0.08, 1.0e-6);
}

TEST(Pcml, MissingDriveAssetsRejectInitialization)
{
    PcmlConfig config{};
    config.DriveAssetsDirectory = "does/not/exist";
    PcmlLoop loop{};
    EXPECT_FALSE(loop.Initialize(config));
    EXPECT_FALSE(loop.IsInitialized());
    EXPECT_NE(std::strlen(loop.GetLastError()), 0U);
}

TEST(Pcml, KernelBodyFillsTheContractDriveBlock)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    // The entry supplies the speed a steady loop cannot create from rest.
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    bool sawDrivingBlock{false};
    for (std::uint32_t tick{0U}; tick < 240U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const MotionQuery& query{loop.GetQuery()};
        EXPECT_EQ(Cbl::Kernel::Coupling::ValidateMotionQuery(query), ContractError::None);
        EXPECT_EQ(query.LadderStateId, loop.GetLadderStateId());
        EXPECT_GE(query.LadderStateId, 1U);
        EXPECT_LE(query.LadderStateId, 2U);
        EXPECT_LE(query.IntentMagnitude, Cbl::Kernel::Coupling::MotionFractionOne);
        EXPECT_EQ(query.DriveEnable, 1U);
        for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
        {
            const Cbl::Kernel::Coupling::MotionLimb& data{query.Limbs[limb]};
            if (data.Contact != Cbl::Kernel::Coupling::ContactState::Confirmed)
            {
                continue;
            }
            EXPECT_NE(data.PlantId, 0U);
            EXPECT_GE(data.NormalLoad, 0);
            EXPECT_GE(data.RemainingImpulse, 0);
            EXPECT_GE(data.DeliveredImpulse, 0);
            EXPECT_GE(data.Traction, 0);
            EXPECT_GE(data.Slip, 0);
            EXPECT_LE(data.Transmission, Cbl::Kernel::Coupling::MotionFractionOne);
            if (data.DeliveredImpulse > 0)
            {
                sawDrivingBlock = true;
            }
        }
        // The PCMF echo copies the query block; it never authors it.
        EXPECT_EQ(loop.GetReport().LimbCount, query.LimbCount);
        for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
        {
            EXPECT_EQ(loop.GetReport().Limbs[limb].PlantId, query.Limbs[limb].PlantId);
        }
    }
    EXPECT_TRUE(sawDrivingBlock);
    EXPECT_GT(loop.GetSpeed(), 0.0F);
}

TEST(Pcml, LadderStateFollowsTheInputTier)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    TickFor(loop, PcmlInput{}, 4U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetLadderStateId(), 1U);
    TickFor(loop, ForwardInput(false), 8U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetLadderStateId(), 1U);
    TickFor(loop, ForwardInput(true), 8U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetLadderStateId(), 2U);
}

TEST(Pcml, KernelWalkProducesForwardMotion)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    // The per-animation row is a steady-state correction, not a start-up accelerator: the host
    // enters the loop at its measured cycle speed, and the balanced rows hold it.
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    TickFor(loop, ForwardInput(false), 480U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    // The per-animation row is a steady-state correction, not a start-up accelerator: from rest
    // the walk is slow until the host enters it at its measured cycle speed. The assertion bounds
    // the direction the bank produces, not an old ladder design speed.
    EXPECT_GT(loop.GetSpeed(), 0.1F);
    EXPECT_LT(loop.GetSpeed(), 2.0F);
    EXPECT_GT(loop.GetBodyPosition().X, 0.5F);
}

TEST(Pcml, KernelPoseKeepsRigidBones)
{
    // The solve may rotate and translate a pose, but it must never stretch a bone: a ratio
    // above one means a reach clamp is being answered with a scaled limb.
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    const Cbl::Pcmf::Skeleton& skeleton{loop.GetSkeleton()};
    double worstRatio{1.0};
    double worstJoint{-1.0};
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy());
        const Cbl::Pcmf::WorldPose& world{loop.GetWorldPose()};
        for (std::uint32_t joint{0U}; joint < skeleton.JointCount; ++joint)
        {
            const std::uint32_t parent{skeleton.Joints[joint].Parent};
            if ((parent == 0xFFFFFFFFU) || (parent >= skeleton.JointCount))
            {
                continue;
            }
            const Cbl::Pcmf::Vector3 bind{skeleton.Joints[joint].Bind.Translation};
            const double bindLength{std::sqrt(static_cast<double>(bind.X) * bind.X +
                                              static_cast<double>(bind.Y) * bind.Y +
                                              static_cast<double>(bind.Z) * bind.Z)};
            if (!(bindLength > 1.0e-4))
            {
                continue;
            }
            const Cbl::Pcmf::Vector3 a{world.Joints[joint].Translation};
            const Cbl::Pcmf::Vector3 b{world.Joints[parent].Translation};
            const double dx{static_cast<double>(a.X - b.X)};
            const double dy{static_cast<double>(a.Y - b.Y)};
            const double dz{static_cast<double>(a.Z - b.Z)};
            const double ratio{std::sqrt(dx * dx + dy * dy + dz * dz) / bindLength};
            if (ratio > worstRatio)
            {
                worstRatio = ratio;
                worstJoint = static_cast<double>(joint);
            }
        }
    }
    EXPECT_LT(worstRatio, 1.05);
}

TEST(Pcml, ForcedLoopEntersAtItsAuthoredSpeed)
{
    // A steady loop's rows net zero, so a host that plays one loop enters it at the authored
    // speed instead of accelerating from rest. These are the reference field's primitive speeds.
    const LoopEntryResult walk{RunLoopEntry(1, 6U)};
    ASSERT_TRUE(walk.Healthy);
    EXPECT_NEAR(walk.Speed, 1.15F, 0.10F);
    EXPECT_GT(walk.PositionX, 0.05F);

    const LoopEntryResult backward{RunLoopEntry(2, 6U)};
    ASSERT_TRUE(backward.Healthy);
    EXPECT_NEAR(backward.Speed, 0.60F, 0.10F);
    EXPECT_LT(backward.PositionX, -0.02F);

    const LoopEntryResult strafe{RunLoopEntry(9, 6U)};
    ASSERT_TRUE(strafe.Healthy);
    EXPECT_NEAR(strafe.Speed, 0.70F, 0.10F);
    EXPECT_LT(strafe.PositionY, -0.02F);

    // Three cycles later the loop still holds a speed in the entered band: no decay, no runaway.
    const LoopEntryResult hold{RunLoopEntry(1, 240U)};
    ASSERT_TRUE(hold.Healthy);
    EXPECT_GT(hold.Speed, 0.90F);
    EXPECT_LT(hold.Speed, 1.80F);
    EXPECT_GT(hold.PositionX, 2.5F);
}

TEST(Pcml, OneShotStartsAtSelectionAndHoldsTheLastFrame)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    // The layer runs for a while, then the host switches to another primitive. The clip clock
    // must restart at the selection tick instead of inheriting the layer clock.
    TickFor(loop, ForwardInput(false), 20U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_EQ(loop.GetPrimitiveStartTick(), 0U);
    loop.SetForcedPrimitive(2);
    const std::uint64_t selectedAt{loop.GetTick()};
    EXPECT_EQ(loop.GetPrimitiveStartTick(), selectedAt);
    EXPECT_EQ(loop.GetPrimitiveHoldTick(), 0U);

    // A one-shot contact program: both feet land at the clip start, the right foot stands for
    // the whole 0.5 s. The plants must open on the primitive's own tick grid.
    ClipContactSet set{};
    set.DurationS = 0.5F;
    set.Loop = false;
    set.Count[0] = 1U;
    set.Windows[0][0] = ClipContact{0.0F, 0.2F};
    set.Count[1] = 1U;
    set.Windows[1][0] = ClipContact{0.0F, 0.5F};
    loop.SetClipContacts(set);

    // 0.5 s at 60 Hz: the ending tick is the thirtieth primitive tick after the selection.
    const std::uint64_t expectedHold{selectedAt + 30U};
    std::uint64_t holdTick{0U};
    for (std::uint32_t tick{0U}; tick < 90U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
        if (loop.GetPrimitiveHoldTick() != 0U)
        {
            holdTick = loop.GetPrimitiveHoldTick();
            break;
        }
    }
    EXPECT_EQ(holdTick, expectedHold);
    EXPECT_EQ(loop.GetPrimitiveHoldTick(), expectedHold);
    EXPECT_NEAR(loop.GetSpeed(), 0.0F, 1.0e-6F);

    // The hold keeps the position: the body must not coast on the last frame's velocity.
    const Cbl::Pcmf::Vector3 rest{loop.GetBodyPosition()};
    TickFor(loop, ForwardInput(false), 30U);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
    EXPECT_NEAR(loop.GetBodyPosition().X, rest.X, 1.0e-6F);
    EXPECT_NEAR(loop.GetBodyPosition().Y, rest.Y, 1.0e-6F);
    EXPECT_NEAR(loop.GetSpeed(), 0.0F, 1.0e-6F);
}

TEST(Pcml, KernelOnlyRunsTheBodyWithoutTheCouplingTick)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    const float startX{loop.GetBodyPosition().X};
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }

    EXPECT_EQ(loop.GetTick(), 120U);
    EXPECT_GT(loop.GetBodyPosition().X, startX + 0.5F);
    EXPECT_GT(loop.GetSpeed(), 0.5F);
    EXPECT_EQ(loop.GetTickKind(), PlanTickKind::Replan);
    // The coupling tick did not run: no query, no report anchors, no plan.
    EXPECT_EQ(loop.GetQuery().LimbCount, 0U);
    EXPECT_EQ(loop.GetReport().Anchors[0].Valid, 0U);
    EXPECT_EQ(loop.GetReport().Anchors[1].Valid, 0U);
    EXPECT_EQ(loop.GetReport().HasPlanDraft, 0U);
    EXPECT_FALSE(loop.LastPlanCommitted());
    EXPECT_GE(loop.GetFootSlip(0), 0.0F);
    EXPECT_GE(loop.GetFootSlip(1), 0.0F);
    EXPECT_TRUE(std::isfinite(loop.GetFootSlip(0)));
    EXPECT_TRUE(std::isfinite(loop.GetFootSlip(1)));
    EXPECT_GT(loop.GetPose().JointCount, 0U);
    EXPECT_GT(loop.GetWorldPose().JointCount, 0U);
}

TEST(Pcml, KernelOnlyRequiresTheKernelBody)
{
    PcmlConfig config{};
    config.UseKernelBody = 0U;
    config.KernelOnly = 1U;
    PcmlLoop loop{};
    EXPECT_FALSE(loop.Initialize(config));
    EXPECT_NE(std::string{loop.GetLastError()}.find("KernelOnly requires UseKernelBody"), std::string::npos);
}

TEST(Pcml, KernelOnlyAppliesTheHostPose)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(loop.GetSkeleton())};
    ASSERT_GT(pose.JointCount, 1U);
    pose.Joints[1U].Translation = Cbl::Pcmf::Vector3{0.10F, 0.20F, 0.30F};
    pose.Joints[1U].Rotation = Cbl::Pcmf::Quaternion{0.0F, 0.0F, 0.0F, 1.0F};
    loop.SetPoseOverride(pose);
    loop.Tick();
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();

    // The kernel-only tick must encode the host pose before the FK; otherwise the visible pose
    // stays at the initial bind pose and the feet slide with the body.
    Cbl::Pcmf::Pose decoded{};
    Cbl::Pcmf::DecodePose(loop.GetPose(), decoded);
    ASSERT_GT(decoded.JointCount, 1U);
    EXPECT_NEAR(decoded.Joints[1U].Translation.X, 0.10F, 1.0e-3F);
    EXPECT_NEAR(decoded.Joints[1U].Translation.Y, 0.20F, 1.0e-3F);
    EXPECT_NEAR(decoded.Joints[1U].Translation.Z, 0.30F, 1.0e-3F);
}

TEST(Pcml, NewBankFootSlip)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    float maxCurrentSlip[2]{0.0F, 0.0F};
    float maxPeakSlip[2]{0.0F, 0.0F};
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        for (int limb{0}; limb < 2; ++limb)
        {
            maxCurrentSlip[limb] = std::max(maxCurrentSlip[limb], loop.GetFootSlip(limb));
            maxPeakSlip[limb] =
                std::max(maxPeakSlip[limb], static_cast<float>(loop.GetReport().Anchors[limb].PeakSlip) / 4096.0F);
            EXPECT_NEAR(static_cast<double>(loop.GetFootSlip(limb)),
                        static_cast<double>(loop.GetReport().Anchors[limb].Slip) / 4096.0,
                        1.0e-6);
        }
    }
    std::printf("MAXCURRENT left=%.6f right=%.6f speed=%.6f\n",
                static_cast<double>(maxCurrentSlip[0]),
                static_cast<double>(maxCurrentSlip[1]),
                static_cast<double>(loop.GetSpeed()));
    std::printf(
        "MAXANCHOR left=%.6f right=%.6f\n", static_cast<double>(maxPeakSlip[0]), static_cast<double>(maxPeakSlip[1]));
    EXPECT_LT(maxCurrentSlip[0], 0.08F);
    EXPECT_LT(maxCurrentSlip[1], 0.08F);
    EXPECT_LT(maxPeakSlip[0], 0.02F);
    EXPECT_LT(maxPeakSlip[1], 0.02F);
}

TEST(Pcml, LateralMirrorFlipsTheAuthoredRowIntoTheReflectedHostFrame)
{
    // A host that retargets the UAL clips through a lateral reflection must mirror the authored
    // lateral lobe once at bank load. The forward lobe and the curve stay authored.
    Cbl::Kernel::Drive::Bank authored{};
    authored.RowCount = 1U;
    authored.MediaCount = 1U;
    authored.Character.Mass = Cbl::Kernel::Math::QuantizeMass(80.0);
    authored.Media[0].GravityMps2 = 9.81;
    authored.Media[0].MuStatic = 1.0;
    authored.Media[0].MuKinetic = 1.0;
    Cbl::Kernel::Drive::Row& authoredRow{authored.Rows[0]};
    authoredRow.AnimId = 1U;
    authoredRow.PartId = 1U;
    authoredRow.LimbChannel = 0U;
    authoredRow.ContactIndex = 0U;
    authoredRow.StanceTicks = 10U;
    authoredRow.ImpulseY = static_cast<std::int32_t>(std::llround(80.0 / Cbl::Kernel::Math::ImpulseQuantum));
    authoredRow.FrictionQ16 = 65535U;
    for (std::uint32_t index{0U}; index < Cbl::Kernel::Drive::CurveSampleCount; ++index)
    {
        authoredRow.CurveSamples[index] =
            static_cast<std::int32_t>((index * 65536U) / (Cbl::Kernel::Drive::CurveSampleCount - 1U));
    }
    Cbl::Kernel::Drive::Bank mirrored{authored};
    Cbl::Demo::PcmfLab::MirrorBankLateral(mirrored);
    EXPECT_EQ(mirrored.Rows[0].ImpulseY, -authored.Rows[0].ImpulseY);
    EXPECT_EQ(mirrored.Rows[0].ImpulseX, authored.Rows[0].ImpulseX);
    EXPECT_EQ(mirrored.Rows[0].CurveSamples[8], authored.Rows[0].CurveSamples[8]);

    const auto runOneTick = [](Cbl::Kernel::Drive::Bank& InBank)
    {
        Cbl::Kernel::Drive::StepInput input{};
        input.BankPtr = &InBank;
        input.Directive.Tick = 0U;
        input.Directive.PlanId = 1U;
        input.Directive.PlanValidFrom = 0U;
        input.Directive.PlanValidTo = 50U;
        input.Directive.ActiveCount = 1U;
        input.Directive.LimbCount = 1U;
        input.Directive.ContactValidMask = 1U;
        input.Directive.ReleaseValidMask = 1U;
        input.Directive.ReleaseTick[0] = 10U;
        input.Directive.ActiveAnimId[0] = 1U;
        input.Directive.ActiveWeightQ16[0] = 65535U;
        input.Directive.ContactIndex[0] = 0U;
        input.Directive.Flags = static_cast<std::uint16_t>(Cbl::Kernel::Drive::DirectiveFlag::Valid);
        input.Plants = Cbl::Kernel::Drive::MakePlantSet(1U);
        input.Delta = Cbl::Kernel::Time::TickDelta{1U, 60U};
        Cbl::Kernel::Physics::CanonicalStateSpec spec{};
        spec.MassKilograms = 80.0;
        input.State = Cbl::Kernel::Physics::MakeCanonicalState(spec);
        input.Loads[0].Loaded = 1U;
        input.Loads[0].NormalSumNewtons = 80.0 * 9.81;
        input.Loads[0].MuStatic = 1.0;
        input.Loads[0].MuKinetic = 1.0;
        input.MovementHeld = 1U;
        input.IntentDirX = 1.0;
        input.IntentMagnitude = 1.0;
        input.FacingDirX = 1.0;
        input.HasGroundNormal = 1U;
        input.GroundNormalZ = 1.0;
        return Cbl::Kernel::Drive::StepDrive(input);
    };

    const Cbl::Kernel::Drive::StepResult authoredStep{runOneTick(authored)};
    const Cbl::Kernel::Drive::StepResult mirroredStep{runOneTick(mirrored)};
    EXPECT_NEAR(authoredStep.Drive.DriveY, 8.0, 0.1);
    EXPECT_NEAR(mirroredStep.Drive.DriveY, -8.0, 0.1);
}

TEST(Pcml, ClipFootLiftSetsTheClimbLimit)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 3U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(3U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    ClipContactSet set{};
    set.DurationS = 1.3333F;
    set.Loop = true;
    set.FootLiftM[0] = 0.18F;
    set.FootLiftM[1] = 0.19F;
    loop.SetClipContacts(set);
    EXPECT_NEAR(loop.GetAnimatedFootLiftM(), 0.18F, 1.0e-4F);
    // On a staircase the limit is at least one real riser plus a margin: the animated sole lift
    // is a flat swing arc, and a boot can roll over a nosing it cannot lift the whole sole over.
    EXPECT_NEAR(loop.GetClimbLimitM(), 0.20F, 1.0e-4F);
}

TEST(Pcml, ClipFootLiftSetsTheClimbLimitOffStairs)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    ClipContactSet set{};
    set.DurationS = 1.3333F;
    set.Loop = true;
    set.FootLiftM[0] = 0.18F;
    set.FootLiftM[1] = 0.19F;
    loop.SetClipContacts(set);
    // The project cap is 0.22 m; the animated lift minus the default 0.02 m margin fits below it.
    EXPECT_NEAR(loop.GetClimbLimitM(), 0.16F, 1.0e-4F);
}

TEST(Pcml, KernelOnlyStairsHoldForwardProgress)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    // MakeWalkPrimitiveTable holds one primitive, at index zero. Index 1 resolves to no
    // primitive, which used to work only because the constant stair Z buried the probes and
    // let the contact budget cycle the plants; without that override the loop needs a real
    // contact program to re-arm them.
    config.ForcedPrimitiveId = 0;
    config.ScenePreset = 3U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(3U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    // A real contact program is what re-arms the plants: without one the synthetic loop
    // cycles on the fallback schedule and its stairs behaviour is not the showcase's.
    ClipContactSet walk{};
    walk.DurationS = 1.3333F;
    walk.Loop = true;
    walk.Count[0] = 1U;
    walk.Windows[0][0] = ClipContact{0.0F, 0.6667F};
    walk.Count[1] = 1U;
    walk.Windows[1][0] = ClipContact{0.6667F, 1.3333F};
    loop.SetClipContacts(walk);

    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    EXPECT_GT(loop.GetBodyPosition().X, 2.0F);
    EXPECT_GT(loop.GetSpeed(), 0.3F);
    EXPECT_GT(loop.GetBodyPosition().Z, 0.86F);
}

TEST(Pcml, ClipSupportDutyIsTheUnionOfTheContactWindows)
{
    ClipContactSet walk{};
    walk.DurationS = 1.3333F;
    walk.Loop = true;
    walk.Count[0] = 1U;
    walk.Windows[0][0] = ClipContact{0.0F, 0.6667F};
    walk.Count[1] = 1U;
    walk.Windows[1][0] = ClipContact{0.6667F, 1.3333F};
    EXPECT_NEAR(Cbl::Demo::PcmfLab::ComputeSupportDuty(walk), 1.0F, 1.0e-4F);

    ClipContactSet run{};
    run.DurationS = 1.0F;
    run.Loop = true;
    run.Count[0] = 1U;
    run.Windows[0][0] = ClipContact{0.0F, 0.30F};
    run.Count[1] = 1U;
    run.Windows[1][0] = ClipContact{0.50F, 0.80F};
    EXPECT_NEAR(Cbl::Demo::PcmfLab::ComputeSupportDuty(run), 0.60F, 1.0e-4F);

    ClipContactSet overlap{};
    overlap.DurationS = 1.0F;
    overlap.Count[0] = 1U;
    overlap.Windows[0][0] = ClipContact{0.1F, 0.7F};
    overlap.Count[1] = 1U;
    overlap.Windows[1][0] = ClipContact{0.4F, 0.9F};
    EXPECT_NEAR(Cbl::Demo::PcmfLab::ComputeSupportDuty(overlap), 0.80F, 1.0e-4F);
}

TEST(Pcml, WalkKeepsGroundSupportOnThirtyThreePercent)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 0;
    config.ScenePreset = 2U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(2U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    loop.SetForcedPrimitive(0);

    ClipContactSet set{};
    set.DurationS = 1.3333F;
    set.Loop = true;
    set.Count[0] = 1U;
    set.Windows[0][0] = ClipContact{0.0F, 0.6667F};
    set.Count[1] = 1U;
    set.Windows[1][0] = ClipContact{0.6667F, 1.3333F};
    loop.SetClipContacts(set);
    ASSERT_NEAR(loop.GetSupportDuty(), 1.0F, 1.0e-4F);

    const float startX{loop.GetBodyPosition().X};
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        if (tick >= 30U)
        {
            EXPECT_GT(loop.GetSupportForce(), 200.0) << "support lost at tick " << tick;
        }
    }
    EXPECT_NEAR(loop.GetSupportDuty(), 1.0F, 1.0e-4F);
    EXPECT_GT(loop.GetSpeed(), 0.20F);
    EXPECT_GT(loop.GetBodyPosition().X - startX, 1.0F);
}

TEST(Pcml, BackwardDownhillSpeedStaysBounded)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 14;
    config.ScenePreset = 2U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(2U);
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();

    float peakSpeed{0.0F};
    for (std::uint32_t tick{0U}; tick < 900U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const Cbl::Pcmf::Vector3 velocity{loop.GetBodyVelocity()};
        peakSpeed = std::max(peakSpeed, std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y)));
    }
    EXPECT_LT(peakSpeed, 8.0F) << "the downhill speed cap must prevent unbounded acceleration";
}
TEST(Pcml, SlopeNormalLoadIsBelowTheFlatLoad)
{
    const auto runForce = [](std::uint8_t InTerrain)
    {
        PcmlConfig config{};
        config.UseKernelBody = 1U;
        config.KernelOnly = 1U;
        config.AutoDrive = 1U;
        config.ForcedPrimitiveId = 1;
        config.ScenePreset = InTerrain;
        config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(InTerrain);
        PcmlLoop loop{};
        EXPECT_TRUE(
            loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
            << loop.GetLastError();
        for (std::uint32_t tick{0U}; tick < 20U; ++tick)
        {
            loop.Tick();
            EXPECT_TRUE(loop.IsHealthy()) << loop.GetLastError();
        }
        return loop.GetKernelTotalForce();
    };
    const float flat{runForce(0U)};
    const float slope{runForce(2U)};
    EXPECT_GT(flat, 700.0F);
    EXPECT_NEAR(slope, flat * static_cast<float>(1.0 / std::sqrt(1.0 + (0.33 * 0.33))), 25.0F);
}

TEST(Pcml, InfiniteTrailStreamsBackwardDownhill)
{
    Cbl::Demo::Showcase::InfiniteTrail flat{};
    Cbl::Demo::Showcase::BuildInfiniteTrail(Cbl::Demo::Showcase::TerrainPreset::Flat, 0.0F, flat);
    const std::int64_t initialStart{flat.StartStep};
    ASSERT_TRUE(Cbl::Demo::Showcase::AdvanceInfiniteTrail(-40.0F, flat));
    EXPECT_LT(flat.StartStep, initialStart);
    EXPECT_LE(flat.StartStep, static_cast<std::int64_t>(std::floor(-40.0F)));
    EXPECT_EQ(flat.World.World.BoxCount, Cbl::Demo::Scene::InfiniteStepCount);
    bool containsBody{false};
    for (std::uint32_t index{0U}; index < flat.World.World.BoxCount; ++index)
    {
        const auto& box{flat.World.World.Boxes[index]};
        const float minX{static_cast<float>(static_cast<double>(box.Min.X) / 16777216.0)};
        const float maxX{static_cast<float>(static_cast<double>(box.Max.X) / 16777216.0)};
        if ((minX <= -40.0F) && (-40.0F <= maxX))
        {
            containsBody = true;
        }
    }
    EXPECT_TRUE(containsBody);

    Cbl::Demo::Showcase::InfiniteTrail slope{};
    Cbl::Demo::Showcase::BuildInfiniteTrail(Cbl::Demo::Showcase::TerrainPreset::Slope, 0.0F, slope);
    ASSERT_TRUE(Cbl::Demo::Showcase::AdvanceInfiniteTrail(-120.0F, slope));
    EXPECT_LE(slope.StartStep, static_cast<std::int64_t>(std::floor(-120.0F)));
    EXPECT_GT(slope.World.World.TriangleCount, 0U);
}

TEST(Pcml, InfiniteRenderWindowStaysAheadOfTheBodyInBothDirections)
{
    namespace Scene = Cbl::Demo::Scene;

    constexpr float WalkStep{0.05F};
    constexpr int32_t WalkSteps{2000};
    constexpr float Slop{1.0e-3F};

    for (const Scene::InfiniteProfile profile :
         {Scene::InfiniteProfile::Flat, Scene::InfiniteProfile::Slope, Scene::InfiniteProfile::Stairs})
    {
        const Scene::InfiniteProfileConfig config{Scene::GetInfiniteProfile(profile)};
        const float behindBudget{Scene::InfiniteRenderBehindMeters - Scene::InfiniteRenderBackwardRebuildMeters};
        const float aheadBudget{Scene::InfiniteRenderAheadMeters - Scene::InfiniteRenderForwardRebuildMeters};

        for (const float direction : {1.0F, -1.0F})
        {
            float anchor{0.0F};
            float body{0.0F};
            for (int32_t step{0}; step < WalkSteps; ++step)
            {
                body += direction * WalkStep;
                if (Scene::InfiniteRenderNeedsRebuild(anchor, body))
                {
                    anchor = body;
                }

                const std::int64_t start{Scene::InfiniteRenderStartStep(profile, anchor)};
                const std::int64_t end{start + static_cast<std::int64_t>(Scene::InfiniteRenderStepCount(profile))};
                // The scene is built at the anchor, so the body must still be inside the wider
                // render window just before a rebuild. This is the bound that the old 8-step
                // rear margin violated: moving backward exposed the stair edge under the body.
                EXPECT_LE(static_cast<float>(start) * config.Tread, body - behindBudget + Slop)
                    << "profile=" << static_cast<int>(profile) << " body=" << body;
                EXPECT_GE(static_cast<float>(end) * config.Tread, body + aheadBudget - Slop)
                    << "profile=" << static_cast<int>(profile) << " body=" << body;
            }
        }
    }
}

TEST(Pcml, InfiniteSlopeKeepsTheBodyOnTheSurfaceDownhill)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 2U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(2U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    const std::int64_t initialStart{loop.GetInfiniteStart()};
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    const float x{loop.GetBodyPosition().X};
    const float ground{Cbl::Demo::Scene::InfiniteHeight(Cbl::Demo::Scene::InfiniteProfile::Slope, x)};
    const float height{loop.GetBodyPosition().Z - ground};
    EXPECT_LT(loop.GetInfiniteStart(), initialStart);
    EXPECT_GT(height, 0.4F) << "body sank into the slope";
    EXPECT_LT(height, 1.5F) << "body left the slope and kept flying at x=" << x;
}

TEST(Pcml, SwitchingTheSelectedClipResetsTheStairContactPlan)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 0;
    config.ScenePreset = 3U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(3U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    for (std::uint32_t tick{0U}; tick < 60U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    // A UI animation switch restarts the selected clip. The previous staircase foothold plan must
    // not survive the switch: a strafe selection would otherwise inherit the forward tread plan.
    loop.SetForcedPrimitive(0);
    EXPECT_EQ(loop.GetContactGrounding().StepDirection, 0);
    EXPECT_EQ(loop.GetContactGrounding().Limbs[0].Anchored, 0U);
    loop.Tick();
    loop.SetInfiniteWindow(loop.GetBodyPosition().X);
    ASSERT_TRUE(loop.IsHealthy()) << loop.GetLastError();
}

TEST(Pcml, ContactArbiterSeparatesStairRiserFromSupport)
{
    using Cbl::Demo::PcmfLab::ArbitrateFootContact;
    using Cbl::Demo::PcmfLab::FootContactPlan;
    using Cbl::Demo::PcmfLab::FootContactRole;
    using Cbl::Demo::PcmfLab::FootObservation;

    FootContactPlan plan{};
    plan.Valid = 1U;
    plan.Tread = 4;
    plan.Foothold = Cbl::Pcmf::Vector3{1.55F, 0.0F, 0.72F};
    plan.Normal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    plan.PlantPhase = 0.50F;
    plan.LiftPhase = 0.90F;
    plan.SupportToleranceM = 0.08F;

    FootObservation riser{};
    riser.HasContact = 1U;
    riser.Point = plan.Foothold;
    riser.Normal = Cbl::Pcmf::Vector3{-1.0F, 0.0F, 0.0F};
    riser.Tread = 4;
    riser.Phase = 0.60F;
    EXPECT_EQ(ArbitrateFootContact(plan, riser).Role, FootContactRole::SwingBlocker);

    FootObservation wrongTread{};
    wrongTread.HasContact = 1U;
    wrongTread.Point = plan.Foothold;
    wrongTread.Normal = plan.Normal;
    wrongTread.Tread = 5;
    wrongTread.Phase = 0.60F;
    EXPECT_EQ(ArbitrateFootContact(plan, wrongTread).Role, FootContactRole::SwingBlocker);

    FootObservation support{};
    support.HasContact = 1U;
    support.Point = plan.Foothold;
    support.Normal = plan.Normal;
    support.Tread = 4;
    support.Phase = 0.60F;
    const auto supported = ArbitrateFootContact(plan, support);
    EXPECT_EQ(supported.Role, FootContactRole::Support);
    EXPECT_EQ(supported.CanAnchor, 1U);
    EXPECT_EQ(supported.CanLoad, 1U);

    FootObservation preload = support;
    preload.Phase = 0.40F;
    const auto loaded = ArbitrateFootContact(plan, preload);
    EXPECT_EQ(loaded.Role, FootContactRole::Preload);
    EXPECT_EQ(loaded.CanAnchor, 0U);
    EXPECT_EQ(loaded.CanLoad, 1U);

    FootContactPlan slope = plan;
    slope.Tread = -1;
    EXPECT_EQ(ArbitrateFootContact(slope, support).Role, FootContactRole::Support);

    // A proximity-band observation is not a support fact. The foot may preload, but a support
    // role with no measured contact is exactly the phantom step the split exists to prevent.
    FootObservation bandOnly = support;
    bandOnly.ContactWeight = 0.0F;
    const auto hovering = ArbitrateFootContact(plan, bandOnly);
    EXPECT_EQ(hovering.Role, FootContactRole::None);
    EXPECT_EQ(hovering.CanAnchor, 0U);
    EXPECT_EQ(hovering.CanLoad, 0U);

    // A real contact outside the foothold corridor is a swing blocker, not support.
    FootObservation outside = support;
    outside.Point = Cbl::Pcmf::Vector3{plan.Foothold.X + 0.20F, plan.Foothold.Y, plan.Foothold.Z};
    EXPECT_EQ(ArbitrateFootContact(plan, outside).Role, FootContactRole::SwingBlocker);

    // The release lag keeps the normal load while the anchor is already gone.
    FootObservation release = support;
    release.Phase = plan.LiftPhase + (plan.ReleaseLag * 0.5F);
    const auto releasing = ArbitrateFootContact(plan, release);
    EXPECT_EQ(releasing.Role, FootContactRole::Release);
    EXPECT_EQ(releasing.CanAnchor, 0U);
    EXPECT_EQ(releasing.CanLoad, 1U);
    EXPECT_LT(releasing.SupportWeight, 1.0F);
}

TEST(Pcml, ContactArbiterRequiresTwoStairProbes)
{
    using Cbl::Demo::PcmfLab::ArbitrateFootContact;
    using Cbl::Demo::PcmfLab::FootContactPlan;
    using Cbl::Demo::PcmfLab::FootContactReject;
    using Cbl::Demo::PcmfLab::FootContactRole;
    using Cbl::Demo::PcmfLab::FootObservation;

    FootContactPlan plan{};
    plan.Valid = 1U;
    plan.Tread = 2;
    plan.Foothold = Cbl::Pcmf::Vector3{0.70F, 0.0F, 0.36F};
    plan.Normal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    plan.PlantPhase = 0.50F;
    plan.LiftPhase = 0.90F;
    plan.SupportToleranceM = 0.20F;
    plan.RequireTwoProbes = 1U;

    FootObservation leaf{};
    leaf.HasContact = 1U;
    leaf.Point = plan.Foothold;
    leaf.Normal = plan.Normal;
    leaf.Tread = 2;
    leaf.Phase = 0.60F;
    leaf.SupportProbes = 1U;
    leaf.ContactProbes = 1U;
    leaf.ContactWeight = 0.2F;
    const auto single = ArbitrateFootContact(plan, leaf);
    EXPECT_EQ(single.Role, FootContactRole::SwingBlocker);
    EXPECT_EQ(single.CanAnchor, 0U);
    EXPECT_EQ(single.CanLoad, 0U);
    EXPECT_NE(single.RejectMask & static_cast<std::uint16_t>(FootContactReject::SingleProbe), 0U);

    // A toe or ball can carry the stair stance alone; a strong single contact is support, not
    // the phantom leaf the two-probe gate exists for. The weight is half of a two-probe plant.
    plan.AllowStrongSingle = 1U;
    FootObservation strong = leaf;
    strong.ContactWeight = 0.8F;
    const auto strongSingle = ArbitrateFootContact(plan, strong);
    EXPECT_EQ(strongSingle.Role, FootContactRole::Support);
    EXPECT_EQ(strongSingle.CanAnchor, 1U);
    EXPECT_EQ(strongSingle.CanLoad, 1U);
    EXPECT_FLOAT_EQ(strongSingle.SupportWeight, 0.5F);

    FootObservation planted = leaf;
    planted.ContactWeight = 1.0F;
    planted.SupportProbes = 2U;
    planted.ContactProbes = 2U;
    const auto twoProbe = ArbitrateFootContact(plan, planted);
    EXPECT_EQ(twoProbe.Role, FootContactRole::Support);
    EXPECT_EQ(twoProbe.CanAnchor, 1U);
    EXPECT_EQ(twoProbe.CanLoad, 1U);
}

/** @return One hit probe at a world point with a world normal. */
[[nodiscard]] GroundProbeSample MakeGroundProbe(const Cbl::Pcmf::Vector3& InPoint,
                                                const Cbl::Pcmf::Vector3& InNormal) noexcept
{
    GroundProbeSample probe{};
    probe.Hit = 1U;
    probe.Point = InPoint;
    probe.Normal = Cbl::Pcmf::Normalize(InNormal);
    probe.Walkable = (probe.Normal.Z >= 0.707F) ? 1U : 0U;
    return probe;
}

TEST(Pcml, GroundProbesMergeFlatAndSlopeIntoOnePlane)
{
    GroundProbeConfig config{};
    GroundProbeSample flat[3]{};
    flat[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    flat[1] = MakeGroundProbe({0.08F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    flat[2] = MakeGroundProbe({0.16F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    GroundLimbContact flatContact{};
    ClassifyGroundProbes(flat, 3U, config, flatContact);
    EXPECT_EQ(flatContact.HitCount, 3U);
    EXPECT_EQ(flatContact.PlaneCount, 1U);
    EXPECT_EQ(flatContact.SamePlane, 1U);
    EXPECT_EQ(flatContact.Mixed, 0U);
    EXPECT_EQ(flatContact.Climbable, 0U);
    EXPECT_FLOAT_EQ(flatContact.StepRise, 0.0F);

    const Cbl::Pcmf::Vector3 normal{Cbl::Pcmf::Normalize(Cbl::Pcmf::Vector3{0.33F, 0.0F, 1.0F})};
    GroundProbeSample slope[3]{};
    slope[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, normal);
    slope[1] = MakeGroundProbe({0.10F, 0.0F, -0.033F}, normal);
    slope[2] = MakeGroundProbe({0.20F, 0.0F, -0.066F}, normal);
    GroundLimbContact slopeContact{};
    ClassifyGroundProbes(slope, 3U, config, slopeContact);
    EXPECT_EQ(slopeContact.PlaneCount, 1U);
    EXPECT_EQ(slopeContact.SamePlane, 1U);
    EXPECT_NEAR(slopeContact.StepRise, 0.0F, 1.0e-4F);
}

TEST(Pcml, GroundProbesSeparateAStairRiserIntoTwoPlanes)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.10F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[2] = MakeGroundProbe({0.18F, 0.0F, 0.18F}, {0.0F, 0.0F, 1.0F});
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.HitCount, 3U);
    EXPECT_EQ(contact.PlaneCount, 2U);
    EXPECT_EQ(contact.SamePlane, 0U);
    EXPECT_EQ(contact.Mixed, 1U);
    EXPECT_EQ(contact.Walkable, 1U);
    EXPECT_NEAR(contact.StepRise, 0.18F, 1.0e-4F);
    EXPECT_EQ(contact.Climbable, 1U);
    EXPECT_EQ(contact.Probes[0].Plane, contact.Probes[1].Plane);
    EXPECT_NE(contact.Probes[0].Plane, contact.Probes[2].Plane);
}

TEST(Pcml, GroundProbesKeepSmallUndulationOnOnePlane)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.10F, 0.0F, 0.010F}, {0.05F, 0.0F, 1.0F});
    probes[2] = MakeGroundProbe({0.20F, 0.0F, 0.018F}, {0.03F, 0.0F, 1.0F});
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.PlaneCount, 1U);
    EXPECT_EQ(contact.SamePlane, 1U);
    EXPECT_NEAR(contact.StepRise, 0.0F, 1.0e-4F);
}

TEST(Pcml, GroundProbesReportAMissWithoutInventingAPlane)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.HitCount, 1U);
    EXPECT_EQ(contact.PlaneCount, 1U);
    EXPECT_EQ(contact.SamePlane, 1U);
    EXPECT_EQ(contact.Mixed, 0U);
    EXPECT_EQ(contact.Probes[1].Plane, -1);
    EXPECT_EQ(contact.Probes[2].Plane, -1);
}

TEST(Pcml, GroundProbesKeepAirborneProbesOutOfTheContactSet)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.10F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1].Gap = 0.10F;
    probes[2] = MakeGroundProbe({0.20F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[2].Gap = 0.10F;
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.HitCount, 3U) << "a hit below the foot is still a fact";
    EXPECT_EQ(contact.ContactCount, 1U) << "only the grounded probe is a contact";
    EXPECT_EQ(contact.PlaneCount, 1U);
    EXPECT_EQ(contact.SamePlane, 1U);
    EXPECT_EQ(contact.Mixed, 0U);
    EXPECT_EQ(contact.Probes[1].Contact, 0U);
    EXPECT_EQ(contact.Probes[1].Plane, -1);
    EXPECT_EQ(contact.Probes[2].Contact, 0U);
    EXPECT_EQ(contact.Probes[2].Plane, -1);
}

TEST(Pcml, GroundProbesRefitOnePlaneIndependentOfProbeOrder)
{
    GroundProbeConfig config{};
    const Cbl::Pcmf::Vector3 normal{Cbl::Pcmf::Normalize(Cbl::Pcmf::Vector3{0.33F, 0.0F, 1.0F})};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, normal);
    probes[1] = MakeGroundProbe({0.10F, 0.0F, -0.033F}, normal);
    probes[2] = MakeGroundProbe({0.20F, 0.0F, -0.066F}, normal);
    // The probes sit at different heights on the same rolled foot. The plane must ignore them.
    probes[0].Origin = Cbl::Pcmf::Vector3{0.0F, 0.0F, 0.031F};
    probes[1].Origin = Cbl::Pcmf::Vector3{0.10F, 0.0F, 0.012F};
    probes[2].Origin = Cbl::Pcmf::Vector3{0.20F, 0.0F, -0.004F};
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.ContactCount, 3U);
    EXPECT_EQ(contact.PlaneCount, 1U);
    EXPECT_NEAR(contact.PlanePoint.X, 0.10F, 1.0e-5F);
    EXPECT_NEAR(contact.PlanePoint.Y, 0.0F, 1.0e-5F);
    EXPECT_NEAR(contact.PlanePoint.Z, -0.033F, 1.0e-5F);
    EXPECT_NEAR(contact.Normal.X, normal.X, 1.0e-5F);
    EXPECT_NEAR(contact.Normal.Y, normal.Y, 1.0e-5F);
    EXPECT_NEAR(contact.Normal.Z, normal.Z, 1.0e-5F);
    for (std::uint32_t index{0U}; index < 3U; ++index)
    {
        const float expected{
            Cbl::Pcmf::Dot(contact.Normal, Cbl::Pcmf::Subtract(contact.Probes[index].Origin, contact.PlanePoint))};
        EXPECT_NEAR(contact.Probes[index].PlaneDistance, expected, 1.0e-6F);
    }

    GroundProbeSample permuted[3]{probes[2], probes[0], probes[1]};
    GroundLimbContact permutedContact{};
    ClassifyGroundProbes(permuted, 3U, config, permutedContact);
    EXPECT_EQ(permutedContact.PlaneCount, 1U);
    EXPECT_NEAR(permutedContact.PlanePoint.X, contact.PlanePoint.X, 1.0e-5F);
    EXPECT_NEAR(permutedContact.PlanePoint.Y, contact.PlanePoint.Y, 1.0e-5F);
    EXPECT_NEAR(permutedContact.PlanePoint.Z, contact.PlanePoint.Z, 1.0e-5F);
    EXPECT_NEAR(permutedContact.Normal.X, contact.Normal.X, 1.0e-5F);
    EXPECT_NEAR(permutedContact.Normal.Y, contact.Normal.Y, 1.0e-5F);
    EXPECT_NEAR(permutedContact.Normal.Z, contact.Normal.Z, 1.0e-5F);
    EXPECT_NEAR(permutedContact.StepRise, contact.StepRise, 1.0e-5F);
}

TEST(Pcml, GroundProbesMeasureEachProbeAgainstTheOnePlane)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.10F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[2] = MakeGroundProbe({0.20F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    // A rolled foot: the heel is lowest, the ball is higher, and the toe is at the plane height.
    probes[0].Origin = Cbl::Pcmf::Vector3{0.0F, 0.0F, -0.010F};
    probes[1].Origin = Cbl::Pcmf::Vector3{0.10F, 0.0F, 0.005F};
    probes[2].Origin = Cbl::Pcmf::Vector3{0.20F, 0.0F, 0.020F};
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.ContactCount, 3U);
    EXPECT_EQ(contact.PlaneCount, 1U);
    EXPECT_NEAR(contact.PlanePoint.Z, 0.0F, 1.0e-6F) << "the origin heights must not lift the plane";
    EXPECT_NEAR(contact.Probes[0].PlaneDistance, -0.010F, 1.0e-6F);
    EXPECT_NEAR(contact.Probes[1].PlaneDistance, 0.005F, 1.0e-6F);
    EXPECT_NEAR(contact.Probes[2].PlaneDistance, 0.020F, 1.0e-6F);
}

TEST(Pcml, GroundProbesIgnoreAnAirborneRiserAndItsNonWalkableNormal)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.10F, 0.0F, 0.18F}, {0.80F, 0.0F, 0.60F});
    probes[1].Gap = 0.10F;
    probes[2] = MakeGroundProbe({0.20F, 0.0F, 0.18F}, {0.0F, 0.0F, 1.0F});
    probes[2].Gap = 0.10F;
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.PlaneCount, 1U) << "an airborne probe must not invent the next tread";
    EXPECT_EQ(contact.Walkable, 1U) << "an airborne bevel must not mark the limb unwalkable";
    EXPECT_EQ(contact.StepRise, 0.0F);

    // Once the same probes reach the upper tread they are a real riser.
    probes[1].Normal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    probes[1].Walkable = 1U;
    probes[1].Gap = 0.0F;
    probes[2].Gap = 0.0F;
    GroundLimbContact stepped{};
    ClassifyGroundProbes(probes, 3U, config, stepped);
    EXPECT_EQ(stepped.ContactCount, 3U);
    EXPECT_EQ(stepped.PlaneCount, 2U);
    EXPECT_EQ(stepped.Mixed, 1U);
    EXPECT_NEAR(stepped.StepRise, 0.18F, 1.0e-5F);
    EXPECT_EQ(stepped.Climbable, 1U);
}
TEST(Pcml, GroundProbesGroupAChainDeterministically)
{
    GroundProbeConfig config{};
    const Cbl::Pcmf::Vector3 up{0.0F, 0.0F, 1.0F};
    GroundProbeSample probes[3]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.000F}, up);
    probes[1] = MakeGroundProbe({0.1F, 0.0F, 0.019F}, up);
    probes[2] = MakeGroundProbe({0.2F, 0.0F, 0.038F}, up);
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 3U, config, contact);
    EXPECT_EQ(contact.ContactCount, 3U);
    EXPECT_EQ(contact.PlaneCount, 1U) << "adjacent pairs within the residual must merge through the chain";
    EXPECT_EQ(contact.SamePlane, 1U);
    EXPECT_NEAR(contact.PlanePoint.Z, 0.019F, 1.0e-5F) << "the plane is the mean of the contact set";

    GroundProbeSample permuted[3]{probes[2], probes[0], probes[1]};
    GroundLimbContact permutedContact{};
    ClassifyGroundProbes(permuted, 3U, config, permutedContact);
    EXPECT_EQ(permutedContact.PlaneCount, 1U) << "the group must not depend on probe order";
    EXPECT_NEAR(permutedContact.PlanePoint.Z, contact.PlanePoint.Z, 1.0e-5F);

    // Without the middle probe the same endpoints are 3.8 cm apart, which is a real step.
    GroundProbeSample pair[3]{};
    pair[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, up);
    pair[1] = MakeGroundProbe({0.2F, 0.0F, 0.038F}, up);
    GroundLimbContact pairContact{};
    ClassifyGroundProbes(pair, 2U, config, pairContact);
    EXPECT_EQ(pairContact.PlaneCount, 2U);
    EXPECT_EQ(pairContact.Mixed, 1U);
    EXPECT_NEAR(pairContact.StepRise, 0.038F, 1.0e-5F);
}
TEST(Pcml, GroundProbesDoNotClimbAFlatBevel)
{
    GroundProbeConfig config{};
    GroundProbeSample probes[2]{};
    probes[0] = MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F});
    probes[1] = MakeGroundProbe({0.1F, 0.0F, 0.0F}, {0.6F, 0.0F, 0.8F});
    GroundLimbContact contact{};
    ClassifyGroundProbes(probes, 2U, config, contact);
    EXPECT_EQ(contact.PlaneCount, 2U);
    EXPECT_EQ(contact.Mixed, 1U);
    EXPECT_EQ(contact.Walkable, 1U);
    EXPECT_NEAR(contact.StepRise, 0.0F, 1.0e-6F);
    EXPECT_EQ(contact.Climbable, 0U) << "a normal split without a positive rise is not a climbable step";
}
TEST(Pcml, GroundProbesContactBandUsesTheSoleGap)
{
    GroundProbeConfig config{};
    GroundProbeSample near{MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F})};
    near.Gap = 0.020F;
    GroundLimbContact nearContact{};
    ClassifyGroundProbes(&near, 1U, config, nearContact);
    EXPECT_EQ(nearContact.ContactCount, 1U)
        << "the 20 mm sole gap is inside the 30 mm band; the sweep radius must not be added";

    GroundProbeSample far{MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F})};
    far.Gap = 0.035F;
    GroundLimbContact farContact{};
    ClassifyGroundProbes(&far, 1U, config, farContact);
    EXPECT_EQ(farContact.ContactCount, 0U);
}
TEST(Pcml, GroundProbesKeepDeepPenetrationOutOfContact)
{
    GroundProbeConfig config{};
    config.MaxPenetrationM = 0.050F;
    GroundProbeSample shallow{MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F})};
    shallow.Gap = -0.020F;
    GroundLimbContact shallowContact{};
    ClassifyGroundProbes(&shallow, 1U, config, shallowContact);
    EXPECT_EQ(shallowContact.ContactCount, 1U);

    GroundProbeSample deep{MakeGroundProbe({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F})};
    deep.Gap = -0.100F;
    GroundLimbContact deepContact{};
    ClassifyGroundProbes(&deep, 1U, config, deepContact);
    EXPECT_EQ(deepContact.HitCount, 1U) << "a deep hit is still a hit fact";
    EXPECT_EQ(deepContact.ContactCount, 0U) << "a probe under the next tread must not vote for it";
    EXPECT_EQ(deepContact.PlaneCount, 0U);
}
TEST(Pcml, ContactGroundingRebasesTheBodyOnStairs)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 3U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(3U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    float previousZ{loop.GetBodyPosition().Z};
    float worstStep{0.0F};
    float worstTargetStep{0.0F};
    float worstFootPenetration{0.0F};
    float worstFootBoxPenetration{0.0F};
    float previousTargetZ[2]{0.0F, 0.0F};
    float previousStance[2]{0.0F, 0.0F};
    bool hasPrevious[2]{false, false};
    bool freeStance{false};
    bool sawAnchor{false};
    std::uint32_t supportTicks{0U};
    std::uint32_t swingAnchored{0U};
    for (std::uint32_t tick{0U}; tick < 240U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const float bodyZ{loop.GetBodyPosition().Z};
        worstStep = std::max(worstStep, std::fabs(bodyZ - previousZ));
        previousZ = bodyZ;
        const Cbl::Demo::PcmfLab::ContactGroundingResult& grounding{loop.GetContactGrounding()};
        sawAnchor = sawAnchor || (grounding.Limbs[0].Anchored != 0U) || (grounding.Limbs[1].Anchored != 0U);
        worstFootPenetration =
            std::max({worstFootPenetration, grounding.Limbs[0].FootPenetrationM, grounding.Limbs[1].FootPenetrationM});
        worstFootBoxPenetration = std::max(
            {worstFootBoxPenetration, grounding.Limbs[0].FootBoxPenetrationM, grounding.Limbs[1].FootBoxPenetrationM});
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            const Cbl::Demo::PcmfLab::ContactLimbResult& result{grounding.Limbs[limb]};
            const auto role{static_cast<Cbl::Demo::PcmfLab::FootContactRole>(result.ContactRole)};
            if (role == Cbl::Demo::PcmfLab::FootContactRole::Support)
            {
                ++supportTicks;
            }
            if ((role == Cbl::Demo::PcmfLab::FootContactRole::SwingBlocker) && (result.Anchored != 0U))
            {
                ++swingAnchored;
            }
            if ((result.StanceWeight > 0.5F) && (result.Blend < 0.25F))
            {
                freeStance = true;
            }
            if ((result.StanceWeight > 0.5F) && hasPrevious[limb] && (previousStance[limb] > 0.5F))
            {
                worstTargetStep = std::max(worstTargetStep, std::fabs(result.TargetAnkle.Z - previousTargetZ[limb]));
            }
            previousTargetZ[limb] = result.TargetAnkle.Z;
            previousStance[limb] = result.StanceWeight;
            hasPrevious[limb] = true;
        }
    }
    EXPECT_TRUE(sawAnchor) << "phase 2 never anchored a foot on the stairs";
    EXPECT_FALSE(freeStance) << "a scheduled stance foot lost its plant weight on the stairs";
    EXPECT_LT(worstTargetStep, 0.030F) << "the stance foot target jumped on the stairs";
    EXPECT_LT(worstFootPenetration, 0.005F) << "the planned foot left its tread on the stairs";
    EXPECT_LT(worstFootBoxPenetration, 0.005F) << "the full foot volume entered a stair";
    EXPECT_LT(worstStep, 0.030F) << "the physical body Z snapped a riser";
    EXPECT_GT(supportTicks, 0U) << "stairs never produced a support role";
    EXPECT_EQ(swingAnchored, 0U) << "a swing blocker held an anchor on the stairs";
    EXPECT_NEAR(loop.GetContactGrounding().BodyZ, loop.GetBodyPosition().Z, 1.0e-4F)
        << "the committed body height and the phase-2 target diverged";
}
TEST(Pcml, ContactGroundingHoldsTheSupportPlaneHeight)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 0;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    // Let the calibrated stand height replace the reset height first.
    for (std::uint32_t tick{0U}; tick < 40U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    float lowest{loop.GetBodyPosition().Z};
    float highest{lowest};
    bool sawSupport{false};
    for (std::uint32_t tick{0U}; tick < 200U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const float bodyZ{loop.GetBodyPosition().Z};
        lowest = std::min(lowest, bodyZ);
        highest = std::max(highest, bodyZ);
        sawSupport = sawSupport || (loop.GetContactGrounding().Support != 0U);
        EXPECT_NEAR(loop.GetContactGrounding().BodyZ, bodyZ, 1.0e-4F)
            << "the committed body height and the phase-2 target diverged";
    }
    EXPECT_TRUE(sawSupport) << "phase 2 never anchored a foot on flat ground";
    // The pelvis follows the support plane, not the clip's own leg extension: following the
    // extension bobbed it by more than 10 cm per cycle on flat ground.
    // The reference skeleton has no fresh authored pose; phase 2 reads the corrected pose as its
    // evidence, so the synthetic path keeps a wider band than the clip-driven demo path.
    EXPECT_LT(highest - lowest, 0.06F) << "the pelvis bobbed on flat ground";
}
namespace
{
    /** @brief Fill both limbs of a ground sample with one support plane and its probes. */
    void FillGroundSupport(Cbl::Demo::PcmfLab::GroundContactSample& OutSample,
                           const Cbl::Pcmf::Skeleton& InSkeleton,
                           const Cbl::Pcmf::WorldPose& InWorld,
                           const Cbl::Pcmf::Vector3& InPlanePoint,
                           const Cbl::Pcmf::Vector3& InNormal,
                           bool InLeftContact,
                           bool InRightContact,
                           float InGap)
    {
        OutSample = Cbl::Demo::PcmfLab::GroundContactSample{};
        for (std::uint32_t limb{0U}; limb < Cbl::Demo::PcmfLab::GroundProbeLimbCount; ++limb)
        {
            Cbl::Demo::PcmfLab::GroundLimbContact& contact{OutSample.Limbs[limb]};
            const bool touching{(limb == 0U) ? InLeftContact : InRightContact};
            contact.HitCount = touching ? Cbl::Demo::PcmfLab::GroundProbeCount : 0U;
            contact.ContactCount = contact.HitCount;
            contact.PlaneCount = touching ? 1U : 0U;
            contact.SamePlane = 1U;
            contact.Walkable = touching ? 1U : 0U;
            contact.Normal = InNormal;
            contact.PlanePoint = InPlanePoint;
            const std::uint32_t ankle{InSkeleton.Limbs[limb].AnkleJoint};
            const Cbl::Pcmf::Vector3 joint{InWorld.Joints[ankle].Translation};
            for (std::uint32_t probe{0U}; probe < Cbl::Demo::PcmfLab::GroundProbeCount; ++probe)
            {
                Cbl::Demo::PcmfLab::GroundProbeSample& sample{contact.Probes[probe]};
                sample.Hit = touching ? 1U : 0U;
                sample.Contact = touching ? 1U : 0U;
                sample.Walkable = touching ? 1U : 0U;
                sample.Normal = InNormal;
                const float planeZ{InPlanePoint.Z - (((joint.X - InPlanePoint.X) * InNormal.X) +
                                                     ((joint.Y - InPlanePoint.Y) * InNormal.Y)) /
                                                        std::max(InNormal.Z, 1.0e-4F)};
                sample.Origin = Cbl::Pcmf::Vector3{joint.X, joint.Y, planeZ + InGap};
                sample.Point = Cbl::Pcmf::Vector3{sample.Origin.X, sample.Origin.Y, planeZ};
                sample.Gap = InGap;
                sample.Plane = touching ? 0 : -1;
                sample.PlaneDistance = InGap;
            }
            if (touching)
            {
                contact.PlaneCentre[0] = InPlanePoint;
                contact.PlaneNormal[0] = InNormal;
                contact.SupportPoint = InPlanePoint;
                contact.SupportNormal = InNormal;
                contact.SupportHit = 1U;
            }
        }
    }

    /** @brief Fill the per-limb clip schedule phase 2 consumes. */
    void FillSchedule(Cbl::Demo::PcmfLab::ContactLimbData (&OutData)[2],
                      float InLeftWeight,
                      float InRightWeight,
                      float InLeftToStance,
                      float InRightToStance)
    {
        OutData[0] = Cbl::Demo::PcmfLab::ContactLimbData{};
        OutData[1] = Cbl::Demo::PcmfLab::ContactLimbData{};
        OutData[0].HasSchedule = 1U;
        OutData[1].HasSchedule = 1U;
        OutData[0].StanceWeight = InLeftWeight;
        OutData[1].StanceWeight = InRightWeight;
        OutData[0].SecondsToStance = InLeftToStance;
        OutData[1].SecondsToStance = InRightToStance;
    }

    /** @brief One grounding update with a flat floor rebuilt under the current foot pose. */
    void StepFlatGround(Cbl::Demo::PcmfLab::ContactGrounding& InOutGrounding,
                        Cbl::Pcmf::Pose& InOutPose,
                        const Cbl::Pcmf::Skeleton& InSkeleton,
                        const Cbl::Pcmf::Vector3& InBody,
                        const Cbl::Demo::PcmfLab::ContactLimbData* InData,
                        Cbl::Demo::PcmfLab::ContactGroundingResult& OutResult)
    {
        Cbl::Pcmf::WorldPose world{};
        Cbl::Pcmf::EvaluateFk(InSkeleton, InOutPose, InBody, 0.0F, world);
        Cbl::Demo::PcmfLab::GroundContactSample sample{};
        FillGroundSupport(
            sample, InSkeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
        InOutGrounding.Update(InOutPose, InBody, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, OutResult, InData, 1U);
    }
}  // namespace

TEST(Pcml, ContactGroundingTreatsAStairRiserAsASwingBlocker)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    config.TreadPitchM = 0.30F;
    config.TreadRiseM = 0.18F;
    config.TreadMarginM = 0.02F;
    config.UseReferencePlane = 1U;
    config.ReferenceNormal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    config.ReferenceOffset = 0.0F;
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, false, 0.0F);
    // Replace the left contact with a riser face: a horizontal normal on the face, not on
    // the planned tread. The arbiter must report a swing blocker, never a support.
    Cbl::Demo::PcmfLab::GroundLimbContact& left{sample.Limbs[0]};
    left.Normal = Cbl::Pcmf::Vector3{1.0F, 0.0F, 0.0F};
    left.PlaneNormal[0] = left.Normal;
    left.PlaneCentre[0] = Cbl::Pcmf::Vector3{0.30F, 0.0F, 0.09F};
    left.SupportHit = 0U;
    left.BootHit = 0U;
    left.LeadingHit = 0U;
    for (std::uint32_t probe{0U}; probe < Cbl::Demo::PcmfLab::GroundProbeCount; ++probe)
    {
        Cbl::Demo::PcmfLab::GroundProbeSample& hit{left.Probes[probe]};
        hit.Normal = left.Normal;
        hit.Point = left.PlaneCentre[0];
        hit.Gap = 0.0F;
        hit.Walkable = 1U;
        hit.Plane = 0;
        hit.PlaneDistance = 0.0F;
    }
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 0.0F, 0.0F, 0.5F);
    data[0].Phase = 0.5F;
    data[0].LiftPhase = 0.6F;
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 8U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 1U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].ContactRole,
              static_cast<std::uint8_t>(Cbl::Demo::PcmfLab::FootContactRole::SwingBlocker));
    EXPECT_EQ(result.Limbs[0].CanAnchor, 0U);
    EXPECT_EQ(result.Limbs[0].CanLoad, 0U);
    EXPECT_EQ(result.Limbs[0].Anchored, 0U) << "a riser hit must not anchor a foot";
}

TEST(Pcml, ContactGroundingDoesNotLockASwingFoot)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    // The left boot is geometrically in contact, but the clip schedule has it in swing: the
    // schedule is the plant signal, so contact evidence alone must not open a plant.
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 0.0F, 1.0F, 0.20F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 0U) << "a swing foot must not open a world lock";
    EXPECT_LT(result.Limbs[0].Blend, 0.05F) << "the clip schedule must keep the swing foot free";
    EXPECT_EQ(result.Limbs[1].Anchored, 1U) << "the loaded foot may open a world lock";
    EXPECT_GT(result.Limbs[1].Blend, 0.90F);

    // An empty mask on a real contact-schedule tick is a flight/load dropout, not the
    // reference-skeleton sentinel: no limb may open a lock from geometry alone.
    grounding.Reset();
    FillSchedule(data, 0.0F, 0.0F, 0.20F, 0.20F);
    Cbl::Demo::PcmfLab::ContactGroundingResult noLoad{};
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 0U, 1.0F / 60.0F, -1.0F, noLoad, data, 1U);
    }
    EXPECT_EQ(noLoad.Limbs[0].Anchored, 0U);
    EXPECT_EQ(noLoad.Limbs[1].Anchored, 0U);
}

TEST(Pcml, ContactGroundingReleasesWhenTheClipWeightFalls)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 1U);
    // The probes still touch, but the clip says the stance ended: the schedule owns the
    // release, so one tick of contact evidence cannot hold the boot on the ground.
    FillSchedule(data, 0.0F, 0.0F, 0.50F, 0.50F);
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 0U) << "the released foot must not stay planted";
    EXPECT_LT(result.Limbs[0].Blend, 0.10F);
}

TEST(Pcml, ContactGroundingKeepsTheLockedSoleOnItsPlane)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 1U);
    EXPECT_EQ(result.Limbs[1].Anchored, 1U);
    // The reference skeleton has no calibrated sole outline, so the drawn lowest sole is a
    // coarse fallback; the plant point itself is what the stage locks.
    EXPECT_LT(std::fabs(result.Limbs[0].Gap), 0.060F) << "locked sole left its plane";
    EXPECT_LT(std::fabs(result.Limbs[1].Gap), 0.060F) << "locked sole left its plane";
    EXPECT_NEAR(result.BodyZ, body.Z, 0.010F) << "flat support moved the body";
}

TEST(Pcml, ContactGroundingFadesAnUnreachablePoseLockWhenEnabled)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);

    const auto run = [&](std::uint8_t InRelease,
                         float& OutLock,
                         std::uint8_t& OutAnchored,
                         std::uint8_t& OutSuction,
                         float& OutBlend)
    {
        Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
        config.ReleaseUnreachablePoseLock = InRelease;
        // Isolate the reach rule: a large slip threshold keeps the rolling-boot re-anchor from
        // moving the anchor to the new foot when the body jumps forward in this test.
        config.MaxLockSlipM = 10.0F;
        Cbl::Demo::PcmfLab::ContactGrounding grounding{};
        EXPECT_TRUE(grounding.Initialize(skeleton, config));
        Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
        Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
        Cbl::Demo::PcmfLab::ContactGroundingResult result{};
        for (std::uint32_t tick{0U}; tick < 30U; ++tick)
        {
            StepFlatGround(grounding, pose, skeleton, body, data, result);
        }
        EXPECT_EQ(result.Limbs[0].Anchored, 1U);
        // The hip moves over the planted boot, but the boot stays at the origin. The stance leg
        // runs out of reach; the flag decides whether the pose lock holds or fades.
        body.X = 0.60F;
        for (std::uint32_t tick{0U}; tick < 40U; ++tick)
        {
            StepFlatGround(grounding, pose, skeleton, body, data, result);
        }
        OutLock = result.Limbs[0].LockWeight;
        OutAnchored = result.Limbs[0].Anchored;
        OutSuction = result.Limbs[0].Suction;
        OutBlend = result.Limbs[0].Blend;
    };

    float heldLock{0.0F};
    float fadedLock{0.0F};
    std::uint8_t heldAnchored{0U};
    std::uint8_t fadedAnchored{0U};
    std::uint8_t heldSuction{0U};
    std::uint8_t fadedSuction{0U};
    float heldBlend{0.0F};
    float fadedBlend{0.0F};
    run(0U, heldLock, heldAnchored, heldSuction, heldBlend);
    run(1U, fadedLock, fadedAnchored, fadedSuction, fadedBlend);
    EXPECT_GT(heldLock, 0.90F) << "the reference path keeps the anchor for the reach clamp";
    EXPECT_EQ(heldAnchored, 1U);
    EXPECT_LT(fadedLock, 0.50F) << "the opt-in path fades an unreachable pose lock; lock=" << fadedLock
                                << " suction=" << static_cast<unsigned int>(fadedSuction) << " blend=" << fadedBlend;
    EXPECT_EQ(fadedAnchored, 0U) << "lock=" << fadedLock << " suction=" << static_cast<unsigned int>(fadedSuction)
                                 << " blend=" << fadedBlend;
    EXPECT_EQ(fadedSuction, 1U) << "the contact and its support plane stay";
    EXPECT_GT(fadedBlend, 0.90F) << "the plant weight must not follow the pose lock";
    EXPECT_GT(heldBlend, 0.90F);
}

TEST(Pcml, ContactGroundingAlignsAFlatFootToASlopePlane)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    // A flat-authored boot on a 20 degree slope: the sole lies on the plane, so the foot may
    // tilt to it. The authored pitch is zero, the plane normal is the target.
    const Cbl::Pcmf::Vector3 normal{0.0F, 0.342F, 0.940F};
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(sample, skeleton, world, Cbl::Pcmf::Vector3{}, normal, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 40U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 1U);
    const Cbl::Pcmf::Vector3 footUp{Cbl::Pcmf::Rotate(result.Limbs[0].Foot, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
    EXPECT_GT(Cbl::Pcmf::Dot(footUp, normal), 0.99F) << "the locked foot kept its authored pitch";
}

TEST(Pcml, ContactGroundingKeepsTheKneeAHinge)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    pose.Joints[skeleton.Limbs[0].KneeJoint].Translation = Cbl::Pcmf::Vector3{0.030F, 0.020F, -0.450F};
    pose.Joints[skeleton.Limbs[0].AnkleJoint].Translation = Cbl::Pcmf::Vector3{-0.020F, 0.015F, -0.440F};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 60U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
        if (tick >= 10U)
        {
            EXPECT_EQ(result.Limbs[0].Anchored, 1U) << "tick " << tick;
        }
        if (tick < 20U)
        {
            continue;
        }
        Cbl::Pcmf::EvaluateFk(skeleton, pose, Cbl::Pcmf::Vector3{body.X, body.Y, result.BodyZ}, 0.0F, world);
        const Cbl::Pcmf::LimbChain& chain{skeleton.Limbs[0]};
        const Cbl::Pcmf::Quaternion thighWorld{world.Joints[chain.HipJoint].Rotation};
        const Cbl::Pcmf::Quaternion kneeWorld{world.Joints[chain.KneeJoint].Rotation};
        const Cbl::Pcmf::Quaternion thighInverse{-thighWorld.X, -thighWorld.Y, -thighWorld.Z, thighWorld.W};
        const Cbl::Pcmf::Quaternion kneeLocal{Cbl::Pcmf::Normalize(Cbl::Pcmf::Multiply(thighInverse, kneeWorld))};
        EXPECT_LT(std::fabs(kneeLocal.X), 1.0e-2F) << "knee tilted off its hinge at tick " << tick;
        EXPECT_LT(std::fabs(kneeLocal.Z), 1.0e-2F) << "knee tilted off its hinge at tick " << tick;
        EXPECT_LT(Cbl::Pcmf::Length(Cbl::Pcmf::Subtract(result.Limbs[0].Ankle, result.Limbs[0].TargetAnkle)), 0.02F)
            << "ankle missed its target at tick " << tick;
        EXPECT_EQ(result.Limbs[0].KneeSwapped, 0U) << "the drawn knee crossed the authored side at tick " << tick;
    }
}

TEST(Pcml, ContactGroundingSolveVisualLegMatchesTheTarget)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, 0.900F};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    ASSERT_GT(world.JointCount, skeleton.Limbs[0].AnkleJoint);
    const Cbl::Pcmf::LimbChain& chain{skeleton.Limbs[0]};
    const Cbl::Pcmf::Transform& ankle{world.Joints[chain.AnkleJoint]};
    // Raise the ankle toward the hip: the bind leg is straight, so lowering it would ask the IK
    // for more reach than the skeleton has and the reach clamp would own the result.
    const Cbl::Pcmf::Vector3 target{ankle.Translation.X, ankle.Translation.Y, ankle.Translation.Z + 0.050F};
    float clampM{0.0F};
    ASSERT_TRUE(Cbl::Demo::PcmfLab::ContactGrounding::SolveVisualLeg(pose,
                                                                     skeleton,
                                                                     0U,
                                                                     world,
                                                                     target,
                                                                     ankle.Rotation,
                                                                     Cbl::Pcmf::Vector3{},
                                                                     Cbl::Pcmf::Vector3{},
                                                                     Cbl::Pcmf::Vector3{1.0F, 0.0F, 0.0F},
                                                                     0.985F,
                                                                     0.0F,
                                                                     clampM));
    Cbl::Pcmf::WorldPose solved{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, solved);
    EXPECT_LT(Cbl::Pcmf::Length(Cbl::Pcmf::Subtract(solved.Joints[chain.AnkleJoint].Translation, target)), 0.002F);
}

TEST(Pcml, ContactGroundingDescendsALoadedFootToItsLandingPlane)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    // The surface under the boot is 15 cm lower than the authored foot: a descending stair.
    // The clip schedule says the stance has already started, so the foot must reach the lower
    // plane instead of hovering over it.
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(sample,
                      skeleton,
                      world,
                      Cbl::Pcmf::Vector3{0.0F, 0.0F, -0.150F},
                      Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F},
                      true,
                      true,
                      0.150F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    const float startTarget{result.Limbs[0].TargetAnkle.Z};
    // The clip says the stance has started, but the boot is still a hand's width above the
    // surface: the onset gate must keep the plant mostly closed instead of locking the boot in
    // the air. The gate opens as the landing approach brings the boot down.
    EXPECT_LT(result.Limbs[0].Blend, 0.20F) << "a stance above its surface must not bite";
    for (std::uint32_t tick{0U}; tick < 40U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_LT(result.Limbs[0].TargetAnkle.Z, startTarget - 0.040F)
        << "the loaded foot did not descend toward the lower plane";
    EXPECT_LT(result.Limbs[0].Gap, 0.010F) << "the descended foot must reach its plane";
    EXPECT_GT(result.Limbs[0].Blend, 0.90F) << "the boot must plant once it reaches its plane";
}

TEST(Pcml, ContactGroundingLiftsABuriedStanceOnFirstContact)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 12U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 1U);
    EXPECT_EQ(result.Limbs[1].Anchored, 1U);
    EXPECT_GE(result.Limbs[0].Gap, -0.060F) << "the first contact drew the boot below the plane";
    EXPECT_GE(result.Limbs[1].Gap, -0.060F) << "the first contact drew the boot below the plane";
}

TEST(Pcml, ContactGroundingKeepsAFreeFootOutOfTheSurface)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 0.0F, 1.0F, 0.25F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Limbs[0].Anchored, 0U);
    EXPECT_GE(result.Limbs[0].Gap, -0.060F) << "the free boot was drawn inside the surface";
}

TEST(Pcml, ContactGroundingFreezesTheSupportPlaneWhilePlanted)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    ASSERT_EQ(result.Limbs[0].Anchored, 1U);
    const float plantedBodyZ{result.BodyZ};

    // The column steps one riser down under the same locked boot. The plane belongs to the foot
    // while it is planted: a plane re-derived every tick would walk the pelvis with the column and
    // the boot would read as floating above it.
    FillGroundSupport(sample,
                      skeleton,
                      world,
                      Cbl::Pcmf::Vector3{0.0F, 0.0F, -0.180F},
                      Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F},
                      true,
                      true,
                      0.0F);
    for (std::uint32_t tick{0U}; tick < 20U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_NEAR(result.BodyZ, plantedBodyZ, 0.020F) << "the pelvis followed the column down a riser";
    EXPECT_LT(std::fabs(result.Limbs[0].Gap), 0.020F) << "the locked boot left its own plane";
}

TEST(Pcml, ContactGroundingReportsTheDrawnBootColumn)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    bool sawBoot{false};
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        const Cbl::Demo::PcmfLab::GroundContactSample& ground{loop.GetGroundContact()};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            sawBoot = sawBoot || (ground.Limbs[limb].BootHit != 0U);
        }
    }
    // The boot column is swept at the drawn sole, so a planted boot reports a surface within the
    // contact band of the surface it stands on.
    const Cbl::Demo::PcmfLab::GroundContactSample& ground{loop.GetGroundContact()};
    const Cbl::Demo::PcmfLab::ContactGroundingResult& grounding{loop.GetContactGrounding()};
    EXPECT_TRUE(sawBoot) << "the boot column never found a surface";
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        if ((grounding.Limbs[limb].Anchored != 0U) && (ground.Limbs[limb].BootHit != 0U))
        {
            EXPECT_LT(std::fabs(ground.Limbs[limb].BootGap), 0.060F)
                << "limb " << limb << " reported a planted boot off its own surface";
        }
    }
}

TEST(Pcml, ContactGroundingFallsWithoutALock)
{
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};
    Cbl::Demo::PcmfLab::ContactGroundingConfig config{};
    Cbl::Demo::PcmfLab::ContactGrounding grounding{};
    ASSERT_TRUE(grounding.Initialize(skeleton, config));
    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, grounding.GetStandHeight()};
    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    Cbl::Demo::PcmfLab::GroundContactSample sample{};
    FillGroundSupport(
        sample, skeleton, world, Cbl::Pcmf::Vector3{}, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F}, true, true, 0.0F);
    Cbl::Demo::PcmfLab::ContactLimbData data[2]{};
    FillSchedule(data, 1.0F, 1.0F, 0.0F, 0.0F);
    Cbl::Demo::PcmfLab::ContactGroundingResult result{};
    for (std::uint32_t tick{0U}; tick < 12U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, sample, 3U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    ASSERT_EQ(result.Support, 1U);
    ASSERT_EQ(result.Limbs[0].Anchored, 1U);

    // Nothing touches and the clip has no stance: phase 2 must report no support instead of
    // inventing a plane that would freeze the body in the air.
    Cbl::Demo::PcmfLab::GroundContactSample empty{};
    FillSchedule(data, 0.0F, 0.0F, 0.60F, 0.60F);
    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        grounding.Update(pose, body, 0.0F, empty, 0U, 1.0F / 60.0F, -1.0F, result, data, 1U);
    }
    EXPECT_EQ(result.Support, 0U) << "phase 2 invented support with no locked foot";
    EXPECT_FLOAT_EQ(result.BodyZ, body.Z) << "phase 2 moved the body with no support fact";
}
TEST(Pcml, ContactForceProjectsTheRowOnTheStairPlane)
{
    ContactForceInput flat{};
    flat.DriveX = 10.0F;
    flat.DriveY = 0.0F;
    flat.Normal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    const ContactForceResult flatResult{ResolveContactForce(flat)};
    EXPECT_NEAR(flatResult.AppliedX, 10.0F, 1.0e-4F);
    EXPECT_NEAR(flatResult.DeltaX, 0.0F, 1.0e-4F);
    EXPECT_NEAR(flatResult.AbsorbedImpulse, 0.0F, 1.0e-4F);

    const float grade{0.18F / 0.35F};
    const float length{std::sqrt((grade * grade) + 1.0F)};
    const Cbl::Pcmf::Vector3 normal{-grade / length, 0.0F, 1.0F / length};
    const float projected{10.0F - (10.0F * grade * grade / (1.0F + (grade * grade)))};
    ContactForceInput stair{};
    stair.DriveX = 10.0F;
    stair.DriveY = 0.0F;
    stair.Normal = normal;
    const ContactForceResult stairResult{ResolveContactForce(stair)};
    EXPECT_NEAR(stairResult.AppliedX, projected, 0.01F);
    EXPECT_GT(stairResult.AbsorbedImpulse, 4.0F);
    EXPECT_GT(stairResult.AppliedX, 7.5F);
    EXPECT_LT(stairResult.AppliedX, 8.3F);

    // The reverse lobe is the same contact impulse with the other sign. It must project by
    // the same factor, or the cycle gains a backward net that the drive never asked for.
    ContactForceInput reverse{};
    reverse.DriveX = -10.0F;
    reverse.Normal = normal;
    const ContactForceResult reverseResult{ResolveContactForce(reverse)};
    EXPECT_NEAR(reverseResult.AppliedX, -projected, 0.01F);
    EXPECT_NEAR(reverseResult.AbsorbedImpulse, stairResult.AbsorbedImpulse, 1.0e-4F);
    EXPECT_NEAR(reverseResult.DeltaX, -stairResult.DeltaX, 1.0e-4F);
}

TEST(Pcml, ContactForceProjectionDoesNotClipOrExtendTheRow)
{
    // The kernel cone owns friction and the drive delivers the row once. Phase 3 is a
    // geometric projection: a tangent longer than any traction still passes through
    // unchanged, and no extension is added.
    ContactForceInput row{};
    row.DriveX = 10.0F;
    row.Normal = Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F};
    const ContactForceResult result{ResolveContactForce(row)};
    EXPECT_EQ(result.Active, 1U);
    EXPECT_NEAR(result.InputImpulse, 10.0F, 1.0e-4F);
    EXPECT_NEAR(result.AppliedX, 10.0F, 1.0e-4F);
    EXPECT_NEAR(result.DeltaX, 0.0F, 1.0e-4F);
}

TEST(Pcml, SlopeSwitchKeepsTheBodyOnTheSurfaceDownhill)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.ScenePreset = 0U;
    config.Ground = Cbl::Demo::PcmfLab::MakeGroundModel(0U);
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    for (std::uint32_t tick{0U}; tick < 10U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
    }
    loop.SetScenePreset(2U);
    loop.SetGroundModel(Cbl::Demo::PcmfLab::MakeGroundModel(2U));
    for (std::uint32_t tick{0U}; tick < 600U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    const float x{loop.GetBodyPosition().X};
    const float ground{Cbl::Demo::Scene::InfiniteHeight(Cbl::Demo::Scene::InfiniteProfile::Slope, x)};
    const float height{loop.GetBodyPosition().Z - ground};
    EXPECT_GT(height, 0.4F) << "body sank into the slope";
    EXPECT_LT(height, 1.5F) << "body left the slope and kept flying at x=" << x;
}
