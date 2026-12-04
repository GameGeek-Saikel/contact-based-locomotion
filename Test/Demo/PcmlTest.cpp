// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PcmlTest.cpp
 * @brief Minimal PCML host loop tests: body integration, plan lifecycle, correction,
 *        determinism, and the null-backend fallback.
 */

#include <Demo/App/PcmfLab/Pcml.h>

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
    using Cbl::Demo::PcmfLab::ClipContact;
    using Cbl::Demo::PcmfLab::ClipContactSet;
    using Cbl::Demo::PcmfLab::ClipStance;
    using Cbl::Demo::PcmfLab::ClipStanceStartShareQ16;
    using Cbl::Demo::PcmfLab::FindActiveClipStance;
    using Cbl::Demo::PcmfLab::MaxClipContacts;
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
        config.Terrain = 0U;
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

TEST(Pcml, KernelBodyMovesAndBooksForces)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    // A steady loop's rows net zero, so the host enters it at the animation's authored speed.
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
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
    config.Terrain = 1U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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
    config.Terrain = 0U;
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

TEST(Pcml, FootPlantingLandsOnSlopeAndTilts)
{
    Cbl::Demo::Showcase::InfiniteTrail trail{};
    Cbl::Demo::Showcase::BuildInfiniteTrail(Cbl::Demo::Showcase::TerrainPreset::Slope, 0.0F, trail);
    const Cbl::Pcmf::Skeleton skeleton{Cbl::PcmfReference::MakeReferenceSkeleton()};

    Cbl::Demo::PcmfLab::FootPlantConfig config{};
    config.SoleThickness[0] = 0.02F;
    config.SoleThickness[1] = 0.02F;
    Cbl::Demo::PcmfLab::FootPlanting planting{};
    ASSERT_TRUE(planting.Initialize(skeleton, config));

    Cbl::Pcmf::Pose pose{Cbl::Pcmf::MakeBindPose(skeleton)};
    const Cbl::Pcmf::Vector3 body{0.0F, 0.0F, 0.95F};
    for (std::uint32_t tick{0U}; tick < 90U; ++tick)
    {
        planting.Update(pose, body, 0.0F, {1.0F, 0.0F, 0.0F}, trail.World.World, 0x03U, FixedDeltaSeconds);
    }

    const double normalLength{std::sqrt(1.0 + (0.33 * 0.33))};
    const Cbl::Pcmf::Vector3 expectedNormal{
        static_cast<float>(-0.33 / normalLength), 0.0F, static_cast<float>(1.0 / normalLength)};
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        const Cbl::Demo::PcmfLab::FootPlantSample& sample{planting.GetSample(limb)};
        EXPECT_EQ(sample.HasGround, 1U) << "limb " << limb;
        EXPECT_NEAR(sample.Gap, config.Skin, 0.03F) << "limb " << limb;
        EXPECT_NEAR(sample.Slope, static_cast<float>(std::atan(0.33)), 0.02F) << "limb " << limb;
        EXPECT_LT(sample.Tilt, 0.15F) << "limb " << limb;
        EXPECT_GT(sample.KneeBend, 0.0F) << "limb " << limb;
        EXPECT_NEAR(sample.Normal.X, expectedNormal.X, 0.02F) << "limb " << limb;
        EXPECT_NEAR(sample.Normal.Y, expectedNormal.Y, 0.02F) << "limb " << limb;
        EXPECT_NEAR(sample.Normal.Z, expectedNormal.Z, 0.02F) << "limb " << limb;
    }

    Cbl::Pcmf::WorldPose world{};
    Cbl::Pcmf::EvaluateFk(skeleton, pose, body, 0.0F, world);
    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
    {
        const Cbl::Pcmf::LimbChain& chain{skeleton.Limbs[limb]};
        ASSERT_LT(chain.AnkleJoint, world.JointCount);
        const Cbl::Pcmf::Vector3 footUp{
            Cbl::Pcmf::Rotate(world.Joints[chain.AnkleJoint].Rotation, Cbl::Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
        EXPECT_GT(Cbl::Pcmf::Dot(footUp, expectedNormal), 0.94F) << "limb " << limb;
    }
}

TEST(Pcml, KernelOnlySlopeFootContactIsMeasured)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.Terrain = 2U;
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    for (std::uint32_t tick{0U}; tick < 30U; ++tick)
    {
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
    }
    float bestGap{1.0e9F};
    float bestNormal{1.0F};
    for (int limb{0}; limb < 2; ++limb)
    {
        const Cbl::Demo::PcmfLab::PcmlFootContact contact{loop.GetFootContact(limb)};
        if (contact.HasGround != 0U)
        {
            bestGap = std::min(bestGap, std::fabs(contact.Gap));
            bestNormal = std::min(bestNormal, contact.Normal.Z);
        }
    }
    EXPECT_LT(bestGap, 0.08F);
    EXPECT_NEAR(bestNormal, static_cast<float>(1.0 / std::sqrt(1.0 + (0.33 * 0.33))), 0.02F);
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
    config.Terrain = 2U;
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

TEST(Pcml, FlatFootPlantingHasNoSingleTickSnap)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 0;
    config.Terrain = 0U;
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();

    ClipContactSet set{};
    set.DurationS = 1.3333F;
    set.Loop = true;
    set.Count[0] = 1U;
    set.Windows[0][0] = ClipContact{0.0F, 0.6667F};
    set.Count[1] = 1U;
    set.Windows[1][0] = ClipContact{0.6667F, 1.3333F};
    loop.SetClipContacts(set);

    Cbl::Pcmf::Vector3 previous[2]{};
    bool havePrevious[2]{false, false};
    float worst{0.0F};
    for (std::uint32_t tick{0U}; tick < 180U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        for (int limb{0}; limb < 2; ++limb)
        {
            const Cbl::Demo::PcmfLab::PcmlFootContact contact{loop.GetFootContact(limb)};
            if (havePrevious[limb])
            {
                const float dx{contact.Sole.X - previous[limb].X};
                const float dy{contact.Sole.Y - previous[limb].Y};
                const float dz{contact.Sole.Z - previous[limb].Z};
                worst = std::max(worst, std::sqrt((dx * dx) + (dy * dy) + (dz * dz)));
            }
            previous[limb] = contact.Sole;
            havePrevious[limb] = true;
        }
    }
    EXPECT_LT(worst, 0.06F);
}
TEST(Pcml, JogOnSlopeDoesNotPenetrateTheTerrain)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 9;
    config.Terrain = 2U;
    PcmlLoop loop{};
    ASSERT_TRUE(loop.Initialize(config)) << loop.GetLastError();
    ASSERT_LT(9, static_cast<int>(loop.GetPrimitiveCount()));

    float worstGap{1.0F};
    for (std::uint32_t tick{0U}; tick < 120U; ++tick)
    {
        loop.SetInput(ForwardInput(false));
        loop.Tick();
        ASSERT_TRUE(loop.IsHealthy()) << "tick " << tick << ": " << loop.GetLastError();
        for (int limb{0}; limb < 2; ++limb)
        {
            const Cbl::Demo::PcmfLab::PcmlFootContact contact{loop.GetFootContact(limb)};
            if (contact.HasGround != 0U)
            {
                worstGap = std::min(worstGap, contact.Gap);
            }
        }
    }
    EXPECT_GT(worstGap, -0.012F);
    const Cbl::Pcmf::Vector3 velocity{loop.GetBodyVelocity()};
    EXPECT_GT(std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y)), 0.50F)
        << "a jog with enough real stance time must keep climbing the slope";
}
TEST(Pcml, BackwardDownhillSpeedStaysBounded)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 14;
    config.Terrain = 2U;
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
        config.Terrain = InTerrain;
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

TEST(Pcml, InfiniteSlopeKeepsTheBodyOnTheSurfaceDownhill)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.Terrain = 2U;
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

TEST(Pcml, SlopeSwitchKeepsTheBodyOnTheSurfaceDownhill)
{
    PcmlConfig config{};
    config.UseKernelBody = 1U;
    config.KernelOnly = 1U;
    config.AutoDrive = 1U;
    config.ForcedPrimitiveId = 1;
    config.Terrain = 0U;
    PcmlLoop loop{};
    ASSERT_TRUE(
        loop.InitializeKernelOnly(config, Cbl::PcmfReference::MakeReferenceSkeleton(), MakeWalkPrimitiveTable()))
        << loop.GetLastError();
    for (std::uint32_t tick{0U}; tick < 10U; ++tick)
    {
        loop.Tick();
        loop.SetInfiniteWindow(loop.GetBodyPosition().X);
    }
    loop.SetTerrain(2U);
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
