// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcmf.cpp
 * @brief PCMF backend orchestration: pattern, phase, field, solve, planner, and report.
 */

#include <Cbl/Animation/Pcmf/Pcmf.h>

#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Pattern.h>
#include <Cbl/Animation/Pcmf/Phase.h>
#include <Cbl/Animation/Pcmf/Planner.h>
#include <Cbl/Animation/Pcmf/Solve.h>

#include <algorithm>
#include <cmath>
#include <utility>

namespace Cbl::Pcmf
{
    namespace
    {
        constexpr float Pi{3.14159265358979323846F};

        constexpr float FractionOne{32767.0F};

        constexpr float PositionQuantum{4096.0F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float Fractional(float InValue) noexcept
        {
            return InValue - std::floor(InValue);
        }

        [[nodiscard]] float WrapPi(float InRadians) noexcept
        {
            float wrapped{InRadians};
            while (wrapped > Pi)
            {
                wrapped -= 2.0F * Pi;
            }
            while (wrapped < -Pi)
            {
                wrapped += 2.0F * Pi;
            }
            return wrapped;
        }

        /** @return Phase in [0,1) as a Q0.15 fraction below one. */
        [[nodiscard]] Coupling::MotionFraction QuantizePhase(float InPhase) noexcept
        {
            const float wrapped{Fractional(InPhase)};
            const auto raw{static_cast<std::uint32_t>(std::lround(wrapped * FractionOne))};
            return static_cast<Coupling::MotionFraction>(
                std::min<std::uint32_t>(raw, static_cast<std::uint32_t>(Coupling::MotionFractionOne - 1U)));
        }

        [[nodiscard]] Coupling::MotionFraction QuantizeUnit(float InValue) noexcept
        {
            return static_cast<Coupling::MotionFraction>(std::lround(Clamp(InValue, 0.0F, 1.0F) * FractionOne));
        }

        [[nodiscard]] std::uint32_t CountBits(std::uint32_t InValue) noexcept
        {
            std::uint32_t count{0U};
            while (InValue != 0U)
            {
                count += (InValue & 1U);
                InValue >>= 1U;
            }
            return count;
        }

        [[nodiscard]] ControlPoint BuildControlPoint(const Coupling::MotionQuery& InQuery,
                                                     const PatternSelection& InPattern,
                                                     const PhaseEstimate& InPhase) noexcept
        {
            ControlPoint point{};
            const float velocityX{static_cast<float>(InQuery.BodyVelocity.X) / 65536.0F};
            const float velocityY{static_cast<float>(InQuery.BodyVelocity.Y) / 65536.0F};
            const float facingX{static_cast<float>(InQuery.BodyFacing.X) / FractionOne};
            const float facingY{static_cast<float>(InQuery.BodyFacing.Y) / FractionOne};
            const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
            const float intentX{static_cast<float>(InQuery.IntentDirection.X) / FractionOne};
            const float intentY{static_cast<float>(InQuery.IntentDirection.Y) / FractionOne};
            const float intentMagnitude{static_cast<float>(InQuery.IntentMagnitude) / FractionOne};
            // At rest the body velocity cannot tell forward from backward; bias the control point
            // with the intent so a run request does not land on the backward family. The bias
            // fades out by 0.6 m/s, where the measured velocity is authoritative.
            const float lowSpeed{1.0F - Clamp(speed / 0.6F, 0.0F, 1.0F)};
            const float intentForward{(intentX * facingX) + (intentY * facingY)};
            const float forward{(velocityX * facingX) + (velocityY * facingY) +
                                (intentForward * intentMagnitude * 0.9F * lowSpeed)};
            // L 帧的右向是 (-facingY, facingX)。
            const float intentLateral{(intentY * facingX) - (intentX * facingY)};
            const float lateral{(velocityY * facingX) - (velocityX * facingY) +
                                (intentLateral * intentMagnitude * 0.9F * lowSpeed)};
            const float aim{WrapPi(static_cast<float>(InQuery.AimYaw) / 65536.0F)};
            const float normalForce[2]{static_cast<float>(InQuery.Limbs[0].NormalLoad) / 1024.0F,
                                       static_cast<float>(InQuery.Limbs[1].NormalLoad) / 1024.0F};
            const float forceSum{normalForce[0] + normalForce[1] + 1.0F};
            point.Values[static_cast<std::uint32_t>(ControlDimension::Speed)] = Clamp(speed / 4.5F, -1.5F, 1.5F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::ForwardVelocity)] =
                Clamp(forward / 4.5F, -1.5F, 1.5F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::YawRate)] =
                Clamp(static_cast<float>(InQuery.BodyYawRate) / 65536.0F / 2.0F, -2.0F, 2.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::LateralVelocity)] =
                Clamp(lateral / 2.0F, -2.0F, 2.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::AimOffset)] = Clamp(aim / Pi, -1.0F, 1.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::SupportTilt)] =
                Clamp(InPattern.SupportTilt / 0.5F, 0.0F, 1.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::StepHeight)] =
                Clamp(InPattern.StepHeight / 0.2F, 0.0F, 1.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::LoadAsymmetry)] =
                Clamp((normalForce[0] - normalForce[1]) / forceSum, -1.0F, 1.0F);
            point.Values[static_cast<std::uint32_t>(ControlDimension::PhaseRate)] =
                Clamp(InPhase.PhaseRate / 0.05F, 0.0F, 1.0F);
            return point;
        }

        /** @return Limbs whose planned foothold, plane, or stance mask changed. */
        [[nodiscard]] std::uint32_t DiffPlanLimbs(const Coupling::ContactPlan& InPrevious,
                                                  const Coupling::ContactPlan& InNext,
                                                  std::uint32_t InLimbCount) noexcept
        {
            std::uint32_t changed{0U};
            for (std::uint32_t limb{0U}; limb < InLimbCount; ++limb)
            {
                const Coupling::MotionLimbPlan& previous{InPrevious.Limbs[limb]};
                const Coupling::MotionLimbPlan& next{InNext.Limbs[limb]};
                if ((previous.Foothold.X != next.Foothold.X) || (previous.Foothold.Y != next.Foothold.Y) ||
                    (previous.Foothold.Z != next.Foothold.Z) || (previous.SupportPlaneId != next.SupportPlaneId) ||
                    (previous.PlantTick != next.PlantTick) || (previous.ReleaseTick != next.ReleaseTick))
                {
                    changed |= (1U << limb);
                }
            }
            const std::uint32_t tickCount{std::min(
                std::min(InPrevious.SupportScheduleCount, InNext.SupportScheduleCount), Coupling::MaxPlanHorizon)};
            for (std::uint32_t tick{0U}; tick < tickCount; ++tick)
            {
                const std::uint32_t difference{
                    static_cast<std::uint32_t>(InPrevious.SupportSchedule[tick] ^ InNext.SupportSchedule[tick])};
                for (std::uint32_t limb{0U}; limb < InLimbCount; ++limb)
                {
                    if ((difference & (1U << limb)) != 0U)
                    {
                        changed |= (1U << limb);
                    }
                }
            }
            return changed;
        }

        void Configure(const PcmfConfig& InConfig,
                       PatternSettings& OutPattern,
                       PhaseSettings& OutPhase,
                       PlanSettings& OutPlan,
                       SolveSettings& OutSolve) noexcept
        {
            OutPattern.RegimeTicks = InConfig.RegimeHysteresis;
            OutPattern.DirectionTicks = InConfig.DirectionHysteresis;
            OutPattern.TerrainTicks = InConfig.TerrainHysteresis;
            OutPattern.SlopeTilt = InConfig.SlopeTiltThreshold;
            OutPattern.StairHeight = InConfig.StairHeightThreshold;

            OutPhase.NominalStride = InConfig.NominalStride;
            OutPhase.MinPhaseRate = InConfig.MinPhaseRate;
            OutPhase.MaxPhaseRate = InConfig.MaxPhaseRate;
            OutPhase.WarpRate = InConfig.PhaseWarpRate;
            OutPhase.ConflictThreshold = InConfig.PhaseConflictThreshold;
            OutPhase.ConfidenceRise = InConfig.ConfidenceRise;
            OutPhase.ConfidenceFall = InConfig.ConfidenceFall;

            OutPlan.HorizonTicks = InConfig.PlanHorizonTicks;
            OutPlan.CandidateCount = InConfig.FootholdCandidates;
            OutPlan.SupportMargin = InConfig.PlanSupportMargin;
            OutPlan.MaxStepHeight = InConfig.MaxStepHeight;
            OutPlan.ReachScale = InConfig.ReachScale;
            OutPlan.PelvisHeight = InConfig.PelvisHeight;
            OutPlan.DefaultMassKg = InConfig.DefaultMassKg;
            OutPlan.Gravity = InConfig.Gravity;
            OutPlan.MaxPreContactImpulse = InConfig.MaxPreContactImpulse;

            OutSolve.PelvisHeight = InConfig.PelvisHeight;
            OutSolve.MaxPelvisShift = InConfig.MaxPelvisShift;
            OutSolve.MaxCrouch = InConfig.MaxCrouch;
            OutSolve.MaxForcePoseOffset = InConfig.MaxForcePoseOffset;
            OutSolve.ForcePoseGain = InConfig.ForcePoseGain;
            OutSolve.ForcePhaseGain = InConfig.ForcePhaseGain;
            OutSolve.MaxForcePitch = InConfig.MaxForcePitch;
            OutSolve.MaxForceRoll = InConfig.MaxForceRoll;
            OutSolve.MaxTorsoLean = InConfig.MaxTorsoLean;
            OutSolve.MaxAimYaw = InConfig.MaxAimYaw;
            OutSolve.SlipLimit = InConfig.SlipLimit;
            OutSolve.GraceTicks = InConfig.AnchorGraceTicks;
            OutSolve.ReachScale = InConfig.ReachScale;
            OutSolve.FootHeight = InConfig.FootHeight;
            OutSolve.Gravity = InConfig.Gravity;
            OutSolve.ForceDeadband = InConfig.ForceDeadbandFraction;
            OutSolve.ForceFilterAlpha = InConfig.ForceFilterAlpha;
            OutSolve.MaxDisplayResidual = InConfig.MaxDisplayResidual;
            OutSolve.MaxPlantResidual = InConfig.MaxPlantResidual;
            OutSolve.MaxPoseRootOffset = InConfig.MaxPoseRootOffset;
            OutSolve.DefaultMassKg = InConfig.DefaultMassKg;
            OutSolve.EnableAnchors = InConfig.EnableAnchors;
        }

        void ApplyPatternGeometry(Coupling::MotionReport& OutReport, const PatternSelection& InPattern) noexcept
        {
            OutReport.PatternId = InPattern.PatternId;
            OutReport.ContactRegimeId = static_cast<std::uint32_t>(InPattern.Regime);
            OutReport.DirectionId = static_cast<std::uint32_t>(InPattern.Direction);
            OutReport.TerrainId = static_cast<std::uint32_t>(InPattern.Terrain);
        }
    }  // namespace

    struct PcmfBackend::Impl
    {
        Skeleton Binding{};
        BindingView RigBinding{};
        PcmfConfig Config{};
        PcmfObservability Observation{};
        Field FieldData{};
        PatternSelector PatternState{};
        PhaseEstimator PhaseState{};
        ContactPlanner Planner{};
        ContactSolver Solver{};
        PatternSettings PatternConfig{};
        PhaseSettings PhaseConfig{};
        PlanSettings PlanConfig{};
        SolveSettings SolveConfig{};
        Pose PreviousBasePose{};
        Pose TransitionBasePose{};
        Coupling::ContactPlan PreviousPlan{};
        std::uint32_t TransitionRemaining{0U};
        std::uint32_t PatternChangeTick{0U};
        std::uint32_t PatternChangeCount{0U};
        std::uint32_t LastAppliedPlanId{0U};
        std::uint32_t LastFieldEpoch{0U};
        /** Filtered force phase response from the previous solve; the single force path. */
        float PhaseRateFeedback{0.0F};
        std::uint32_t LastPatternId{0U};
        std::uint8_t PreviousPlanValid{0U};
        std::uint8_t Primed{0U};
        std::uint8_t Initialized{0U};
    };

    PcmfBackend::PcmfBackend() = default;

    PcmfBackend::~PcmfBackend() = default;

    bool PcmfBackend::Initialize(const Skeleton& InSkeleton, Field&& InField, const PcmfConfig& InConfig) noexcept
    {
        return Initialize(InSkeleton, std::move(InField), BindingView{}, InConfig);
    }

    bool PcmfBackend::Initialize(const Skeleton& InSkeleton,
                                 Field&& InField,
                                 const BindingView& InBinding,
                                 const PcmfConfig& InConfig) noexcept
    {
        if ((InSkeleton.JointCount == 0U) || (InSkeleton.JointCount > MaxSkeletonJoints) || !InField.IsInitialized())
        {
            return false;
        }
        if (ValidateBindingView(InBinding, InSkeleton.LimbCount, InSkeleton.JointCount) != BindingError::None)
        {
            return false;
        }
        State = std::make_unique<Impl>();
        State->Binding = InSkeleton;
        State->RigBinding = InBinding;
        State->Config = InConfig;
        // Configure maps the numeric settings; the per-state binding values are handed to the
        // pattern selector on every evaluation and flow into the phase and plan through it.
        Configure(InConfig, State->PatternConfig, State->PhaseConfig, State->PlanConfig, State->SolveConfig);
        State->FieldData = std::move(InField);
        Reset();
        State->Initialized = 1U;
        return true;
    }

    std::uint32_t PcmfBackend::GetPrimitiveCount() const noexcept
    {
        return State ? State->FieldData.GetPrimitiveCount() : 0U;
    }

    FieldPrimitiveInfo PcmfBackend::GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept
    {
        return State ? State->FieldData.GetPrimitiveInfo(InPrimitiveId) : FieldPrimitiveInfo{};
    }

    void PcmfBackend::SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept
    {
        if (State)
        {
            State->Config.ForcedPrimitiveId = InPrimitiveId;
        }
    }

    void PcmfBackend::Reset() noexcept
    {
        if (!State)
        {
            return;
        }
        State->PatternState.Reset();
        State->PhaseState.Reset();
        State->Planner.Reset();
        State->Solver.Reset();
        State->PreviousBasePose = MakeBindPose(State->Binding);
        State->TransitionBasePose = MakeBindPose(State->Binding);
        State->PreviousPlan = Coupling::ContactPlan{};
        State->TransitionRemaining = 0U;
        State->PatternChangeTick = 0U;
        State->PatternChangeCount = 0U;
        State->LastAppliedPlanId = 0U;
        State->LastFieldEpoch = 0U;
        State->PhaseRateFeedback = 0.0F;
        State->LastPatternId = 0U;
        State->PreviousPlanValid = 0U;
        State->Primed = 0U;
        State->Observation = PcmfObservability{};
    }

    bool PcmfBackend::IsInitialized() const noexcept
    {
        return State && (State->Initialized != 0U);
    }

    bool PcmfBackend::Evaluate(const Coupling::MotionQuery& InQuery,
                               Coupling::MotionPoseBuffer& OutPose,
                               Coupling::MotionReport& OutReport) noexcept
    {
        OutReport = Coupling::MotionReport{};
        OutReport.Tick = InQuery.Tick;
        OutReport.SkeletonId = State ? State->Binding.Id : 0U;
        OutReport.FieldEpoch = InQuery.FieldEpoch;
        OutReport.TickKind = static_cast<std::uint8_t>(InQuery.TickKind);
        OutReport.AppliedPlanId = InQuery.AppliedPlanId;
        if (!IsInitialized())
        {
            return false;
        }

        // A caller-owned buffer must hold the whole skeleton. Reject without partial
        // adoption when it cannot.
        if (OutPose.Capacity < State->Binding.JointCount)
        {
            OutReport.MotionQualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PoseOverflow);
            return false;
        }

        const Coupling::MotionQuery& query{InQuery};
        const std::uint32_t limbCount{
            std::min(std::min(query.LimbCount, State->Binding.LimbCount), Coupling::MaxMotionLimbs)};
        const bool teleport{HasQueryFlag(query.Flags, Coupling::QueryFlag::Teleport) ||
                            HasQueryFlag(query.Flags, Coupling::QueryFlag::Rollback)};
        const bool fieldChanged{State->Primed != 0U && (State->LastFieldEpoch != query.FieldEpoch)};
        if (State->Primed == 0U)
        {
            State->LastFieldEpoch = query.FieldEpoch;
        }

        const PatternSelection& pattern{State->PatternState.Update(query, State->PatternConfig, &State->RigBinding)};
        const bool patternChanged{(State->LastPatternId != 0U) && (State->LastPatternId != pattern.PatternId)};
        if (patternChanged)
        {
            State->PatternChangeTick = static_cast<std::uint32_t>(query.Tick);
            ++State->PatternChangeCount;
        }

        const bool planValid{query.AppliedPlanId != 0U &&
                             Coupling::IsPlanExecutable(query.AppliedPlan, static_cast<std::uint32_t>(query.Tick))};
        const bool planExpired{(State->LastAppliedPlanId != 0U) && ((query.AppliedPlanId == 0U) || !planValid)};
        std::uint32_t changedLimbs{0U};
        bool committedChange{false};
        if ((query.AppliedPlanId != 0U) && (State->LastAppliedPlanId != 0U))
        {
            if (query.AppliedPlanId != State->LastAppliedPlanId)
            {
                committedChange = true;
                if (State->PreviousPlanValid != 0U)
                {
                    changedLimbs = DiffPlanLimbs(State->PreviousPlan, query.AppliedPlan, limbCount);
                }
            }
            else if ((State->PreviousPlanValid != 0U) && (State->PreviousPlan.PatternId != query.AppliedPlan.PatternId))
            {
                committedChange = true;
            }
        }

        // The solve is the only force path into the phase: its filtered per-limb response is
        // applied on the next tick, so no second force-rate estimate exists.
        const PhaseEstimate& phase{State->PhaseState.Update(
            query, pattern, State->PhaseConfig, State->PhaseRateFeedback, fieldChanged, teleport, committedChange)};

        ControlPoint control{};
        control = BuildControlPoint(query, pattern, phase);
        Pose fieldPose{};
        FieldWeights weights{};
        const std::int32_t forced{State->Config.ForcedPrimitiveId};
        if ((forced >= 0) && (static_cast<std::uint32_t>(forced) < State->FieldData.GetPrimitiveCount()))
        {
            const std::uint32_t primitive{static_cast<std::uint32_t>(forced)};
            State->FieldData.EvaluatePrimitivePose(primitive, phase.BodyPhase, fieldPose);
            weights.Count = 1U;
            weights.Entries[0].PrimitiveId = primitive;
            weights.Entries[0].Weight = Coupling::MotionFractionOne;
            weights.Entries[0].Distance = 0.0F;
        }
        else
        {
            State->FieldData.EvaluatePose(
                control, static_cast<std::uint32_t>(pattern.Regime), phase.BodyPhase, fieldPose, &weights);
        }

        const Pose previousBase{State->PreviousBasePose};
        if (teleport || fieldChanged)
        {
            State->TransitionRemaining = 0U;
        }
        if (patternChanged && !teleport && !fieldChanged)
        {
            State->TransitionBasePose = previousBase;
            State->TransitionRemaining = State->Config.TransitionTicks;
        }
        Pose blendedBase{fieldPose};
        bool transitionActive{false};
        if (State->TransitionRemaining > 0U)
        {
            const std::uint32_t transitionTicks{std::max(State->Config.TransitionTicks, 1U)};
            const float progress{
                1.0F - (static_cast<float>(State->TransitionRemaining - 1U) / static_cast<float>(transitionTicks))};
            BlendPoses(
                State->TransitionBasePose, fieldPose, progress * progress * (3.0F - (2.0F * progress)), blendedBase);
            --State->TransitionRemaining;
            transitionActive = true;
        }
        State->PreviousBasePose = fieldPose;

        SolveInput solveInput{};
        solveInput.SkeletonData = &State->Binding;
        solveInput.Query = &query;
        solveInput.Pattern = &pattern;
        solveInput.Phase = &phase;
        solveInput.AppliedPlan = planValid ? &query.AppliedPlan : nullptr;
        solveInput.BasePose = &blendedBase;
        solveInput.PlanValid = planValid ? 1U : 0U;
        solveInput.PatternChanged = patternChanged ? 1U : 0U;
        solveInput.Teleport = teleport ? 1U : 0U;
        solveInput.PlanExpired = planExpired ? 1U : 0U;
        solveInput.PlanChangedLimbs = changedLimbs;
        SolveOutput solveOutput{};
        State->Solver.Solve(solveInput, State->SolveConfig, solveOutput);
        State->PhaseRateFeedback = solveOutput.PhaseRateResponse;

        // Draft for the next tick only on a replan tick. A lease tick carries the
        // committed plan and produces no draft.
        PlanDraftResult draft{};
        bool hasDraft{false};
        if ((query.TickKind == Coupling::PlanTickKind::Replan) && (State->Config.ProducePlanDraft != 0U))
        {
            draft = State->Planner.Draft(query, State->Binding, pattern, phase, State->PlanConfig);
            hasDraft = draft.Produced != 0U;
        }

        // Encode the evaluated pose and fill the report.
        OutPose.SkeletonId = State->Binding.Id;
        OutPose.RootDelta = Coupling::MotionVector{};
        OutPose.RootDeltaYaw = 0;
        EncodePose(solveOutput.PoseOut, OutPose);
        OutPose.SkeletonId = State->Binding.Id;

        std::uint32_t qualityFlags{solveOutput.QualityFlags};
        if (hasDraft && (draft.Accepted == 0U))
        {
            qualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PlanRejected);
        }
        if ((pattern.Regime == Coupling::ContactRegime::Flight) || (pattern.Regime == Coupling::ContactRegime::Land))
        {
            qualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::OutOfCoverage);
        }

        OutReport.StateEpoch = query.StateEpoch;
        OutReport.FieldEpoch = query.FieldEpoch;
        OutReport.SkeletonId = State->Binding.Id;
        OutReport.PoseJointCount = OutPose.JointCount;
        OutReport.PhaseEpoch = phase.Epoch;
        OutReport.BodyPhase = QuantizePhase(phase.BodyPhase);
        OutReport.PhaseRate = QuantizePhase(phase.PhaseRate);
        OutReport.PhaseFlags = phase.Flags;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            OutReport.LimbPhase[limb] =
                (limb < limbCount) ? QuantizePhase(phase.LimbPhase[limb]) : static_cast<Coupling::MotionFraction>(0U);
            OutReport.PhaseConfidence[limb] =
                (limb < limbCount) ? QuantizeUnit(phase.Confidence[limb]) : static_cast<Coupling::MotionFraction>(0U);
        }
        ApplyPatternGeometry(OutReport, pattern);
        OutReport.AppliedPlanId = query.AppliedPlanId;
        OutReport.TickKind = static_cast<std::uint8_t>(query.TickKind);
        OutReport.ProposedPlanId = (hasDraft && (draft.Accepted != 0U)) ? draft.Plan.PlanId : 0U;
        OutReport.HasPlanDraft = hasDraft ? 1U : 0U;
        if (hasDraft)
        {
            OutReport.PlanDraft = draft.Plan;
        }
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            OutReport.Anchors[limb] = solveOutput.Anchors[limb];
            OutReport.ForceResponse[limb] = solveOutput.ForceResponse[limb];
        }
        // The per-limb drive block is a strict echo of the kernel's numbers: the animation
        // never derives, filters, or converts these counters.
        OutReport.LimbCount = std::min(query.LimbCount, Coupling::MaxMotionLimbs);
        for (std::uint32_t limb{0U}; limb < OutReport.LimbCount; ++limb)
        {
            OutReport.Limbs[limb] = query.Limbs[limb];
        }
        OutReport.PoseRootOffset[0] = solveOutput.PoseRootOffset[0];
        OutReport.PoseRootOffset[1] = solveOutput.PoseRootOffset[1];
        OutReport.PoseRootOffset[2] = solveOutput.PoseRootOffset[2];
        OutReport.PoseCorrection[0] = solveOutput.PoseCorrection[0];
        OutReport.PoseCorrection[1] = solveOutput.PoseCorrection[1];
        OutReport.PoseCorrection[2] = solveOutput.PoseCorrection[2];
        OutReport.PoseCorrectionYaw = solveOutput.PoseCorrectionYaw;
        OutReport.DisplayRoot = solveOutput.Display;
        OutReport.FootSlipRatio = static_cast<std::uint16_t>(Coupling::MotionFractionOne);
        OutReport.MotionQualityFlags = qualityFlags;
        OutReport.ContactHoleCount = 0U;

        // Publish diagnostics for the HUD and tests.
        PcmfObservability& observation{State->Observation};
        observation = PcmfObservability{};
        observation.PatternId = pattern.PatternId;
        observation.ContactRegimeId = static_cast<std::uint32_t>(pattern.Regime);
        observation.DirectionId = static_cast<std::uint32_t>(pattern.Direction);
        observation.TerrainId = static_cast<std::uint32_t>(pattern.Terrain);
        observation.PrimitiveCount = State->FieldData.GetPrimitiveCount();
        observation.TopK = State->FieldData.GetTopK();
        observation.WeightCount = std::min(weights.Count, MaxDisplayedWeights);
        for (std::uint32_t index{0U}; index < observation.WeightCount; ++index)
        {
            observation.Weights[index].PrimitiveId = weights.Entries[index].PrimitiveId;
            observation.Weights[index].Weight = weights.Entries[index].Weight;
            observation.Weights[index].Distance = weights.Entries[index].Distance;
        }
        observation.BodyPhase = OutReport.BodyPhase;
        observation.PhaseRate = OutReport.PhaseRate;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            observation.LimbPhase[limb] = OutReport.LimbPhase[limb];
            observation.PhaseConfidence[limb] = OutReport.PhaseConfidence[limb];
            observation.AnchorSlip[limb] = static_cast<float>(solveOutput.Anchors[limb].Slip) / PositionQuantum;
        }
        observation.PhaseEpoch = phase.Epoch;
        observation.AppliedPlanId = query.AppliedPlanId;
        observation.ProposedPlanId = OutReport.ProposedPlanId;
        observation.TickKind = static_cast<std::uint8_t>(query.TickKind);
        observation.PlanState = static_cast<std::uint8_t>(hasDraft ? draft.Plan.State : query.AppliedPlan.State);
        observation.SupportMask = pattern.SupportMask(phase.BodyPhase);
        observation.QualityFlags = qualityFlags;
        observation.RootHeight = solveOutput.RootHeight;
        observation.LowestSupportHeight = solveOutput.LowestSupportHeight;
        observation.ContactCount = CountBits(solveOutput.ContactMask);
        observation.ForceResponseScale = solveOutput.ForceResponseScale;
        observation.PatternFlags = pattern.Flags;
        observation.PatternChanged = patternChanged ? 1U : 0U;
        observation.TransitionActive = transitionActive ? 1U : 0U;
        observation.TransitionTicksRemaining = State->TransitionRemaining;
        observation.PatternChangeTick = State->PatternChangeTick;
        observation.PatternChangeCount = State->PatternChangeCount;
        observation.SupportTilt = pattern.SupportTilt;
        observation.StepHeight = pattern.StepHeight;
        observation.PhaseWarp = phase.Warp;
        observation.ConflictMask = phase.ConflictMask;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            observation.ContactError[limb] = phase.ContactError[limb];
        }
        observation.PhaseRateResponse = solveOutput.PhaseRateResponse;
        observation.PlanFlags = hasDraft ? draft.Flags : 0U;
        observation.PlanDraftId = hasDraft ? draft.Plan.PlanId : 0U;
        observation.PlanAccepted = hasDraft ? draft.Accepted : 0U;
        observation.PlanExpired = planExpired ? 1U : 0U;
        observation.ReleasedAnchorMask = solveOutput.ReleasedAnchorMask;
        observation.ValidAnchorMask = solveOutput.ValidAnchorMask;
        observation.ReachingLimbs = solveOutput.ReachingLimbs;
        observation.AimYawTarget = static_cast<float>(query.AimYaw) / 65536.0F;
        observation.AimYawApplied = solveOutput.AimYawApplied;
        for (std::uint32_t joint{0U}; joint < 5U; ++joint)
        {
            observation.AimDistribution[joint] = solveOutput.AimDistribution[joint];
        }
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            observation.FootTarget[limb][0] = solveOutput.Feet[limb].Target.X;
            observation.FootTarget[limb][1] = solveOutput.Feet[limb].Target.Y;
            observation.FootTarget[limb][2] = solveOutput.Feet[limb].Target.Z;
            observation.FootActual[limb][0] = solveOutput.Feet[limb].Actual.X;
            observation.FootActual[limb][1] = solveOutput.Feet[limb].Actual.Y;
            observation.FootActual[limb][2] = solveOutput.Feet[limb].Actual.Z;
            observation.HipPosition[limb][0] = solveOutput.HipPosition[limb].X;
            observation.HipPosition[limb][1] = solveOutput.HipPosition[limb].Y;
            observation.HipPosition[limb][2] = solveOutput.HipPosition[limb].Z;
            observation.FootReachDistance[limb] = solveOutput.Feet[limb].ReachDistance;
            observation.FootClamped[limb] = solveOutput.Feet[limb].Clamped;
        }
        observation.LadderStateId = query.LadderStateId;
        observation.PhaseStateId = phase.StateId;
        observation.PhaseSpeed = phase.Speed;
        observation.PhaseSpeedCap = phase.SpeedCap;
        observation.PhaseStrideM = pattern.Stride;
        observation.PhaseCadenceMaxHz = pattern.CadenceMaxHz;
        observation.PhaseStanceWindowS = pattern.StanceWindowS;
        observation.CadenceClamped = phase.CadenceClamped;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            observation.PlantId[limb] = query.Limbs[limb].PlantId;
            observation.LimbClock[limb] = query.Limbs[limb].LimbClock;
            observation.RemainingImpulse[limb] = query.Limbs[limb].RemainingImpulse;
            observation.DeliveredImpulse[limb] = query.Limbs[limb].DeliveredImpulse;
            observation.NormalLoad[limb] = query.Limbs[limb].NormalLoad;
            observation.Traction[limb] = query.Limbs[limb].Traction;
            observation.LimbSlip[limb] = query.Limbs[limb].Slip;
            observation.LimbFlags[limb] = query.Limbs[limb].Flags;
            observation.LimbTransmission[limb] = query.Limbs[limb].Transmission;
        }

        // Persist the plan and field evidence for the next tick's change detection.
        State->LastAppliedPlanId = query.AppliedPlanId;
        State->LastPatternId = pattern.PatternId;
        State->LastFieldEpoch = query.FieldEpoch;
        State->PreviousPlanValid = planValid ? 1U : 0U;
        if (planValid)
        {
            State->PreviousPlan = query.AppliedPlan;
        }
        State->Primed = 1U;
        return true;
    }

    const Skeleton& PcmfBackend::GetSkeleton() const noexcept
    {
        static const Skeleton Empty{};
        return State ? State->Binding : Empty;
    }

    const PcmfConfig& PcmfBackend::GetConfig() const noexcept
    {
        static const PcmfConfig Empty{};
        return State ? State->Config : Empty;
    }

    const BindingView& PcmfBackend::GetBinding() const noexcept
    {
        static const BindingView Empty{};
        return State ? State->RigBinding : Empty;
    }

    const PcmfObservability& PcmfBackend::GetObservability() const noexcept
    {
        static const PcmfObservability Empty{};
        return State ? State->Observation : Empty;
    }

    bool NullPoseBackend::Initialize(const Skeleton& InSkeleton) noexcept
    {
        if ((InSkeleton.JointCount == 0U) || (InSkeleton.JointCount > MaxSkeletonJoints))
        {
            return false;
        }
        Binding = InSkeleton;
        HeldPose = MakeBindPose(InSkeleton);
        Initialized = 1U;
        return true;
    }

    void NullPoseBackend::Reset() noexcept
    {
        HeldPose = MakeBindPose(Binding);
    }

    bool NullPoseBackend::IsInitialized() const noexcept
    {
        return Initialized != 0U;
    }

    bool NullPoseBackend::Evaluate(const Coupling::MotionQuery& InQuery,
                                   Coupling::MotionPoseBuffer& OutPose,
                                   Coupling::MotionReport& OutReport) noexcept
    {
        OutReport = Coupling::MotionReport{};
        OutReport.Tick = InQuery.Tick;
        OutReport.SkeletonId = Binding.Id;
        OutReport.FieldEpoch = InQuery.FieldEpoch;
        OutReport.TickKind = static_cast<std::uint8_t>(InQuery.TickKind);
        OutReport.AppliedPlanId = InQuery.AppliedPlanId;
        if (Initialized == 0U)
        {
            return false;
        }
        if (OutPose.Capacity < Binding.JointCount)
        {
            OutReport.MotionQualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PoseOverflow) |
                                            static_cast<std::uint32_t>(Coupling::MotionQualityFlag::NullBackend);
            return false;
        }
        OutPose.SkeletonId = Binding.Id;
        OutPose.RootDelta = Coupling::MotionVector{};
        OutPose.RootDeltaYaw = 0;
        EncodePose(HeldPose, OutPose);
        OutPose.SkeletonId = Binding.Id;
        OutReport.PoseJointCount = OutPose.JointCount;
        OutReport.PlanDraft = Coupling::ContactPlan{};
        OutReport.HasPlanDraft = 0U;
        OutReport.ProposedPlanId = 0U;
        OutReport.PhaseEpoch = InQuery.PhaseEpoch;
        OutReport.PhaseFlags = static_cast<std::uint32_t>(Coupling::PhaseFlag::Bootstrap);
        OutReport.MotionQualityFlags = static_cast<std::uint32_t>(Coupling::MotionQualityFlag::NullBackend);
        return true;
    }

    const Skeleton& NullPoseBackend::GetSkeleton() const noexcept
    {
        return Binding;
    }
}  // namespace Cbl::Pcmf
