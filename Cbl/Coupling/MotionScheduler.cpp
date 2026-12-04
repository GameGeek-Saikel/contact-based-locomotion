// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionScheduler.cpp
 * @brief Plan slots, prediction, correction, leases, and the motion ledger.
 */

#include <Cbl/Coupling/MotionScheduler.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    namespace
    {
        [[nodiscard]] std::int64_t Abs64(std::int64_t InValue) noexcept
        {
            return (InValue < 0) ? -InValue : InValue;
        }

        [[nodiscard]] std::uint64_t IntegerSqrt(std::uint64_t InValue) noexcept
        {
            if (InValue == 0U)
            {
                return 0U;
            }
            std::uint64_t low{0U};
            std::uint64_t high{InValue};
            while (low < high)
            {
                const std::uint64_t mid{low + ((high - low + 1U) >> 1U)};
                if (mid <= (InValue / mid))
                {
                    low = mid;
                }
                else
                {
                    high = mid - 1U;
                }
            }
            return low;
        }

        [[nodiscard]] std::int64_t ClampInt64(std::int64_t InValue, std::int64_t InMin, std::int64_t InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] std::int32_t ScaleFraction(std::int64_t InValue, MotionFraction InFraction) noexcept
        {
            return static_cast<std::int32_t>((InValue * static_cast<std::int64_t>(InFraction)) /
                                             static_cast<std::int64_t>(MotionFractionOne));
        }

        [[nodiscard]] std::int64_t DistanceRaw(const MotionVector& InA, const MotionVector& InB) noexcept
        {
            const std::int64_t dx{static_cast<std::int64_t>(InA.X) - static_cast<std::int64_t>(InB.X)};
            const std::int64_t dy{static_cast<std::int64_t>(InA.Y) - static_cast<std::int64_t>(InB.Y)};
            const std::int64_t dz{static_cast<std::int64_t>(InA.Z) - static_cast<std::int64_t>(InB.Z)};
            const std::uint64_t squared{static_cast<std::uint64_t>((dx * dx) + (dy * dy) + (dz * dz))};
            return static_cast<std::int64_t>(IntegerSqrt(squared));
        }

        [[nodiscard]] std::uint32_t SupportMaskAt(const ContactPlan& InPlan, std::uint32_t InTick) noexcept
        {
            if ((InTick < InPlan.PlanValidFrom) || (InTick >= InPlan.PlanValidTo))
            {
                return 0U;
            }
            const std::uint32_t index{InTick - InPlan.PlanValidFrom};
            if (index >= InPlan.SupportScheduleCount)
            {
                return 0U;
            }
            return InPlan.SupportSchedule[index];
        }

        [[nodiscard]] bool SameSupportDecision(const ContactPlan& InA, const ContactPlan& InB) noexcept
        {
            const std::uint32_t from{std::max(InA.PlanValidFrom, InB.PlanValidFrom)};
            const std::uint32_t to{std::min(InA.PlanValidTo, InB.PlanValidTo)};
            if (from >= to)
            {
                return false;
            }
            for (std::uint32_t tick{from}; tick < to; ++tick)
            {
                if (SupportMaskAt(InA, tick) != SupportMaskAt(InB, tick))
                {
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] bool SamePoint(const MotionVector& InA, const MotionVector& InB) noexcept
        {
            return (InA.X == InB.X) && (InA.Y == InB.Y) && (InA.Z == InB.Z);
        }

        /**
         * @brief Applied normal contact impulse of one limb this tick.
         *
         * The per-limb block reports the normal load as a force; the debt ledger and the hole
         * metric are impulses. The conversion uses the query's tick length and rounds to the
         * nearest impulse quantum:
         * \c N_raw/1024 * dt_us/1e6 * 65536 = N_raw * dt_us / 15625.
         */
        [[nodiscard]] std::int64_t NormalImpulseQuanta(const MotionLimb& InLimb,
                                                       std::uint32_t InDeltaMicroseconds) noexcept
        {
            constexpr std::int64_t Divisor{15625};
            const std::int64_t scaled{static_cast<std::int64_t>(InLimb.NormalLoad) *
                                      static_cast<std::int64_t>(InDeltaMicroseconds)};
            return (scaled >= 0) ? ((scaled + (Divisor / 2)) / Divisor) : ((scaled - (Divisor / 2)) / Divisor);
        }
    }  // namespace

    void MotionScheduler::Reset() noexcept
    {
        CommittedPlan = ContactPlan{};
        AppliedPlan = ContactPlan{};
        AppliedDrivePlan = DrivePlanView{};
        LastActualReport = MotionReport{};
        Predicted = PredictedReport{};
        Ledger = MotionLedgerState{};
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            PreContactImpulse[limb] = 0;
            PredictedAnchor[limb] = MotionVector{};
            PredictedAnchorValid[limb] = 0U;
            OpenHole[limb] = 0U;
        }
        CurrentTick = 0U;
        LastReportTick = 0U;
        NextPlanId = 1U;
        NextPlantId = 1U;
        CurrentKind = PlanTickKind::Replan;
        HasLastReport = 0U;
        Bootstrap = 1U;
        FilteredPoseCorrection[0] = 0;
        FilteredPoseCorrection[1] = 0;
        FilteredPoseCorrection[2] = 0;
        FilteredPoseYaw = 0;
    }

    void MotionScheduler::SetConfig(const MotionSchedulerConfig& InConfig) noexcept
    {
        Config = InConfig;
        Config.ReplanIntervalTicks = std::max(1U, Config.ReplanIntervalTicks);
        Config.PlanHorizonTicks = std::clamp(Config.PlanHorizonTicks, 1U, MaxPlanHorizon);
        Config.MaxLeaseTicks = std::clamp(Config.MaxLeaseTicks, 1U, MaxPlanHorizon);
        Config.DebtRepayTicks = std::max(1U, Config.DebtRepayTicks);
        Config.MaxPredictionDebt = std::max<MotionImpulse>(0, Config.MaxPredictionDebt);
        Config.MaxPoseCorrection = std::max<MotionPosition>(0, Config.MaxPoseCorrection);
    }

    const MotionSchedulerConfig& MotionScheduler::GetConfig() const noexcept
    {
        return Config;
    }

    bool MotionScheduler::ResolveTickKind(std::uint32_t InTick) const noexcept
    {
        if (!IsPlanValid(InTick))
        {
            return true;
        }
        return (InTick % Config.ReplanIntervalTicks) == 0U;
    }

    MotionStep MotionScheduler::BeginTick(std::uint32_t InTick) noexcept
    {
        CurrentTick = InTick;
        const bool wasValid{IsPlanValid(InTick)};
        CurrentKind = ResolveTickKind(InTick) ? PlanTickKind::Replan : PlanTickKind::Lease;

        MotionStep step{};
        step.TickKind = CurrentKind;
        step.PlanApplied = wasValid ? 1U : 0U;
        step.AppliedPlanId = wasValid ? CommittedPlan.PlanId : 0U;
        step.LeaseExpired = ((!wasValid) && (CommittedPlan.PlanId != 0U)) ? 1U : 0U;

        AppliedPlan = wasValid ? CommittedPlan : ContactPlan{};
        AppliedDrivePlan = wasValid ? MakeDrivePlanView(CommittedPlan) : DrivePlanView{};
        if (wasValid)
        {
            step.Flags |= static_cast<std::uint32_t>(MotionEvent::PlanApplied);
        }
        if (step.LeaseExpired != 0U)
        {
            // Plan expiry releases every plant window of the expired plan so the host can
            // drop the anchors; the predictor already falls back because no plan is applied.
            step.ReleasedAnchorMask = MakeDrivePlanView(CommittedPlan).LimbMask;
            step.Flags |= static_cast<std::uint32_t>(MotionEvent::LeaseExpired) |
                          static_cast<std::uint32_t>(MotionEvent::AnchorsReleased);
        }

        Ledger.Flags = step.Flags;
        Ledger.TickKind = static_cast<std::uint8_t>(CurrentKind);
        Ledger.AppliedPlanId = wasValid ? CommittedPlan.PlanId : 0U;
        Ledger.ProposedPlanId = 0U;
        Ledger.PlanStateRaw = static_cast<std::uint8_t>(wasValid ? PlanState::Committed : PlanState::NoPlan);
        Ledger.PlanValidFrom = wasValid ? CommittedPlan.PlanValidFrom : 0U;
        Ledger.PlanValidTo = wasValid ? CommittedPlan.PlanValidTo : 0U;
        Ledger.PlanLeaseTicks = wasValid ? CommittedPlan.PlanLeaseTicks : 0U;
        Ledger.LeaseRemaining = wasValid ? (CommittedPlan.PlanValidTo - InTick) : 0U;
        Ledger.ReleasedAnchorMask = step.ReleasedAnchorMask;
        return step;
    }

    const PredictedReport& MotionScheduler::Predict(const MotionQuery& InQuery) noexcept
    {
        Predicted = PredictedReport{};
        Predicted.Tick = InQuery.Tick;
        Predicted.LimbCount = static_cast<std::uint8_t>(std::min(InQuery.LimbCount, MaxMotionLimbs));
        Predicted.SnapshotAge = InQuery.SnapshotAge;
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            PreContactImpulse[limb] = 0;
            PredictedAnchorValid[limb] = 0U;
        }

        const bool teleport{HasQueryFlag(InQuery.Flags, QueryFlag::Teleport) ||
                            HasQueryFlag(InQuery.Flags, QueryFlag::Rollback)};
        const bool planApplied{IsPlanValid(CurrentTick) && (InQuery.AppliedPlanId == CommittedPlan.PlanId)};
        const bool stale{(HasLastReport != 0U) &&
                         ((InQuery.Tick > (LastReportTick + 1U)) || (InQuery.SnapshotAge > 1U))};
        if ((HasLastReport == 0U) || (Bootstrap != 0U) || teleport || (!planApplied) || stale)
        {
            Predicted.Valid = 0U;
            Predicted.Flags = static_cast<std::uint32_t>(PredictionFlag::Fallback);
            if (teleport)
            {
                Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::Teleport);
            }
            if (stale)
            {
                Predicted.Flags |= static_cast<std::uint32_t>(PredictionFlag::Fallback);
            }
            for (std::uint32_t limb{0U}; limb < Predicted.LimbCount; ++limb)
            {
                PredictedLimb& predicted{Predicted.Limbs[limb]};
                predicted.State = LastActualReport.Limbs[limb].Contact;
                predicted.Anchor = LastActualReport.Anchors[limb].Point;
                predicted.AnchorAge = LastActualReport.Anchors[limb].Age;
                predicted.Validity = PredictionValidity::Fallback;
                predicted.ReasonBits = static_cast<std::uint32_t>(PredictionFlag::Fallback);
            }
            return Predicted;
        }

        Predicted.Valid = 1U;
        Predicted.AppliedPlanId = CommittedPlan.PlanId;
        Predicted.PhaseEpoch = InQuery.PhaseEpoch;
        Predicted.PatternId = InQuery.PatternId;

        const std::uint32_t plannedMask{SupportMaskAt(CommittedPlan, CurrentTick)};
        const std::uint32_t planIndex{CurrentTick - CommittedPlan.PlanValidFrom};
        bool speculative{false};
        for (std::uint32_t limb{0U}; limb < Predicted.LimbCount; ++limb)
        {
            PredictedLimb& predicted{Predicted.Limbs[limb]};
            predicted.PlanId = CommittedPlan.PlanId;
            predicted.PhaseEpoch = InQuery.PhaseEpoch;
            predicted.Phase = InQuery.LimbPhase[limb];
            predicted.Confidence = InQuery.PhaseConfidence[limb];
            predicted.FrameId = static_cast<std::uint16_t>(limb);
            predicted.PlaneId = CommittedPlan.Limbs[limb].SupportPlaneId;

            const bool plannedSupport{(plannedMask & (1U << limb)) != 0U};
            const ContactState lastState{LastActualReport.Limbs[limb].Contact};
            const ContactState queryContact{InQuery.Limbs[limb].Contact};
            const MotionAnchor& lastAnchor{LastActualReport.Anchors[limb]};

            // The query already contains the current contact evidence. The predictor
            // serves those channels; it does not have to infer a plant from an older
            // report. This is what keeps the host reference and the prediction consistent.
            if (plannedSupport)
            {
                if (queryContact == ContactState::Confirmed)
                {
                    predicted.State = ContactState::Confirmed;
                    predicted.Anchor = (lastAnchor.Valid != 0U) ? lastAnchor.Point : CommittedPlan.Limbs[limb].Foothold;
                    predicted.AnchorAge = (lastAnchor.Valid != 0U) ? (lastAnchor.Age + 1U) : 1U;
                    predicted.Validity = PredictionValidity::Stable;
                    PredictedAnchor[limb] = predicted.Anchor;
                    PredictedAnchorValid[limb] = 1U;
                }
                else if (queryContact == ContactState::PlanConfirmedSpeculative)
                {
                    predicted.State = ContactState::PlanConfirmedSpeculative;
                    predicted.Anchor = CommittedPlan.Limbs[limb].Foothold;
                    predicted.AnchorAge = 1U;
                    predicted.Validity = PredictionValidity::Stable;
                    predicted.SupportSpeculative = 1U;
                    speculative = true;
                    PredictedAnchor[limb] = predicted.Anchor;
                    PredictedAnchorValid[limb] = 1U;
                    if (planIndex < MaxPlanHorizon)
                    {
                        const MotionImpulse committed{CommittedPlan.PreContactImpulse[limb]};
                        const MotionImpulse expected{
                            committed != 0 ? committed : CommittedPlan.ExpectedNormalImpulse[limb][planIndex]};
                        PreContactImpulse[limb] =
                            std::clamp(expected, static_cast<MotionImpulse>(0), Config.MaxPreContactImpulse);
                    }
                }
                else if ((lastState == ContactState::Confirmed) && (lastAnchor.Valid != 0U))
                {
                    predicted.State = ContactState::Confirmed;
                    predicted.Anchor = lastAnchor.Point;
                    predicted.AnchorAge = lastAnchor.Age + 1U;
                    predicted.Validity = PredictionValidity::Stable;
                    PredictedAnchor[limb] = lastAnchor.Point;
                    PredictedAnchorValid[limb] = 1U;
                }
                else
                {
                    // Find the start of the current stance run. A long plan may contain
                    // several plant/release runs; the first run is not the only one.
                    std::uint32_t runStart{CurrentTick};
                    const std::uint32_t planStart{CommittedPlan.PlanValidFrom};
                    while ((runStart > planStart) &&
                           ((SupportMaskAt(CommittedPlan, runStart - 1U) & (1U << limb)) != 0U))
                    {
                        --runStart;
                    }
                    const bool inPreContact{(CurrentTick >= runStart) &&
                                            ((CurrentTick - runStart) <= Config.PreContactTicks)};
                    if (inPreContact && (planIndex < MaxPlanHorizon))
                    {
                        const MotionImpulse committed{CommittedPlan.PreContactImpulse[limb]};
                        const MotionImpulse expected{
                            committed != 0 ? committed : CommittedPlan.ExpectedNormalImpulse[limb][planIndex]};
                        PreContactImpulse[limb] =
                            std::clamp(expected, static_cast<MotionImpulse>(0), Config.MaxPreContactImpulse);
                        predicted.State = ContactState::PlanConfirmedSpeculative;
                        predicted.Anchor = CommittedPlan.Limbs[limb].Foothold;
                        predicted.AnchorAge = 0U;
                        predicted.Validity = PredictionValidity::Stable;
                        predicted.SupportSpeculative = 1U;
                        speculative = true;
                        PredictedAnchor[limb] = predicted.Anchor;
                        PredictedAnchorValid[limb] = 1U;
                    }
                    else
                    {
                        predicted.State = ContactState::UnpredictedTransition;
                        predicted.Validity = PredictionValidity::Fallback;
                        predicted.ReasonBits = static_cast<std::uint32_t>(PredictionFlag::Fallback);
                    }
                }
            }
            else if ((queryContact == ContactState::Confirmed) || (lastState == ContactState::Confirmed))
            {
                // A loaded kernel contact is authoritative; the plan proposed swing.
                predicted.State = ContactState::Confirmed;
                predicted.Anchor = lastAnchor.Point;
                predicted.AnchorAge = lastAnchor.Age + 1U;
                predicted.Validity = PredictionValidity::Uncertain;
                predicted.ReasonBits = static_cast<std::uint32_t>(PredictionFlag::PhaseUncertain);
                PredictedAnchor[limb] = lastAnchor.Point;
                PredictedAnchorValid[limb] = (lastAnchor.Valid != 0U) ? 1U : 0U;
            }
            else
            {
                predicted.State = ContactState::Swing;
                predicted.Validity = PredictionValidity::Stable;
            }
        }

        Predicted.Flags |= static_cast<std::uint32_t>(PredictionFlag::Predicted);
        if (speculative)
        {
            Predicted.Flags |= static_cast<std::uint32_t>(PredictionFlag::Speculative);
        }
        return Predicted;
    }

    const MotionLedgerState& MotionScheduler::Reconcile(const MotionQuery& InQuery,
                                                        const MotionReport& InReport) noexcept
    {
        MotionLedgerState next{Ledger};
        next.PredictionFlags = Predicted.Valid != 0U ? static_cast<std::uint32_t>(PredictionFlag::Predicted)
                                                     : static_cast<std::uint32_t>(PredictionFlag::Fallback);
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            next.ContactCorrection[limb] = 0;
            next.PredictionRepay[limb] = 0;
            next.AnchorError[limb] = 0;
        }
        next.PoseCorrection[0] = 0;
        next.PoseCorrection[1] = 0;
        next.PoseCorrection[2] = 0;
        next.PoseCorrectionYaw = 0;
        next.TickKind = static_cast<std::uint8_t>(CurrentKind);
        next.AppliedPlanId = IsPlanValid(CurrentTick) ? CommittedPlan.PlanId : 0U;
        next.ProposedPlanId = 0U;
        next.PlanStateRaw =
            static_cast<std::uint8_t>(IsPlanValid(CurrentTick) ? PlanState::Committed : PlanState::NoPlan);
        next.PlanValidFrom = IsPlanValid(CurrentTick) ? CommittedPlan.PlanValidFrom : 0U;
        next.PlanValidTo = IsPlanValid(CurrentTick) ? CommittedPlan.PlanValidTo : 0U;
        next.PlanLeaseTicks = IsPlanValid(CurrentTick) ? CommittedPlan.PlanLeaseTicks : 0U;
        next.LeaseRemaining = IsPlanValid(CurrentTick) ? (CommittedPlan.PlanValidTo - CurrentTick) : 0U;
        next.PhaseEpoch = InQuery.PhaseEpoch;
        next.FieldEpoch = InQuery.FieldEpoch;
        next.SkeletonId = InQuery.SkeletonId;
        next.SnapshotAge = InQuery.SnapshotAge;
        next.PredictionAge = 0U;
        next.Flags = Ledger.Flags;

        const ContractError queryError{ValidateMotionQuery(InQuery)};
        const ContractError reportError{ValidateMotionReport(InReport)};
        if ((queryError != ContractError::None) || (reportError != ContractError::None) ||
            (InReport.Tick != InQuery.Tick))
        {
            next.PredictionFlags |= static_cast<std::uint32_t>(PredictionFlag::Fallback);
            next.Flags |= static_cast<std::uint32_t>(MotionEvent::PredictionFallback);
            Ledger = next;
            return Ledger;
        }

        const bool teleport{HasQueryFlag(InQuery.Flags, QueryFlag::Teleport) ||
                            HasQueryFlag(InQuery.Flags, QueryFlag::Rollback)};
        if (teleport)
        {
            for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
            {
                PredictedAnchorValid[limb] = 0U;
                PreContactImpulse[limb] = 0;
                OpenHole[limb] = 0U;
                next.PredictionDebt[limb] = 0;
                next.PredictionRepay[limb] = 0;
            }
            FilteredPoseCorrection[0] = 0;
            FilteredPoseCorrection[1] = 0;
            FilteredPoseCorrection[2] = 0;
            FilteredPoseYaw = 0;
            // A teleport clears the ledger, the residual, and every anchor.
            next.ReleasedAnchorMask = MotionAllLimbsMask;
            next.Flags |= static_cast<std::uint32_t>(MotionEvent::Teleport) |
                          static_cast<std::uint32_t>(MotionEvent::AnchorsReleased);
        }

        Ledger = next;
        std::int64_t correctionSum[3]{0, 0, 0};
        std::uint32_t correctionCount{0U};

        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            const PredictedLimb& predicted{Predicted.Limbs[limb]};
            const ContactState actual{InReport.Limbs[limb].Contact};
            const MotionAnchor& actualAnchor{InReport.Anchors[limb]};
            const std::int64_t appliedNormalImpulse{
                NormalImpulseQuanta(InReport.Limbs[limb], InQuery.DeltaMicroseconds)};

            if ((predicted.Validity != PredictionValidity::Fallback) && (actualAnchor.Valid != 0U) &&
                (PredictedAnchorValid[limb] != 0U))
            {
                const std::int64_t error{DistanceRaw(actualAnchor.Point, PredictedAnchor[limb])};
                Ledger.AnchorError[limb] = static_cast<MotionPosition>(
                    std::min<std::int64_t>(error, static_cast<std::int64_t>(MotionPositionMax)));
            }

            if (Predicted.Valid != 0U)
            {
                // Debt is only the speculative/pre-contact prediction error. Ordinary
                // confirmed stance has no predicted impulse, so it must not accrue debt
                // against the full normal contact impulse.
                std::int64_t debt{static_cast<std::int64_t>(Ledger.PredictionDebt[limb])};
                if (PreContactImpulse[limb] != 0)
                {
                    debt += static_cast<std::int64_t>(PreContactImpulse[limb]) - appliedNormalImpulse;
                }
                const std::int64_t capped{ClampInt64(debt, -Config.MaxPredictionDebt, Config.MaxPredictionDebt)};
                if (capped != debt)
                {
                    Ledger.PredictionFlags |= static_cast<std::uint32_t>(PredictionFlag::DebtSaturated);
                }
                // The new drive has no per-limb absorption budget. Prediction debt is carried
                // without repayment until a drive-level budget source replaces it.
                if (capped != 0)
                {
                    Ledger.PredictionFlags |= static_cast<std::uint32_t>(PredictionFlag::DebtUnrepaid);
                }
                Ledger.PredictionRepay[limb] = 0;
                Ledger.PredictionDebt[limb] = static_cast<MotionImpulse>(capped);
                Ledger.ContactCorrection[limb] = 0;
            }

            const bool expectedLanding{(predicted.State == ContactState::PlanConfirmedSpeculative) &&
                                       (actual == ContactState::Confirmed)};
            const bool mismatch{(predicted.Validity != PredictionValidity::Fallback) && (actual != predicted.State) &&
                                (!expectedLanding)};
            if (mismatch)
            {
                Ledger.PredictionFlags |= static_cast<std::uint32_t>(PredictionFlag::ContactHole);
                const std::uint32_t planIndex{(CurrentTick >= CommittedPlan.PlanValidFrom)
                                                  ? (CurrentTick - CommittedPlan.PlanValidFrom)
                                                  : MaxPlanHorizon};
                const bool plannedSupport{(SupportMaskAt(CommittedPlan, CurrentTick) & (1U << limb)) != 0U};
                if ((Config.RecordContactHoles != 0U) && plannedSupport && (planIndex < MaxPlanHorizon))
                {
                    const MotionImpulse expected{CommittedPlan.ExpectedNormalImpulse[limb][planIndex]};
                    const std::int64_t missing{Abs64(static_cast<std::int64_t>(expected) - appliedNormalImpulse)};
                    RecordHole(limb,
                               CurrentTick,
                               static_cast<MotionImpulse>(std::min<std::int64_t>(missing, 0x7FFFFFFF)),
                               InQuery.Limbs[limb].NormalLoad,
                               static_cast<std::uint32_t>(PredictionFlag::ContactHole));
                }
            }

            if ((actual == ContactState::Confirmed) && (actualAnchor.Valid != 0U) && (PredictedAnchorValid[limb] != 0U))
            {
                const MotionVector delta{static_cast<MotionPosition>(actualAnchor.Point.X - PredictedAnchor[limb].X),
                                         static_cast<MotionPosition>(actualAnchor.Point.Y - PredictedAnchor[limb].Y),
                                         static_cast<MotionPosition>(actualAnchor.Point.Z - PredictedAnchor[limb].Z)};
                correctionSum[0] += delta.X;
                correctionSum[1] += delta.Y;
                correctionSum[2] += delta.Z;
                ++correctionCount;
                OpenHole[limb] = 0U;
            }
        }

        if (correctionCount != 0U)
        {
            const std::int64_t count{static_cast<std::int64_t>(correctionCount)};
            correctionSum[0] /= count;
            correctionSum[1] /= count;
            correctionSum[2] /= count;
        }

        const std::int64_t maxCorrection{Config.MaxPoseCorrection};
        const std::int64_t magnitude{static_cast<std::int64_t>(IntegerSqrt(
            static_cast<std::uint64_t>((correctionSum[0] * correctionSum[0]) + (correctionSum[1] * correctionSum[1]) +
                                       (correctionSum[2] * correctionSum[2]))))};
        if ((magnitude > maxCorrection) && (maxCorrection > 0))
        {
            correctionSum[0] = (correctionSum[0] * maxCorrection) / magnitude;
            correctionSum[1] = (correctionSum[1] * maxCorrection) / magnitude;
            correctionSum[2] = (correctionSum[2] * maxCorrection) / magnitude;
            Ledger.PredictionFlags |= static_cast<std::uint32_t>(PredictionFlag::CorrectionClipped);
        }

        const std::int64_t deadband{std::max<std::int64_t>(0, Config.CorrectionDeadband)};
        const std::uint16_t blend{static_cast<std::uint16_t>(
            std::max<std::int64_t>(0, static_cast<std::int64_t>(MotionFractionOne) - Config.CorrectionDecay))};
        for (std::uint32_t axis{0U}; axis < 3U; ++axis)
        {
            const std::int64_t target{(Abs64(correctionSum[axis]) <= deadband) ? 0 : correctionSum[axis]};
            const std::int64_t previous{FilteredPoseCorrection[axis]};
            FilteredPoseCorrection[axis] += ScaleFraction(target - previous, blend);
            Ledger.PoseCorrection[axis] = FilteredPoseCorrection[axis];
        }
        Ledger.PoseCorrectionYaw = FilteredPoseYaw;

        LastActualReport = InReport;
        LastReportTick = InQuery.Tick;
        HasLastReport = 1U;
        Bootstrap = 0U;
        return Ledger;
    }

    bool MotionScheduler::IsWindowChanged(const MotionLimbPlan& InPrevious,
                                          const MotionLimbPlan& InNext,
                                          std::uint32_t InFrom,
                                          std::uint32_t InTo) const noexcept
    {
        if (InFrom >= InTo)
        {
            return false;
        }
        const bool previousOverlaps{(InPrevious.PlantTick < InTo) && (InPrevious.ReleaseTick > InFrom)};
        const bool nextOverlaps{(InNext.PlantTick < InTo) && (InNext.ReleaseTick > InFrom)};
        if (!previousOverlaps && !nextOverlaps)
        {
            return false;
        }
        return (InPrevious.PlantTick != InNext.PlantTick) || (InPrevious.ReleaseTick != InNext.ReleaseTick);
    }

    bool MotionScheduler::IsRefresh(const ContactPlan& InPrevious, const ContactPlan& InNext) const noexcept
    {
        if (InNext.PatternId != InPrevious.PatternId)
        {
            return false;
        }
        if (!SameSupportDecision(InPrevious, InNext))
        {
            return false;
        }
        const std::uint32_t overlapStart{std::max(InPrevious.PlanValidFrom, InNext.PlanValidFrom)};
        const std::uint32_t overlapEnd{std::min(InPrevious.PlanValidTo, InNext.PlanValidTo)};
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            const MotionLimbPlan& previous{InPrevious.Limbs[limb]};
            const MotionLimbPlan& next{InNext.Limbs[limb]};
            // A plant/release tick that differs on the overlapping applied span is a change, not
            // a refresh; an in-force plant must keep its release tick across a refresh.
            if (IsWindowChanged(previous, next, overlapStart, overlapEnd))
            {
                return false;
            }
            // A foothold decision for a tick outside the overlap is a future decision;
            // it may change without releasing an anchor that is already in force.
            const bool overlaps{(next.PlantTick < overlapEnd) && (previous.PlantTick < overlapEnd)};
            if (!overlaps)
            {
                continue;
            }
            if (previous.SupportPlaneId != next.SupportPlaneId)
            {
                return false;
            }
            if (!SamePoint(previous.Foothold, next.Foothold))
            {
                return false;
            }
            if ((previous.ContactFrameBase != next.ContactFrameBase) ||
                (previous.ContactFrameCount != next.ContactFrameCount))
            {
                return false;
            }
        }
        return true;
    }

    std::uint32_t MotionScheduler::FindChangedLimbs(const ContactPlan& InPrevious,
                                                    const ContactPlan& InNext) const noexcept
    {
        const std::uint32_t overlapStart{std::max(InPrevious.PlanValidFrom, InNext.PlanValidFrom)};
        const std::uint32_t overlapEnd{std::min(InPrevious.PlanValidTo, InNext.PlanValidTo)};
        std::uint32_t changed{0U};
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            const MotionLimbPlan& previous{InPrevious.Limbs[limb]};
            const MotionLimbPlan& next{InNext.Limbs[limb]};
            bool different{(previous.SupportPlaneId != next.SupportPlaneId) ||
                           (!SamePoint(previous.Foothold, next.Foothold)) ||
                           (previous.ContactFrameBase != next.ContactFrameBase) ||
                           (previous.ContactFrameCount != next.ContactFrameCount) ||
                           IsWindowChanged(previous, next, overlapStart, overlapEnd)};
            for (std::uint32_t tick{0U}; tick < MaxPlanHorizon; ++tick)
            {
                const bool previousSupport{(InPrevious.SupportSchedule[tick] & (1U << limb)) != 0U};
                const bool nextSupport{(InNext.SupportSchedule[tick] & (1U << limb)) != 0U};
                if (previousSupport != nextSupport)
                {
                    different = true;
                    break;
                }
            }
            if (different)
            {
                changed |= (1U << limb);
            }
        }
        return changed;
    }

    bool MotionScheduler::CommitPlan(const ContactPlan& InDraft, std::uint32_t InTick) noexcept
    {
        if ((CurrentKind != PlanTickKind::Replan) || (InDraft.State != PlanState::Draft))
        {
            return false;
        }
        if (InDraft.PlanValidFrom != (InTick + 1U))
        {
            return false;
        }
        const std::uint32_t maxHorizon{
            std::min(std::max(1U, Config.PlanHorizonTicks), std::max(1U, Config.MaxLeaseTicks))};
        if ((InDraft.PlanValidTo <= InDraft.PlanValidFrom) ||
            ((InDraft.PlanValidTo - InDraft.PlanValidFrom) > maxHorizon) ||
            (InDraft.SupportScheduleCount > MaxPlanHorizon))
        {
            return false;
        }
        if (ValidateContactPlan(InDraft) != ContractError::None)
        {
            return false;
        }

        ContactPlan next{InDraft};
        next.State = PlanState::Committed;
        next.TickKind = PlanTickKind::Replan;
        next.CommitTick = InTick;
        next.SupportScheduleCount = std::min(next.SupportScheduleCount, MaxPlanHorizon);

        const bool hadPlan{CommittedPlan.PlanId != 0U};
        if (!hadPlan)
        {
            if (next.PlanId == 0U)
            {
                next.PlanId = NextPlanId++;
            }
            next.PhaseEpoch = std::max(next.PhaseEpoch, 1U);
            next.PlanLeaseTicks = next.PlanValidTo - next.PlanValidFrom;
            next.LeaseRemaining = next.PlanValidTo - InTick;
            NextPlanId = std::max(NextPlanId, next.PlanId + 1U);
            CommittedPlan = next;
            Ledger.ProposedPlanId = next.PlanId;
            Ledger.ReleasedAnchorMask = 0U;
            Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::PlanCommitted);
            AppliedPlan = ContactPlan{};
            AppliedDrivePlan = DrivePlanView{};
            return true;
        }

        const bool refresh{IsRefresh(CommittedPlan, next)};
        if (refresh)
        {
            next.PlanId = CommittedPlan.PlanId;
            next.PhaseEpoch = CommittedPlan.PhaseEpoch;
            next.PlanValidTo = std::max(next.PlanValidTo, CommittedPlan.PlanValidTo);
            next.PlanLeaseTicks = next.PlanValidTo - next.PlanValidFrom;
            next.LeaseRemaining = next.PlanValidTo - InTick;
            Ledger.ReleasedAnchorMask = 0U;
            Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::PlanRefresh);
        }
        else
        {
            if ((next.PlanId == 0U) || (next.PlanId <= CommittedPlan.PlanId))
            {
                next.PlanId = NextPlanId++;
            }
            next.PhaseEpoch = CommittedPlan.PhaseEpoch + 1U;
            const std::uint32_t changed{FindChangedLimbs(CommittedPlan, next)};
            Ledger.ReleasedAnchorMask = changed;
            Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::PlanChanged) |
                            static_cast<std::uint32_t>(MotionEvent::AnchorsReleased);
        }
        NextPlanId = std::max(NextPlanId, next.PlanId + 1U);
        CommittedPlan = next;
        Ledger.ProposedPlanId = next.PlanId;
        Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::PlanCommitted);
        AppliedPlan = ContactPlan{};
        AppliedDrivePlan = DrivePlanView{};
        return true;
    }

    bool MotionScheduler::CarryLease(std::uint32_t InTick) noexcept
    {
        if ((CurrentKind != PlanTickKind::Lease) || (!IsPlanValid(InTick)))
        {
            return false;
        }
        if (CommittedPlan.PlanLeaseTicks >= Config.MaxLeaseTicks)
        {
            return false;
        }
        const std::uint32_t maxValid{CommittedPlan.PlanValidFrom + Config.MaxLeaseTicks};
        if (CommittedPlan.PlanValidTo >= maxValid)
        {
            return false;
        }
        ++CommittedPlan.PlanValidTo;
        ++CommittedPlan.PlanLeaseTicks;
        CommittedPlan.LeaseRemaining = CommittedPlan.PlanValidTo - InTick;
        Ledger.LeaseRemaining = CommittedPlan.LeaseRemaining;
        Ledger.PlanValidTo = CommittedPlan.PlanValidTo;
        Ledger.PlanLeaseTicks = CommittedPlan.PlanLeaseTicks;
        Ledger.ProposedPlanId = 0U;
        Ledger.Flags |= static_cast<std::uint32_t>(MotionEvent::LeaseExtended);
        AppliedPlan = CommittedPlan;
        AppliedDrivePlan = MakeDrivePlanView(CommittedPlan);
        return true;
    }

    void MotionScheduler::RecordHole(std::uint32_t InLimb,
                                     std::uint32_t InTick,
                                     MotionImpulse InMissingImpulse,
                                     MotionForce InPeakForce,
                                     std::uint32_t InReasonBits) noexcept
    {
        if (InLimb >= MaxMotionLimbs)
        {
            return;
        }
        std::uint32_t index{OpenHole[InLimb]};
        if (index != 0U)
        {
            MotionContactHole& hole{Ledger.ContactHoles[index - 1U]};
            if ((hole.StartTick + hole.Duration) == InTick)
            {
                ++hole.Duration;
                hole.MissingImpulse += InMissingImpulse;
                hole.PeakNormalLoad = std::max(hole.PeakNormalLoad, InPeakForce);
                return;
            }
            OpenHole[InLimb] = 0U;
        }
        if (Ledger.ContactHoleCount >= MaxContactHoles)
        {
            return;
        }
        MotionContactHole& hole{Ledger.ContactHoles[Ledger.ContactHoleCount]};
        hole = MotionContactHole{};
        hole.LimbId = static_cast<std::uint8_t>(InLimb);
        hole.ContactStateRaw = static_cast<std::uint8_t>(ContactState::UnpredictedTransition);
        hole.StartTick = InTick;
        hole.Duration = 1U;
        hole.MissingImpulse = InMissingImpulse;
        hole.PeakNormalLoad = InPeakForce;
        hole.ReasonBits = InReasonBits;
        OpenHole[InLimb] = static_cast<std::uint8_t>(Ledger.ContactHoleCount + 1U);
        ++Ledger.ContactHoleCount;
    }

    const ContactPlan& MotionScheduler::GetAppliedPlan() const noexcept
    {
        return AppliedPlan;
    }

    const DrivePlanView& MotionScheduler::GetDrivePlanView() const noexcept
    {
        return AppliedDrivePlan;
    }

    const MotionReport& MotionScheduler::GetLastActualReport() const noexcept
    {
        return LastActualReport;
    }

    const PredictedReport& MotionScheduler::GetPredictedReport() const noexcept
    {
        return Predicted;
    }

    const MotionLedgerState& MotionScheduler::GetLedger() const noexcept
    {
        return Ledger;
    }

    const MotionImpulse* MotionScheduler::GetPreContactImpulse() const noexcept
    {
        return PreContactImpulse;
    }

    bool MotionScheduler::HasAppliedPlan() const noexcept
    {
        return (AppliedPlan.State == PlanState::Committed) && IsPlanValid(CurrentTick);
    }

    bool MotionScheduler::IsPlanValid(std::uint32_t InTick) const noexcept
    {
        return (CommittedPlan.State == PlanState::Committed) && (CommittedPlan.PlanValidFrom <= InTick) &&
               (InTick < CommittedPlan.PlanValidTo);
    }

    const ContactPlan& MotionScheduler::GetCommittedPlan() const noexcept
    {
        return CommittedPlan;
    }

    PlanTickKind MotionScheduler::GetTickKind() const noexcept
    {
        return CurrentKind;
    }

    MotionSchedulerConfig MakeMotionSchedulerConfig() noexcept
    {
        return MotionSchedulerConfig{};
    }
}  // namespace Cbl::Kernel::Coupling
