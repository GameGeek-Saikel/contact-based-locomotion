// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionScheduler.h
 * @brief Coupling layer for the motion loop: plan slots, prediction, correction, leases,
 *        and the prediction/contact ledger.
 *
 * The scheduler is the only plan committer. A PCMF-produced draft is never executable;
 * it must pass validation and be promoted at the tick boundary. The scheduler never
 * writes canonical body state and never writes pose: it returns bounded corrections that
 * the host applies to the caller-owned pose buffer.
 */

#pragma once

#include <Cbl/Coupling/Contract.h>

#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    /** Configuration of the motion scheduler; written once at assembly time. */
    struct MotionSchedulerConfig
    {
        /** Replan cadence in ticks. Ticks between replans are lease ticks. */
        std::uint32_t ReplanIntervalTicks{8U};

        /** Plan horizon in ticks; at most \c MaxPlanHorizon. */
        std::uint32_t PlanHorizonTicks{48U};

        /** Global lease cap in ticks. */
        std::uint32_t MaxLeaseTicks{MaxPlanHorizon};

        /** Maximum pose root correction, 20.12 m. */
        MotionPosition MaxPoseCorrection{1024};

        /** Maximum pose yaw correction, 16.16 rad. */
        MotionAngle MaxPoseCorrectionYaw{4369};

        /** Maximum predicted pre-contact impulse per limb, 1/65536 kg m/s. */
        MotionImpulse MaxPreContactImpulse{2048};

        /** Prediction-debt cap per limb, 1/65536 kg m/s. */
        MotionImpulse MaxPredictionDebt{8192};

        /** Ticks over which prediction debt is repaid. */
        std::uint32_t DebtRepayTicks{4U};

        /** Correction dead band, 20.12 m. */
        MotionPosition CorrectionDeadband{2};

        /** Low-pass factor for the applied pose correction, Q0.15. */
        MotionFraction CorrectionDecay{20000U};

        /** Pre-contact window length in ticks after the planned plant. */
        std::uint32_t PreContactTicks{2U};

        /** Whether to record a contact hole when a predicted transition fails. */
        std::uint8_t RecordContactHoles{1U};

        std::uint8_t Reserved{0U};

        std::uint16_t Reserved2{0U};
    };

    /** Result of resolving the tick kind and the applied plan at the start of a tick. */
    struct MotionStep
    {
        PlanTickKind TickKind{PlanTickKind::Replan};

        std::uint32_t AppliedPlanId{0U};

        std::uint32_t Flags{0U};

        std::uint8_t PlanApplied{0U};

        std::uint8_t LeaseExpired{0U};

        std::uint16_t Reserved{0U};
    };

    /**
     * @brief Two-slot plan handoff, predictor, and corrector for the motion loop.
     *
     * Usage on tick N:
     * @code
     * const MotionStep step = scheduler.BeginTick(N);
     * query.AppliedPlan = scheduler.GetAppliedPlan();  // empty when not applied
     * query.TickKind = step.TickKind;
     * const PredictedReport& predicted = scheduler.Predict(query);
     * backend.Evaluate(query, pose, report);
     * const MotionLedgerState& ledger = scheduler.Reconcile(query, report);
     * if (step.TickKind == PlanTickKind::Replan) scheduler.CommitPlan(report.PlanDraft, N);
     * else scheduler.CarryLease(N);
     * @endcode
     */
    class MotionScheduler
    {
    public:
        MotionScheduler() = default;

        /** Configure the scheduler; values are clamped to the contract capacities. */
        void SetConfig(const MotionSchedulerConfig& InConfig) noexcept;

        /** @return The active scheduler configuration. */
        [[nodiscard]] const MotionSchedulerConfig& GetConfig() const noexcept;

        /** Clear the plan slots, prediction state, debt, and ledger. */
        void Reset() noexcept;

        /**
         * @brief Resolve the tick kind and the committed plan for \p InTick.
         *
         * The plan must satisfy `PlanValidFrom <= InTick < PlanValidTo`; a draft is
         * never applied.
         */
        [[nodiscard]] MotionStep BeginTick(std::uint32_t InTick) noexcept;

        /**
         * @brief Predict the report channels for the current tick.
         *
         * Only a committed plan can produce a speculative contact. A transition not
         * contained in the plan is unpredicted and carries no force.
         */
        [[nodiscard]] const PredictedReport& Predict(const MotionQuery& InQuery) noexcept;

        /**
         * @brief Reconcile the actual report with the prediction and update the ledger.
         *
         * The returned ledger contains the bounded pose correction, contact correction,
         * anchor errors, prediction debt, and contact holes for this tick.
         */
        [[nodiscard]] const MotionLedgerState& Reconcile(const MotionQuery& InQuery,
                                                         const MotionReport& InReport) noexcept;

        /**
         * @brief Promote a validated draft for the next tick.
         *
         * A refresh keeps the plan id and phase epoch and releases no anchors. A change
         * assigns a new plan id and phase epoch and releases only the limbs whose
         * support schedule or foothold changed.
         *
         * @return true when the draft was committed.
         */
        [[nodiscard]] bool CommitPlan(const ContactPlan& InDraft, std::uint32_t InTick) noexcept;

        /**
         * @brief Carry or extend the committed lease on a lease tick.
         *
         * A lease extension increments `PlanValidTo` and `PlanLeaseTicks` together and
         * never changes the plan id, phase epoch, support schedule, or anchors.
         */
        [[nodiscard]] bool CarryLease(std::uint32_t InTick) noexcept;

        /** @return The committed plan applied for the current tick; empty when none. */
        [[nodiscard]] const ContactPlan& GetAppliedPlan() const noexcept;

        /** @return The last actual report accepted by the scheduler. */
        [[nodiscard]] const MotionReport& GetLastActualReport() const noexcept;

        /** @return The prediction produced for the current tick. */
        [[nodiscard]] const PredictedReport& GetPredictedReport() const noexcept;

        /** @return The correction and debt ledger for the current tick. */
        [[nodiscard]] const MotionLedgerState& GetLedger() const noexcept;

        /** @return Pre-contact impulse requests for the current prediction, per limb. */
        [[nodiscard]] const MotionImpulse* GetPreContactImpulse() const noexcept;

        /** @return True when a committed plan is applied for the current tick. */
        [[nodiscard]] bool HasAppliedPlan() const noexcept;

        /** @return True when the committed plan is still valid at \p InTick. */
        [[nodiscard]] bool IsPlanValid(std::uint32_t InTick) const noexcept;

        /** @return The current committed plan, valid or not. */
        [[nodiscard]] const ContactPlan& GetCommittedPlan() const noexcept;

        /** @return The current tick kind. */
        [[nodiscard]] PlanTickKind GetTickKind() const noexcept;

    private:
        /** @return Whether the plan for \p InTick should be replanned. */
        [[nodiscard]] bool ResolveTickKind(std::uint32_t InTick) const noexcept;

        /** @return Number of changed support limbs between two plans. */
        [[nodiscard]] std::uint32_t FindChangedLimbs(const ContactPlan& InPrevious,
                                                     const ContactPlan& InNext) const noexcept;

        /** @return Whether \p InNext is a refresh of \p InPrevious. */
        [[nodiscard]] bool IsRefresh(const ContactPlan& InPrevious, const ContactPlan& InNext) const noexcept;

        /** Append or extend a contact-hole record. */
        void RecordHole(std::uint32_t InLimb,
                        std::uint32_t InTick,
                        MotionImpulse InMissingImpulse,
                        MotionForce InPeakForce,
                        std::uint32_t InReasonBits) noexcept;

        /** Clamp a 20.12 vector to a magnitude cap. */
        void ClampCorrection() noexcept;

        MotionSchedulerConfig Config{};

        ContactPlan CommittedPlan{};

        ContactPlan PreviousCommittedPlan{};

        /** Plan view returned for the current tick; empty when no plan applies. */
        ContactPlan AppliedPlan{};

        MotionReport LastActualReport{};

        PredictedReport Predicted{};

        MotionLedgerState Ledger{};

        MotionImpulse PreContactImpulse[MaxMotionLimbs]{};

        std::uint32_t CurrentTick{0U};

        std::uint32_t LastReportTick{0U};

        std::uint32_t NextPlanId{1U};

        std::uint32_t NextPlantId{1U};

        PlanTickKind CurrentKind{PlanTickKind::Replan};

        std::uint8_t HasLastReport{0U};

        std::uint8_t Bootstrap{1U};

        std::uint8_t Reserved0{0U};

        std::uint8_t Reserved1{0U};

        /** Prediction anchor per limb, kept for the next correction. */
        MotionVector PredictedAnchor[MaxMotionLimbs]{};

        std::uint8_t PredictedAnchorValid[MaxMotionLimbs]{};

        /** Per-limb last contact state and anchor. */
        ContactState LastContactState[MaxMotionLimbs]{};

        /** Per-limb active contact-hole index + 1; zero means no open hole. */
        std::uint8_t OpenHole[MaxMotionLimbs]{};

        /** Filtered pose correction, 20.12 m and 16.16 rad. */
        MotionPosition FilteredPoseCorrection[3]{};

        MotionAngle FilteredPoseYaw{0};
    };

    /** @return A scheduler configuration with the documented defaults. */
    [[nodiscard]] MotionSchedulerConfig MakeMotionSchedulerConfig() noexcept;
}  // namespace Cbl::Kernel::Coupling
