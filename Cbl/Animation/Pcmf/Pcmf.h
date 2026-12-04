// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcmf.h
 * @brief Physics-coupled motion field (PCMF): one contact-constrained pose solve per tick.
 *
 * The PCMF consumes the motion contract query, writes pose into a caller-owned buffer,
 * and returns a report with a phase proposal, anchors, a plan draft (replan ticks only),
 * and the evaluated travel. It never writes canonical body state and never commits a
 * plan. The field is compact and allocation-free after Initialize.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Binding.h>
#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>
#include <Cbl/Coupling/Contract.h>

#include <cstdint>
#include <memory>

namespace Cbl::Pcmf
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /** Maximum displayed field weights. */
    inline constexpr std::uint32_t MaxDisplayedWeights{8U};

    /** One primitive weight for diagnostics and the demo HUD. */
    struct FieldWeightView
    {
        std::uint32_t PrimitiveId{0U};

        Coupling::MotionFraction Weight{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved{0U};

        float Distance{0.0F};
    };

    /** Read-only state for the demo HUD and tests. */
    struct PcmfObservability
    {
        std::uint32_t PatternId{0U};

        std::uint32_t ContactRegimeId{0U};

        std::uint32_t DirectionId{0U};

        std::uint32_t TerrainId{0U};

        std::uint32_t PrimitiveCount{0U};

        std::uint32_t TopK{0U};

        FieldWeightView Weights[MaxDisplayedWeights]{};

        std::uint32_t WeightCount{0U};

        std::uint16_t BodyPhase{0U};

        std::uint16_t PhaseRate{0U};

        std::uint16_t LimbPhase[Coupling::MaxMotionLimbs]{};

        std::uint16_t PhaseConfidence[Coupling::MaxMotionLimbs]{};

        std::uint32_t PhaseEpoch{0U};

        std::uint32_t AppliedPlanId{0U};

        std::uint32_t ProposedPlanId{0U};

        std::uint8_t TickKind{0U};

        std::uint8_t PlanState{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t PlanReserved{0U};

        std::uint32_t SupportMask{0U};

        std::uint32_t QualityFlags{0U};

        float RootHeight{0.0F};

        float LowestSupportHeight{0.0F};

        std::uint32_t ContactCount{0U};

        float AnchorSlip[Coupling::MaxMotionLimbs]{};

        float ForceResponseScale{0.0F};

        // Pattern and phase diagnostics.
        std::uint32_t PatternFlags{0U};

        std::uint8_t PatternChanged{0U};

        std::uint8_t TransitionActive{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t TransitionReserved{0U};

        std::uint32_t TransitionTicksRemaining{0U};

        std::uint32_t PatternChangeTick{0U};

        std::uint32_t PatternChangeCount{0U};

        float SupportTilt{0.0F};

        float StepHeight{0.0F};

        float PhaseWarp{0.0F};

        float ContactError[Coupling::MaxMotionLimbs]{};

        std::uint32_t ConflictMask{0U};

        float PhaseRateResponse{0.0F};

        // Plan diagnostics.
        std::uint32_t PlanFlags{0U};

        std::uint32_t PlanDraftId{0U};

        std::uint8_t PlanAccepted{0U};

        std::uint8_t PlanExpired{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t PlanReserved2{0U};

        std::uint32_t ReleasedAnchorMask{0U};

        std::uint32_t ValidAnchorMask{0U};

        std::uint32_t ReachingLimbs{0U};

        // Aim and foot diagnostics.
        float AimYawTarget{0.0F};

        float AimYawApplied{0.0F};

        float AimDistribution[5]{};

        float FootTarget[Coupling::MaxMotionLimbs][3]{};

        float FootActual[Coupling::MaxMotionLimbs][3]{};

        float HipPosition[Coupling::MaxMotionLimbs][3]{};

        float FootReachDistance[Coupling::MaxMotionLimbs]{};

        std::uint8_t FootClamped[Coupling::MaxMotionLimbs]{};

        // Binding and cadence-clamp payload (PhaseModel: the clamp reports the state, the
        // achieved speed, and the speed cap).

        /** Ladder state index from the query; zero when no state is selected. */
        std::uint32_t LadderStateId{0U};

        /** Binding state that presented the pattern; \c 0xFFFFFFFF when none applies. */
        std::uint32_t PhaseStateId{0xFFFFFFFFU};

        /** Achieved horizontal speed used by the phase advance, 16.16 m/s. */
        std::int32_t PhaseSpeed{0};

        /** Binding speed cap (stride times maximum cadence), 16.16 m/s. */
        std::int32_t PhaseSpeedCap{0};

        /** Binding stride of the presented state, metres; zero without a binding state. */
        float PhaseStrideM{0.0F};

        /** Binding maximum cadence of the presented state, hertz. */
        float PhaseCadenceMaxHz{0.0F};

        /** Binding stance window of the presented state, seconds. */
        float PhaseStanceWindowS{0.0F};

        /** One when the cadence clamp limited the phase rate this tick. */
        std::uint32_t CadenceClamped{0U};

        // Per-limb drive echo for the HUD; the kernel authors it and the animation only copies it.
        std::uint32_t PlantId[Coupling::MaxMotionLimbs]{};

        std::uint32_t LimbClock[Coupling::MaxMotionLimbs]{};

        std::int32_t RemainingImpulse[Coupling::MaxMotionLimbs]{};

        std::int32_t DeliveredImpulse[Coupling::MaxMotionLimbs]{};

        std::int32_t NormalLoad[Coupling::MaxMotionLimbs]{};

        std::int32_t Traction[Coupling::MaxMotionLimbs]{};

        /** Absolute plant slip, 20.12 m. */
        std::int32_t LimbSlip[Coupling::MaxMotionLimbs]{};

        std::uint16_t LimbFlags[Coupling::MaxMotionLimbs]{};

        std::uint16_t LimbTransmission[Coupling::MaxMotionLimbs]{};
    };

    /**
     * @brief PCMF configuration; written once at initialization.
     *
     * The binding, when one is configured, is the authoritative source of the per-state
     * stride, cadence, and stance window. The stride and rate bounds below are the
     * no-binding fallback for reference hosts.
     */
    struct PcmfConfig
    {
        /** Mid-stride used by the phase estimator when no binding and no pattern stride exists, metres. */
        float NominalStride{1.4F};

        /** Minimum and maximum phase advance per tick without a binding state, cycles. */
        float MinPhaseRate{0.008F};

        float MaxPhaseRate{0.12F};

        /** Bounded phase correction per tick. */
        float PhaseWarpRate{0.02F};

        /** Field top-k requested when a host builds the field. */
        std::uint32_t TopK{4U};

        /** Field softmax temperature; see \ref FieldSettings. */
        float Temperature{0.12F};

        /** Field phase keys per primitive; see \ref FieldSettings. */
        std::uint32_t PhaseKeys{8U};

        /** Pose transition length in ticks after a pattern change. */
        std::uint32_t TransitionTicks{6U};

        /** Force-to-pose gain and clamp, metres per unit normalized force. */
        float ForcePoseGain{0.02F};

        float MaxForcePoseOffset{0.04F};

        /** Phase-rate force gain, cycles/tick per unit normalized force. */
        float ForcePhaseGain{0.004F};

        /** Display-root residual caps, metres. */
        float MaxDisplayResidual{0.03F};

        float MaxPlantResidual{0.06F};

        /** Pose root correction cap, metres. */
        float MaxPoseRootOffset{0.12F};

        /** Reach clamp scale. */
        float ReachScale{0.98F};

        /** If true, the evaluator writes a plan draft on replan ticks. */
        std::uint8_t ProducePlanDraft{1U};

        /** If true, anchors are seeded from confirmed contacts. */
        std::uint8_t EnableAnchors{1U};

        /**
         * @brief Force one field primitive for a showcase/diagnostic preview; -1 blends normally.
         *
         * This is a read-only debug selection. It does not change contact planning, the
         * discrete pattern, or the pose solve; it only replaces the field weight vector
         * with a single primitive at the current phase.
         */
        std::int32_t ForcedPrimitiveId{-1};

        std::uint16_t Reserved{0U};

        // Plan and contact-solve settings.

        /** Draft horizon in ticks. */
        std::uint32_t PlanHorizonTicks{24U};

        /** Foothold candidates per limb. */
        std::uint32_t FootholdCandidates{4U};

        /** Accepted support height window relative to the query support planes, metres. */
        float PlanSupportMargin{0.02F};

        float MaxStepHeight{0.22F};

        /** Pelvis height above the lowest valid support, metres. */
        float PelvisHeight{0.90F};

        /** Sole-point offset below the ankle, metres. */
        float FootHeight{0.08F};

        /** Bounded pre-contact request per limb, contract impulse raw. */
        std::uint32_t MaxPreContactImpulse{262144U};

        /** Bounded pelvis shift/crouch and force pose limits. */
        float MaxPelvisShift{0.04F};

        float MaxCrouch{0.05F};

        float MaxForcePitch{0.25F};

        float MaxForceRoll{0.20F};

        float MaxTorsoLean{0.30F};

        /** Bounded aim yaw, radians. */
        float MaxAimYaw{1.20F};

        /** Absolute anchor slip that releases a plant, metres. */
        float SlipLimit{0.08F};

        /** Landing grace before the post-grace slip peak is recorded. */
        std::uint32_t AnchorGraceTicks{2U};

        /** Force deadband as a fraction of body weight and the low-pass factor. */
        float ForceDeadbandFraction{0.02F};

        float ForceFilterAlpha{0.5F};

        float Gravity{9.81F};

        /** Default mass when the query leaves it unset, kilograms. */
        float DefaultMassKg{70.0F};

        /** Per-axis pattern hysteresis in ticks. */
        std::uint32_t RegimeHysteresis{4U};

        std::uint32_t DirectionHysteresis{4U};

        std::uint32_t TerrainHysteresis{6U};

        /** Contact-window error beyond which the phase proposal reports a conflict. */
        float PhaseConflictThreshold{0.35F};

        /** Confidence response per agreeing/disagreeing loaded tick. */
        float ConfidenceRise{0.20F};

        float ConfidenceFall{0.50F};

        /** Terrain thresholds: support tilt in radians and step height in metres. */
        float SlopeTiltThreshold{0.105F};

        float StairHeightThreshold{0.08F};
    };

    /**
     * @brief PCMF backend implementing the motion contract.
     *
     * Initialize once. Evaluate is deterministic and allocation-free. The caller owns
     * the pose buffer; a buffer too small for the skeleton is rejected with
     * \c MotionQualityFlag::PoseOverflow and the previous pose is kept.
     */
    class PcmfBackend
    {
    public:
        PcmfBackend();
        ~PcmfBackend();
        PcmfBackend(const PcmfBackend&) = delete;
        PcmfBackend& operator=(const PcmfBackend&) = delete;
        PcmfBackend(PcmfBackend&&) = delete;
        PcmfBackend& operator=(PcmfBackend&&) = delete;

        /**
         * @brief Bind the skeleton and adopt a caller-built field without a binding.
         *
         * Keeps the prototype fallback: the phase uses the built-in pattern stride and the
         * configured per-tick rate bounds.
         *
         * @param InSkeleton Bind skeleton; must match the field's bind skeleton.
         * @param InField Fully built field, moved into the backend.
         * @param InConfig Backend configuration.
         * @return false when the skeleton or field is invalid.
         */
        [[nodiscard]] bool Initialize(const Skeleton& InSkeleton, Field&& InField, const PcmfConfig& InConfig) noexcept;

        /**
         * @brief Bind the skeleton, adopt a caller-built field, and configure the rig binding.
         *
         * The binding supplies the per-state stride, cadence, and stance window and the
         * slot-to-channel mapping. It is validated against the skeleton here; an empty view
         * selects the same prototype fallback as the three-argument overload.
         *
         * @param InSkeleton Bind skeleton; must match the field's bind skeleton.
         * @param InField Fully built field, moved into the backend.
         * @param InBinding Binding view; copied into the backend, so the caller may release it.
         * @param InConfig Backend configuration.
         * @return false when the skeleton, field, or binding is invalid.
         */
        [[nodiscard]] bool Initialize(const Skeleton& InSkeleton,
                                      Field&& InField,
                                      const BindingView& InBinding,
                                      const PcmfConfig& InConfig) noexcept;

        /** @return The number of primitives in the adopted field. */
        [[nodiscard]] std::uint32_t GetPrimitiveCount() const noexcept;

        /** @return Public description of one field primitive. */
        [[nodiscard]] FieldPrimitiveInfo GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept;

        /** @brief Select one field primitive for a showcase preview (-1 restores blending). */
        void SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept;

        /** Clear phase, anchors, transitions, and history. */
        void Reset() noexcept;

        /** @return Whether Initialize succeeded. */
        [[nodiscard]] bool IsInitialized() const noexcept;

        /**
         * @brief Evaluate one tick.
         *
         * @param InQuery Solver-authored query with the committed plan and tick kind.
         * @param OutPose Caller-owned pose buffer.
         * @param OutReport Report for this tick.
         * @return true when a valid pose was written.
         */
        [[nodiscard]] bool Evaluate(const Coupling::MotionQuery& InQuery,
                                    Coupling::MotionPoseBuffer& OutPose,
                                    Coupling::MotionReport& OutReport) noexcept;

        /** @return The bound skeleton. */
        [[nodiscard]] const Skeleton& GetSkeleton() const noexcept;

        /** @return The configuration. */
        [[nodiscard]] const PcmfConfig& GetConfig() const noexcept;

        /** @return The configured binding view; empty when the backend runs the fallback. */
        [[nodiscard]] const BindingView& GetBinding() const noexcept;

        /** @return Last-tick diagnostics. */
        [[nodiscard]] const PcmfObservability& GetObservability() const noexcept;

    private:
        struct Impl;

        std::unique_ptr<Impl> State;
    };

    /**
     * @brief Null/pose-hold backend with no plan source.
     *
     * It returns a held bind pose, `PlanState = NoPlan`, phase confidence 0, and no
     * predicted force. The coupling layer then falls back to confirmed contact.
     */
    class NullPoseBackend
    {
    public:
        [[nodiscard]] bool Initialize(const Skeleton& InSkeleton) noexcept;

        void Reset() noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        [[nodiscard]] bool Evaluate(const Coupling::MotionQuery& InQuery,
                                    Coupling::MotionPoseBuffer& OutPose,
                                    Coupling::MotionReport& OutReport) noexcept;

        [[nodiscard]] const Skeleton& GetSkeleton() const noexcept;

    private:
        Skeleton Binding{};

        Pose HeldPose{};

        std::uint8_t Initialized{0U};
    };
}  // namespace Cbl::Pcmf
