// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.h
 * @brief Contact-constrained pose solve.
 *
 * The solve places the root at the canonical body position, resolves planted feet
 * against their stable world anchors or planned footholds with two-bone analytic IK,
 * shapes the pose from the per-limb kernel force, distributes the aim yaw, evaluates one
 * full FK, and reports anchors and display ledger data. It never writes query or body
 * state.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Pattern.h>
#include <Cbl/Animation/Pcmf/Phase.h>
#include <Cbl/Animation/Pcmf/Skeleton.h>
#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/MotionData.h>

#include <cstdint>

namespace Cbl::Pcmf
{
    /** Solver settings; written once from the PCMF configuration. */
    struct SolveSettings
    {
        /** Pelvis height above the lowest valid support, metres. */
        float PelvisHeight{0.90F};

        /** Bounded pelvis shift from load asymmetry, metres. */
        float MaxPelvisShift{0.04F};

        /** Bounded crouch from vertical load, metres. */
        float MaxCrouch{0.05F};

        /** Bounded pose offset from the force response, metres. */
        float MaxForcePoseOffset{0.04F};

        /** Force-response gains. */
        float ForcePoseGain{0.02F};

        float ForcePhaseGain{0.004F};

        /** Bounded force foot pitch/roll, radians. */
        float MaxForcePitch{0.25F};

        float MaxForceRoll{0.20F};

        /** Bounded torso lean from force, radians. */
        float MaxTorsoLean{0.30F};

        /** Aim yaw limits, radians. */
        float MaxAimYaw{1.20F};

        float AimWeightPelvis{0.30F};

        float AimWeightSpine{0.35F};

        float AimWeightNeck{0.15F};

        float AimWeightHead{0.20F};

        float AimLimitPelvis{0.35F};

        float AimLimitSpine{0.45F};

        float AimLimitNeck{0.35F};

        float AimLimitHead{0.35F};

        /** Absolute anchor slip that releases the plant, metres. */
        float SlipLimit{0.08F};

        /** Landing grace ticks before the post-grace peak is recorded. */
        std::uint32_t GraceTicks{2U};

        /** Leg reach scale for two-bone IK. */
        float ReachScale{0.98F};

        /** Sole-point offset below the ankle, metres. */
        float FootHeight{0.08F};

        float Gravity{9.81F};

        /** Force deadband as a fraction of body weight. */
        float ForceDeadband{0.02F};

        /** Force low-pass factor per tick. */
        float ForceFilterAlpha{0.5F};

        /** Display-residual caps and ledger limits, metres. */
        float MaxDisplayResidual{0.03F};

        float MaxPlantResidual{0.06F};

        /** Pose root offset cap, metres. */
        float MaxPoseRootOffset{0.12F};

        /** Maximum root drop used for a reach clamp, metres. */
        float MaxRootDrop{0.15F};

        /** Default mass when the query leaves it unset, kilograms. */
        float DefaultMassKg{70.0F};

        /** When true, confirmed contacts seed stable world anchors. */
        std::uint8_t EnableAnchors{1U};

        std::uint8_t Reserved{0U};

        std::uint16_t Reserved2{0U};
    };

    /** Per-limb foot target and solved sole point. */
    struct FootSolveState
    {
        Vector3 Target{};

        Vector3 Actual{};

        float ReachDistance{0.0F};

        std::uint8_t HasTarget{0U};

        std::uint8_t Clamped{0U};

        std::uint8_t Planned{0U};
    };

    /** One-tick solve input. */
    struct SolveInput
    {
        const Skeleton* SkeletonData{nullptr};

        const Coupling::MotionQuery* Query{nullptr};

        const PatternSelection* Pattern{nullptr};

        const PhaseEstimate* Phase{nullptr};

        /** Committed plan for this tick, or null when none is applied. */
        const Coupling::ContactPlan* AppliedPlan{nullptr};

        /** Base local pose from the field, already transition-blended. */
        const Pose* BasePose{nullptr};

        std::uint8_t PlanValid{0U};

        std::uint8_t PatternChanged{0U};

        std::uint8_t Teleport{0U};

        std::uint8_t PlanExpired{0U};

        /** Limbs whose committed foothold/support changed. */
        std::uint32_t PlanChangedLimbs{0U};
    };

    /** One-tick solve output. */
    struct SolveOutput
    {
        Pose PoseOut{};

        WorldPose World{};

        Vector3 RootPosition{};

        float RootYaw{0.0F};

        Coupling::MotionAnchor Anchors[Coupling::MaxMotionLimbs]{};

        Coupling::MotionForceResponse ForceResponse[Coupling::MaxMotionLimbs]{};

        Coupling::MotionDisplayRoot Display{};

        Coupling::MotionPosition PoseRootOffset[3]{};

        Coupling::MotionPosition PoseCorrection[3]{};

        Coupling::MotionAngle PoseCorrectionYaw{0};

        FootSolveState Feet[Coupling::MaxMotionLimbs]{};

        Vector3 HipPosition[Coupling::MaxMotionLimbs]{};

        /** Aim yaw split across pelvis, spine, chest, neck, and head. */
        float AimDistribution[5]{};

        float AimYawApplied{0.0F};

        /** Bounded phase-rate response for the next phase update, cycles/tick. */
        float PhaseRateResponse{0.0F};

        float ForceResponseScale{0.0F};

        float LowestSupportHeight{0.0F};

        float RootHeight{0.0F};

        std::uint32_t QualityFlags{0U};

        std::uint32_t ValidAnchorMask{0U};

        std::uint32_t ReleasedAnchorMask{0U};

        std::uint32_t ContactMask{0U};

        std::uint32_t ReachingLimbs{0U};

        std::uint32_t SolveTicks{0U};
    };

    /**
     * @brief Compute the bounded phase-rate contribution from query force summaries.
     *
     * This helper is shared by the phase update and the solve so both observe the same
     * force-rate term within one tick.
     */
    [[nodiscard]] float ComputePhaseRateHint(const Coupling::MotionQuery& InQuery,
                                             float InGravity,
                                             float InDefaultMassKg,
                                             float InForcePhaseGain) noexcept;

    /** @brief Stateful contact solver: anchors, force filters, and display ledgers. */
    class ContactSolver
    {
    public:
        ContactSolver() = default;

        /** Clear anchors, force filters, plant ids, and display ledgers. */
        void Reset() noexcept;

        /** @return The next plant id. */
        [[nodiscard]] std::uint32_t GetNextPlantId() const noexcept;

        /** Run one tick. */
        void Solve(const SolveInput& InInput, const SolveSettings& InSettings, SolveOutput& OutOutput) noexcept;

    private:
        struct AnchorSlot
        {
            Vector3 Point{};

            float Slip{0.0F};

            float PeakSlip{0.0F};

            float PeakSlipPostGrace{0.0F};

            std::uint32_t PlantId{0U};

            std::uint32_t Age{0U};

            std::uint32_t Grace{0U};

            std::uint8_t Valid{0U};

            std::uint8_t ReleaseReason{0U};
        };

        /** Release \p InOutSlot with \p InReason, keeping the last point and peaks. */
        static void Release(AnchorSlot& InOutSlot, Coupling::AnchorReleaseReason InReason) noexcept;

        AnchorSlot Anchors_[Coupling::MaxMotionLimbs]{};

        float FilteredNormal_[Coupling::MaxMotionLimbs]{};

        float FilteredTangential_[Coupling::MaxMotionLimbs]{};

        std::uint32_t NextPlantId_{1U};

        float PreviousRootHeight_{0.0F};

        float DisplayResidualZ_{0.0F};

        float PlantDisplayLedgerZ_{0.0F};

        std::uint32_t DisplayPlantId_{0U};

        std::uint8_t Initialized_{0U};
    };
}  // namespace Cbl::Pcmf
