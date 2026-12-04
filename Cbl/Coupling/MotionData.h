// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionData.h
 * @brief Motion contract data blocks shared by the kernel, coupling layer, and PCMF.
 *
 * The contract is fixed-capacity and trivially copyable. It uses explicit fixed-point
 * integers so the kernel boundary and the replay record do not depend on floating-point
 * representation:
 *
 * | Quantity | Storage | Quantum |
 * |---|---|---|
 * | Position, anchor, root, pose translation | int32 | 1/4096 m, 20.12 |
 * | Speed, surface velocity | int32 | 1/65536 m/s, 16.16 |
 * | Angle, yaw rate | int32 | 1/65536 rad, 16.16 |
 * | Direction axis | int16 | Q0.15 |
 * | Ratio, load share, confidence | uint16 | Q0.15 |
 * | Normal force | int32 | 1/1024 N |
 * | Impulse | int32 | 1/65536 kg m/s |
 *
 * The blocks here are the physical and animation data that cross the layer boundary.
 * Pose is written to a caller-owned buffer; it is not a handle with a lifetime across
 * the boundary. No block owns memory.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Coupling
{
    /** Maximum per-limb channels; matches the contact solver and the reference geometry. */
    inline constexpr std::uint32_t MaxMotionLimbs{8U};

    /** Bit mask with one bit per motion limb. */
    inline constexpr std::uint32_t MotionAllLimbsMask{(1U << MaxMotionLimbs) - 1U};

    /** Maximum sole contact points: 8 limbs x 4 sole points. */
    inline constexpr std::uint32_t MaxContactPoints{32U};

    /** Maximum support planes: one per loaded limb. */
    inline constexpr std::uint32_t MaxMotionSupports{8U};

    /** Maximum contact frames: one per sole point. */
    inline constexpr std::uint32_t MaxContactFrames{32U};

    /** Maximum pose joints in one reported pose. */
    inline constexpr std::uint32_t MaxPoseJoints{128U};

    /** Maximum trajectory samples in a solver-authored reachable trajectory. */
    inline constexpr std::uint32_t MaxMotionTrajectorySamples{8U};

    /** Maximum contact-plan horizon in ticks. */
    inline constexpr std::uint32_t MaxPlanHorizon{64U};

    /** Maximum foothold candidates per limb. */
    inline constexpr std::uint32_t MaxFootholdCandidates{4U};

    /** Maximum environment height samples in the query. */
    inline constexpr std::uint32_t MaxEnvironmentHeights{64U};

    /** Maximum contact-hole records in one report. */
    inline constexpr std::uint32_t MaxContactHoles{16U};

    /** Q0.15 one. */
    inline constexpr std::uint16_t MotionFractionOne{32767U};

    /** Position quantum: 1/4096 m. */
    inline constexpr std::int32_t MotionPositionQuantum{4096};

    /** 20.12 position range: [-128, 128) m. */
    inline constexpr std::int32_t MotionPositionMin{-128 * MotionPositionQuantum};

    inline constexpr std::int32_t MotionPositionMax{128 * MotionPositionQuantum};

    /** Fixed-point position, 20.12 m. */
    using MotionPosition = std::int32_t;

    /** Fixed-point speed, 16.16 m/s. */
    using MotionSpeed = std::int32_t;

    /** Fixed-point angle, 16.16 rad. */
    using MotionAngle = std::int32_t;

    /** Fixed-point vertical height, 20.12 m. */
    using MotionHeight = std::int32_t;

    /** Q0.15 ratio. */
    using MotionFraction = std::uint16_t;

    /** Normal force, 1/1024 N. */
    using MotionForce = std::int32_t;

    /** Impulse, 1/65536 kg m/s. */
    using MotionImpulse = std::int32_t;

    /** Tick kind at the plan boundary. */
    enum class PlanTickKind : std::uint8_t
    {
        Replan = 0U,

        Lease = 1U,
    };

    /** Plan slot state. Only \c Committed is executable. */
    enum class PlanState : std::uint8_t
    {
        NoPlan = 0U,

        Draft = 1U,

        Committed = 2U,

        Rejected = 3U,
    };

    /** Per-limb contact state. */
    enum class ContactState : std::uint8_t
    {
        /** Not in support. */
        Swing = 0U,

        /** The kernel confirmed a loaded contact. */
        Confirmed = 1U,

        /** The committed plan contains a plant, but the kernel has not confirmed it yet. */
        PlanConfirmedSpeculative = 2U,

        /** A transition not contained in the committed plan; no predicted force. */
        UnpredictedTransition = 3U,
    };

    /** Contact regime axis of the discrete pattern tuple. */
    enum class ContactRegime : std::uint8_t
    {
        Walk = 0U,

        Jog = 1U,

        Run = 2U,

        Stop = 3U,

        Turn = 4U,

        Flight = 5U,

        Land = 6U,
    };

    /** Direction/aim axis of the discrete pattern tuple. */
    enum class GaitDirection : std::uint8_t
    {
        Forward = 0U,

        Back = 1U,

        StrafeLeft = 2U,

        StrafeRight = 3U,

        AimLeft = 4U,

        AimRight = 5U,
    };

    /** Terrain adaptation axis of the discrete pattern tuple. */
    enum class TerrainClass : std::uint8_t
    {
        Flat = 0U,

        Slope = 1U,

        Stair = 2U,
    };

    /** Why the PCMF released a world anchor. */
    enum class AnchorReleaseReason : std::uint8_t
    {
        None = 0U,

        ContactLost = 1U,

        PlanChanged = 2U,

        ReachLimit = 3U,

        SupportPolytope = 4U,

        SlipLimit = 5U,

        PhaseConflict = 6U,

        RollReseat = 7U,

        SolveFailed = 8U,

        Teleport = 9U,

        PlanExpired = 10U,

        /** The committed plan's plant for the limb changed. */
        PlantChanged = 11U,
    };

    /** Prediction validity for one report channel. */
    enum class PredictionValidity : std::uint8_t
    {
        Fallback = 0U,

        Uncertain = 1U,

        Stable = 2U,
    };

    /** Plan flag bits. */
    enum class PlanFlag : std::uint32_t
    {
        None = 0U,

        /** A saturated trajectory or foothold was clipped. */
        Saturated = 1U,

        /** No candidate foothold was available. */
        NoCandidate = 2U,

        /** The plan has low confidence. */
        LowConfidence = 4U,

        /** A refresh kept the plan id and phase epoch. */
        Refresh = 8U,

        /** A fallback pattern was selected. */
        Fallback = 16U,

        /** The lease was extended because no replan occurred. */
        LeaseExtended = 32U,

        /** Expected load/impulse arrays are valid. */
        ExpectedLoadValid = 64U,
    };

    /** Phase flag bits. */
    enum class PhaseFlag : std::uint32_t
    {
        None = 0U,

        /** The kernel contact and the proposed phase conflict. */
        Conflict = 1U,

        /** The phase epoch was reset. */
        Reset = 2U,

        /** The predictor must use the last actual report. */
        Fallback = 4U,

        /** Bootstrap, even if contact evidence exists. */
        Bootstrap = 8U,

        /** The phase rate reached the binding's maximum cadence and was clamped. */
        CadenceClamped = 16U,
    };

    /** Quality flag bits reported by the animation layer. */
    enum class MotionQualityFlag : std::uint32_t
    {
        None = 0U,

        /** The pose solve did not converge; the last valid pose is held. */
        SolveFailed = 1U,

        /** A leg target was reach-clamped. */
        ReachClamped = 2U,

        /** A support point was unavailable. */
        NoSupport = 4U,

        /** A contact frame was malformed or incomplete. */
        FrameInvalid = 8U,

        /** The field has no coverage for the query; it held the nearest pattern. */
        OutOfCoverage = 16U,

        /** The display residual hit its cap and was clamped. */
        DisplayClamped = 32U,

        /** The force response hit its cap. */
        ForceClamped = 64U,

        /** The pose buffer was smaller than the skeleton. */
        PoseOverflow = 128U,

        /** The plan draft was rejected. */
        PlanRejected = 256U,

        /** The null backend is active. */
        NullBackend = 512U,
    };

    /** Prediction flag bits in the coupling ledger. */
    enum class PredictionFlag : std::uint32_t
    {
        None = 0U,

        Predicted = 1U,

        Fallback = 2U,

        PhaseUncertain = 4U,

        AnchorUncertain = 8U,

        CorrectionClipped = 16U,

        Speculative = 32U,

        ContactHole = 64U,

        DebtSaturated = 128U,

        DebtUnrepaid = 256U,
    };

    /**
     * @brief Per-limb drive flag bits carried by the query and the report.
     *
     * The bits describe the kernel's plant record for one limb this tick; the animation echoes
     * them and never authors them.
     */
    enum class MotionLimbFlag : std::uint16_t
    {
        None = 0U,

        /** The plant record is valid. */
        Valid = 1U,

        /** The plant is at the kinetic cone. */
        Sliding = 2U,

        /** The per-plant switch is open: it gates the drive and the absorption. */
        Enabled = 4U,

        /** The enable tick came after the windup window; the authored impulse is shortened. */
        WindupMiss = 8U,

        /** The authored impulse was not fully delivered; \c RemainingImpulse is nonzero. */
        ImpulseShort = 16U,

        /** The plant-resultant friction cone clipped the drive. */
        FrictionClip = 64U,

        /** The anchor slip exceeded its release limit. */
        AnchorSlip = 512U,

        /** \c Transmission is valid for the reported plant. */
        TransmissionValid = 1024U,
    };

    /** Every defined @ref MotionLimbFlag bit. */
    inline constexpr std::uint16_t MotionLimbFlagMask{static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(MotionLimbFlag::Valid) | static_cast<std::uint16_t>(MotionLimbFlag::Sliding) |
        static_cast<std::uint16_t>(MotionLimbFlag::Enabled) | static_cast<std::uint16_t>(MotionLimbFlag::WindupMiss) |
        static_cast<std::uint16_t>(MotionLimbFlag::ImpulseShort) |
        static_cast<std::uint16_t>(MotionLimbFlag::FrictionClip) |
        static_cast<std::uint16_t>(MotionLimbFlag::AnchorSlip) |
        static_cast<std::uint16_t>(MotionLimbFlag::TransmissionValid))};

    /** Coupling event bits in the ledger. */
    enum class MotionEvent : std::uint32_t
    {
        None = 0U,

        PlanApplied = 1U,

        PlanCommitted = 2U,

        PlanRefresh = 4U,

        PlanChanged = 8U,

        LeaseExtended = 16U,

        LeaseExpired = 32U,

        AnchorsReleased = 64U,

        PredictionFallback = 128U,

        ModeSwitched = 256U,

        Teleport = 512U,

        Rollback = 1024U,
    };

    [[nodiscard]] constexpr bool HasPlanFlag(std::uint32_t InFlags, PlanFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr bool HasPhaseFlag(std::uint32_t InFlags, PhaseFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr bool HasQualityFlag(std::uint32_t InFlags, MotionQualityFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr bool HasPredictionFlag(std::uint32_t InFlags, PredictionFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr bool HasMotionEvent(std::uint32_t InFlags, MotionEvent InEvent) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InEvent)) != 0U;
    }

    [[nodiscard]] constexpr bool HasMotionLimbFlag(std::uint16_t InFlags, MotionLimbFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /** World position in the kernel frame: X/Y horizontal, Z up. */
    struct MotionVector
    {
        MotionPosition X{0};

        MotionPosition Y{0};

        MotionPosition Z{0};
    };

    static_assert(sizeof(MotionVector) == 12U, "motion vector must stay 12 bytes");

    /** Unit direction, one Q0.15 axis per component. */
    struct MotionDirection
    {
        std::int16_t X{0};

        std::int16_t Y{static_cast<std::int16_t>(MotionFractionOne)};

        std::int16_t Z{0};
    };

    static_assert(sizeof(MotionDirection) == 6U, "motion direction must stay 6 bytes");

    /** One trajectory sample of the solver-authored reachable envelope. */
    struct MotionTrajectorySample
    {
        MotionVector Position{};

        MotionVector Velocity{};

        MotionDirection Facing{};

        /** Sample time in ticks from the query tick. */
        std::uint16_t TimeTicks{0U};

        /** Contact-phase mask from the applied plan. */
        std::uint16_t ContactMask{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        /** Flags: saturated, unknown, slope. */
        std::uint32_t Flags{0U};

        /** Available acceleration/force envelope, 1/1024. */
        std::int32_t AvailableAcceleration{0};

        /** Required impulse estimate, 1/65536 kg m/s. */
        MotionImpulse RequiredImpulse{0};
    };

    /**
     * @brief Per-limb drive block supplied by the kernel and echoed by the report.
     *
     * One plant is one continuous confirmation of a limb's contact, from the first loaded tick to
     * loss. The block is the only per-limb physical channel of the contract: the query fills it
     * from the kernel plant record and the report repeats it unchanged for the evaluated plants.
     */
    struct MotionLimb
    {
        /** @ref ContactState of the plant for this limb. */
        ContactState Contact{ContactState::Swing};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint8_t Reserved0{0U};

        /** @ref MotionLimbFlag bits for the plant record. */
        std::uint16_t Flags{0U};

        /** Monotonic id of the current plant; 0 before the first plant. */
        std::uint32_t PlantId{0U};

        /** Ticks since the plant's first loaded tick. */
        std::uint32_t LimbClock{0U};

        /** Authored impulse the plant has not delivered, 1/65536 kg m/s. */
        MotionImpulse RemainingImpulse{0};

        /** Drive impulse credited to the body this tick, 1/65536 kg m/s. */
        MotionImpulse DeliveredImpulse{0};

        /** Normal load carried by the limb this tick, 1/1024 N. */
        MotionForce NormalLoad{0};

        /** Tangential impulse the static or kinetic cone allows this tick, 1/65536 kg m/s. */
        MotionImpulse Traction{0};

        /** Absolute anchor slip for the plant, 20.12 m. */
        MotionPosition Slip{0};

        /** Plant transmission, Q0.15. */
        MotionFraction Transmission{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved1{0U};
    };

    static_assert(sizeof(MotionLimb) == 36U, "per-limb drive block must stay 36 bytes");
    static_assert(std::is_trivially_copyable_v<MotionLimb>, "per-limb drive block must be trivially copyable");
    static_assert(std::is_standard_layout_v<MotionLimb>, "per-limb drive block must be standard layout");

    /** One indexed contact point. */
    struct MotionContactPoint
    {
        std::uint8_t LimbId{0U};

        std::uint8_t SolePointIndex{0U};

        std::uint8_t Loaded{0U};

        std::uint8_t Reserved{0U};

        std::uint16_t FrameId{0U};

        std::uint16_t PlaneId{0U};

        MotionVector Point{};

        MotionDirection Normal{};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        /** Support-patch slope in the plane frame, 16.16. */
        std::int32_t GradientX{0};

        std::int32_t GradientY{0};
    };

    /** Support plane for one loaded limb. */
    struct MotionSupport
    {
        MotionVector Point{};

        MotionDirection Normal{};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        MotionVector SurfaceVelocity{};

        /** Static friction, Q0.15. */
        MotionFraction Friction{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved1{0U};

        /** Normal force, 1/1024 N. */
        MotionForce NormalForce{0};

        /** Load share, Q0.15. */
        MotionFraction LoadShare{0U};

        /** Traction budget, Q0.15. */
        MotionFraction Traction{0U};

        /** CoP in the plane, 20.12 m. */
        MotionVector CoP{};

        /** Ticks since the anchor was planted. */
        std::uint16_t AnchorAge{0U};

        std::uint8_t Channel{0xFFU};

        std::uint8_t ContactFrameBase{0U};

        std::uint8_t ContactFrameCount{0U};

        std::uint8_t Flags{0U};

        std::uint16_t Reserved{0U};
    };

    /** Per-sole-point contact frame. */
    struct MotionContactFrame
    {
        std::uint8_t ContactPointId{0U};

        std::uint8_t LimbId{0U};

        std::uint8_t SolePointIndex{0U};

        std::uint8_t Reserved{0U};

        std::uint16_t FrameId{0U};

        std::uint16_t PlaneId{0U};

        MotionVector Point{};

        MotionDirection Normal{};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        std::int32_t GradientX{0};

        std::int32_t GradientY{0};
    };

    /** Per-limb contact-plan entry. */
    struct MotionLimbPlan
    {
        std::uint32_t PlantTick{0U};

        std::uint32_t ReleaseTick{0U};

        MotionVector Foothold{};

        std::uint8_t SupportPlaneId{0xFFU};

        std::uint8_t ContactFrameBase{0U};

        std::uint8_t ContactFrameCount{0U};

        std::uint8_t Flags{0U};

        /** Chosen-foothold confidence, Q0.15. */
        MotionFraction Confidence{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        /** Swing clearance, 20.12 m. */
        MotionPosition SwingClearance{0};

        std::uint32_t Reserved{0U};
    };

    /** One foothold candidate. */
    struct MotionFootholdCandidate
    {
        MotionVector Point{};

        MotionDirection Normal{};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        /** Deterministic score, 16.16; higher is better. */
        std::int32_t Score{0};

        std::uint16_t FrameId{0U};

        std::uint8_t Valid{0U};

        std::uint8_t Reserved{0U};
    };

    /**
     * @brief Contact plan for one horizon.
     *
     * The layout is shared by the draft and the committed slot. A draft is never
     * executable; only the coupling layer promotes a validated draft.
     */
    struct ContactPlan
    {
        std::uint32_t PlanId{0U};

        PlanTickKind TickKind{PlanTickKind::Replan};

        PlanState State{PlanState::NoPlan};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved0{0U};

        std::uint32_t PlanValidFrom{0U};

        std::uint32_t PlanValidTo{0U};

        std::uint32_t PlanLeaseTicks{0U};

        std::uint32_t LeaseRemaining{0U};

        std::uint32_t MaxLeaseTicks{MaxPlanHorizon};

        std::uint32_t CommitTick{0U};

        std::uint32_t PatternId{0U};

        std::uint32_t PhaseEpoch{0U};

        std::uint32_t CandidateCount{0U};

        std::uint32_t Flags{0U};

        /** Number of valid entries in \c SupportSchedule. */
        std::uint32_t SupportScheduleCount{0U};

        /** Per-tick support mask; bit \c l means limb \c l is planned in support. */
        std::uint8_t SupportSchedule[MaxPlanHorizon]{};

        /** Per-limb/tick expected normal impulse, 1/65536 kg m/s. */
        MotionImpulse ExpectedNormalImpulse[MaxMotionLimbs][MaxPlanHorizon]{};

        /** Per-limb/tick expected load share, Q0.15. */
        MotionFraction ExpectedLoadShare[MaxMotionLimbs][MaxPlanHorizon]{};

        /** Bounded pre-contact request, 1/65536 kg m/s. */
        MotionImpulse PreContactImpulse[MaxMotionLimbs]{};

        MotionLimbPlan Limbs[MaxMotionLimbs]{};

        MotionFootholdCandidate Footholds[MaxMotionLimbs][MaxFootholdCandidates]{};
    };

    /**
     * @brief Transport view of the committed plan's drive window for the kernel.
     *
     * The coupling layer builds it from the committed plan with \c MakeDrivePlanView and the host
     * passes it to the kernel drive step. The kernel selection order is this plan, then the pattern
     * window, then the binding stance window. A limb bit is set exactly when that limb carries a
     * non-empty plant window \c [PlantTick, ReleaseTick): the window is the enabled interval and
     * \c ReleaseTick is its exclusive end.
     */
    struct DrivePlanView
    {
        /** Plan id the window belongs to. */
        std::uint32_t PlanId{0U};

        /** First tick the plan is valid for; the validity window is \c [ValidFrom, ValidTo). */
        std::uint32_t ValidFrom{0U};

        /** Exclusive end of the plan validity window. */
        std::uint32_t ValidTo{0U};

        /** Bit per limb: set when the limb carries a non-empty plant window. */
        std::uint32_t LimbMask{0U};

        /** Absolute plant tick per limb; meaningful only where \c LimbMask is set. */
        std::uint32_t PlantTick[MaxMotionLimbs]{};

        /** Absolute release tick per limb; the exclusive end of the enabled window. */
        std::uint32_t ReleaseTick[MaxMotionLimbs]{};
    };

    static_assert(sizeof(DrivePlanView) == 80U, "drive plan view must stay 80 bytes");
    static_assert(std::is_trivially_copyable_v<DrivePlanView>, "drive plan view must be trivially copyable");
    static_assert(std::is_standard_layout_v<DrivePlanView>, "drive plan view must be standard layout");

    /**
     * @brief Build the kernel transport view from the committed plan.
     *
     * The plan id, the validity window, and every limb's plant/release ticks are copied
     * unchanged. The limb mask marks a limb exactly when \c ReleaseTick > \c PlantTick.
     */
    [[nodiscard]] constexpr DrivePlanView MakeDrivePlanView(const ContactPlan& InPlan) noexcept
    {
        DrivePlanView view{};
        view.PlanId = InPlan.PlanId;
        view.ValidFrom = InPlan.PlanValidFrom;
        view.ValidTo = InPlan.PlanValidTo;
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            view.PlantTick[limb] = InPlan.Limbs[limb].PlantTick;
            view.ReleaseTick[limb] = InPlan.Limbs[limb].ReleaseTick;
            if (InPlan.Limbs[limb].ReleaseTick > InPlan.Limbs[limb].PlantTick)
            {
                view.LimbMask |= (1U << limb);
            }
        }
        return view;
    }

    /** One local pose joint: fixed-point translation and Q0.15 rotation. */
    struct MotionPoseJoint
    {
        MotionVector Translation{};

        std::int16_t RotationX{0};

        std::int16_t RotationY{0};

        std::int16_t RotationZ{0};

        std::int16_t RotationW{static_cast<std::int16_t>(MotionFractionOne)};

        std::uint32_t Flags{0U};
    };

    static_assert(sizeof(MotionPoseJoint) == 24U, "pose joint must stay 24 bytes");

    /**
     * @brief Caller-owned pose buffer.
     *
     * The backend writes at most \c MaxPoseJoints local transforms. A buffer with a
     * smaller capacity reports \c PoseOverflow and is not partially adopted.
     */
    struct MotionPoseBuffer
    {
        std::uint32_t JointCount{0U};

        std::uint32_t Capacity{MaxPoseJoints};

        std::uint32_t SkeletonId{0U};

        MotionVector RootDelta{};

        MotionAngle RootDeltaYaw{0};

        MotionPoseJoint Joints[MaxPoseJoints]{};
    };

    /** A stable world anchor for one limb. */
    struct MotionAnchor
    {
        MotionVector Point{};

        /** Ticks since plant. */
        std::uint32_t Age{0U};

        /** Monotonic plant id. */
        std::uint32_t PlantId{0U};

        /** Absolute anchor slip, 20.12 m. */
        MotionPosition Slip{0};

        /** Peak absolute slip for the current plant, 20.12 m. */
        MotionPosition PeakSlip{0};

        /** Peak absolute slip after the landing grace, 20.12 m. */
        MotionPosition PeakSlipPostGrace{0};

        /** Release reason from \c AnchorReleaseReason. */
        std::uint8_t ReleaseReason{0U};

        std::uint8_t Valid{0U};

        std::uint16_t GraceTicks{0U};

        std::uint32_t Flags{0U};
    };

    /** Display-only residual and its accounting. */
    struct MotionDisplayRoot
    {
        MotionVector Residual{};

        MotionAngle Yaw{0};

        MotionVector PerTickLedger{};

        MotionVector PerPlantLedger{};

        MotionVector MaxResidual{};

        MotionAngle MaxYaw{0};

        std::uint32_t Flags{0U};
    };

    /** Bounded force-to-pose response for one limb. */
    struct MotionForceResponse
    {
        MotionVector PelvisOffset{};

        MotionVector PoseOffset{};

        MotionAngle PhaseRateResponse{0};

        MotionAngle FootPitch{0};

        MotionAngle FootRoll{0};

        MotionAngle KneeFlexion{0};

        MotionAngle TorsoLean{0};

        std::uint32_t Flags{0U};
    };

    /** Energy ledger summary carried by the report. */
    struct MotionEnergySummary
    {
        std::int64_t ActuatorWorkIn{0};

        std::int64_t GravityWork{0};

        std::int64_t ContactWork{0};

        std::int64_t BrakeWork{0};

        std::int64_t FrictionDissipation{0};

        std::int64_t ContactImpactLoss{0};

        std::int64_t RegenStored{0};

        std::int64_t RegenWorkIn{0};

        std::int64_t LiftWork{0};

        std::int64_t LiftActuatorBudget{0};

        std::uint32_t Flags{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved{0U};
    };

    /** Angular momentum ledger summary carried by the report. */
    struct MotionAngularSummary
    {
        std::int64_t YawImpulseIn{0};

        std::int64_t ReactionImpulse{0};

        std::int64_t ContactTorqueImpulse{0};

        std::int64_t YawMomentum{0};

        std::int64_t YawCap{0};

        std::uint32_t Flags{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved{0U};
    };

    /** One classified contact hole. */
    struct MotionContactHole
    {
        std::uint8_t LimbId{0U};

        std::uint8_t ContactStateRaw{0U};

        std::uint16_t Duration{0U};

        std::uint32_t StartTick{0U};

        /** Missing normal impulse, 1/65536 kg m/s. */
        MotionImpulse MissingImpulse{0};

        /** Peak normal load observed over the hole, 1/1024 N. */
        MotionForce PeakNormalLoad{0};

        std::uint32_t ReasonBits{0U};
    };

    /**
     * @brief Strict predicted-report channel.
     *
     * It carries no pose, travel, slip, force, impulse, or display data; the per-limb drive
     * counters and transmission belong to the query and the actual report only.
     */
    struct PredictedLimb
    {
        ContactState State{ContactState::Swing};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint8_t Reserved0[3]{};

        MotionVector Anchor{};

        std::uint32_t AnchorAge{0U};

        std::uint16_t FrameId{0U};

        std::uint16_t PlaneId{0U};

        MotionFraction Phase{0U};

        MotionFraction Confidence{0U};

        PredictionValidity Validity{PredictionValidity::Fallback};

        std::uint8_t SupportSpeculative{0U};

        std::uint8_t Reserved{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint8_t Reserved2{0U};

        std::uint32_t PlanId{0U};

        std::uint32_t PhaseEpoch{0U};

        std::uint32_t ReasonBits{0U};
    };

    /** Predicted report served to the kernel for one tick. */
    struct PredictedReport
    {
        std::uint64_t Tick{0U};

        std::uint32_t AppliedPlanId{0U};

        std::uint32_t PhaseEpoch{0U};

        std::uint32_t PatternId{0U};

        std::uint32_t Flags{0U};

        std::uint8_t Valid{0U};

        std::uint8_t LimbCount{0U};

        std::uint16_t SnapshotAge{0U};

        PredictedLimb Limbs[MaxMotionLimbs]{};

        /** Explicit tail padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved{0U};
    };
}  // namespace Cbl::Kernel::Coupling
