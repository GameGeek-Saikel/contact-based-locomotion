// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactGrounding.h
 * @brief Phase 2: continuous plant weights, footbase anchor, and physical body height.
 *
 * Phase 1 reports the drawn boot's bone probes and their support planes. This stage turns
 * that fact into pose and body state with two separate weights: the contact weight (the strongest
 * probe weight scaled by the clip's baked stance weight) drives the body height, and the anchor
 * lock drives the foot target. The foot target is a weighted correction of the authored ankle, not
 * a rigid transform.
 *
 * The planted point is a footbase anchor, not the whole foot: the heel can lift and the toe can
 * pivot while the anchor holds. The anchor is captured at the plant latch from the drawn boot's
 * contact point, so the foot starts on the contact it actually has. The lock releases when the
 * rigid drawn foot slips more than MaxLockSlipM from its anchor, when the leg cannot reach it,
 * when the boot straddles a riser, or when contact ends; a released lock stays released for that
 * stance and the foot follows the authored pose again.
 *
 * The foot's own plane is the highest surface the drawn sole touches; phase 1 probes the drawn
 * boot, so a contacting probe is the boot's own contact patch. The foot plane follows the boot
 * while the plant is opening and freezes at the latch. The body support plane is support-weighted
 * and keeps its slower frozen follow, because a plane re-derived from a moving column walks the
 * pelvis up and down a riser tick by tick.
 *
 * A free foot approaches its predicted landing: the clip data supplies the time to the next
 * stance start, the authored sole supplies its own world velocity, and the phase-1 plane under
 * the foot supplies the landing height. The approach is a weighted correction of the authored
 * pose, so the authored swing arc is preserved and the direction of travel (forward, backward,
 * or lateral) never enters the rule.
 *
 * The pelvis height is a support-weighted average of the support planes, not the lowest locked
 * plane alone, so a foot that is scheduled to stand but has not reached a lower tread still
 * pulls the body down to it. The final state is rate- and acceleration-limited and capped by the
 * reach budget of the planted legs.
 */

#pragma once

#include <Demo/App/PcmfLab/ContactArbiter.h>
#include <Demo/App/PcmfLab/GroundContact.h>

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <cstdint>

namespace Cbl::Host::Geometry
{
    struct ReferenceWorld;
}

namespace Cbl::Demo::PcmfLab
{
    /** Why the anchor lock ended; diagnostic only. */
    enum class LockReleaseReason : std::uint8_t
    {
        None = 0U,
        Slip = 1U,
        Straddle = 2U,
        SupportLost = 3U,
        ContactLost = 4U,
        Unreachable = 5U,
        StanceEnd = 6U,
    };

    /** Phase-2 tuning. Every field is a continuous shaping term; none is a state threshold. */
    struct ContactGroundingConfig
    {
        /** Mesh sole offset below the retarget sole plane, per limb, metres. */
        float SoleThickness[GroundProbeLimbCount]{0.0F, 0.0F};

        /** Clearance kept between the sole and the support plane, metres. */
        float Skin{0.004F};

        /** Gap below which a probe counts as fully planted, metres. */
        float ContactFullGapM{0.012F};

        /** Gap above which a probe carries no plant weight, metres. */
        float ContactZeroGapM{0.050F};

        /** Largest penetration that still carries plant weight, metres. */
        float MaxPenetrationM{0.250F};

        /** Seconds before the planned plant at which a contact becomes a preload, seconds. */
        float PreloadLeadSeconds{0.120F};

        /** Seconds after the planned lift at which a contact stops loading, seconds. */
        float ReleaseLagSeconds{0.080F};

        /** Largest drawn-sole gap that still counts as a contact candidate, metres. */
        float PreloadGapM{0.080F};

        /** Foothold corridor radius that separates a planned support from a swing blocker, metres. */
        float SupportToleranceM{0.080F};

        /** Probe contact weight at or above which the observation reports actual contact. */
        float ContactWeightFloor{0.05F};

        /** Signed drawn-sole clearance at or below which a stance plant is fully open, metres. */
        float PlantOpenGapM{0.030F};

        /**
         * Signed drawn-sole clearance at or above which a stance plant is fully closed, metres.
         *
         * The drawn sole is the contact evidence: a boot the correction left in the air over its
         * surface (a stair descent, a late landing) keeps the plant closed, so a scheduled stance
         * cannot stand on nothing.
         */
        float PlantClosedGapM{0.100F};

        /** First-order rate at which a free foot's support plane follows its boot probes, 1/s. */
        float SupportPlaneRate{24.0F};

        /** First-order rise rate of the reference plant weight, 1/s. */
        float PlantRiseRate{18.0F};

        /** First-order fall rate of the reference plant weight, 1/s. */
        float PlantFallRate{16.0F};

        /** First-order rate at which a free anchor follows the authored foot point, 1/s. */
        float AnchorFollowRate{14.0F};

        /**
         * First-order rate at which the pose-only anchor-lock weight follows its latch, 1/s.
         *
         * The lock state is binary so the release rules are unambiguous; the weight that moves
         * the foot is not. Ramping it keeps a captured or released anchor from snapping the boot
         * in the tick the latch flips, which reads as a 30 Hz step on a slope.
         */
        float LockRampRate{24.0F};

        /**
         * Tangent slip of the drawn rigid foot at which the anchor is re-captured, metres.
         *
         * The authored heel-to-toe roll moves the rigid-foot point by most of the sole length; the
         * threshold covers that roll. A larger slip re-anchors to the current contact point and keeps
         * the lock; the lock still releases if the support or contact fact is gone or the new point
         * is unreachable.
         */
        float MaxLockSlipM{0.12F};

        /**
         * When set, an anchor the leg cannot reach fades the pose lock instead of holding it.
         *
         * A retargeted rig can reach full stance-leg extension in the middle of a clip stance. The
         * anchor then sits behind the hip by more than the leg can span, and the horizontal reach
         * clamp slides the planted boot forward in one tick. Fading the pose lock lets the boot
         * follow the authored swing; the plant and its support plane stay. The reference rigs keep
         * the anchor and let the reach clamp own the limb, so the default is clear.
         */
        std::uint8_t ReleaseUnreachablePoseLock{0U};

        /** Largest target correction in the foot plane, metres; the slip budget. */
        float MaxTangentOffsetM{0.450F};

        /** Largest target correction along the foot normal, metres; the step budget. */
        float MaxNormalOffsetM{0.450F};

        /** Largest target correction offset applied to the authored ankle, metres; safety only. */
        float MaxOffsetM{0.450F};

        /**
         * Optional reference plane for the body height: n dot x = ReferenceOffset.
         *
         * A staircase uses the macro plane through its nosings here while the actual treads stay
         * the contact evidence. The offset is fixed for the flight; never re-derive it from the
         * per-tread support point. Flat and slope leave UseReferencePlane clear and use their own
         * plane.
         */
        Pcmf::Vector3 ReferenceNormal{0.0F, 0.0F, 1.0F};
        float ReferenceOffset{0.0F};

        /** One when ReferenceNormal/ReferenceOffset are the body reference plane. */
        std::uint8_t UseReferencePlane{0U};

        /** Time to the next stance at which the landing approach starts, seconds. */
        float LandingLookaheadSeconds{0.150F};

        /** Time to the next stance at which the landing approach is full, seconds. */
        float LandingFullSeconds{0.050F};

        /** Horizontal lead from the authored sole velocity used for the landing point, seconds. */
        float LandingLeadSeconds{0.120F};

        /** First-order rate of the landing approach weight, 1/s. */
        float PredictRate{20.0F};

        /**
         * Authored-sole clearance at or below which the landing approach is full, metres.
         *
         * The clip's clock is not the only landing signal: a boot already hanging a few
         * centimetres above its surface descends to it whatever the stance window says, so a
         * backward stride does not hold the boot in the air until the trailing plant releases.
         */
        float LandingNearM{0.120F};

        /** Authored-sole clearance at or above which the landing approach is zero, metres. */
        float LandingFarM{0.300F};

        /** Pelvis height above the support plane, metres; zero uses the calibrated stand. */
        float StandHeight{0.0F};

        /**
         * Fraction of the straight-leg pelvis height kept as the stand height.
         *
         * A leg planted at full extension has no horizontal reach left, so the pelvis must sit
         * below the bind pose by enough to let the stance leg travel. The height is calibrated
         * from the skeleton's own bind pose, so it follows the character, not a tuning value.
         */
        float StandReachScale{0.94F};

        /**
         * Fraction of a stair clip's baked stance reach used for the pelvis height.
         *
         * The bake reports the largest root-to-sole distance over the clip's contact frames.
         * Using it exactly leaves no horizontal IK reach at a stair edge, so the boot lifts off
         * its plane. The fraction leaves a small crouch; it is not a contact threshold.
         */
        float StairStanceReachScale{0.97F};

        /** Largest body-Z change in one tick, metres. */
        float MaxBodyStepM{0.100F};

        /**
         * Fraction of the straight-leg height a planted leg may hold the pelvis at.
         *
         * The cap only exists so the support average cannot follow the next tread while the
         * trailing boot is still down; it is not a crouch. The calibrated stand is what the
         * character stands at, and the authored clips want their own stance reach.
         */
        float BodyReachScale{1.01F};

        /** Height rate limit for a support change, m/s. */
        float MaxHeightRateMps{1.20F};

        /** Height acceleration limit for a support change, m/s^2. */
        float MaxHeightAccelerationMps2{8.00F};

        /** Time the reference path keeps its last support plane between plants, seconds. */
        float SupportHoldSeconds{0.180F};

        /**
         * Stance horizon that keeps the body height during a flight phase, seconds.
         *
         * The demo body height is the reverse-solved pose height, not a ballistic body: while the
         * clip has a stance within this horizon, the pelvis holds its last height instead of
         * falling under the kernel gravity channel. A run's flight phase is shorter than this.
         */
        float StanceHoldHorizonSeconds{0.450F};

        /**
         * Gravity the flight arc integrates, m/s².
         *
         * The pure-physics body height is owned by this stage, so a flight phase is a real
         * ballistic arc: the kernel is told the body is supported and never integrates it.
         * Zero makes the flight a pure hold (the reference tests use that).
         */
        float GravityMps2{9.81F};

        /** Largest vertical speed a flight arc may use, m/s. */
        float FlightMaxVerticalSpeedMps{4.50F};

        /** Largest body-Z change in one flight tick, metres. */
        float FlightMaxStepM{0.075F};

        /**
         * Largest height above the body-centre surface a flight arc may hold, metres.
         *
         * A flight target is a foot column, so on a descending slope a column ahead of the body
         * can hold the pelvis above the surface it is actually passing over. The body-centre
         * column is the continuous-surface fact; this cap keeps an animation flight above that
         * surface instead of letting the offset grow. Zero disables the cap.
         */
        float MaxAirborneHeightM{0.10F};

        /** Largest body-Z snap on the first support tick after a flight, metres. */
        float MaxLandingStepM{0.090F};

        /** Largest target-ankle movement per second, m/s. */
        float MaxFootSpeedMps{2.40F};

        /**
         * Hard cap on the final target-ankle movement per second, m/s.
         *
         * The authored clip can step the ankle through a contact seam; the correction slew does
         * not see that free-target step. A walk host sets this to the walk rate so the boot
         * cannot jump a clip-frame distance; a jog host leaves it open.
         */
        float MaxTargetSpeedMps{0.00F};

        /** Largest target-foot angular movement per second, rad/s. */
        float MaxFootAngularRateRadPerSec{8.00F};

        /** Largest knee-plane swivel rotation per second, rad/s. */
        float MaxKneePlaneRateRadPerSec{10.00F};

        /** Maximum foot tilt away from the authored orientation, radians. */
        float MaxAlignRadians{0.85F};

        /** Maximum leg extension used by the IK, as a fraction of hip-to-ankle length. */
        float MaxReachScale{0.985F};

        /** Largest reach clamp a planted leg tolerates, metres. */
        float MaxReachClampM{0.040F};

        /** Rate at which an unreachable plant fades out, 1/s. */
        float ReachFadeRate{8.0F};

        /** Cosine of the smallest normal the plant accepts as walkable. */
        float WalkableCos{0.707107F};

        /** Largest walkable riser, metres; the straddle gate scales its rise from this. */
        float MaxStepM{0.220F};

        /**
         * Stair tread pitch in the travel axis, metres; zero disables the foothold snap.
         *
         * A clip authored for level ground lands its boot wherever its stride reaches, which on a
         * staircase is often the rim of a tread with half the sole past the riser. With the pitch
         * known, the landing foothold is clamped inside the tread the boot is over, so the boot
         * always stands wholly on one tread and as far in as that tread allows.
         */
        float TreadPitchM{0.0F};

        /** Stair riser height paired with @ref TreadPitchM, metres. */
        float TreadRiseM{0.0F};

        /** Clearance kept between the sole outline and the tread boundary, metres. */
        float TreadMarginM{0.020F};

        /** Horizontal distance the foothold moves off a straddled edge, metres. */
        float StraddleShiftM{0.060F};

        /** Rate at which the straddle shift follows the detected edge, 1/s. */
        float StraddleShiftRate{12.0F};

        /**
         * Surface lift, as a fraction of @c MaxStepM, above which a contacting probe reports a
         * riser inside the boot's footprint.
         *
         * The span is measured from the support plane to the probe's contact. A boot that
         * straddles a stair edge stands on one tread and puts its toe on the next one, which is a
         * lift of one riser; planting it would balance the whole boot on that contact.
         */
        float StraddleRiseScale{0.40F};

        /** Cosine of the smallest normal a support plane may use for the body height. */
        float BodyNormalCos{0.900000F};

        /**
         * One when the body-centre column caps the support-weighted body height.
         *
         * A continuous slope under the body is the exact body-height fact; a foot column is a
         * local fact and on a backward gait it can sit uphill and hoist the pelvis. Enable this
         * on flat and slope terrain, not on stairs, where the tread under the body is not the
         * tread the stance foot is climbing to.
         */
        std::uint8_t UseBodyColumnHeight{0U};

        /**
         * Time constant of the authored stance-height filter, seconds; zero disables it.
         *
         * The body height that puts the authored stance sole on its plane follows the clip's
         * pelvis bob. The visible root already adds that bob, so on continuous ground the two add
         * up to roughly twice the authored vertical travel. A slow filter keeps the mean stance
         * offset above the support plane and lets the clip's own root translation carry the bob.
         * The support plane itself is passed through, so a slope is not lagged; a stair or
         * reference plane keeps the instantaneous tread height.
         */
        float StanceHeightFilterSeconds{0.0F};
    };

    /** Per-limb clip data: the baked contact schedule phase 2 consumes. */
    struct ContactLimbData
    {
        /** Baked stance weight of the clip at the current phase, [0, 1]. */
        float StanceWeight{0.0F};

        /**
         * Seconds from the current clip phase to the next stance start.
         *
         * Zero while the clip phase is inside a stance. A value at or above
         * @c ContactGroundingConfig::LandingLookaheadSeconds means the next landing is not yet
         * predicted.
         */
        float SecondsToStance{0.0F};

        /** One when the clip supplies a contact schedule for this limb. */
        std::uint8_t HasSchedule{0U};

        /** Authored stance reach of the clip, metres; zero keeps the calibrated stand height. */
        float StanceReachM{0.0F};

        /** Measured maximum sole lift of the clip, metres; zero when unknown. */
        float FootLiftM{0.0F};

        /** Seconds from the planned plant: negative before, 0..@ref LiftPhase inside, larger after. */
        float Phase{0.0F};

        /** Planned stance duration of the current or next stance, seconds. */
        float LiftPhase{1.0F};
    };

    /** One limb's phase-2 result. */
    struct ContactLimbResult
    {
        /** One when the anchor lock weight is above one half. */
        std::uint8_t Anchored{0U};

        /** One when a probe rests inside the contact band. */
        std::uint8_t Contact{0U};

        /** One when the limb has no anchor lock and follows its authored pose. */
        std::uint8_t Swing{0U};

        /** One when the drive schedules this limb as loaded. */
        std::uint8_t Loaded{0U};

        /** One when the IK reach clamp changed the target. */
        std::uint8_t Clamped{0U};

        /** Strongest contact probe, or -1. */
        std::int8_t Probe{-1};

        /** Footbase anchor in the world, metres. */
        Pcmf::Vector3 Anchor{};

        /** Target ankle after the weighted correction, world, metres. */
        Pcmf::Vector3 TargetAnkle{};

        /** Free target plus the full anchor correction, before the correction slew, world, metres. */
        Pcmf::Vector3 DesiredAnkle{};

        /** Actual ankle after the IK, world, metres. */
        Pcmf::Vector3 Ankle{};

        /** World foot rotation used by the IK. */
        Pcmf::Quaternion Foot{};

        /** Knee-plane pole used by the last leg solve, world offset. */
        Pcmf::Vector3 Pole{};

        /** Knee continuity side used by the last leg solve, world offset. */
        Pcmf::Vector3 SideLock{};

        /** Drawn foot rotation after the IK, world; diagnostic for the boot roll. */
        Pcmf::Quaternion FootDraw{};

        /** Foot-plane normal used by the plant, unit. */
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

        /** Foot-plane point used by the plant, world, metres; diagnostic only. */
        Pcmf::Vector3 PlanePoint{};

        /** Foot-plane height at the body position, metres; diagnostic only. */
        float PlaneHeight{0.0F};

        /** Continuous plant weight in [0, 1]. */
        float Blend{0.0F};

        /** Continuous anchor-lock weight in [0, 1]; diagnostic and pose-only. */
        float LockWeight{0.0F};

        /** One while the anchor lock is active. */
        std::uint8_t Suction{0U};

        /** One when a walkable contact sits a riser above the support plane inside the sole. */
        std::uint8_t Straddled{0U};

        /** @ref LockReleaseReason value of the last lock release; diagnostic only. */
        std::uint8_t LockReleaseReason{0U};

        /** Signed clearance of the drawn sole to its foot plane, metres. */
        float Gap{0.0F};

        /** Baked clip stance weight at the current phase, [0, 1]. */
        float StanceWeight{0.0F};

        /** Stance reach phase 2 used for the body height, metres. */
        float StanceReach{0.0F};

        /** Continuous landing-approach weight in [0, 1]. */
        float PredictWeight{0.0F};

        /** Authored lowest-sole point, world, metres. */
        Pcmf::Vector3 AuthoredSole{};

        /** Drawn lowest-sole point, world, metres. */
        Pcmf::Vector3 Sole{};

        /** Drawn sole offset from the ankle in world, metres; diagnostic for the boot roll. */
        Pcmf::Vector3 SoleOffset{};

        /** Distance from the drawn sole to the anchor, metres; diagnostic only. */
        float AnchorSlipM{0.0F};

        /** Anchor slip component in the support plane, metres; diagnostic only. */
        float AnchorSlipTangent{0.0F};

        /** Anchor slip component along the support normal, metres; diagnostic only. */
        float AnchorSlipNormal{0.0F};

        /** Distance from the drawn rigid foot to the anchor, metres; diagnostic only. */
        float LockSlipM{0.0F};

        /** Rigid-foot slip component in the support plane, metres; diagnostic only. */
        float LockSlipTangent{0.0F};

        /** Rigid-foot slip component along the support normal, metres; diagnostic only. */
        float LockSlipNormal{0.0F};

        /**
         * Angle between the drawn foot up and the support normal, radians.
         *
         * Together with @ref SoleOffset it separates a boot that rolls on its contact patch from
         * a boot whose contact point translates. Diagnostic only.
         */
        float FootPitch{0.0F};

        /** One when the correction slew changed the target this tick. */
        std::uint8_t SlewLimited{0U};

        /** Distance removed from the anchor correction by the correction slew, metres. */
        float SlewExcessM{0.0F};

        /** Correction slew limit used this tick, m/s. */
        float SlewLimitMps{0.0F};

        /** Authored sole clearance to the local plane, metres. */
        float AuthoredClearance{0.0F};

        /**
         * Smallest drawn-sole clearance over the phase-1 probe surfaces, metres.
         *
         * Negative means the visible boot is inside one of the surfaces near it. This is the
         * no-penetration metric the acceptance audit reports; it is stricter than @ref Gap,
         * which measures one plane.
         */
        float ProbeClearance{0.0F};

        /**
         * Angle between the drawn and the authored knee side, radians.
         *
         * Both sides are measured perpendicular to their own hip-ankle line. Zero when the
         * authored knee is too close to its line to define a side; a value near pi means the
         * drawn knee folds to the opposite side of the leg and reads as a backwards knee.
         */
        float KneeSideError{0.0F};

        /** One when the drawn knee lies on the opposite side of the leg from the authored knee. */
        std::uint8_t KneeSwapped{0U};

        /** One when the drawn knee sits above the hip while the ankle is below the hip. */
        std::uint8_t KneeAboveHip{0U};

        /** Deepest sole-corner overlap with the planned tread, metres. */
        float FootPenetrationM{0.0F};

        /** Deepest overlap of the full skinned-foot box with the terrain, metres. */
        float FootBoxPenetrationM{0.0F};

        /** Planned stair tread index for this limb; zero when no foothold is active. */
        std::int32_t FootholdTread{0};

        /** @ref FootContactRole value of this tick. */
        std::uint8_t ContactRole{0U};

        /** @ref FootContactReject diagnostic bits of the arbitration. */
        std::uint16_t RejectMask{0U};

        /** One when the arbiter permits a world anchor for this contact. */
        std::uint8_t CanAnchor{0U};

        /** One when the arbiter permits a support load for this contact. */
        std::uint8_t CanLoad{0U};

        /** Support share in [0, 1] the arbiter grants this contact. */
        float SupportWeight{0.0F};

        /** Tread index under the observed contact point; -1 on continuous terrain. */
        std::int32_t ObservedTread{-1};

        /** Signed clearance of the drawn sole to the planned foothold, metres. */
        float ContactGapM{0.0F};

        /** Measured contact strength in [0, 1]; zero means only the preload band was hit. */
        float ContactStrength{0.0F};

        /** Distance from the observed contact to the planned foothold, metres. */
        float ContactCorridorM{0.0F};

        /** Foothold corridor the arbiter used for this contact, metres. */
        float SupportToleranceM{0.0F};

        /** Number of contacting probes on this limb this tick. */
        std::uint8_t ContactProbes{0U};

        /** One when the boot column independently confirms the contact surface. */
        std::uint8_t BootConfirmed{0U};

        /** Number of contacts in the primary fitted plane; one is a single-leaf contact. */
        std::uint8_t SupportProbes{0U};
    };

    /** Phase-2 output for both limbs and the body height. */
    struct ContactGroundingResult
    {
        /** Body Z after the rebase, metres. */
        float BodyZ{0.0F};

        /** Body Z change applied this tick, metres. */
        float RootRebase{0.0F};

        /** One when phase 2 owns the body height; set while the stage is initialized. */
        std::uint8_t Support{0U};

        /** Support-plane height under the body, or the held support between locks, metres. */
        float SupportZ{0.0F};

        /**
         * Vertical velocity the stage used this tick, m/s, positive up.
         *
         * A ballistic arc carries its own velocity; the kernel takes it over when the stage
         * stops owning the height, so a handoff never restarts the fall from rest.
         */
        float VerticalVelocity{0.0F};

        /** Stair traversal direction used by the foothold plan: -1 back, 0 lateral, +1 forward. */
        std::int32_t StepDirection{0};

        ContactLimbResult Limbs[GroundProbeLimbCount]{};
    };

    /**
     * @brief Convert phase-1 probes and the baked clip schedule into pose and body state.
     *
     * Initialize once after the skeleton is known. Update reads the phase-1 sample, the authored
     * pose, and the clip schedule, writes the pose in place, and returns the body Z the caller
     * must commit to the canonical state.
     */
    class ContactGrounding
    {
    public:
        [[nodiscard]] bool Initialize(const Pcmf::Skeleton& InSkeleton,
                                      const ContactGroundingConfig& InConfig) noexcept;

        void Reset() noexcept;

        /**
         * @brief Correct both legs and the body height for one tick.
         *
         * @param InOutPose Local pose; the root translation is relative to @p InBodyPosition.
         * @param InBodyPosition Body root before this stage, metres.
         * @param InBodyYaw Body yaw, radians.
         * @param InGround Phase-1 bone probes of this tick, evaluated on the drawn boot.
         * @param InLoadedMask One bit per limb: the drive schedules that limb as loaded.
         * @param InDeltaSeconds Fixed tick duration, seconds.
         * @param InBodyHeightOverride Forced body Z for a lateral or stationary stance, metres;
         *        negative lets the support planes choose it.
         * @param OutResult Plant weights, targets, and the body Z to commit.
         * @param InData Baked clip schedule per limb; a null pointer derives the stance weight
         *        from @p InLoadedMask and disables landing prediction.
         * @param InHasContactSchedule One when the host supplies a per-limb contact schedule. Zero
         *        selects the reference-skeleton path, which has no schedule and no prediction.
         * @param InBodyVelocity Horizontal body velocity in the kernel frame, m/s; the stair
         *        foothold plan uses its axis component to distinguish a step from a lateral stance.
         */
        void Update(Pcmf::Pose& InOutPose,
                    const Pcmf::Vector3& InBodyPosition,
                    float InBodyYaw,
                    const GroundContactSample& InGround,
                    std::uint32_t InLoadedMask,
                    float InDeltaSeconds,
                    float InBodyHeightOverride,
                    ContactGroundingResult& OutResult,
                    const ContactLimbData* InData = nullptr,
                    std::uint8_t InHasContactSchedule = 1U,
                    std::uint8_t InFlightEnabled = 0U,
                    const Host::Geometry::ReferenceWorld* InWorld = nullptr,
                    Pcmf::Vector3 InBodyVelocity = Pcmf::Vector3{}) noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        /** @return The calibrated pelvis height above the support plane, metres. */
        [[nodiscard]] float GetStandHeight() const noexcept;

        /** @return The tuning this stage was initialized with. */
        [[nodiscard]] const ContactGroundingConfig& GetConfig() const noexcept;

        /**
         * @brief Adopt the active medium's gravity for the flight arc.
         *
         * The flight arc is the only place this stage integrates gravity, and it must use the
         * same value as the kernel drive and the contact load. A medium switch updates it
         * without reinitializing the stage; the existing arc keeps its state.
         */
        void SetGravityMps2(float InGravity) noexcept;

        /**
         * @brief Change the hard final-target speed cap without reinitializing the stage.
         *
         * The cap follows the selected clip: a walk uses the walk rate, a jog disables it so the
         * fast swing is not dragged behind the body. A primitive switch updates it in place.
         */
        void SetTargetSpeedCap(float InMetersPerSecond) noexcept;

        /** @brief Enable or disable the body-centre height cap for the current terrain. */
        void SetBodyColumnHeight(std::uint8_t InEnabled) noexcept;

        /** Update the discrete tread geometry used by the foothold snap, metres. */
        void SetTreadGeometry(float InTreadPitchM, float InTreadRiseM) noexcept;

        /** Update the stance-height filter time constant, seconds; zero disables it. */
        void SetStanceHeightFilterSeconds(float InSeconds) noexcept;

        /** @brief Set the optional fixed reference plane for the body height. */
        void SetReferencePlane(const Pcmf::Vector3& InNormal, float InOffset, std::uint8_t InEnabled) noexcept;

        /**
         * @brief Re-solve one leg on a display-frame pose against a world target.
         *
         * The tick path solves the leg as part of the phase-2 correction, so the pose it writes
         * already carries the tick's latch and plane state. A renderer that only blends those
         * output poses cannot remove a one- or two-tick correction ramp. This entry point lets a
         * host blend the target ankle, target foot, and knee side first and re-solve the leg at
         * the display time. It changes only @p InOutPose; no phase-2 state is read or written.
         *
         * @param InOutPose Local pose to correct; the leg joints must be writable.
         * @param InSkeleton Skeleton that owns the limb.
         * @param InLimb Limb index into @p InSkeleton.
         * @param InWorld FK of @p InOutPose at the display body and yaw.
         * @param InTargetAnkle World ankle target, metres.
         * @param InTargetFoot World foot rotation target.
         * @param InPole Knee-plane pole, world; zero derives it from @p InWorld.
         * @param InSideLock Knee continuity side, world; zero falls back to the pole.
         * @param InFallbackSide Character forward side, world.
         * @param InMaxReachScale IK reach fraction.
         * @param InMaxPlaneStepRadians Largest knee-plane rotation for this display frame.
         * @param OutClampM Amount the reach clamp removed, metres.
         * @return True when the leg was solved.
         */
        [[nodiscard]] static bool SolveVisualLeg(Pcmf::Pose& InOutPose,
                                                 const Pcmf::Skeleton& InSkeleton,
                                                 std::uint32_t InLimb,
                                                 const Pcmf::WorldPose& InWorld,
                                                 const Pcmf::Vector3& InTargetAnkle,
                                                 const Pcmf::Quaternion& InTargetFoot,
                                                 const Pcmf::Vector3& InPole,
                                                 const Pcmf::Vector3& InSideLock,
                                                 const Pcmf::Vector3& InFallbackSide,
                                                 float InMaxReachScale,
                                                 float InMaxPlaneStepRadians,
                                                 float& OutClampM) noexcept;

    private:
        /**
         * @brief Data-driven stair path: continuous contact hypotheses and a soft body height.
         *
         * Stairs are the case where a boot can span two treads and where a per-tread reach cap
         * would switch a whole riser. This path derives every pose/body term from the clip curve
         * and the probe/column evidence instead of latching a plant or a plane.
         */
        void UpdateStairs(Pcmf::Pose& InOutPose,
                          const Pcmf::Vector3& InBodyPosition,
                          float InBodyYaw,
                          const GroundContactSample& InGround,
                          std::uint32_t InLoadedMask,
                          float InDeltaSeconds,
                          float InBodyHeightOverride,
                          ContactGroundingResult& OutResult,
                          const ContactLimbData* InData,
                          const Host::Geometry::ReferenceWorld* InWorld,
                          const Pcmf::Vector3& InBodyVelocity) noexcept;

        /** One limb's continuous phase-2 state. */
        struct LimbState
        {
            /** Continuous plant weight in [0, 1]. */
            float PlantWeight{0.0F};

            /** Continuous probe-contact weight of this tick, in [0, 1]. */
            float ContactWeight{0.0F};

            /** Continuous landing-approach weight in [0, 1]. */
            float PredictWeight{0.0F};

            /** Baked clip stance weight of this tick. */
            float StanceWeight{0.0F};

            /** Planned foothold for the current stance: tread index, surface point, normal, anchor. */
            std::uint8_t HasFoothold{0U};

            /** Contacting probes on this limb from the previous observation. */
            std::uint8_t ContactProbes{0U};

            /** Plan, observation, and arbitration of this tick. */
            FootContactPlan Plan{};

            FootObservation Observation{};

            FootContactDecision Decision{};

            std::int32_t FootholdTread{0};

            Pcmf::Vector3 FootholdPoint{};

            Pcmf::Vector3 FootholdNormal{0.0F, 0.0F, 1.0F};

            Pcmf::Vector3 FootholdAnchor{};

            /** Seconds from the current phase to the next stance start; zero inside a stance. */
            float ToStance{1.0e3F};

            /** Heel and toe weight product; one when the whole sole lies on the plane. */
            float Flatness{0.0F};

            /** One when the limb carries a plant point; the point itself is the lowest sole. */
            std::uint8_t HasPlantPoint{0U};

            /** One once the plant opened in this stance; the onset gate is off until it clears. */
            std::uint8_t PlantLatched{0U};

            /** One when a walkable contact sits a riser above the support plane inside the sole. */
            std::uint8_t Straddled{0U};

            /** Horizontal foothold shift off a straddled edge, world, metres. */
            Pcmf::Vector3 StraddleShift{};

            /** Footbase anchor in the world, metres. */
            Pcmf::Vector3 Anchor{};

            /** One when @ref Anchor carries a world point. */
            std::uint8_t HasAnchor{0U};

            /** Pose-only anchor lock weight in [0, 1]; the contact weight stays PlantWeight. */
            float LockWeight{0.0F};

            /** Target the pose-only lock weight ramps toward; the latch sets this, not the weight. */
            float LockTarget{0.0F};

            /** One while the planted foot is locked to its captured anchor. */
            std::uint8_t SuctionLatched{0U};

            /** One after the lock was released in this stance; no re-latch until the next one. */
            std::uint8_t LockReleased{0U};

            /** @ref LockReleaseReason value of the last release; diagnostic only. */
            std::uint8_t LockReleaseReason{0U};

            /** Sole offset in the drawn foot frame at the anchor capture, metres. */
            Pcmf::Vector3 PlantSoleLocal{};

            /** One when @ref PlantSoleLocal carries the capture offset. */
            std::uint8_t HasPlantSoleLocal{0U};

            /** Rigid-foot slip from the anchor this tick, metres; diagnostic only. */
            float LockSlipM{0.0F};

            /** @ref LockSlipM in the support plane, metres; diagnostic only. */
            float LockSlipTangent{0.0F};

            /** @ref LockSlipM along the support normal, metres; diagnostic only. */
            float LockSlipNormal{0.0F};

            /** Body support plane, world; frozen while the plant is open. */
            Pcmf::Vector3 SupportPoint{};

            /** Normal of @ref SupportPoint, unit. */
            Pcmf::Vector3 SupportNormal{0.0F, 0.0F, 1.0F};

            /** One when @ref SupportPoint carries a plane. */
            std::uint8_t HasSupportPlane{0U};

            /** Support plane under the drawn boot this tick, world; the foot's own frame. */
            Pcmf::Vector3 FootPoint{};

            /** Normal of @ref FootPoint, unit. */
            Pcmf::Vector3 FootNormal{0.0F, 0.0F, 1.0F};

            /** One when @ref FootPoint carries the drawn boot's own plane. */
            std::uint8_t HasFootPlane{0U};

            /** Landing plane under the authored sole, world. */
            Pcmf::Vector3 LandingPoint{};

            /** Normal of @ref LandingPoint, unit. */
            Pcmf::Vector3 LandingNormal{0.0F, 0.0F, 1.0F};

            /** One when @ref LandingPoint carries a plane. */
            std::uint8_t HasLandingPlane{0U};

            /** Authored sole clearance to the landing plane, metres. */
            float LandingGap{0.0F};

            /** Low-passed landing gap used by the swing approach, metres. */
            float LandingGapFiltered{0.0F};

            /** Smallest remaining time seen in the current swing, seconds. */
            float ToStanceLatch{1.0e9F};

            /** Smoothed authored sole world velocity, m/s. */
            Pcmf::Vector3 FootVelocity{};

            /** Previous authored sole point, world, metres. */
            Pcmf::Vector3 PrevAuthoredSole{};

            /** One when @ref PrevAuthoredSole carries a sample. */
            std::uint8_t HasPrevAuthoredSole{0U};

            /** Smoothed target ankle, world, metres. */
            Pcmf::Vector3 TargetAnkle{};

            /**
             * Smoothed lock correction on top of the free authored target, world, metres.
             *
             * The free target follows the clip directly; only this correction is rate limited, so a
             * fast jog swing is not capped by the contact slew budget.
             */
            Pcmf::Vector3 Correction{};

            /** One when @ref Correction carries the anchor correction. */
            std::uint8_t HasCorrection{0U};

            /** Smoothed target foot rotation, world. */
            Pcmf::Quaternion TargetFoot{};

            /** One when @ref TargetAnkle and @ref TargetFoot carry a target. */
            std::uint8_t HasTarget{0U};

            /** Last solved local rotations, kept for an unreachable-target fade. */
            Pcmf::Quaternion LastHip{};
            Pcmf::Quaternion LastKnee{};
            Pcmf::Quaternion LastAnkle{};

            /** One when @ref LastHip carries a solve. */
            std::uint8_t HasLastSolve{0U};

            /** Lowest drawn sole point of the previous tick, world, metres. */
            Pcmf::Vector3 LastSole{};

            /** One when @ref LastSole carries a drawn sole. */
            std::uint8_t HasLastSole{0U};

            /** Ankle world position the drawn pose ended on last tick, metres. */
            Pcmf::Vector3 LastAnkleWorld{};

            /** One when @ref LastAnkleWorld carries a drawn pose. */
            std::uint8_t HasLastAnkleWorld{0U};

            /** Foot rotation the drawn pose ended on last tick, world. */
            Pcmf::Quaternion LastFootDraw{};

            /** One when @ref LastFootDraw carries a drawn pose. */
            std::uint8_t HasLastFootDraw{0U};

            /**
             * Knee side offset the drawn pose ended on last tick, world, metres.
             *
             * This is the knee minus the hip, projected off the hip-ankle line. It is not the
             * knee position: the hip translates every tick, and feeding that position back as a
             * side vector rotates the knee plane about the leg.
             */
            Pcmf::Vector3 KneeSide{};

            /** One when @ref KneeSide carries a drawn side. */
            std::uint8_t HasKneeSide{0U};

            /** Knee flexion the drawn pose ended on last tick, radians. */
            float LastFlexionRad{0.0F};

            /** One when @ref LastFlexionRad carries a drawn pose. */
            std::uint8_t HasLastFlexion{0U};
        };

        /**
         * @brief Record the drawn knee side, flexion, and diagnostics for one limb.
         *
         * The continuity state is the pose that was drawn, not the authored pose the solve
         * started from: feeding the authored side back rotates the next plane about the leg.
         * The diagnostics compare the drawn side with the authored side only when both define a
         * measurable side, so a near-straight knee is not reported as an error.
         */
        void ReportDrawnKnee(const Pcmf::LimbChain& InChain,
                             const Pcmf::WorldPose& InFinalWorld,
                             const Pcmf::WorldPose& InAuthored,
                             ContactLimbResult& OutResult,
                             LimbState& InOutState) noexcept;

        /** @brief Copy the per-tick contact plan, observation, and arbitration into the result. */
        void FillContactDiagnostics(ContactLimbResult& OutResult,
                                    const LimbState& InState,
                                    const GroundLimbContact& InContact) noexcept;

        Pcmf::Skeleton Skeleton{};

        ContactGroundingConfig Config{};

        /** Fixed body reference plane: n dot x = ReferenceOffset; stairs use the macro plane. */
        Pcmf::Vector3 ReferenceNormal{0.0F, 0.0F, 1.0F};
        float ReferenceOffset{0.0F};

        /** One when @ref ReferenceNormal/@ref ReferenceOffset are active. Mirrors Config. */
        std::uint8_t UseReferencePlane{0U};

        LimbState Limbs[GroundProbeLimbCount]{};

        std::uint8_t LimbValid[GroundProbeLimbCount]{0U, 0U};

        /** Bind leg length per limb, metres. */
        float LegLength[GroundProbeLimbCount]{0.0F, 0.0F};

        /** Bind pose pelvis height above the limb's own sole, metres. */
        float StraightReach[GroundProbeLimbCount]{0.0F, 0.0F};

        /** Rate-limited body height, metres. */
        float HeldBodyZ{0.0F};

        /** Filtered stance-height offset above the support plane, metres. */
        float FilteredBodyZ{0.0F};

        /** One when @ref FilteredBodyZ carries an offset. */
        std::uint8_t HasFilteredBodyZ{0U};

        /** Body height rate, m/s. */
        float HeldBodyRate{0.0F};

        /** Stand height calibrated from the bind pose, metres. */
        float CalibratedStand{0.0F};

        /** Last loaded support plane height, metres. */
        float HeldSupportZ{0.0F};

        /** Seconds remaining on @ref HeldSupportZ after the last support, seconds. */
        float HeldSupportSeconds{0.0F};

        /** One when @ref HeldSupportZ carries a plane. */
        std::uint8_t HasHeldSupport{0U};

        /** Last support plane point at the body, world, metres. */
        Pcmf::Vector3 HeldSupportPoint{};

        /** Last support plane normal at the body, unit. */
        Pcmf::Vector3 HeldSupportNormal{0.0F, 0.0F, 1.0F};

        /** One when the held support plane is valid. */
        std::uint8_t HasHeldSupportPlane{0U};

        std::uint8_t HasHeld{0U};

        /** Last body position used to infer the stair travel direction. */
        Pcmf::Vector3 LastPlanBody{};

        /** One when @ref LastPlanBody is valid. */
        std::uint8_t HasLastPlanBody{0U};

        /** +1 for ascending, -1 for descending; inferred from the body displacement. */
        std::int32_t StepDirection{0};

        /** One while the body follows a ballistic flight arc. */
        std::uint8_t FlightActive{0U};

        /** Vertical speed of the current flight arc, m/s. */
        float FlightVelocityZ{0.0F};

        /** Body height the current flight arc must land on, metres; negative means free fall. */
        float FlightTargetZ{-1.0e30F};

        /** Duration of the current flight leg, seconds; zero for free fall. */
        float FlightSeconds{0.0F};

        std::uint8_t Initialized{0U};
    };
}  // namespace Cbl::Demo::PcmfLab
