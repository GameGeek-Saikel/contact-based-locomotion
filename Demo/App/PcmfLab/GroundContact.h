// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundContact.h
 * @brief Bone-anchored ground probes and per-limb support-plane grouping.
 *
 * The probe points follow the animated bones: the heel is the ankle (calf-foot) joint on the
 * foot bone, the ball is the foot-ball joint on the foot bone, and the toe is the ball-leaf
 * joint on the ball bone. Each point drops to the skinned sole below its joint; a calibrated
 * skeleton carries those anchors in @c LimbChain::ContactProbes. Each limb is then split into
 * support planes: a slope is one plane, a stair edge is two planes with the riser as their
 * separation. The result is a fact description for the later foot correction and force
 * stages; this module does not move the pose or the body.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <cstdint>

namespace Cbl::Host::Geometry
{
    struct ReferenceWorld;
}  // namespace Cbl::Host::Geometry

namespace Cbl::Demo::PcmfLab
{
    /** Probes per limb: heel, ball, and toe. */
    inline constexpr std::uint32_t GroundProbeCount{3U};

    /** Limbs the probe set covers. */
    inline constexpr std::uint32_t GroundProbeLimbCount{2U};

    /** Probe identity inside one limb. */
    enum class GroundProbeId : std::uint8_t
    {
        Heel = 0U,
        Ball = 1U,
        Toe = 2U,
    };

    /** Probe and plane-group thresholds. */
    struct GroundProbeConfig
    {
        /** Probe start above the bone point, metres. */
        float ProbeUp{0.35F};

        /** Probe end below the bone point, metres. */
        float ProbeDown{0.55F};

        /** Probe sphere radius, metres. */
        float ProbeRadius{0.020F};

        /**
         * Largest sole-to-surface clearance that still counts as a contact, metres.
         *
         * The sweep sphere radius only widens the geometry query; the band is measured from the
         * sole point. This band catches a landing probe between ticks and never moves a plane,
         * because membership is tested against the grouped plane, not the probe's own height.
         */
        float ContactClearanceM{0.030F};

        /**
         * Largest sole penetration below a surface that still counts as a contact, metres.
         *
         * The probes ride the drawn boot, which the correction keeps out of every surface, so a
         * deep reading is a probe sphere grazing a stair nosing rather than a pose under the next
         * tread. A shallow band keeps that corner out of the contact set.
         */
        float MaxPenetrationM{0.020F};

        /** Mesh sole offset below the retarget sole plane, per limb, metres. */
        float SoleThickness[GroundProbeLimbCount]{0.0F, 0.0F};

        /** Cosine of the largest normal angle that still counts as one plane. */
        float PlaneNormalCos{0.966F};

        /** Largest off-plane distance that still counts as one plane, metres. */
        float PlaneResidualM{0.020F};

        /** Largest walkable riser the grouping reports as climbable, metres. */
        float MaxStepM{0.220F};

        /**
         * Sweep depth of the body-centre column, metres.
         *
         * The column is the terrain-following fact while both boots are airborne. The body root
         * sits one stance reach above the surface, so the probe must reach deeper than the sole
         * probes: a depth shorter than the reach misses the ground on a run and freezes the body
         * on its last plane, which reads as floating over a descending staircase.
         */
        float BodyProbeDownM{1.400F};

        /** Cosine of the smallest walkable slope normal. */
        float WalkableCos{0.707107F};

        /**
         * Cosine of the smallest normal a column reports as a surface instead of a nosing.
         *
         * A sphere swept past a stair edge touches the rounded corner and reports that corner's
         * normal, which is nowhere on the terrain. The hit point is still the tread top, so a
         * column below this cosine keeps its height and drops the tilt.
         */
        float SupportNormalCos{0.900000F};
    };

    /** One bone-anchored probe and its terrain hit. */
    struct GroundProbeSample
    {
        /** Bone the probe is anchored to. */
        std::uint32_t Bone{0U};

        /** Probe point in the world, metres; the point follows the bone. */
        Pcmf::Vector3 Origin{};

        /** Anchor joint position in the world at the sampled pose, metres. */
        Pcmf::Vector3 Joint{};

        /** Terrain contact point, metres. */
        Pcmf::Vector3 Point{};

        /** Unit surface normal. */
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

        /**
         * Signed sole-to-surface distance along the hit normal, metres.
         *
         * Zero means the sole point is on the surface, positive means the surface is below the
         * sole, and negative means the sole is buried. This is the value the contact band and the
         * debug trace report; it never includes @c ProbeRadius.
         */
        float Gap{0.0F};

        /**
         * Signed sole-point distance to the grouped plane along that plane's normal, metres.
         *
         * Every probe of one plane measures against that same plane, so the value reflects the
         * probe's clearance and never redefines the plane. Zero when @c Plane is unassigned.
         */
        float PlaneDistance{0.0F};

        /** One when the downward sweep hit a surface. */
        std::uint8_t Hit{0U};

        /** One when the probe is inside the two-sided contact band. */
        std::uint8_t Contact{0U};

        /** One when the hit normal is walkable. */
        std::uint8_t Walkable{0U};

        /** Support-plane index inside the limb, or -1 when unassigned. */
        std::int8_t Plane{-1};
    };

    /** One limb's probes and their plane grouping. */
    struct GroundLimbContact
    {
        GroundProbeSample Probes[GroundProbeCount]{};

        /** Number of hit probes. */
        std::uint32_t HitCount{0U};

        /** Number of probes inside the contact band. */
        std::uint32_t ContactCount{0U};

        /** Number of distinct support planes. */
        std::uint32_t PlaneCount{0U};

        /** Fitted point of each support plane, metres. */
        Pcmf::Vector3 PlaneCentre[GroundProbeCount]{};

        /** Fitted normal of each support plane, unit. */
        Pcmf::Vector3 PlaneNormal[GroundProbeCount]{};

        /** Number of probes in each support plane. */
        std::uint8_t PlaneSize[GroundProbeCount]{};

        /** Index of the primary (largest) support plane. */
        std::uint8_t PrimaryPlane{0U};

        /** One when every contacting probe shares one plane (or there is at most one). */
        std::uint8_t SamePlane{1U};

        /** One when the contacting probes split into more than one plane. */
        std::uint8_t Mixed{0U};

        /** One when every contacting probe's normal is walkable. */
        std::uint8_t Walkable{0U};

        /** Largest plane separation along the primary normal, metres. */
        float StepRise{0.0F};

        /** One when the planes differ by a positive climbable step. */
        std::uint8_t Climbable{0U};

        /** Normal of the largest contact plane, or up when nothing contacts. */
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

        /** A point on the largest contact plane, fitted from its members; zero when nothing contacts. */
        Pcmf::Vector3 PlanePoint{};

        /**
         * Highest walkable surface under the ankle column, world, metres.
         *
         * The probe points sit on the sole outline, so a boot that straddles a stair edge can
         * report two treads at once. This column is one downward sweep at the ankle's own
         * horizontal position and reports the first (highest) surface below the boot, which is
         * the surface the boot would meet. The correction stage uses it as its plane instead of
         * extrapolating a nosing or a riser fit.
         */
        Pcmf::Vector3 SupportPoint{};

        /** Normal of @ref SupportPoint, unit. */
        Pcmf::Vector3 SupportNormal{0.0F, 0.0F, 1.0F};

        /** One when @ref SupportPoint carries a walkable surface. */
        std::uint8_t SupportHit{0U};

        /**
         * First walkable surface below the toe, world, metres.
         *
         * The leading edge decides where a step lands: on a staircase the toe column reports the
         * next tread before the ankle does, so the correction stage can start the descent (or
         * the climb) with the surface the boot is actually heading for.
         */
        Pcmf::Vector3 LeadingPoint{};

        /** Normal of @ref LeadingPoint, unit. */
        Pcmf::Vector3 LeadingNormal{0.0F, 0.0F, 1.0F};

        /** One when @ref LeadingPoint carries a walkable surface. */
        std::uint8_t LeadingHit{0U};

        /**
         * Walkable surface under the drawn sole, world, metres.
         *
         * One downward sweep at the lowest point of the boot that was actually drawn. A column
         * cannot straddle an edge, and it sits under the boot's own contact patch instead of
         * behind its nose, so this is the tread the boot rests on: the highest contacting probe
         * is one riser up when the toe has already crossed onto the next step.
         */
        Pcmf::Vector3 BootPoint{};

        /** Normal of @ref BootPoint, unit. */
        Pcmf::Vector3 BootNormal{0.0F, 0.0F, 1.0F};

        /** One when @ref BootPoint carries a walkable surface. */
        std::uint8_t BootHit{0U};

        /** Signed clearance of the drawn sole to @ref BootPoint, metres. */
        float BootGap{0.0F};
    };

    /** Both limbs' ground contact for one tick. */
    struct GroundContactSample
    {
        GroundLimbContact Limbs[GroundProbeLimbCount]{};

        /** Support surface below the body centre, world, metres. */
        Pcmf::Vector3 BodySupportPoint{};

        /** Normal of @ref BodySupportPoint, unit. */
        Pcmf::Vector3 BodySupportNormal{0.0F, 0.0F, 1.0F};

        /** One when @ref BodySupportPoint carries a walkable surface. */
        std::uint8_t BodySupportHit{0U};

        std::uint64_t Tick{0U};
    };

    /** One probe evaluated on a caller-supplied world pose, for display only. */
    struct GroundProbePose
    {
        /** Probe point in the world, metres. */
        Pcmf::Vector3 Origin{};

        /** Anatomical joint the probe represents, world, metres. */
        Pcmf::Vector3 Joint{};
    };

    /**
     * @brief Group one limb's probes into support planes.
     *
     * Only probes whose sole is inside the contact band are grouped; a hit below the foot does
     * not vote while the foot is still in the air, and a probe buried deeper than
     * @c MaxPenetrationM does not vote for the surface above it. Two contacts share a plane when
     * their normals are within @c PlaneNormalCos and their separation along their common normal
     * is within @c PlaneResidualM. The connected components of that relation form the planes, so
     * a continuous slope merges through adjacent probes while a stair edge separates by its
     * riser. The partition is a property of the contact set and does not depend on probe order.
     *
     * The group plane is fitted after membership is decided: @c PlanePoint is the mean of the
     * member contact points and the normal is the normalized sum of the member normals. The
     * plane is therefore a property of the contact set, not of whichever probe happened to be
     * processed first, and each member reports its own @c PlaneDistance to it.
     *
     * @param InProbes Probe samples; hit points and normals are read, grouping fields are written.
     * @param InCount Number of probes, at most @ref GroundProbeCount.
     * @param InConfig Plane thresholds.
     * @param OutContact Grouping result.
     */
    void ClassifyGroundProbes(const GroundProbeSample* InProbes,
                              std::uint32_t InCount,
                              const GroundProbeConfig& InConfig,
                              GroundLimbContact& OutContact) noexcept;

    /**
     * @brief Bone-anchored probe set for both feet.
     *
     * Initialize once after the skeleton is known. Update is a read-only diagnostic: it
     * evaluates the supplied pose and writes the contact sample; it never changes the pose,
     * the body, or the drive state.
     */
    class GroundContact
    {
    public:
        [[nodiscard]] bool Initialize(const Pcmf::Skeleton& InSkeleton, const GroundProbeConfig& InConfig) noexcept;

        void Reset() noexcept;

        /**
         * @brief Probe both feet at one pose.
         *
         * @param InSkeleton Skeleton the anchors were built from.
         * @param InPose Local pose to probe; the caller owns its placement.
         * @param InBodyPosition World body root, metres.
         * @param InBodyYaw Body yaw, radians.
         * @param InWorld Kernel reference world.
         * @param InTick Tick index recorded in the sample.
         * @param InBootSoles Drawn lowest sole point per limb, world, metres; null leaves the
         *        boot column unsampled. The caller passes the previous tick's drawn sole, so the
         *        column describes the boot the player saw.
         */
        void Update(const Pcmf::Skeleton& InSkeleton,
                    const Pcmf::Pose& InPose,
                    const Pcmf::Vector3& InBodyPosition,
                    float InBodyYaw,
                    const Host::Geometry::ReferenceWorld& InWorld,
                    std::uint64_t InTick,
                    const Pcmf::Vector3* InBootSoles = nullptr) noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        [[nodiscard]] const GroundContactSample& GetSample() const noexcept;

        /**
         * @brief Evaluate the calibrated probe anchors on a supplied world pose.
         *
         * This does not query the terrain. The display uses it to draw the probes on the pose
         * that is actually rendered; @ref Update reads the previous tick's phase-2-corrected
         * pose.
         */
        [[nodiscard]] bool EvaluateProbes(
            const Pcmf::WorldPose& InWorld,
            GroundProbePose (&Out)[GroundProbeLimbCount][GroundProbeCount]) const noexcept;

    private:
        /** One probe anchor: the carrying bone, its anatomical joint, and the local point. */
        struct ProbeAnchor
        {
            std::uint32_t Bone{0U};

            std::uint32_t Joint{0U};

            Pcmf::Vector3 Local{};
        };

        Pcmf::Skeleton Skeleton{};

        GroundProbeConfig Config{};

        ProbeAnchor Anchors[GroundProbeLimbCount][GroundProbeCount]{};

        GroundContactSample Sample{};

        /** One per limb whose anchors were built. */
        std::uint8_t LimbValid[GroundProbeLimbCount]{0U, 0U};

        std::uint8_t Initialized{0U};
    };
}  // namespace Cbl::Demo::PcmfLab
