// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootPlanting.h
 * @brief Host-side foot probing, world anchoring, slope tilt, and two-bone IK.
 *
 * The pure-physics layer plays a flat-authored clip, so the authored foot pose does not
 * know the terrain. This adapter probes the terrain under each visible sole, pins a
 * stance foot to its touchdown point, tilts the sole to the terrain normal, and solves a
 * two-bone IK for the ankle target. It only changes the visible pose: the body state, the
 * drive rows, and the kernel contacts stay host-owned.
 *
 * The terrain probe is a small downward sphere sweep in the kernel reference world. The
 * probe point is the mesh sole (the bone sole plane minus the measured sole thickness),
 * so the visible boot, not the ankle bone, rests on the surface.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <cstdint>

namespace Cbl::Host::Geometry
{
    struct ReferenceWorld;
}

namespace Cbl::Demo::PcmfLab
{
    /** Tuning of the terrain probe, the stance anchor, and the two-bone IK. */
    struct FootPlantConfig
    {
        /** Enables the adapter; off keeps the authored pose untouched. */
        std::uint8_t Enabled{1U};

        /** Gap between the mesh sole and the support surface, metres. */
        float Skin{0.004F};

        /** Probe start above the mesh sole, metres. */
        float ProbeUp{0.28F};

        /** Probe end below the mesh sole, metres. */
        float ProbeDown{0.60F};

        /** Probe sphere radius, metres. Small enough that the hit point is under the sole. */
        float ProbeRadius{0.020F};

        /** Maximum gap that still counts as a contact on the loaded stance, metres. */
        float ContactWindow{0.03F};

        /** Gap at which an existing toe or heel contact releases, metres. */
        float ContactReleaseWindow{0.060F};

        /** Swing penetration that is left alone, metres. */
        float PenetrationTolerance{0.006F};

        /** Largest sole-to-surface gap that still follows the surface in stance, metres. */
        float StanceFollowWindow{0.22F};

        /** Authored sole rise above which a loaded foot is still swinging, m/s. */
        float RiseLimitMps{0.20F};

        /** Maximum leg extension used by the IK. Leave a small bend so the knee pole stays readable. */
        float MaxReachScale{0.999F};

        /** Maximum horizontal distance between the ankle and its stance anchor, metres. */
        float AnchorStretch{0.32F};

        /** Maximum horizontal sole slide used to keep an overreaching stance on the plane, metres. */
        float MaxFootSlide{0.015F};

        /** Maximum foot tilt away from the authored orientation, radians. */
        float MaxAlignRadians{0.85F};

        /** Rate at which the tilt weight reaches one, 1/s. */
        float AlignRate{20.0F};

        /** Vertical correction rate for a swing foot, m/s. */
        float LiftRate{3.0F};

        /** First-order rate at which a stance correction blends in, 1/s. */
        float BlendInRate{20.0F};

        /** First-order rate at which a stance correction blends out, 1/s. */
        float BlendOutRate{14.0F};

        /** Maximum upward swing correction, metres. */
        float MaxFootLift{0.28F};

        /** Vertical mesh sole offset below the bone sole plane, metres, per limb. */
        float SoleThickness[2]{0.0F, 0.0F};
    };

    /** One limb's probe and IK result for the current tick. */
    struct FootPlantSample
    {
        /** One when the drive plant of this limb is loaded. */
        std::uint8_t Loaded{0U};

        /** One when the terrain probe found a walkable surface. */
        std::uint8_t HasGround{0U};

        /** One while the sole is pinned to a world anchor. */
        std::uint8_t Planted{0U};

        /** One while the sole follows the surface under the animated foot without an anchor. */
        std::uint8_t Following{0U};

        /** One when the loaded foot is geometrically in contact this tick. */
        std::uint8_t Contact{0U};

        /** One when the IK or the anchor clamp changed the requested target. */
        std::uint8_t Clamped{0U};

        /** One when a loaded foot released its anchor because the body overran it. */
        std::uint8_t Released{0U};

        /** Terrain hit point under the mesh sole, world metres. */
        Pcmf::Vector3 Point{};

        /** Actual mesh sole centre after the IK, world metres. */
        Pcmf::Vector3 Sole{};

        /** Terrain normal, unit length. */
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

        /** World stance anchor; zero while none is held. */
        Pcmf::Vector3 Anchor{};

        /** Signed mesh-sole gap to the support plane, metres; positive is above. */
        float Gap{0.0F};

        /** Signed toe and heel gaps before the foot correction, metres. */
        float ToeGap{0.0F};

        float HeelGap{0.0F};

        /** One when the toe or heel is inside the contact window. */
        std::uint8_t ToeContact{0U};

        std::uint8_t HeelContact{0U};

        /** Vertical swing correction applied this tick, metres. */
        float Lift{0.0F};

        /** Angle between the foot up axis and the support normal, radians; zero is flush. */
        float Tilt{0.0F};

        /** Terrain incline, radians; zero is level ground. */
        float Slope{0.0F};

        /** Authored mesh-sole vertical speed, m/s; positive is rising. */
        float Rise{0.0F};

        /** Signed sagittal knee bend, metres^2; positive is a forward knee, negative is hyperextension. */
        float KneeBend{0.0F};
    };

    /**
     * @brief Foot probing and IK for the pure-physics host pose.
     *
     * The object is deterministic and allocation-free after Initialize. Update is called
     * once per fixed tick with the visible pose already placed at the body root.
     */
    class FootPlanting
    {
    public:
        [[nodiscard]] bool Initialize(const Pcmf::Skeleton& InSkeleton,
                                      const FootPlantConfig& InConfig = FootPlantConfig{}) noexcept;

        void Reset() noexcept;

        /** @return The configuration in use. */
        [[nodiscard]] const FootPlantConfig& GetConfig() const noexcept;

        /**
         * @brief Probe the terrain and adapt both leg chains of the visible pose.
         *
         * @param InOutPose Local pose; the root translation is relative to @p InBodyPosition.
         * @param InBodyPosition Visible body root in the kernel frame.
         * @param InBodyYaw Visible body yaw in radians.
         * @param InPoleHint Horizontal authored knee facing used to lock the knee plane; zero falls back to body yaw.
         * @param InWorld Kernel reference world; an empty world leaves the pose untouched.
         * @param InLoadedMask One bit per limb: the drive plant for that limb is loaded.
         * @param InDeltaSeconds Fixed tick duration, seconds.
         */
        void Update(Pcmf::Pose& InOutPose,
                    const Pcmf::Vector3& InBodyPosition,
                    float InBodyYaw,
                    const Pcmf::Vector3& InPoleHint,
                    const Host::Geometry::ReferenceWorld& InWorld,
                    std::uint32_t InLoadedMask,
                    float InDeltaSeconds) noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        /** @return The current sample of one limb; empty when out of range. */
        [[nodiscard]] const FootPlantSample& GetSample(std::uint32_t InLimb) const noexcept;

        /** @return The mesh sole centre in the ankle local frame, metres. */
        [[nodiscard]] Pcmf::Vector3 GetMeshSoleLocal(std::uint32_t InLimb) const noexcept;

        /** @return The mesh sole centre in the kernel world frame from a world pose, metres. */
        [[nodiscard]] Pcmf::Vector3 GetMeshSoleWorld(std::uint32_t InLimb,
                                                     const Pcmf::WorldPose& InWorld) const noexcept;

    private:
        struct LimbState
        {
            std::uint8_t WasLoaded{0U};
            std::uint8_t HasAnchor{0U};
            std::uint8_t ReleasedThisStance{0U};
            std::uint8_t HasMemory{0U};
            Pcmf::Vector3 Anchor{};
            float AnchorSurfaceZ{0.0F};
            Pcmf::Vector3 AnchorNormal{0.0F, 0.0F, 1.0F};
            float AnchorOffset{0.0F};
            Pcmf::Vector3 PreviousRawSole{};
            std::uint8_t HasPreviousRawSole{0U};
            std::uint8_t ToeWasContact{0U};
            std::uint8_t HeelWasContact{0U};
            Pcmf::Vector3 MemoryNormal{0.0F, 0.0F, 1.0F};
            float MemoryOffset{0.0F};
            float MemoryAge{0.0F};
            float AlignWeight{0.0F};
            float AppliedLift{0.0F};
            Pcmf::Quaternion OutputHip{};
            Pcmf::Quaternion OutputKnee{};
            Pcmf::Quaternion OutputAnkle{};
            std::uint8_t HasOutput{0U};
        };

        [[nodiscard]] bool IsLimbValid(std::uint32_t InLimb) const noexcept;

        Pcmf::Skeleton Skeleton{};

        FootPlantConfig Config{};

        LimbState Limbs[Pcmf::MaxSkeletonLimbs]{};

        FootPlantSample Samples[Pcmf::MaxSkeletonLimbs]{};

        std::uint32_t LimbCount{0U};

        std::uint8_t Initialized{0U};
    };
}  // namespace Cbl::Demo::PcmfLab
