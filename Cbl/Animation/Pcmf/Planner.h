// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Planner.h
 * @brief Contact-plan draft and validation.
 *
 * The planner drafts a plan for tick N+1 on a replan tick only. It builds the support
 * schedule from the pattern's contact windows, selects a reachable foothold per limb
 * from the query support geometry, and fills the expected load/impulse arrays. The
 * per-limb plant and release ticks are absolute phase images of the window, not clipped
 * to the horizon; a plant already in force keeps its applied ticks when the draft is
 * expected to land as a refresh. A draft that fails validation is reported as rejected
 * and never replaces the applied plan.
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
    /** Planner settings; written once from the PCMF configuration. */
    struct PlanSettings
    {
        /** Draft horizon in ticks; clamped to the contract capacity. Drive ticks may exceed it. */
        std::uint32_t HorizonTicks{24U};

        /** Foothold candidates per limb; clamped to four. */
        std::uint32_t CandidateCount{4U};

        /** Accepted support height window relative to the query support planes, metres. */
        float SupportMargin{0.02F};

        float MaxStepHeight{0.22F};

        /** Leg reach scale applied to thigh plus shin. */
        float ReachScale{0.98F};

        /** Pelvis height above the support used for the reach proxy, metres. */
        float PelvisHeight{0.90F};

        /** Default mass when the query leaves it unset, kilograms. */
        float DefaultMassKg{70.0F};

        float Gravity{9.81F};

        /** Maximum pre-contact request per limb, contract impulse raw (1/65536). */
        std::uint32_t MaxPreContactImpulse{262144U};

        /** Foothold candidate lattice in the support plane, metres. */
        float CandidateLateral{0.06F};

        float CandidateForward{0.08F};

        /** Lead time used to offset the nominal landing point, seconds. */
        float LeadTime{0.15F};

        /** Half stance width used for the nominal foothold, metres. */
        float StanceHalfWidth{0.12F};

        /** Confidence assigned to a planned foothold, Q0.15. */
        std::uint16_t FootholdConfidence{30000U};
    };

    /** One planner result: the draft slot plus acceptance and flags. */
    struct PlanDraftResult
    {
        Coupling::ContactPlan Plan{};

        /** 1 when a draft (accepted or rejected) was produced. */
        std::uint8_t Produced{0U};

        /** 1 when the draft passed validation and is offered as a plan. */
        std::uint8_t Accepted{0U};

        /** \c PlanFlag bits. */
        std::uint32_t Flags{0U};

        /** Limbs whose foothold differs from the previous draft; backend-computed. */
        std::uint32_t ChangedLimbs{0U};
    };

    /** @brief Deterministic contact planner; drafts for the next tick only. */
    class ContactPlanner
    {
    public:
        ContactPlanner() = default;

        /** Clear the id sequence; after reset the same inputs produce the same ids. */
        void Reset() noexcept;

        /** @return The id that the next accepted or rejected draft will receive. */
        [[nodiscard]] std::uint32_t GetNextPlanId() const noexcept;

        /**
         * @brief Draft a contact plan for tick N+1 from the query at tick N.
         *
         * @param InQuery Solver-authored query; the applied plan supplies the in-force
         *        release ticks that a refresh must keep.
         * @param InSkeleton Bound skeleton for reach/limb geometry.
         * @param InPattern Selected contact pattern; owns the windows.
         * @param InPhase Phase proposal that supplies the schedule phase rate.
         * @param InSettings Planner limits.
         */
        [[nodiscard]] PlanDraftResult Draft(const Coupling::MotionQuery& InQuery,
                                            const Skeleton& InSkeleton,
                                            const PatternSelection& InPattern,
                                            const PhaseEstimate& InPhase,
                                            const PlanSettings& InSettings) noexcept;

    private:
        std::uint32_t NextPlanId_{1U};

        /** Last valid foothold per limb, kept for carry-forward fallback. */
        Vector3 LastFoothold_[Coupling::MaxMotionLimbs]{};

        std::uint8_t HasLastFoothold_[Coupling::MaxMotionLimbs]{};
    };
}  // namespace Cbl::Pcmf
