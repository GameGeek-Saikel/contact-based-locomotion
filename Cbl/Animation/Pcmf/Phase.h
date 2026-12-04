// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Phase.h
 * @brief Phase estimator, bounded warp, confidence, and phase epochs.
 *
 * Body phase is the shared clock of the contact program. It advances from body speed
 * and stride, then warps forward by a bounded amount toward confirmed kernel contact
 * windows. The estimator never vetoes a valid contact: a proposal that disagrees with
 * a loaded contact reports a conflict and follows the kernel. There is no wall clock.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Pattern.h>
#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/MotionData.h>

#include <cstdint>

namespace Cbl::Pcmf
{
    /** Phase estimator settings; written once from the PCMF configuration. */
    struct PhaseSettings
    {
        /** Stride used when the selected pattern has no usable stride, metres. */
        float NominalStride{1.4F};

        /**
         * @brief Minimum and maximum phase advance per tick without a binding state, cycles.
         *
         * A binding state removes the floor and replaces the ceiling with its cadence clamp, so
         * these bounds are the no-binding fallback for reference hosts only.
         */
        float MinPhaseRate{0.008F};

        float MaxPhaseRate{0.12F};

        /** Maximum bounded warp per tick, cycles. */
        float WarpRate{0.02F};

        /** Contact-window error beyond which the proposal reports a conflict. */
        float ConflictThreshold{0.35F};

        /** Confidence increase per agreeing loaded tick. */
        float ConfidenceRise{0.2F};

        /** Confidence decrease per disagreeing loaded tick. */
        float ConfidenceFall{0.5F};

        /** Confidence increase for an agreeing swing tick after contact evidence. */
        float ConfidenceSwingRise{0.05F};

        /** Fallback tick rate used when the query carries no tick delta, hertz. */
        float TicksPerSecond{60.0F};

        /** Confidence below which the proposal sets the fallback flag. */
        float FallbackConfidence{0.6F};
    };

    /** One-tick phase proposal. */
    struct PhaseEstimate
    {
        float BodyPhase{0.0F};

        float LimbPhase[Coupling::MaxMotionLimbs]{};

        float PhaseRate{0.0F};

        float Confidence[Coupling::MaxMotionLimbs]{};

        /** Signed forward phase error to the contact window per limb; zero in support. */
        float ContactError[Coupling::MaxMotionLimbs]{};

        std::uint32_t Epoch{0U};

        std::uint32_t Flags{0U};

        /** Bounded forward warp applied this tick, cycles. */
        float Warp{0.0F};

        /** Limbs whose proposal conflicts with kernel contact. */
        std::uint32_t ConflictMask{0U};

        std::uint8_t Bootstrap{0U};

        /** Achieved horizontal speed used by the advance, 16.16 m/s. */
        std::int32_t Speed{0};

        /** Binding speed cap (stride times maximum cadence), 16.16 m/s; zero without a binding. */
        std::int32_t SpeedCap{0};

        /** Binding state that presented the pattern; \c 0xFFFFFFFF when none applies. */
        std::uint32_t StateId{0xFFFFFFFFU};

        /** One when the cadence clamp limited the phase rate this tick. */
        std::uint8_t CadenceClamped{0U};
    };

    /** Persistent phase-estimator state. */
    struct PhaseState
    {
        float BodyPhase{0.0F};

        float PhaseRate{0.0F};

        float Confidence[Coupling::MaxMotionLimbs]{};

        std::uint32_t Epoch{0U};

        std::uint32_t LastAppliedPlanId{0U};

        std::uint32_t LastFieldEpoch{0U};

        std::uint32_t LastPatternId{0U};

        std::uint32_t ConflictMask{0U};

        std::uint8_t Primed{0U};

        std::uint8_t BootstrapPending{1U};

        std::uint8_t EvidenceSeen[Coupling::MaxMotionLimbs]{};
    };

    /** @brief Deterministic phase estimator; see the file comment for the contract. */
    class PhaseEstimator
    {
    public:
        PhaseEstimator() = default;

        /**
         * @brief Reset phase, confidence, and evidence.
         *
         * The phase epoch increments. The next update reports the bootstrap flag and
         * zero confidence.
         */
        void Reset() noexcept;

        /** @return The persistent state. */
        [[nodiscard]] const PhaseState& GetState() const noexcept;

        /** @return The last one-tick estimate. */
        [[nodiscard]] const PhaseEstimate& GetEstimate() const noexcept;

        /**
         * @brief Advance and correct one tick.
         *
         * @param InQuery Solver-authored query.
         * @param InPattern Selected discrete contact pattern; owns the windows.
         * @param InSettings Estimator limits.
         * @param InForcePhaseRate Filtered force-response rate from the previous solve, cycles/tick;
         *        the solve is the only force path into the phase.
         * @param InFieldChanged True when the query field epoch changed.
         * @param InTeleport True on a teleport/rollback tick.
         * @param InPlanChanged True when a committed plan change took effect.
         * @return The proposal for this tick.
         */
        const PhaseEstimate& Update(const Coupling::MotionQuery& InQuery,
                                    const PatternSelection& InPattern,
                                    const PhaseSettings& InSettings,
                                    float InForcePhaseRate,
                                    bool InFieldChanged,
                                    bool InTeleport,
                                    bool InPlanChanged) noexcept;

    private:
        /** Clear phase/confidence/evidence and arm a bootstrap. Epoch increments. */
        void BeginBootstrap() noexcept;

        PhaseState State_{};

        PhaseEstimate Estimate_{};
    };
}  // namespace Cbl::Pcmf
