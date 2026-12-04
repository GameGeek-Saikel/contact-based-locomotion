// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Phase.cpp
 * @brief Phase advance, bounded contact warp, confidence, and epoch handling.
 */

#include <Cbl/Animation/Pcmf/Phase.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float Fractional(float InValue) noexcept
        {
            return InValue - std::floor(InValue);
        }
    }  // namespace

    void PhaseEstimator::BeginBootstrap() noexcept
    {
        const std::uint32_t nextEpoch{State_.Epoch + 1U};
        State_ = PhaseState{};
        State_.Epoch = nextEpoch;
        State_.BootstrapPending = 1U;
    }

    void PhaseEstimator::Reset() noexcept
    {
        BeginBootstrap();
        Estimate_ = PhaseEstimate{};
    }

    const PhaseState& PhaseEstimator::GetState() const noexcept
    {
        return State_;
    }

    const PhaseEstimate& PhaseEstimator::GetEstimate() const noexcept
    {
        return Estimate_;
    }

    const PhaseEstimate& PhaseEstimator::Update(const Coupling::MotionQuery& InQuery,
                                                const PatternSelection& InPattern,
                                                const PhaseSettings& InSettings,
                                                float InForcePhaseRate,
                                                bool InFieldChanged,
                                                bool InTeleport,
                                                bool InPlanChanged) noexcept
    {
        Estimate_ = PhaseEstimate{};
        const bool wasPrimed{State_.Primed != 0U};
        bool suppressBootstrapFlag{false};
        std::uint32_t resetFlags{0U};

        if (wasPrimed && (InTeleport || InFieldChanged))
        {
            BeginBootstrap();
            if (InTeleport)
            {
                resetFlags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::Reset);
                suppressBootstrapFlag = true;
            }
            else
            {
                resetFlags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::Bootstrap);
            }
        }
        if (wasPrimed && InPlanChanged && !InTeleport && !InFieldChanged)
        {
            // A committed contact-plan change advances the phase epoch; it is not a
            // phase reset and keeps the current phase and anchors.
            ++State_.Epoch;
        }
        if ((State_.Primed == 0U) && (State_.BootstrapPending == 0U))
        {
            State_.BootstrapPending = 1U;
        }

        // Advance by achieved horizontal speed and the binding stride, with the real tick
        // delta. A binding state removes the minimum-rate floor and clamps at stride times the
        // binding maximum cadence; without a binding the configured per-tick bounds are the
        // fallback. The rate is never negative.
        const float velocityX{static_cast<float>(InQuery.BodyVelocity.X) / 65536.0F};
        const float velocityY{static_cast<float>(InQuery.BodyVelocity.Y) / 65536.0F};
        const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
        const float stride{(InPattern.Stride > 0.1F) ? InPattern.Stride : InSettings.NominalStride};
        const float fallbackDeltaSeconds{1.0F / std::max(InSettings.TicksPerSecond, 1.0F)};
        const float deltaSeconds{(InQuery.DeltaMicroseconds > 0U)
                                     ? (static_cast<float>(InQuery.DeltaMicroseconds) * 1.0e-6F)
                                     : fallbackDeltaSeconds};
        float phaseRate{0.0F};
        std::int32_t speedCap{0};
        bool cadenceClamped{false};
        if ((InPattern.BindingStateValid != 0U) && (InPattern.CadenceMaxHz > 0.0F) && (stride > 0.1F) &&
            (deltaSeconds > 0.0F))
        {
            const float freeRate{(speed / stride) * deltaSeconds};
            const float rateCap{InPattern.CadenceMaxHz * deltaSeconds};
            const float requested{freeRate + InForcePhaseRate};
            phaseRate = std::clamp(requested, 0.0F, rateCap);
            const float capSpeed{std::min(stride * InPattern.CadenceMaxHz, 1000.0F)};
            speedCap = static_cast<std::int32_t>(std::lround(capSpeed * 65536.0F));
            cadenceClamped = (freeRate > (rateCap + 1.0e-6F)) || (requested > (rateCap + 1.0e-6F));
        }
        else
        {
            float baseRate{(speed / std::max(stride, 0.1F)) * deltaSeconds};
            if (speed < 0.02F)
            {
                baseRate = InSettings.MinPhaseRate;
            }
            phaseRate = Clamp(baseRate + InForcePhaseRate, InSettings.MinPhaseRate, InSettings.MaxPhaseRate);
        }
        State_.PhaseRate = phaseRate;
        State_.BodyPhase = Fractional(State_.BodyPhase + phaseRate);

        const std::uint32_t limbCount{
            std::min(std::min(InQuery.LimbCount, InPattern.LimbCount), Coupling::MaxMotionLimbs)};
        const std::uint32_t kernelLimbCount{std::min(InQuery.LimbCount, Coupling::MaxMotionLimbs)};

        // Warp forward toward confirmed contact windows. The warp is bounded and
        // monotonic; a correction beyond the bound reports a conflict and releases the
        // affected anchors in the solve.
        float desiredWarp{0.0F};
        std::uint32_t conflictMask{0U};
        float contactError[Coupling::MaxMotionLimbs]{};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const float limbPhase{Fractional(State_.BodyPhase + InPattern.PhaseOffsets[limb])};
            const bool contacted{InQuery.Limbs[limb].Contact == Coupling::ContactState::Confirmed};
            const bool inWindow{InPattern.IsSupport(limb, limbPhase)};
            if (contacted && !inWindow)
            {
                const float delta{Fractional(InPattern.Windows[limb].Start - limbPhase)};
                contactError[limb] = delta;
                desiredWarp = std::max(desiredWarp, delta);
                if (delta > InSettings.ConflictThreshold)
                {
                    conflictMask |= (1U << limb);
                }
            }
            else if (!contacted && inWindow)
            {
                // A support proposal without a confirmed contact is rejected; the
                // kernel has no contact and the solve must not invent support.
                conflictMask |= (1U << limb);
            }
        }
        const float warp{std::min(desiredWarp, std::max(InSettings.WarpRate, 0.0F))};
        State_.BodyPhase = Fractional(State_.BodyPhase + warp);

        const bool bootstrap{State_.BootstrapPending != 0U};
        for (std::uint32_t limb{0U}; limb < kernelLimbCount; ++limb)
        {
            float confidence{State_.Confidence[limb]};
            if (limb < limbCount)
            {
                const float limbPhase{Fractional(State_.BodyPhase + InPattern.PhaseOffsets[limb])};
                const bool contacted{InQuery.Limbs[limb].Contact == Coupling::ContactState::Confirmed};
                const bool inWindow{InPattern.IsSupport(limb, limbPhase)};
                if (contacted)
                {
                    State_.EvidenceSeen[limb] = 1U;
                }
                if (!bootstrap)
                {
                    if (contacted && inWindow)
                    {
                        confidence = std::min(1.0F, confidence + InSettings.ConfidenceRise);
                    }
                    else if (contacted)
                    {
                        confidence = std::max(0.0F, confidence - InSettings.ConfidenceFall);
                    }
                    else if (!inWindow)
                    {
                        if (State_.EvidenceSeen[limb] != 0U)
                        {
                            confidence = std::min(1.0F, confidence + InSettings.ConfidenceSwingRise);
                        }
                    }
                    else
                    {
                        confidence = std::max(0.0F, confidence - (InSettings.ConfidenceFall * 0.6F));
                    }
                }
                else
                {
                    confidence = 0.0F;
                }
                Estimate_.ContactError[limb] = contactError[limb];
            }
            State_.Confidence[limb] = confidence;
            Estimate_.Confidence[limb] = confidence;
        }
        State_.BootstrapPending = 0U;
        State_.ConflictMask = conflictMask;

        Estimate_.BodyPhase = State_.BodyPhase;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            Estimate_.LimbPhase[limb] = Fractional(State_.BodyPhase + InPattern.PhaseOffsets[limb]);
        }
        Estimate_.PhaseRate = State_.PhaseRate;
        Estimate_.Epoch = State_.Epoch;
        Estimate_.Warp = warp;
        Estimate_.ConflictMask = conflictMask;
        Estimate_.Bootstrap = bootstrap ? 1U : 0U;
        Estimate_.Speed = static_cast<std::int32_t>(std::lround(std::min(speed, 32767.0F) * 65536.0F));
        Estimate_.SpeedCap = speedCap;
        Estimate_.StateId = InPattern.BindingStateId;
        Estimate_.CadenceClamped = cadenceClamped ? 1U : 0U;
        Estimate_.Flags = resetFlags;
        if (cadenceClamped)
        {
            Estimate_.Flags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::CadenceClamped);
        }
        if (bootstrap && !suppressBootstrapFlag)
        {
            Estimate_.Flags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::Bootstrap);
        }
        if (conflictMask != 0U)
        {
            Estimate_.Flags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::Conflict);
        }
        float maxConfidence{0.0F};
        for (std::uint32_t limb{0U}; limb < kernelLimbCount; ++limb)
        {
            maxConfidence = std::max(maxConfidence, Estimate_.Confidence[limb]);
        }
        if (!bootstrap && (maxConfidence < InSettings.FallbackConfidence))
        {
            Estimate_.Flags |= static_cast<std::uint32_t>(Coupling::PhaseFlag::Fallback);
        }

        State_.LastAppliedPlanId = InQuery.AppliedPlanId;
        State_.LastFieldEpoch = InQuery.FieldEpoch;
        State_.LastPatternId = InPattern.PatternId;
        State_.Primed = 1U;
        return Estimate_;
    }
}  // namespace Cbl::Pcmf
