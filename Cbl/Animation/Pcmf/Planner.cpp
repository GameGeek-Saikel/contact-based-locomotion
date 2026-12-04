// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Planner.cpp
 * @brief Foothold selection, support schedule, expected load, and draft validation.
 */

#include <Cbl/Animation/Pcmf/Planner.h>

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

        [[nodiscard]] float MetersFromRaw(Coupling::MotionPosition InRaw) noexcept
        {
            return static_cast<float>(InRaw) / 4096.0F;
        }

        [[nodiscard]] Coupling::MotionPosition RawFromMeters(float InMeters) noexcept
        {
            constexpr float limit{128.0F};
            return static_cast<Coupling::MotionPosition>(std::lround(Clamp(InMeters, -limit, limit) * 4096.0F));
        }

        [[nodiscard]] Vector3 NormalizeOr(const Vector3& InValue, const Vector3& InFallback) noexcept
        {
            const float length{Length(InValue)};
            if (length <= 1.0e-5F)
            {
                return InFallback;
            }
            return Scale(InValue, 1.0F / length);
        }

        /** Support geometry used for foothold projection and validation. */
        struct SupportFrame
        {
            Vector3 Point{};

            Vector3 Normal{0.0F, 0.0F, 1.0F};

            Vector3 Forward{1.0F, 0.0F, 0.0F};

            Vector3 Right{0.0F, 1.0F, 0.0F};

            std::uint32_t Index{0U};

            std::uint8_t Valid{0U};
        };

        /** @return The support entry for \p InLimb, preferring a matching channel. */
        [[nodiscard]] std::uint32_t FindSupportIndex(const Coupling::MotionQuery& InQuery,
                                                     std::uint32_t InLimb) noexcept
        {
            const std::uint32_t supportCount{std::min(InQuery.MotionSupportCount, Coupling::MaxMotionSupports)};
            if (supportCount == 0U)
            {
                return 0xFFFFFFFFU;
            }
            for (std::uint32_t index{0U}; index < supportCount; ++index)
            {
                if (InQuery.MotionSupports[index].Channel == InLimb)
                {
                    return index;
                }
            }
            return (InLimb < supportCount) ? InLimb : 0U;
        }

        /** @return The support frame for \p InLimb; invalid when no plane exists. */
        [[nodiscard]] SupportFrame MakeSupportFrame(const Coupling::MotionQuery& InQuery,
                                                    std::uint32_t InLimb,
                                                    const Vector3& InBodyForward) noexcept
        {
            SupportFrame frame{};
            const std::uint32_t index{FindSupportIndex(InQuery, InLimb)};
            if (index == 0xFFFFFFFFU)
            {
                return frame;
            }
            const Coupling::MotionSupport& support{InQuery.MotionSupports[index]};
            frame.Index = index;
            frame.Point =
                Vector3{MetersFromRaw(support.Point.X), MetersFromRaw(support.Point.Y), MetersFromRaw(support.Point.Z)};
            const Vector3 rawNormal{static_cast<float>(support.Normal.X) / 32767.0F,
                                    static_cast<float>(support.Normal.Y) / 32767.0F,
                                    static_cast<float>(support.Normal.Z) / 32767.0F};
            frame.Normal = NormalizeOr(rawNormal, Vector3{0.0F, 0.0F, 1.0F});
            const Vector3 projectedForward{
                Subtract(InBodyForward, Scale(frame.Normal, Dot(InBodyForward, frame.Normal)))};
            frame.Forward = NormalizeOr(projectedForward, Vector3{1.0F, 0.0F, 0.0F});
            // L 帧里右向 = 物理叉积(前, 法线) = 代数叉积(法线, 前)。
            frame.Right = NormalizeOr(Cross(frame.Normal, frame.Forward), Vector3{0.0F, 1.0F, 0.0F});
            frame.Valid = 1U;
            return frame;
        }

        /** @return \p InPoint projected on the plane of \p InFrame. */
        [[nodiscard]] Vector3 ProjectOnPlane(const SupportFrame& InFrame, const Vector3& InPoint) noexcept
        {
            const float distance{Dot(Subtract(InPoint, InFrame.Point), InFrame.Normal)};
            return Subtract(InPoint, Scale(InFrame.Normal, distance));
        }

        /** @return The support height range over all query support points and heights. */
        void ComputeHeightRange(const Coupling::MotionQuery& InQuery, float& OutLowest, float& OutHighest) noexcept
        {
            OutLowest = 0.0F;
            OutHighest = 0.0F;
            bool hasHeight{false};
            const std::uint32_t supportCount{std::min(InQuery.MotionSupportCount, Coupling::MaxMotionSupports)};
            for (std::uint32_t index{0U}; index < supportCount; ++index)
            {
                const float height{MetersFromRaw(InQuery.MotionSupports[index].Point.Z)};
                if (!hasHeight)
                {
                    OutLowest = height;
                    OutHighest = height;
                    hasHeight = true;
                }
                else
                {
                    OutLowest = std::min(OutLowest, height);
                    OutHighest = std::max(OutHighest, height);
                }
            }
            const std::uint32_t heightCount{std::min(InQuery.EnvironmentHeightCount, Coupling::MaxEnvironmentHeights)};
            for (std::uint32_t index{0U}; index < heightCount; ++index)
            {
                const float height{MetersFromRaw(InQuery.EnvironmentHeights[index])};
                if (!hasHeight)
                {
                    OutLowest = height;
                    OutHighest = height;
                    hasHeight = true;
                }
                else
                {
                    OutLowest = std::min(OutLowest, height);
                    OutHighest = std::max(OutHighest, height);
                }
            }
        }

        /** @return A duration in whole ticks, rounded up; zero for a non-positive duration. */
        [[nodiscard]] std::uint32_t SecondsToTicks(float InSeconds, std::uint32_t InDeltaMicroseconds) noexcept
        {
            if (!(InSeconds > 0.0F))
            {
                return 0U;
            }
            const float deltaSeconds{(InDeltaMicroseconds > 0U) ? (static_cast<float>(InDeltaMicroseconds) * 1.0e-6F)
                                                                : (1.0F / 60.0F)};
            const float rawTicks{InSeconds / deltaSeconds};
            std::uint32_t ticks{static_cast<std::uint32_t>(rawTicks)};
            if (static_cast<float>(ticks) < rawTicks)
            {
                ++ticks;
            }
            return (ticks > 0U) ? ticks : 1U;
        }

        /** @return The stance share split for \p InStanceCount limbs; sums to Q0.15 one. */
        [[nodiscard]] Coupling::MotionFraction StanceShare(std::uint32_t InStanceCount,
                                                           std::uint32_t InStanceIndex) noexcept
        {
            if (InStanceCount == 0U)
            {
                return 0U;
            }
            const std::uint32_t base{static_cast<std::uint32_t>(Coupling::MotionFractionOne) / InStanceCount};
            const std::uint32_t remainder{static_cast<std::uint32_t>(Coupling::MotionFractionOne) -
                                          (base * InStanceCount)};
            return static_cast<Coupling::MotionFraction>(base + ((InStanceIndex < remainder) ? 1U : 0U));
        }
    }  // namespace

    void ContactPlanner::Reset() noexcept
    {
        NextPlanId_ = 1U;
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            LastFoothold_[limb] = Vector3{};
            HasLastFoothold_[limb] = 0U;
        }
    }

    std::uint32_t ContactPlanner::GetNextPlanId() const noexcept
    {
        return NextPlanId_;
    }

    PlanDraftResult ContactPlanner::Draft(const Coupling::MotionQuery& InQuery,
                                          const Skeleton& InSkeleton,
                                          const PatternSelection& InPattern,
                                          const PhaseEstimate& InPhase,
                                          const PlanSettings& InSettings) noexcept
    {
        PlanDraftResult result{};
        result.Produced = 1U;
        Coupling::ContactPlan& plan{result.Plan};
        const std::uint32_t limbCount{
            std::min(std::min(InQuery.LimbCount, InSkeleton.LimbCount), Coupling::MaxMotionLimbs)};
        const std::uint32_t horizon{std::clamp(InSettings.HorizonTicks, 1U, Coupling::MaxPlanHorizon)};
        const std::uint32_t validFrom{static_cast<std::uint32_t>(InQuery.Tick) + 1U};
        plan.PlanId = NextPlanId_++;
        plan.TickKind = Coupling::PlanTickKind::Replan;
        plan.State = Coupling::PlanState::Draft;
        plan.PlanValidFrom = validFrom;
        plan.PlanValidTo = validFrom + horizon;
        plan.PlanLeaseTicks = horizon;
        plan.LeaseRemaining = horizon;
        plan.MaxLeaseTicks = Coupling::MaxPlanHorizon;
        plan.CommitTick = 0U;
        plan.PatternId = InPattern.PatternId;
        plan.PhaseEpoch = InPhase.Epoch;
        plan.CandidateCount = std::min(limbCount, Coupling::MaxMotionLimbs);
        plan.SupportScheduleCount = horizon;
        plan.Flags = static_cast<std::uint32_t>(Coupling::PlanFlag::ExpectedLoadValid);
        if (HasPatternFlag(InPattern.Flags, PatternFlag::FallbackTerrain) ||
            HasPatternFlag(InPattern.Flags, PatternFlag::FallbackDirection) ||
            HasPatternFlag(InPattern.Flags, PatternFlag::FallbackRegime) ||
            HasPatternFlag(InPattern.Flags, PatternFlag::Incompatible))
        {
            plan.Flags |= static_cast<std::uint32_t>(Coupling::PlanFlag::Fallback) |
                          static_cast<std::uint32_t>(Coupling::PlanFlag::LowConfidence);
        }

        const std::uint32_t supportCount{std::min(InQuery.MotionSupportCount, Coupling::MaxMotionSupports)};
        float lowestSupport{0.0F};
        float highestSupport{0.0F};
        ComputeHeightRange(InQuery, lowestSupport, highestSupport);

        const float velocityX{static_cast<float>(InQuery.BodyVelocity.X) / 65536.0F};
        const float velocityY{static_cast<float>(InQuery.BodyVelocity.Y) / 65536.0F};
        const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
        float facingX{static_cast<float>(InQuery.BodyFacing.X) / 32767.0F};
        float facingY{static_cast<float>(InQuery.BodyFacing.Y) / 32767.0F};
        const float facingLength{std::sqrt((facingX * facingX) + (facingY * facingY))};
        if (facingLength <= 1.0e-4F)
        {
            facingX = 0.0F;
            facingY = 1.0F;
        }
        else
        {
            facingX /= facingLength;
            facingY /= facingLength;
        }
        const Vector3 bodyForward{facingX, facingY, 0.0F};
        // L frame: right = (-facingY, facingX). Keep this equal to SupportFrame.Right so a
        // limb's hip proxy and its nominal foothold sit on the same side.
        const Vector3 bodyRight{-facingY, facingX, 0.0F};

        // Support schedule from the single contact-window producer.
        const std::uint32_t limbMask{(limbCount >= 32U) ? 0xFFFFFFFFU : ((1U << limbCount) - 1U)};
        const std::uint32_t scheduleCount{horizon};
        std::uint32_t firstStanceTick[Coupling::MaxMotionLimbs]{};
        std::uint32_t lastStanceTick[Coupling::MaxMotionLimbs]{};
        bool hasStance[Coupling::MaxMotionLimbs]{};
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            firstStanceTick[limb] = 0xFFFFFFFFU;
            lastStanceTick[limb] = 0U;
        }
        for (std::uint32_t step{0U}; step < scheduleCount; ++step)
        {
            const float phaseAt{Fractional(InPhase.BodyPhase + (InPhase.PhaseRate * static_cast<float>(step + 1U)))};
            const std::uint32_t mask{InPattern.SupportMask(phaseAt) & limbMask};
            plan.SupportSchedule[step] = static_cast<std::uint8_t>(mask);
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if ((mask & (1U << limb)) != 0U)
                {
                    firstStanceTick[limb] = std::min(firstStanceTick[limb], step);
                    lastStanceTick[limb] = std::max(lastStanceTick[limb], step);
                    hasStance[limb] = true;
                }
            }
        }

        // Expected impulse and load share for every stance limb/tick.
        const float massKg{(InQuery.MassGrams > 0U) ? (static_cast<float>(InQuery.MassGrams) / 1000.0F)
                                                    : InSettings.DefaultMassKg};
        const float deltaSeconds{(InQuery.DeltaMicroseconds > 0U)
                                     ? (static_cast<float>(InQuery.DeltaMicroseconds) / 1.0e6F)
                                     : (1.0F / 60.0F)};
        constexpr float impulseQuantum{65536.0F};
        for (std::uint32_t step{0U}; step < scheduleCount; ++step)
        {
            const std::uint32_t mask{plan.SupportSchedule[step]};
            std::uint32_t stanceCount{0U};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if ((mask & (1U << limb)) != 0U)
                {
                    ++stanceCount;
                }
            }
            std::uint32_t stanceIndex{0U};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if ((mask & (1U << limb)) == 0U)
                {
                    continue;
                }
                const Coupling::MotionFraction share{StanceShare(stanceCount, stanceIndex)};
                ++stanceIndex;
                plan.ExpectedLoadShare[limb][step] = share;
                const float shareFraction{static_cast<float>(share) / static_cast<float>(Coupling::MotionFractionOne)};
                const float impulse{
                    std::max(1.0F, massKg * InSettings.Gravity * deltaSeconds * shareFraction * impulseQuantum)};
                plan.ExpectedNormalImpulse[limb][step] = static_cast<Coupling::MotionImpulse>(std::lround(impulse));
            }
        }

        // Footholds: project a nominal landing point onto the query support plane and
        // search a small deterministic candidate lattice. When no candidate passes the
        // reach/height test, carry the last valid foothold or the nominal support point
        // forward with reduced confidence instead of rejecting the whole draft.
        bool allSupportsPresent{limbCount > 0U && supportCount > 0U};
        const std::uint32_t candidateCount{std::clamp(InSettings.CandidateCount, 1U, Coupling::MaxFootholdCandidates)};
        const float hipHeight{
            std::max(MetersFromRaw(InQuery.BodyPosition.Z), lowestSupport + (InSettings.PelvisHeight * 0.8F))};
        const auto encodeCandidate = [](const SupportFrame& InFrame, const Vector3& InPoint)
        {
            Coupling::MotionFootholdCandidate candidate{};
            candidate.Point =
                Coupling::MotionVector{RawFromMeters(InPoint.X), RawFromMeters(InPoint.Y), RawFromMeters(InPoint.Z)};
            candidate.Normal = Coupling::MotionDirection{
                static_cast<std::int16_t>(std::lround(Clamp(InFrame.Normal.X, -1.0F, 1.0F) * 32767.0F)),
                static_cast<std::int16_t>(std::lround(Clamp(InFrame.Normal.Y, -1.0F, 1.0F) * 32767.0F)),
                static_cast<std::int16_t>(std::lround(Clamp(InFrame.Normal.Z, -1.0F, 1.0F) * 32767.0F))};
            candidate.Valid = 1U;
            return candidate;
        };
        // Absolute drive windows. The support schedule is horizon-bounded, but the drive
        // tracker needs the per-limb plant and release ticks as absolute phase images, which
        // may lie past the horizon. A draft that is expected to land as a refresh keeps a
        // plant already in force on its applied ticks; only a new plant re-images the window.
        const Coupling::ContactPlan& appliedPlan{InQuery.AppliedPlan};
        const bool appliedInForce{(InQuery.AppliedPlanId != 0U) && (appliedPlan.PlanId == InQuery.AppliedPlanId) &&
                                  Coupling::IsPlanExecutable(appliedPlan, static_cast<std::uint32_t>(InQuery.Tick))};
        const bool expectRefresh{appliedInForce && (appliedPlan.PatternId == InPattern.PatternId)};
        const std::uint32_t bindingStanceTicks{SecondsToTicks(InPattern.StanceWindowS, InQuery.DeltaMicroseconds)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const SupportFrame frame{MakeSupportFrame(InQuery, limb, bodyForward)};
            if (frame.Valid == 0U)
            {
                allSupportsPresent = false;
                continue;
            }
            const LimbChain& chain{InSkeleton.Limbs[limb]};
            const float legLength{chain.ThighLength + chain.ShinLength};
            const float reach{(legLength * InSettings.ReachScale) + (chain.FootLength * 0.5F)};
            const float side{(limb == 0U) ? -1.0F : 1.0F};
            const Vector3 hipOrigin{static_cast<float>(InQuery.BodyPosition.X) / 4096.0F +
                                        (bodyRight.X * InSettings.StanceHalfWidth * side),
                                    static_cast<float>(InQuery.BodyPosition.Y) / 4096.0F +
                                        (bodyRight.Y * InSettings.StanceHalfWidth * side),
                                    hipHeight + 0.02F};
            const Vector3 lead{velocityX * InSettings.LeadTime, velocityY * InSettings.LeadTime, 0.0F};
            const float stagger{(limb == 0U) ? 0.08F : -0.08F};
            const Vector3 nominalOnPlane{
                ProjectOnPlane(frame,
                               Add(Add(frame.Point, lead),
                                   Add(Scale(frame.Right, InSettings.StanceHalfWidth * side),
                                       Scale(frame.Forward, stagger * (speed > 0.2F ? 1.0F : 0.0F)))))};

            Vector3 bestPoint{nominalOnPlane};
            std::int32_t bestScore{0};
            std::uint32_t bestIndex{0U};
            bool found{false};
            for (std::uint32_t candidate{0U}; candidate < candidateCount; ++candidate)
            {
                float lateralOffset{0.0F};
                float forwardOffset{0.0F};
                switch (candidate)
                {
                    case 0U:
                        break;
                    case 1U:
                        lateralOffset = InSettings.CandidateLateral;
                        break;
                    case 2U:
                        lateralOffset = -InSettings.CandidateLateral;
                        break;
                    default:
                        forwardOffset = InSettings.CandidateForward;
                        break;
                }
                const Vector3 point{ProjectOnPlane(
                    frame,
                    Add(nominalOnPlane, Add(Scale(frame.Right, lateralOffset), Scale(frame.Forward, forwardOffset))))};
                const bool finite{std::isfinite(point.X) && std::isfinite(point.Y) && std::isfinite(point.Z)};
                const bool heightValid{finite && (point.Z >= (lowestSupport - InSettings.SupportMargin)) &&
                                       (point.Z <= (highestSupport + InSettings.MaxStepHeight))};
                const float reachDistance{Length(Subtract(point, hipOrigin))};
                const bool reachValid{heightValid && (reachDistance <= reach)};
                Coupling::MotionFootholdCandidate& out{plan.Footholds[limb][candidate]};
                out = encodeCandidate(frame, point);
                out.Valid = reachValid ? 1U : 0U;
                out.FrameId = 0U;
                const float offsetLength{std::sqrt((lateralOffset * lateralOffset) + (forwardOffset * forwardOffset))};
                const float score{1000.0F - (100.0F * offsetLength) - (10.0F * std::abs(point.Z - frame.Point.Z))};
                out.Score = static_cast<std::int32_t>(std::lround(score));
                if (reachValid && (!found || (out.Score > bestScore)))
                {
                    bestScore = out.Score;
                    bestIndex = candidate;
                    bestPoint = point;
                    found = true;
                }
            }
            if (!found)
            {
                // No candidate passed the reach/step test. A support plane still exists,
                // so keep a real support point: prefer the last valid foothold projected
                // onto the current plane, otherwise the nominal plane point. Mark the
                // plan low confidence rather than inventing or dropping support.
                Vector3 fallbackPoint{nominalOnPlane};
                if (HasLastFoothold_[limb] != 0U)
                {
                    const Vector3 projected{ProjectOnPlane(frame, LastFoothold_[limb])};
                    if (std::isfinite(projected.X) && std::isfinite(projected.Y) && std::isfinite(projected.Z) &&
                        (Length(Subtract(projected, nominalOnPlane)) <= 0.75F))
                    {
                        fallbackPoint = projected;
                    }
                }
                if (!std::isfinite(fallbackPoint.X) || !std::isfinite(fallbackPoint.Y) ||
                    !std::isfinite(fallbackPoint.Z))
                {
                    fallbackPoint = frame.Point;
                }
                plan.Footholds[limb][0] = encodeCandidate(frame, fallbackPoint);
                plan.Footholds[limb][0].Score = 0;
                bestIndex = 0U;
                bestPoint = fallbackPoint;
                plan.Flags |= static_cast<std::uint32_t>(Coupling::PlanFlag::LowConfidence) |
                              static_cast<std::uint32_t>(Coupling::PlanFlag::Saturated);
            }
            Coupling::MotionLimbPlan& limbPlan{plan.Limbs[limb]};
            limbPlan.Foothold = plan.Footholds[limb][bestIndex].Point;
            limbPlan.SupportPlaneId = static_cast<std::uint8_t>(frame.Index);
            limbPlan.Confidence =
                found ? InSettings.FootholdConfidence : static_cast<std::uint16_t>(InSettings.FootholdConfidence / 2U);
            limbPlan.SwingClearance = RawFromMeters(InPattern.SwingClearance);
            limbPlan.Flags = found ? 1U : 2U;
            LastFoothold_[limb] = bestPoint;
            HasLastFoothold_[limb] = 1U;
            const Coupling::MotionLimbPlan& appliedLimb{appliedPlan.Limbs[limb]};
            const bool plantInForce{expectRefresh && (appliedLimb.PlantTick <= validFrom) &&
                                    (validFrom < appliedLimb.ReleaseTick)};
            if (plantInForce)
            {
                // A refresh or lease leaves the release tick of a plant in force unchanged.
                limbPlan.PlantTick = appliedLimb.PlantTick;
                limbPlan.ReleaseTick = appliedLimb.ReleaseTick;
            }
            else if ((InPattern.Duty > 0.0F) && (limb < InPattern.LimbCount) && (InPhase.PhaseRate > 1.0e-6F))
            {
                // The pattern window end as an absolute phase image. The window is expressed in
                // body phase (its start is the limb offset, and the support schedule samples the
                // same coordinates), so the image advances the body phase and never adds the limb
                // offset a second time. The image is not clipped to the horizon; a stance longer
                // than the horizon still ends where the phase reaches the window end.
                const ContactWindow window{InPattern.GetWindow(limb)};
                const float bodyPhase{Fractional(InPhase.BodyPhase + InPhase.PhaseRate)};
                const float releaseOffsetRaw{Fractional(window.End - bodyPhase) / InPhase.PhaseRate};
                std::uint32_t releaseOffset{static_cast<std::uint32_t>(std::lround(releaseOffsetRaw))};
                if (releaseOffset == 0U)
                {
                    releaseOffset = 1U;
                }
                std::uint32_t stanceTicks{static_cast<std::uint32_t>(std::lround(window.Duty / InPhase.PhaseRate))};
                if (stanceTicks == 0U)
                {
                    stanceTicks = 1U;
                }
                limbPlan.ReleaseTick = validFrom + releaseOffset;
                limbPlan.PlantTick = (limbPlan.ReleaseTick > stanceTicks) ? (limbPlan.ReleaseTick - stanceTicks) : 0U;
            }
            else if (hasStance[limb])
            {
                // The sampled schedule is the fallback when the phase rate cannot image the window.
                limbPlan.PlantTick = validFrom + firstStanceTick[limb];
                limbPlan.ReleaseTick = validFrom + lastStanceTick[limb] + 1U;
            }
            else if (bindingStanceTicks > 0U)
            {
                // A pattern with no usable window falls back to the binding's stance window.
                limbPlan.PlantTick = validFrom;
                limbPlan.ReleaseTick = validFrom + bindingStanceTicks;
            }
            else
            {
                limbPlan.PlantTick = plan.PlanValidTo;
                limbPlan.ReleaseTick = plan.PlanValidTo;
            }
            // Do not copy a transient query contact-frame array index into the plan.
            // Later ticks may have a different per-tick frame set; the plan references
            // the chosen foothold/support plane, and its own frame block stays empty.
            limbPlan.ContactFrameBase = 0U;
            limbPlan.ContactFrameCount = 0U;
            // Bounded pre-contact request for a plant inside the pre-contact window.
            if (hasStance[limb] && (firstStanceTick[limb] <= 1U) &&
                (InQuery.Limbs[limb].Contact != Coupling::ContactState::Confirmed))
            {
                const Coupling::MotionImpulse expected{plan.ExpectedNormalImpulse[limb][firstStanceTick[limb]]};
                plan.PreContactImpulse[limb] = static_cast<Coupling::MotionImpulse>(
                    std::min<std::int64_t>(expected, static_cast<std::int64_t>(InSettings.MaxPreContactImpulse)));
            }
        }
        if (!allSupportsPresent)
        {
            plan.Flags |= static_cast<std::uint32_t>(Coupling::PlanFlag::NoCandidate) |
                          static_cast<std::uint32_t>(Coupling::PlanFlag::LowConfidence);
        }
        const bool planValid{allSupportsPresent && (plan.SupportScheduleCount > 0U) &&
                             (Coupling::ValidateContactPlan(plan) == Coupling::ContractError::None)};
        if (planValid)
        {
            plan.State = Coupling::PlanState::Draft;
            result.Accepted = 1U;
        }
        else
        {
            plan.State = Coupling::PlanState::Rejected;
            plan.Flags |= static_cast<std::uint32_t>(Coupling::PlanFlag::NoCandidate) |
                          static_cast<std::uint32_t>(Coupling::PlanFlag::LowConfidence);
            result.Accepted = 0U;
        }
        result.Flags = plan.Flags;
        return result;
    }
}  // namespace Cbl::Pcmf
