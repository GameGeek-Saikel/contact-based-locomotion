// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LegIk.cpp
 * @brief Two-bone leg solve: reach clamp, authored knee plane, shared hinge axis.
 */

#include <Cbl/Animation/Pcmf/LegIk.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        /** @return The component of @p InValue perpendicular to the unit axis @p InAxis. */
        [[nodiscard]] Vector3 Reject(const Vector3& InValue, const Vector3& InAxis) noexcept
        {
            return Subtract(InValue, Scale(InAxis, Dot(InValue, InAxis)));
        }

        /** @return The hermite smoothstep of @p InValue between the two edges. */
        [[nodiscard]] float SmoothStep(float InEdge0, float InEdge1, float InValue) noexcept
        {
            const float span{InEdge1 - InEdge0};
            if (std::fabs(span) < 1.0e-6F)
            {
                return (InValue >= InEdge1) ? 1.0F : 0.0F;
            }
            const float t{std::clamp((InValue - InEdge0) / span, 0.0F, 1.0F)};
            return t * t * (3.0F - (2.0F * t));
        }

        /** @return The unit direction between two unit directions on a circle, @p InAlpha from the first. */
        [[nodiscard]] Vector3 SlerpDirection(const Vector3& InFrom, const Vector3& InTo, float InAlpha) noexcept
        {
            const float cosine{std::clamp(Dot(InFrom, InTo), -1.0F, 1.0F)};
            if (cosine > 0.9999F)
            {
                return InTo;
            }
            const float angle{std::acos(cosine)};
            const float sine{std::sin(angle)};
            if (!(sine > 1.0e-6F))
            {
                return InTo;
            }
            const float fromWeight{std::sin((1.0F - InAlpha) * angle) / sine};
            const float toWeight{std::sin(InAlpha * angle) / sine};
            return Normalize(Add(Scale(InFrom, fromWeight), Scale(InTo, toWeight)));
        }
    }  // namespace

    bool SolveLegIk(const LegIkInput& InInput, LegIkResult& OutResult) noexcept
    {
        OutResult = LegIkResult{};
        const float thigh{InInput.ThighLength};
        const float shin{InInput.ShinLength};
        if (!(thigh > 1.0e-4F) || !(shin > 1.0e-4F))
        {
            return false;
        }

        const float fullReach{thigh + shin};
        const float minimumReach{
            std::max(std::fabs(thigh - shin) + InInput.MinReachGap, InInput.MinReachScale * fullReach)};
        const float maximumReach{fullReach * std::clamp(InInput.ReachScale, 0.10F, 0.999F)};
        Vector3 target{InInput.AnkleTarget};
        Vector3 axis{Subtract(target, InInput.Hip)};
        float distance{Length(axis)};
        if (!(distance > 1.0e-5F))
        {
            return false;
        }
        float clampAmount{0.0F};
        if (distance > maximumReach)
        {
            clampAmount = distance - maximumReach;
            target = Add(InInput.Hip, Scale(axis, maximumReach / distance));
        }
        else if (distance < minimumReach)
        {
            clampAmount = minimumReach - distance;
            target = Add(InInput.Hip, Scale(axis, minimumReach / distance));
        }
        axis = Subtract(target, InInput.Hip);
        distance = Length(axis);
        if (!(distance > 1.0e-5F))
        {
            return false;
        }
        const Vector3 hipToAnkle{Scale(axis, 1.0F / distance)};

        // The knee plane holds the hip, the knee, and the ankle, so its normal is also the axis
        // both bones rotate about. Its orientation is the swivel angle about the hip-ankle axis.
        // Three data facts can supply it, in order of conditioning:
        //   1. The authored knee hinge. A joint axis stays defined when the knee is straight.
        //   2. The authored pole. It is the knee offset, so it collapses near full extension and
        //      its direction is noise there; its confidence ramps continuously with its length.
        //   3. The previous drawn side, which is the continuity fact, not a pose target.
        // A hard switch between them is what throws a knee a quarter of a metre sideways in one
        // tick on a staircase. This solve blends the candidates and never lets the plane rotate
        // farther than the caller's step budget, so the knee position is continuous.
        Vector3 hinge{Reject(InInput.HingeAxis, hipToAnkle)};
        if (Length(hinge) < 1.0e-4F)
        {
            hinge = Cross(hipToAnkle, Vector3{0.0F, 1.0F, 0.0F});
        }
        if (Length(hinge) < 1.0e-4F)
        {
            hinge = Cross(hipToAnkle, Vector3{0.0F, 0.0F, 1.0F});
        }
        if (Length(hinge) < 1.0e-4F)
        {
            return false;
        }
        hinge = Normalize(hinge);

        // The knee is a full circle height off the hip-ankle line. A hint only has to be a couple
        // of centimetres off that line to choose a side; below that it is floating-point noise.
        // Scale the floor with the leg length so the rule holds for other rigs.
        const float minimumSide{std::max(0.010F, 0.02F * (thigh + shin))};
        const float fullSide{std::max(minimumSide * 3.0F, 0.04F * (thigh + shin))};
        const Vector3 pole{Reject(InInput.Pole, hipToAnkle)};
        const Vector3 sideLock{Reject(InInput.SideLock, hipToAnkle)};
        const Vector3 kneeHinge{Reject(InInput.KneeHinge, hipToAnkle)};
        const Vector3 fallback{Reject(InInput.FallbackSide, hipToAnkle)};
        const float poleSide{Length(pole)};
        const float lockSide{Length(sideLock)};
        const float kneeHingeSide{Length(kneeHinge)};
        const float fallbackSide{Length(fallback)};
        const bool hasFallback{fallbackSide > 0.10F};
        const Vector3 fallbackDir{hasFallback ? Scale(fallback, 1.0F / fallbackSide) : Vector3{}};
        const Vector3 poleDir{(poleSide > minimumSide) ? Scale(pole, 1.0F / poleSide) : Vector3{}};
        const Vector3 lockDir{(lockSide > minimumSide) ? Scale(sideLock, 1.0F / lockSide) : Vector3{}};
        const bool hasPole{poleSide > minimumSide};
        const bool hasLock{lockSide > minimumSide};
        const float poleWeight{SmoothStep(minimumSide, fullSide, poleSide)};
        const float hingeWeight{SmoothStep(minimumSide, fullSide, kneeHingeSide)};

        // The knee hinge's sign is arbitrary: the left and right rigs may point their local Y in
        // opposite directions. Orient its bend toward the strongest available authored fact.
        Vector3 hingeBend{};
        if (hingeWeight > 0.0F)
        {
            hingeBend = Normalize(Cross(hipToAnkle, kneeHinge));
            const Vector3 reference{hasPole ? poleDir : (hasLock ? lockDir : fallbackDir)};
            if ((hasPole || hasLock || hasFallback) && (Dot(hingeBend, reference) < 0.0F))
            {
                hingeBend = Scale(hingeBend, -1.0F);
            }
        }

        // The hinge is the best-conditioned plane fact; the pole corrects it while the pole is
        // measurably off the leg. Both are authored, so a blend cannot leave the authored pose.
        Vector3 bend{};
        bool haveBend{false};
        if (hingeWeight > 0.0F)
        {
            bend = ((poleWeight > 0.0F) && (Dot(hingeBend, poleDir) > 0.0F))
                       ? SlerpDirection(hingeBend, poleDir, poleWeight)
                       : hingeBend;
            haveBend = true;
        }
        else if (hasPole)
        {
            bend = poleDir;
            haveBend = true;
        }
        else if (hasLock)
        {
            bend = lockDir;
            haveBend = true;
        }
        else if (hasFallback)
        {
            bend = fallbackDir;
            haveBend = true;
        }

        // A knee does not hyperextend: a hint on the far side of the leg from the previous drawn
        // side is a topology change, not a pose update, and is ignored. Within the same
        // hemisphere the plane turns toward the hint at the caller's angular budget. This is the
        // swivel-angle filter; it keeps every input continuous even when the target ankle steps.
        if (hasLock)
        {
            const float cosine{std::clamp(Dot(lockDir, bend), -1.0F, 1.0F)};
            if (cosine < 0.0F)
            {
                bend = lockDir;
            }
            else if (InInput.MaxPlaneStepRadians > 0.0F)
            {
                const float angle{std::acos(cosine)};
                if (angle > InInput.MaxPlaneStepRadians)
                {
                    const Vector3 turn{Cross(hipToAnkle, lockDir)};
                    const float sign{(Dot(turn, bend) >= 0.0F) ? 1.0F : -1.0F};
                    bend = Normalize(Add(Scale(lockDir, std::cos(InInput.MaxPlaneStepRadians)),
                                         Scale(turn, sign * std::sin(InInput.MaxPlaneStepRadians))));
                }
            }
        }

        if (haveBend)
        {
            hinge = Normalize(Cross(bend, hipToAnkle));
        }
        else
        {
            // No hint is usable. Keep the analytic rule: the hinge axis supplies the flexion side,
            // and a clearly bent authored knee on the other side means the pose hyperextends.
            bend = Normalize(Cross(hipToAnkle, hinge));
            const Vector3 authoredKnee{Reject(InInput.AuthoredKnee, hipToAnkle)};
            const float authoredLength{Length(authoredKnee)};
            if (authoredLength > (0.12F * thigh))
            {
                const Vector3 authoredSide{Scale(authoredKnee, 1.0F / authoredLength)};
                if (Dot(authoredSide, bend) < -0.5F)
                {
                    bend = Scale(bend, -1.0F);
                }
            }
        }
        // Analytic circle solution: the knee sits on both bone-length spheres at once.
        const float along{((thigh * thigh) - (shin * shin) + (distance * distance)) / (2.0F * distance)};
        const float height{std::sqrt(std::max(0.0F, (thigh * thigh) - (along * along)))};
        const Vector3 knee{Add(InInput.Hip, Add(Scale(hipToAnkle, along), Scale(bend, height)))};

        // Both bones take the same local basis Y, so their relative rotation is a hinge about it.
        const Vector3 thighAxis{Normalize(Subtract(knee, InInput.Hip))};
        const Vector3 shinAxis{Normalize(Subtract(target, knee))};
        OutResult.Knee = knee;
        OutResult.Ankle = target;
        OutResult.ThighRotation = FromBasis(Normalize(Cross(thighAxis, hinge)), hinge, Scale(thighAxis, -1.0F));
        OutResult.ShinRotation = FromBasis(Normalize(Cross(shinAxis, hinge)), hinge, Scale(shinAxis, -1.0F));
        OutResult.ClampAmount = clampAmount;
        return true;
    }
}  // namespace Cbl::Pcmf
