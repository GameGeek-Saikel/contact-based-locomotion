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
        // both bones rotate about. The authored pole supplies the plane; the previous side is the
        // continuity fallback when that pole lies on the hip-ankle line.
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

        // The knee is a full circle height off the hip-ankle line, so a hint only has to be a
        // couple of centimetres off that line to choose the side reliably. A smaller hint is
        // floating-point noise: using it threw the knee a quarter of a metre backwards on a
        // staircase. Scale the floor with the leg length so the rule holds for other rigs.
        const float minimumSide{std::max(0.010F, 0.02F * (thigh + shin))};
        const Vector3 pole{Reject(InInput.Pole, hipToAnkle)};
        const Vector3 sideLock{Reject(InInput.SideLock, hipToAnkle)};
        const Vector3 fallback{Reject(InInput.FallbackSide, hipToAnkle)};
        const float poleSide{Length(pole)};
        const float lockSide{Length(sideLock)};
        const float fallbackSide{Length(fallback)};
        const bool hasFallback{fallbackSide > 0.10F};
        const Vector3 fallbackDir{hasFallback ? Scale(fallback, 1.0F / fallbackSide) : Vector3{}};

        // Priority: the authored pole is the pose fact; the previous side covers a degenerate
        // pole and a pole that has crossed the line. The old order put the previous side first,
        // so the authored knee plane was never read after the first tick and the side slowly
        // walked backwards as the hip passed over a planted foot. The opposite-side check is the
        // other extreme: without it, a pole that becomes valid on the far side after a straight
        // leg snaps the knee across the leg in one tick.
        //
        // The fallback side is the character's forward direction, so it is also a sanity check:
        // near full extension the projected authored pole is a few millimetres long and can point
        // backwards although the authored knee is forward. A knee does not hyperextend, so a hint
        // in the back hemisphere is noise, not a pose.
        const auto usable = [&fallbackDir, hasFallback, minimumSide](float InLength, const Vector3& InSide) noexcept
        {
            if (InLength < minimumSide)
            {
                return false;
            }
            return !hasFallback || (Dot(Scale(InSide, 1.0F / InLength), fallbackDir) > -0.10F);
        };
        Vector3 bend{};
        const bool poleUsable{usable(poleSide, pole)};
        const bool lockUsable{usable(lockSide, sideLock)};
        if (poleUsable && (!lockUsable || (Dot(pole, sideLock) >= 0.0F)))
        {
            bend = Scale(pole, 1.0F / poleSide);
            hinge = Normalize(Cross(bend, hipToAnkle));
        }
        else if (lockUsable)
        {
            bend = Scale(sideLock, 1.0F / lockSide);
            hinge = Normalize(Cross(bend, hipToAnkle));
        }
        else if (hasFallback)
        {
            bend = fallbackDir;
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
