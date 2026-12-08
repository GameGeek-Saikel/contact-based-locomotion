// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LegIk.h
 * @brief Analytic two-bone leg solve with a hinge-consistent knee.
 *
 * The hip-ankle axis leaves the leg one degree of freedom: the swivel angle of the knee plane
 * about that axis. The authored knee hinge supplies the plane and stays defined at full
 * extension; the authored knee offset corrects it while that offset is measurable; the previous
 * drawn side is the continuity fact. The solve blends these facts and budgets the plane's
 * rotation, so a changing foot target cannot flip the knee across the leg. Both bones share the
 * hinge axis, which makes the knee local rotation a single-axis rotation.
 *
 * The solve is a pure function of its input. It reads no pose history, keeps no state, and
 * allocates nothing.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

namespace Cbl::Pcmf
{
    /** One two-bone leg solve input; positions and axes are world space, metres. */
    struct LegIkInput
    {
        /** Hip joint position. */
        Vector3 Hip{};

        /** Desired ankle position; the solve clamps it to the leg reach. */
        Vector3 AnkleTarget{};

        /** Fallback lateral axis, used only when no knee hinge, pole, or side lock defines the plane. */
        Vector3 HingeAxis{};

        /** Authored knee offset from the hip; its side of the bend axis picks the solve branch. */
        Vector3 AuthoredKnee{};

        /**
         * Authored knee side hint in world space; zero keeps the analytic branch rule.
         *
         * Pass the authored knee's offset perpendicular to the authored hip-ankle line, not the
         * raw hip-to-knee position: the along-axis part of a position rotates the plane as the
         * corrected target moves sideways. The hint is projected off the current hip-ankle line
         * and normalized; a hint shorter than a small fraction of the leg is noise.
         */
        Vector3 Pole{};

        /**
         * Authored knee hinge axis in world space; zero disables it.
         *
         * This is the knee joint's own lateral axis, not the hip's. A joint hinge stays defined
         * when the knee is straight, while a knee offset collapses to zero there and its
         * direction becomes noise. The solve uses it as the plane reference when the pole is
         * weak, so a near-straight leg keeps the authored bend plane instead of inventing one.
         */
        Vector3 KneeHinge{};

        /**
         * Optional previous knee side offset in world space, metres.
         *
         * The caller stores the previous solve's knee minus hip, projected off the previous
         * hip-ankle line. Do not pass the previous knee position: the hip translates between
         * ticks, and that position vector rotates about the leg as it does, which drags the knee
         * around the hip-ankle axis and can flip it backwards over a gait cycle.
         *
         * The offset is a fallback only. The authored pole is the pose fact and is used whenever
         * it is measurably off the hip-ankle line; the side offset keeps the previous side when
         * the pole degenerates near full extension.
         */
        Vector3 SideLock{};

        /**
         * Largest knee-plane rotation this solve may apply, radians; zero disables the limit.
         *
         * The knee plane is the swivel angle about the hip-ankle axis. The caller sets this from
         * the tick duration so the plane cannot jump from one side of the leg to the other in a
         * single frame. It is a continuity budget, not a pose threshold: every positive value
         * still converges to the data.
         */
        float MaxPlaneStepRadians{0.0F};

        /**
         * Optional fallback knee side in world space, any length.
         *
         * Used when both the pole and the side lock are degenerate, and as the forward hemisphere
         * check: a hint that points behind it is near-straight noise and is rejected. A
         * character-forward direction keeps the knee folding forward instead of letting the
         * analytic hinge sign choose a side. Zero keeps the analytic rule.
         */
        Vector3 FallbackSide{};

        /** Thigh length, metres. */
        float ThighLength{0.0F};

        /** Shin length, metres. */
        float ShinLength{0.0F};

        /** Maximum reach as a fraction of the summed bone lengths. */
        float ReachScale{0.985F};

        /** Gap added above the minimum reach, metres. */
        float MinReachGap{1.0e-3F};

        /** Minimum reach as a fraction of the summed bone lengths. */
        float MinReachScale{0.10F};
    };

    /** One two-bone leg solve result; positions are world metres and rotations are world space. */
    struct LegIkResult
    {
        /** Knee joint position. */
        Vector3 Knee{};

        /** Ankle position after the reach clamp. */
        Vector3 Ankle{};

        /** Thigh world rotation: local Y is the hinge axis, local -Z runs hip to knee. */
        Quaternion ThighRotation{};

        /** Shin world rotation: local Y is the same hinge axis, local -Z runs knee to ankle. */
        Quaternion ShinRotation{};

        /** Distance the reach clamp moved the target, metres; zero when it was reachable. */
        float ClampAmount{0.0F};
    };

    /**
     * @brief Solve one two-bone leg in the authored knee plane.
     *
     * The knee is the analytic circle solution of the two bone lengths about the hip-ankle
     * axis. The plane normal is the hinge axis, so the returned rotations differ by a rotation
     * about that axis alone. A usable authored pole picks the side; a degenerate pole falls back to
     * the previous side offset, then to the fallback side, then to the analytic branch rule.
     *
     * @param InInput Hip, target, hinge, authored knee, pole, side lock, fallback side, and bone lengths.
     * @param OutResult Knee, ankle, and both world rotations.
     * @return false when a length, the target, or an axis degenerates.
     */
    [[nodiscard]] bool SolveLegIk(const LegIkInput& InInput, LegIkResult& OutResult) noexcept;
}  // namespace Cbl::Pcmf
