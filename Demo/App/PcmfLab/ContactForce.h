// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactForce.h
 * @brief Phase 3: project the cone-resolved drive row onto the support plane.
 *
 * The kernel drive owns the climb. Its slope gravity and strength-limited support are the
 * single authority that writes the body's horizontal velocity for a grade; phase 3 never
 * receives or splits the support force. Phase 3 consumes only the authored row that the
 * kernel cone already resolved and projects it onto the support plane. The projection is
 * sign-symmetric, so a reverse lobe is not exempt and the cycle keeps its authored net
 * direction. The normal part is removed and the tangent's horizontal part is applied; the
 * vertical tangent belongs to the phase-2 body constraint.
 *
 * The kernel cone is the single friction authority and the drive delivers the row once, so
 * phase 3 does not re-clip friction and does not extend the contact.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    /** Phase-3 input: the post-cone authored row and the support plane. */
    struct ContactForceInput
    {
        /** Post-cone authored row impulse, support force excluded, world frame, kg m/s. */
        float DriveX{0.0F};
        float DriveY{0.0F};

        /** Support-plane normal, unit. */
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};
    };

    /** Phase-3 result: the applied horizontal row and its decomposition. */
    struct ContactForceResult
    {
        /** One when a support plane was used. */
        std::uint8_t Active{0U};

        /** Applied horizontal impulse after the plane projection, kg m/s. */
        float AppliedX{0.0F};
        float AppliedY{0.0F};

        /** Applied minus input horizontal impulse, kg m/s. */
        float DeltaX{0.0F};
        float DeltaY{0.0F};

        /** Magnitude of the normal part the projection removed, kg m/s. */
        float AbsorbedImpulse{0.0F};

        /** Recombined tangent magnitude, kg m/s; phase 2 carries its vertical part. */
        float TangentImpulse{0.0F};

        /** Row magnitude before the projection, kg m/s. */
        float InputImpulse{0.0F};
    };

    /**
     * @brief Project one tick of the cone-resolved drive row onto the support plane.
     *
     * The row is always projected, on both lobes: @c J_t = J - (J . n) n. The returned
     * horizontal delta is applied to the canonical body velocity. The vertical tangent is
     * not applied here because phase 2 owns the body height. The kernel cone already clipped
     * the row, so this function has no second friction clip and no extension.
     *
     * @param InInput Post-cone row and the support-plane normal.
     * @return Applied horizontal impulse and its decomposition.
     */
    [[nodiscard]] ContactForceResult ResolveContactForce(const ContactForceInput& InInput) noexcept;
}  // namespace Cbl::Demo::PcmfLab
