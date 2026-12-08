// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactForce.cpp
 * @brief Phase-3 row projection onto the support plane.
 */

#include <Demo/App/PcmfLab/ContactForce.h>

#include <cmath>

namespace Cbl::Demo::PcmfLab
{
    ContactForceResult ResolveContactForce(const ContactForceInput& InInput) noexcept
    {
        ContactForceResult result{};
        result.Active = 1U;
        Pcmf::Vector3 normal{InInput.Normal};
        const float normalLength{Pcmf::Length(normal)};
        if (!(normalLength > 1.0e-6F))
        {
            normal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
        }
        else
        {
            normal = Pcmf::Scale(normal, 1.0F / normalLength);
        }

        const float impulseX{InInput.DriveX};
        const float impulseY{InInput.DriveY};
        result.InputImpulse = std::sqrt((impulseX * impulseX) + (impulseY * impulseY));

        // Project on both lobes. A leading push and a trailing reverse lobe are the same
        // contact impulse with different signs; removing the normal part from only the
        // forward lobe would ratchet the cycle toward a backward net. The vertical tangent
        // is reported but not applied: phase 2 owns the body height.
        const float normalImpulse{(impulseX * normal.X) + (impulseY * normal.Y)};
        const float tangentX{impulseX - (normalImpulse * normal.X)};
        const float tangentY{impulseY - (normalImpulse * normal.Y)};
        const float tangentZ{-normalImpulse * normal.Z};
        result.AbsorbedImpulse = std::fabs(normalImpulse);
        result.AppliedX = tangentX;
        result.AppliedY = tangentY;
        result.TangentImpulse = std::sqrt((tangentX * tangentX) + (tangentY * tangentY) + (tangentZ * tangentZ));
        result.DeltaX = tangentX - impulseX;
        result.DeltaY = tangentY - impulseY;
        return result;
    }
}  // namespace Cbl::Demo::PcmfLab
