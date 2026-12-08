// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactArbiter.h
 * @brief Separates a geometric foot contact from a planned support contact.
 *
 * A swinging foot can hit a stair riser without being a support foot. A downward
 * foot on a slope can be a real support contact. The arbiter combines the planned
 * foothold with the measured contact and returns one role for grounding and load.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>

#include <algorithm>
#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    enum class FootContactRole : std::uint8_t
    {
        None = 0U,
        /** Geometry hit outside the planned support corridor; never load or anchor. */
        SwingBlocker = 1U,
        /** Inside the corridor before the planned plant; preload only. */
        Preload = 2U,
        /** Inside the corridor inside the support window; load and anchor. */
        Support = 3U,
        /** Contact after lift inside the release lag; decaying load. */
        Release = 4U,
    };

    struct FootContactPlan
    {
        std::uint8_t Valid{0U};
        std::int32_t Tread{0};
        Pcmf::Vector3 Foothold{};
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};
        float PlantPhase{0.0F};
        float LiftPhase{1.0F};
        float PreloadLead{0.20F};
        float ReleaseLag{0.10F};
        float SupportToleranceM{0.080F};

        /** One when the plan requires two contacting probes before support or load. A strong
         *  single toe/ball contact (weight >= 0.5) is accepted at half weight when the plan
         *  allows it, and the boot column is the second evidence when present. */
        std::uint8_t RequireTwoProbes{0U};

        /** One when a strong single toe/ball contact may carry the stance at half weight. */
        std::uint8_t AllowStrongSingle{0U};
    };

    struct FootObservation
    {
        std::uint8_t HasContact{0U};
        Pcmf::Vector3 Point{};
        Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};
        std::int32_t Tread{0};
        float GapM{0.0F};
        float Phase{0.0F};

        /**
         * Measured contact strength in [0, 1].
         *
         * Zero means the observation is inside the proximity band but nothing is actually
         * touching. A support role requires a positive weight, so a foot that is merely near its
         * planned foothold can preload but never anchor or load.
         */
        float ContactWeight{1.0F};

        /** Number of contacts in the observation's primary fitted plane. */
        std::uint8_t SupportProbes{0U};

        /** Total contacting probes on this limb, independent of which plane each hits. */
        std::uint8_t ContactProbes{0U};

        /**
         * One when the boot column under the drawn sole is on a surface inside the contact band.
         *
         * The boot column is an independent measurement of the tread under the boot. On a fast
         * gait a toe or ball contact can be the only probe that reaches the tread; the column is
         * the second evidence that the boot is standing on it, not merely grazing a nosing.
         */
        std::uint8_t BootConfirmed{0U};
    };

    struct FootContactDecision
    {
        FootContactRole Role{FootContactRole::None};
        std::uint8_t CanAnchor{0U};
        std::uint8_t CanLoad{0U};
        float SupportWeight{0.0F};

        /** Diagnostic bits: the checks that rejected the contact, @ref FootContactReject. */
        std::uint16_t RejectMask{0U};
    };

    /** Why the arbiter did not grant support; diagnostic bits in @ref FootContactDecision::RejectMask. */
    enum class FootContactReject : std::uint16_t
    {
        None = 0U,
        PlanInvalid = 1U << 0U,
        NoObservation = 1U << 1U,
        Normal = 1U << 2U,
        Tread = 1U << 3U,
        Corridor = 1U << 4U,
        Early = 1U << 5U,
        Late = 1U << 6U,
        NoContact = 1U << 7U,
        SingleProbe = 1U << 8U,
    };

    /** @return The diagnostic name of one contact role. */
    [[nodiscard]] constexpr const char* FootContactRoleName(FootContactRole InRole) noexcept
    {
        switch (InRole)
        {
            case FootContactRole::None:
                return "none";
            case FootContactRole::SwingBlocker:
                return "swing-blocker";
            case FootContactRole::Preload:
                return "preload";
            case FootContactRole::Support:
                return "support";
            case FootContactRole::Release:
                return "release";
        }
        return "none";
    }

    /**
     * @brief Classify one measured foot contact against its planned support.
     *
     * The tread match is required on stairs. On continuous terrain @c Tread is negative
     * and the corridor distance alone selects the support. A contact with a non-supporting
     * normal or outside the corridor is a swing blocker, never a support contact.
     */
    [[nodiscard]] inline FootContactDecision ArbitrateFootContact(const FootContactPlan& InPlan,
                                                                  const FootObservation& InObservation) noexcept
    {
        FootContactDecision decision{};
        if (InPlan.Valid == 0U)
        {
            decision.RejectMask = static_cast<std::uint16_t>(FootContactReject::PlanInvalid);
            return decision;
        }
        if (InObservation.HasContact == 0U)
        {
            decision.RejectMask = static_cast<std::uint16_t>(FootContactReject::NoObservation);
            return decision;
        }
        const float normalDot{Pcmf::Dot(InPlan.Normal, InObservation.Normal)};
        const float corridor{Pcmf::Length(Pcmf::Subtract(InObservation.Point, InPlan.Foothold))};
        const bool treadMatches{(InPlan.Tread < 0) || (InObservation.Tread == InPlan.Tread)};
        if (normalDot < 0.70F)
        {
            decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::Normal);
        }
        if (!treadMatches)
        {
            decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::Tread);
        }
        if (corridor > InPlan.SupportToleranceM)
        {
            decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::Corridor);
        }
        const bool plannedContact{(normalDot >= 0.70F) && treadMatches && (corridor <= InPlan.SupportToleranceM)};
        if (!plannedContact)
        {
            decision.Role = FootContactRole::SwingBlocker;
            return decision;
        }
        // A toe or ball can reach a stair tread alone. One strong contact is a real support
        // witness when its weight is high; a weak/ghost leaf still waits for the second probe or
        // the boot column. Requiring two probes unconditionally made the trailing boot stand on
        // its toe for a third of the stance while the body waited for the second leaf.
        const bool strongSingle{(InPlan.AllowStrongSingle != 0U) && (InObservation.ContactProbes == 1U) &&
                                (InObservation.ContactWeight >= 0.5F)};
        if ((InPlan.RequireTwoProbes != 0U) && (InObservation.ContactProbes < 2U) &&
            (InObservation.BootConfirmed == 0U) && !strongSingle)
        {
            decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::SingleProbe);
            decision.Role = FootContactRole::SwingBlocker;
            return decision;
        }
        if (InObservation.Phase < (InPlan.PlantPhase - InPlan.PreloadLead))
        {
            decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::Early);
            decision.Role = FootContactRole::SwingBlocker;
            return decision;
        }
        if (InObservation.Phase < InPlan.PlantPhase)
        {
            decision.Role = FootContactRole::Preload;
            decision.CanLoad = 1U;
            decision.SupportWeight = 0.30F;
            return decision;
        }
        if (InObservation.Phase <= (InPlan.LiftPhase + InPlan.ReleaseLag))
        {
            // A support role needs actual contact. The preload band puts the foot near its
            // foothold; that is a request to load, not a support fact. Reporting Support for a
            // hovering foot is exactly the phantom step this split exists to prevent.
            if (!(InObservation.ContactWeight > 0.0F))
            {
                decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::NoContact);
                return decision;
            }
            if (InObservation.Phase <= InPlan.LiftPhase)
            {
                decision.Role = FootContactRole::Support;
                decision.CanAnchor = 1U;
            }
            else
            {
                decision.Role = FootContactRole::Release;
                const float lag{std::max(InPlan.ReleaseLag, 1.0e-4F)};
                decision.SupportWeight =
                    std::clamp(1.0F - (0.8F * ((InObservation.Phase - InPlan.LiftPhase) / lag)), 0.2F, 1.0F);
            }
            decision.CanLoad = 1U;
            if (decision.Role == FootContactRole::Support)
            {
                decision.SupportWeight =
                    ((InObservation.ContactProbes >= 2U) || (InObservation.BootConfirmed != 0U)) ? 1.0F : 0.5F;
            }
            return decision;
        }
        decision.RejectMask |= static_cast<std::uint16_t>(FootContactReject::Late);
        decision.Role = FootContactRole::SwingBlocker;
        return decision;
    }
}  // namespace Cbl::Demo::PcmfLab
