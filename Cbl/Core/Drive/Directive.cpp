// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Directive.cpp
 * @brief Directive validation.
 */

#include <Cbl/Core/Drive/Directive.h>

#include <algorithm>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        constexpr std::uint16_t KnownFlags{static_cast<std::uint16_t>(DirectiveFlag::Valid) |
                                          static_cast<std::uint16_t>(DirectiveFlag::Bootstrap) |
                                          static_cast<std::uint16_t>(DirectiveFlag::Lease) |
                                          static_cast<std::uint16_t>(DirectiveFlag::Refresh) |
                                          static_cast<std::uint16_t>(DirectiveFlag::Rejected)};

        constexpr std::uint32_t MaxPlanHorizon{64U};
    }  // namespace

    DirectiveError ValidateDirective(const Directive& InDirective) noexcept
    {
        if ((InDirective.ActiveCount > MaxActiveAnims) || (InDirective.LimbCount > MaxLimbs))
        {
            return DirectiveError::Counts;
        }
        if ((InDirective.Flags & static_cast<std::uint16_t>(~KnownFlags)) != 0U)
        {
            return DirectiveError::Flags;
        }
        if ((InDirective.ContactValidMask & 0xFFU) != InDirective.ContactValidMask)
        {
            return DirectiveError::ContactIndex;
        }
        if ((InDirective.ReleaseValidMask & 0xFFU) != InDirective.ReleaseValidMask)
        {
            return DirectiveError::ReleaseTick;
        }

        std::uint32_t weightSum{0U};
        for (std::uint32_t index{0U}; index < InDirective.ActiveCount; ++index)
        {
            const std::uint32_t anim{InDirective.ActiveAnimId[index]};
            if (anim == 0U)
            {
                return DirectiveError::AnimationId;
            }
            for (std::uint32_t other{0U}; other < index; ++other)
            {
                if (InDirective.ActiveAnimId[other] == anim)
                {
                    return DirectiveError::AnimationId;
                }
            }
            weightSum += InDirective.ActiveWeightQ16[index];
        }
        if (weightSum > 65536U)
        {
            return DirectiveError::Weight;
        }

        for (std::uint32_t limb{0U}; limb < InDirective.LimbCount; ++limb)
        {
            const std::uint32_t bit{1U << limb};
            if (((InDirective.ContactValidMask & bit) != 0U) &&
                (InDirective.ContactIndex[limb] >= MaxContactIndices))
            {
                return DirectiveError::ContactIndex;
            }
            if (((InDirective.ReleaseValidMask & bit) != 0U) &&
                (InDirective.ReleaseTick[limb] <= InDirective.Tick))
            {
                return DirectiveError::ReleaseTick;
            }
        }

        if ((InDirective.PlanValidTo < InDirective.PlanValidFrom) ||
            ((InDirective.PlanValidTo - InDirective.PlanValidFrom) > MaxPlanHorizon))
        {
            return DirectiveError::PlanWindow;
        }
        if (HasDirectiveFlag(InDirective.Flags, DirectiveFlag::Valid) &&
            !HasDirectiveFlag(InDirective.Flags, DirectiveFlag::Bootstrap) && (InDirective.PlanId == 0U))
        {
            return DirectiveError::PlanWindow;
        }
        return DirectiveError::None;
    }

    bool IsDirectiveExecutable(const Directive& InDirective, std::uint32_t InTick) noexcept
    {
        if (ValidateDirective(InDirective) != DirectiveError::None)
        {
            return false;
        }
        if (!HasDirectiveFlag(InDirective.Flags, DirectiveFlag::Valid) ||
            HasDirectiveFlag(InDirective.Flags, DirectiveFlag::Rejected))
        {
            return false;
        }
        return (InDirective.PlanValidFrom <= InTick) && (InTick < InDirective.PlanValidTo);
    }
}  // namespace Cbl::Kernel::Drive
