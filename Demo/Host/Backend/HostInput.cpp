// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostInput.cpp
 * @brief 输入到意图 / 权威的实现。
 */

#include <Host/Backend/HostInput.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Host::Backend
{
    Locomotion::MotionIntent ResolveIntentFromAxes(const HostMoveInput& InInput) noexcept
    {
        Locomotion::MotionIntent intent{};

        double directionX{(InInput.ForwardX * InInput.ForwardAxis) + (InInput.RightX * InInput.RightAxis)};
        double directionY{(InInput.ForwardY * InInput.ForwardAxis) + (InInput.RightY * InInput.RightAxis)};

        const double length{std::sqrt((directionX * directionX) + (directionY * directionY))};
        if (length > 1.0)
        {
            directionX /= length;
            directionY /= length;
        }

        intent.DesiredDirX = directionX;
        intent.DesiredDirY = directionY;
        intent.DesiredDirZ = 0.0;
        intent.DesiredSpeedMps = InInput.Sprint ? 6.0 : 3.2;
        intent.Buttons = InInput.Sprint ? Locomotion::WithIntentButton(0U, Locomotion::IntentButton::Sprint) : 0U;
        intent.TimestampTicks = InInput.Tick;
        intent.Source = static_cast<std::uint8_t>(Locomotion::IntentSource::Player);
        intent.Priority = Locomotion::IntentPriorityNormal;
        return intent;
    }

    Locomotion::AuthorityGrant MakeThrustGrant(double InPowerBudgetWatts,
                                               double InSpeedLimitMps,
                                               std::uint32_t InActId) noexcept
    {
        Locomotion::AuthorityGrant grant{};
        grant.ActId = (InActId == 0U) ? 1U : InActId;
        grant.Priority = Locomotion::PriorityNormal;
        grant.Gate = Locomotion::GateKind::Always;
        grant.Accumulate = Locomotion::AccumulateMode::Override;
        grant.BudgetScope = Locomotion::OwnerBudget::Own;
        grant.BudgetPRaw = Locomotion::QuantizePowerRaw(InPowerBudgetWatts > 0.0 ? InPowerBudgetWatts : 0.0);
        grant.VMaxRaw = Locomotion::QuantizeVMaxRaw(InSpeedLimitMps > 0.0 ? InSpeedLimitMps : 0.0);
        return grant;
    }
}  // namespace Cbl::Host::Backend
