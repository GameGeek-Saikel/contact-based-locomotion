// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ForcedMomentum.cpp
 * @brief 强制位移通道的实现：一次性取用、线性衰减与独立账本。
 */

#include <Cbl/Core/Locomotion/ForcedMomentum.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Locomotion
{
    namespace
    {
        /** @return 有限性判定。 */
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        /** @return 有限向量判定。 */
        [[nodiscard]] bool IsFiniteVector(const Physics::ImpulseVector& InVector) noexcept
        {
            return IsFinite(InVector.X) && IsFinite(InVector.Y) && IsFinite(InVector.Z);
        }

        /** @return 向量的模长。 */
        [[nodiscard]] double LengthOf(const Physics::ImpulseVector& InVector) noexcept
        {
            return std::sqrt((InVector.X * InVector.X) + (InVector.Y * InVector.Y) + (InVector.Z * InVector.Z));
        }
    }  // namespace

    ForcedLedger ApplyForcedMomentum(ForcedMomentum& InOutPending,
                                     const Physics::CanonicalState& InState,
                                     double InMassKilograms,
                                     double InDeltaSeconds) noexcept
    {
        ForcedLedger ledger{};

        // 非有限与**负**衰减率都拒绝：负衰减意味着待作用量随时间增长，是配置笔误而不是
        // 物理量（ForcedMomentum.h 的 1–3 条与 ForcedMomentum.NegativeDecayIsRejected 同口径）。
        // 恰好为 0 不拒绝：那是「只作用一步」的一次冲量。
        const bool decayValid{IsFinite(InOutPending.DecayPerSecond) && (InOutPending.DecayPerSecond >= 0.0)};

        // 非有限输入整条拒绝：残留的待作用量一并清空，避免下一 tick 静默复活一个坏值。
        if (!IsFiniteVector(InOutPending.Impulse) || !IsFinite(InMassKilograms) || !IsFinite(InDeltaSeconds) ||
            !decayValid)
        {
            InOutPending = ForcedMomentum{};
            ledger.Flags = static_cast<std::uint32_t>(ForcedFlag::NonFiniteRejected);
            return ledger;
        }

        const double pendingLength{LengthOf(InOutPending.Impulse)};
        if (!std::isfinite(pendingLength) || (pendingLength <= 0.0) || !(InMassKilograms > 0.0) ||
            !(InDeltaSeconds > 0.0))
        {
            ledger.Flags = static_cast<std::uint32_t>(ForcedFlag::Empty);
            return ledger;
        }

        const Physics::ImpulseVector applied{InOutPending.Impulse};
        const Physics::VelocityVector velocity{Physics::GetVelocity(InState)};

        ledger.AppliedImpulse = applied;
        ledger.ExternalWorkJoules = (applied.X * velocity.X) + (applied.Y * velocity.Y) + (applied.Z * velocity.Z);
        ledger.EventCount = 1U;

        // 线性衰减：factor = max(0, 1 − decay·dt)。内核禁用超越函数，且线性衰减同样确定性、可测试。
        double factor{0.0};
        if (IsFinite(InOutPending.DecayPerSecond) && (InOutPending.DecayPerSecond > 0.0))
        {
            const double retained{1.0 - (InOutPending.DecayPerSecond * InDeltaSeconds)};
            factor = (retained > 0.0) ? ((retained < 1.0) ? retained : 1.0) : 0.0;
        }

        InOutPending.Impulse = Physics::ImpulseVector{applied.X * factor, applied.Y * factor, applied.Z * factor};

        if (LengthOf(InOutPending.Impulse) > 0.0)
        {
            ledger.PendingImpulse = InOutPending.Impulse;
            ledger.Flags = static_cast<std::uint32_t>(ForcedFlag::Decaying);
        }
        else
        {
            InOutPending.Impulse = Physics::ImpulseVector{};
            ledger.Flags = static_cast<std::uint32_t>(ForcedFlag::None);
        }

        return ledger;
    }

    ExternalImpulseResult ApplyExternalImpulse(const Physics::ImpulseVector& InWorldImpulse,
                                               const Physics::ImpulseVector& InCharacterOffset,
                                               const Physics::VelocityVector& InForwardDirection,
                                               double InYawCap) noexcept
    {
        ExternalImpulseResult result{};
        if (!IsFiniteVector(InWorldImpulse) || !IsFiniteVector(InCharacterOffset) || !IsFinite(InForwardDirection.X) ||
            !IsFinite(InForwardDirection.Y) || !IsFinite(InYawCap))
        {
            result.Flags = static_cast<std::uint32_t>(ExternalImpulseFlag::NonFiniteRejected);
            return result;
        }

        double forwardX = InForwardDirection.X;
        double forwardY = InForwardDirection.Y;
        const double forwardLength = std::sqrt((forwardX * forwardX) + (forwardY * forwardY));
        if (forwardLength > 1.0e-9)
        {
            forwardX /= forwardLength;
            forwardY /= forwardLength;
        }
        else
        {
            forwardX = 1.0;
            forwardY = 0.0;
        }
        const double rightX = -forwardY;
        const double rightY = forwardX;
        const double offsetX = (forwardX * InCharacterOffset.X) + (rightX * InCharacterOffset.Y);
        const double offsetY = (forwardY * InCharacterOffset.X) + (rightY * InCharacterOffset.Y);
        if (std::fabs(InCharacterOffset.Z) > 1.0e-9)
        {
            result.Flags |= static_cast<std::uint32_t>(ExternalImpulseFlag::OffsetIgnored);
        }

        const double yawImpulse = (offsetX * InWorldImpulse.Y) - (offsetY * InWorldImpulse.X);
        const double cap = std::fabs(InYawCap);
        if (cap > 0.0 && std::fabs(yawImpulse) > cap)
        {
            result.YawImpulse = yawImpulse > 0.0 ? cap : -cap;
            result.Flags |= static_cast<std::uint32_t>(ExternalImpulseFlag::YawCapClipped);
        }
        else
        {
            result.YawImpulse = yawImpulse;
        }
        result.Linear = InWorldImpulse;
        return result;
    }
}  // namespace Cbl::Kernel::Locomotion
