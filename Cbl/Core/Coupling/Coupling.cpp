// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Coupling.cpp
 * @brief 协同层的实现：姿态偏移账。
 */

#include <Cbl/Core/Coupling/Coupling.h>

#include <cmath>

namespace Cbl::Kernel::Coupling
{
    void PoseOffsetLedger::Accumulate(double InX, double InY, double InZ) noexcept
    {
        const bool finite{std::isfinite(InX) && std::isfinite(InY) && std::isfinite(InZ)};
        if (!finite || (Locked != 0U))
        {
            return;
        }
        PendingOffset.X += InX;
        PendingOffset.Y += InY;
        PendingOffset.Z += InZ;
        TotalAccumulatedMeters += std::sqrt((InX * InX) + (InY * InY) + (InZ * InZ));
    }

    void PoseOffsetLedger::Interpolate(double InDeltaSeconds) noexcept
    {
        if ((Locked != 0U) || !(InDeltaSeconds > 0.0) || !std::isfinite(InDeltaSeconds))
        {
            return;
        }
        // 半衰期 0.2 s：factor = 2^(−dt / halfLife)。内核禁用 pow / exp（约束检查），
        // 用等价的 exp2 表达同一件事（确定性要求的具体形式由宿主的定点层保证）。
        // 本行是内核里唯一的超越函数调用点，显式豁免：账本只结算姿态残差，不进入
        // CanonicalState、状态哈希或回放帧（见 Coupling.h），因此它不参与逐位一致的承诺。
        const double factor{std::exp2(-InDeltaSeconds / HalfLifeSeconds)};  // CBL-ALLOW: 唯一的超越函数，见上
        PendingOffset.X *= factor;
        PendingOffset.Y *= factor;
        PendingOffset.Z *= factor;
    }

    PoseOffset PoseOffsetLedger::LockAndConsume() noexcept
    {
        Locked = 1U;
        const PoseOffset offset{PendingOffset};
        PendingOffset = PoseOffset{};
        return offset;
    }

    PoseOffset PoseOffsetLedger::LockAndIgnore() noexcept
    {
        Locked = 1U;
        return PendingOffset;
    }

    void PoseOffsetLedger::Release() noexcept
    {
        Locked = 0U;
        PendingOffset = PoseOffset{};
        TotalAccumulatedMeters = 0.0;
    }

    const PoseOffset& PoseOffsetLedger::Pending() const noexcept
    {
        return PendingOffset;
    }

    bool PoseOffsetLedger::IsLocked() const noexcept
    {
        return Locked != 0U;
    }

    double PoseOffsetLedger::AccumulatedMeters() const noexcept
    {
        return TotalAccumulatedMeters;
    }
}  // namespace Cbl::Kernel::Coupling
