// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactBudget.cpp
 * @brief 接触预算的实现：两帧迟滞的参与集、按模型的 @c N_k 分配与牵引记账（规范 §9.4）。
 */

#include <cbl/contact/ContactBudget.h>

#include <cbl/fixed/FixedMath.h>

#include <cstdint>

namespace
{
    using Cbl::Kernel::Contact::BudgetPoint;
    using Cbl::Kernel::Contact::ContactBudget;
    using Cbl::Kernel::Contact::ContactCold;
    using Cbl::Kernel::Contact::ContactHot;
    using Cbl::Kernel::Contact::ContactKey;
    using Cbl::Kernel::Contact::EBudgetFlag;
    using Cbl::Kernel::Contact::EBudgetModel;
    using Cbl::Kernel::Contact::ESurfaceFlag;
    using Cbl::Kernel::Contact::MaxBudgetPoints;
    using Cbl::Kernel::Contact::MaxSupportedHysteresisSteps;
    using Cbl::Kernel::Contact::SupportContext;

    /** Q0.15 的单位长度原始值（与内核方向刻度一致）。 */
    constexpr std::int64_t DirectionUnitRaw{32768};

    /** @return 键是否严格排在前面（ProbeIndex 优先，其次 PrimitiveId）。 */
    [[nodiscard]] bool KeyBefore(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        if (InLeft.ProbeIndex != InRight.ProbeIndex)
        {
            return InLeft.ProbeIndex < InRight.ProbeIndex;
        }
        return InLeft.PrimitiveId < InRight.PrimitiveId;
    }

    /** @return 两个键是否相等。 */
    [[nodiscard]] bool KeyEqual(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        return (InLeft.ProbeIndex == InRight.ProbeIndex) && (InLeft.PrimitiveId == InRight.PrimitiveId);
    }

    /** @return 接触是否带标志位。 */
    [[nodiscard]] bool HasSurfaceFlag(const ContactCold& InCold, ESurfaceFlag InFlag) noexcept
    {
        return (InCold.Flags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /** @return 夹到 int32 区间。 */
    [[nodiscard]] std::int32_t ClampToInt32(std::int64_t InValue) noexcept
    {
        constexpr std::int64_t lowest{-2147483647LL - 1LL};
        constexpr std::int64_t highest{2147483647LL};
        if (InValue < lowest)
        {
            return static_cast<std::int32_t>(lowest);
        }
        if (InValue > highest)
        {
            return static_cast<std::int32_t>(highest);
        }
        return static_cast<std::int32_t>(InValue);
    }

    /** 解析一条接触的 Q0.15 摩擦系数；表缺失或索引越界时取中性占位并置诊断位。 */
    [[nodiscard]] std::uint16_t ResolveFriction(const SupportContext& InContext,
                                                const ContactCold& InCold,
                                                std::uint32_t& InOutFlags) noexcept
    {
        constexpr std::uint16_t identity{32767U};
        if ((InContext.MaterialFrictionRaw == nullptr) || (InContext.MaterialFrictionCount == 0U) ||
            (static_cast<std::uint32_t>(InCold.Material) >= InContext.MaterialFrictionCount))
        {
            InOutFlags |= static_cast<std::uint32_t>(EBudgetFlag::IdentityFriction);
            return identity;
        }
        const std::uint16_t raw{InContext.MaterialFrictionRaw[InCold.Material]};
        return raw > identity ? identity : raw;
    }

    /** @return 键是否出现在上一帧。 */
    [[nodiscard]] bool MatchesPrevious(const Cbl::Kernel::Contact::ActorContacts& InPrevious,
                                       std::uint32_t InCount,
                                       const ContactKey& InKey) noexcept
    {
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            if (KeyEqual(InPrevious.Hot[index].Key, InKey))
            {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief 判定一条接触是否通过 @c OneWay 相对速度门控。
     *
     * 与 @ref Cbl::Kernel::Contact::AggregateSupport 同口径：未提供角色速度时保守剔除，
     * 相对速度沿法线的分量不小于 0（远离 / 平行）时放行。
     *
     * @return 通过门控返回 true。
     */
    [[nodiscard]] bool PassesOneWayGate(const SupportContext& InContext,
                                        const ContactHot& InHot,
                                        const ContactCold& InCold,
                                        std::uint32_t& InOutFlags) noexcept
    {
        if (!HasSurfaceFlag(InCold, ESurfaceFlag::OneWay))
        {
            return true;
        }
        if (InContext.HasActorVelocity == 0U)
        {
            InOutFlags |= static_cast<std::uint32_t>(EBudgetFlag::MissingActorVelocity);
            return false;
        }
        const std::int64_t relativeX{static_cast<std::int64_t>(InContext.ActorVelocityX) - InCold.SurfaceVelocityX};
        const std::int64_t relativeY{static_cast<std::int64_t>(InContext.ActorVelocityY) - InCold.SurfaceVelocityY};
        const std::int64_t relativeZ{static_cast<std::int64_t>(InContext.ActorVelocityZ) - InCold.SurfaceVelocityZ};
        const std::int64_t approach{(relativeX * InHot.NormalX) + (relativeY * InHot.NormalY) +
                                    (relativeZ * InHot.NormalZ)};
        if (approach >= 0)
        {
            InOutFlags |= static_cast<std::uint32_t>(EBudgetFlag::OneWayGated);
            return false;
        }
        return true;
    }

    /** 按 @ref ContactKey 升序对预算条目做稳定插入排序；n ≤ 32，无分配、无递归。 */
    void SortPointsByKey(BudgetPoint* InOutPoints, std::uint32_t InCount) noexcept
    {
        for (std::uint32_t index = 1U; index < InCount; ++index)
        {
            const BudgetPoint value{InOutPoints[index]};
            std::uint32_t slot{index};
            while ((slot > 0U) && KeyBefore(value.Key, InOutPoints[slot - 1U].Key))
            {
                InOutPoints[slot] = InOutPoints[slot - 1U];
                --slot;
            }
            InOutPoints[slot] = value;
        }
    }

    /** @return 1/2^10 N 刻度下的 μ·N；μ 是 Q0.15。 */
    [[nodiscard]] std::int64_t FrictionForceOf(std::int32_t InNormalForceRaw, std::uint16_t InFrictionRaw) noexcept
    {
        return Cbl::Kernel::Fixed::MulShiftRound(InNormalForceRaw, InFrictionRaw, 15U);
    }
}  // namespace

namespace Cbl::Kernel::Contact
{
    void ResetContactBudget(ContactBudget& OutBudget) noexcept
    {
        OutBudget = ContactBudget{};
    }

    bool BuildContactBudget(const ContactBudgetInput& InInput, ContactBudget& OutBudget) noexcept
    {
        ResetContactBudget(OutBudget);
        OutBudget.Model = InInput.Config.Model;

        const std::uint32_t hysteresisSteps{InInput.Policy.HysteresisSteps < MaxSupportedHysteresisSteps
                                                ? InInput.Policy.HysteresisSteps
                                                : MaxSupportedHysteresisSteps};

        std::uint32_t currentCount{0U};
        std::uint32_t previousCount{0U};
        if ((InInput.Current.Hot != nullptr) && (InInput.Current.Cold != nullptr))
        {
            currentCount = InInput.Current.Count < MaxBudgetPoints ? InInput.Current.Count : MaxBudgetPoints;
        }
        if ((InInput.Previous.Hot != nullptr) && (InInput.Previous.Cold != nullptr))
        {
            previousCount = InInput.Previous.Count < MaxBudgetPoints ? InInput.Previous.Count : MaxBudgetPoints;
        }
        OutBudget.HasPrevious = previousCount > 0U ? 1U : 0U;

        // 方向感知门控（F4 / 规范 §9.4）：N_k 是「每点承担体重」的静态配重，只有朝向参考 up 的
        // 法线才可能承担体重。up 全零回退到内核约定的 +Z（与 AggregateSupport 同口径）。门控只看
        // 方向符号（dot(n, up) > 0），因此对任何正向场景（平地 / 斜坡 / 台阶 / 移动平台，其法线都
        // 有正的 up 分量）逐位无影响；只有朝下（天花板 / 缝隙）的法线被剔除。
        std::int64_t upX{InInput.Context.UpX};
        std::int64_t upY{InInput.Context.UpY};
        std::int64_t upZ{InInput.Context.UpZ};
        if ((upX == 0) && (upY == 0) && (upZ == 0))
        {
            upZ = DirectionUnitRaw;
        }

        std::uint32_t flags{0U};
        for (std::uint32_t index = 0U; index < currentCount; ++index)
        {
            const ContactHot& hot{InInput.Current.Hot[index]};
            const ContactCold& cold{InInput.Current.Cold[index]};
            BudgetPoint& point{OutBudget.Points[index]};
            point.Key = hot.Key;
            point.PointX = cold.PointX;
            point.PointY = cold.PointY;
            point.PointZ = cold.PointZ;
            point.NormalX = hot.NormalX;
            point.NormalY = hot.NormalY;
            point.NormalZ = hot.NormalZ;
            point.FrictionRaw = ResolveFriction(InInput.Context, cold, flags);

            const bool supportCapable{HasSurfaceFlag(cold, ESurfaceFlag::SupportCapable)};
            if (!supportCapable)
            {
                flags |= static_cast<std::uint32_t>(EBudgetFlag::NotSupportCapable);
            }
            const std::int64_t facing{(static_cast<std::int64_t>(hot.NormalX) * upX) +
                                      (static_cast<std::int64_t>(hot.NormalY) * upY) +
                                      (static_cast<std::int64_t>(hot.NormalZ) * upZ)};
            const bool facesUp{facing > 0};
            if (!facesUp)
            {
                flags |= static_cast<std::uint32_t>(EBudgetFlag::NormalRejected);
            }
            const bool oneWayOk{PassesOneWayGate(InInput.Context, hot, cold, flags)};
            const bool confirmed{MatchesPrevious(InInput.Previous, previousCount, hot.Key)};
            if (!confirmed && (hysteresisSteps > 1U))
            {
                flags |= static_cast<std::uint32_t>(EBudgetFlag::HysteresisDeferred);
            }
            point.GateOpen =
                (supportCapable && oneWayOk && facesUp && (confirmed || (hysteresisSteps <= 1U))) ? 1U : 0U;
        }
        OutBudget.PointCount = currentCount;
        SortPointsByKey(OutBudget.Points, currentCount);

        std::uint32_t participantCount{0U};
        for (std::uint32_t index = 0U; index < currentCount; ++index)
        {
            if (OutBudget.Points[index].GateOpen != 0U)
            {
                ++participantCount;
            }
        }
        OutBudget.ParticipantCount = participantCount;

        std::int64_t totalForce{0};
        const double mass{InInput.Config.MassKilograms};
        if ((mass > 0.0) && (participantCount > 0U) && (InInput.Config.Model < EBudgetModel::Count))
        {
            totalForce = QuantizeForceRaw(mass * InInput.Config.Gravity);
            if (totalForce < 0)
            {
                totalForce = 0;
            }
        }
        if (InInput.Config.Model >= EBudgetModel::Count)
        {
            flags |= static_cast<std::uint32_t>(EBudgetFlag::InvalidModel);
        }

        // 分配：StaticallyDeterminate 每点全重；LoadShare 平摊，余数按 key 升序补给前 r 个点。
        if (participantCount > 0U)
        {
            const std::int64_t force{totalForce};
            if (InInput.Config.Model == EBudgetModel::StaticallyDeterminate)
            {
                for (std::uint32_t index = 0U; index < currentCount; ++index)
                {
                    if (OutBudget.Points[index].GateOpen != 0U)
                    {
                        OutBudget.Points[index].NormalForceRaw = ClampToInt32(force);
                    }
                }
            }
            else if (InInput.Config.Model == EBudgetModel::LoadShare)
            {
                const std::int64_t quotient{force / static_cast<std::int64_t>(participantCount)};
                const std::int64_t remainder{force % static_cast<std::int64_t>(participantCount)};
                std::uint32_t rank{0U};
                for (std::uint32_t index = 0U; index < currentCount; ++index)
                {
                    if (OutBudget.Points[index].GateOpen == 0U)
                    {
                        continue;
                    }
                    const std::int64_t share{quotient + (static_cast<std::int64_t>(rank) < remainder ? 1 : 0)};
                    OutBudget.Points[index].NormalForceRaw = ClampToInt32(share);
                    ++rank;
                }
            }
        }

        std::int64_t total{0};
        std::int64_t traction{0};
        for (std::uint32_t index = 0U; index < currentCount; ++index)
        {
            BudgetPoint& point{OutBudget.Points[index]};
            if (point.GateOpen == 0U)
            {
                point.NormalForceRaw = 0;
                point.FrictionForceRaw = 0;
                continue;
            }
            point.FrictionForceRaw = ClampToInt32(FrictionForceOf(point.NormalForceRaw, point.FrictionRaw));
            total += point.NormalForceRaw;
            traction += point.FrictionForceRaw;
        }
        OutBudget.TotalForceRaw = ClampToInt32(total);
        OutBudget.TractionForceRaw = ClampToInt32(traction);

        if (participantCount == 0U)
        {
            flags |= static_cast<std::uint32_t>(EBudgetFlag::NoParticipants);
        }

        // 牵引消耗记账（规范 §9.4 表）。
        const double gravity{InInput.Config.Gravity};
        const std::int64_t accelerationRaw{
            QuantizeForceRaw(mass > 0.0 ? mass * InInput.Config.RequestedAcceleration : 0.0)};
        const std::int64_t slopeRaw{QuantizeForceRaw(mass > 0.0 ? mass * gravity * InInput.Config.SlopeSinTheta : 0.0)};
        const std::int64_t lateralRaw{QuantizeForceRaw(mass > 0.0 ? mass * InInput.Config.LateralAcceleration : 0.0)};
        const std::int64_t mediumRaw{QuantizeForceRaw(InInput.Config.MediumDragNewtons)};

        OutBudget.Traction.AvailableRaw = OutBudget.TractionForceRaw;
        OutBudget.Traction.ConsumedAccelerationRaw = ClampToInt32(accelerationRaw);
        OutBudget.Traction.ConsumedSlopeRaw = ClampToInt32(slopeRaw);
        OutBudget.Traction.ConsumedLateralRaw = ClampToInt32(lateralRaw);
        OutBudget.Traction.ConsumedMediumRaw = ClampToInt32(mediumRaw);
        const std::int64_t consumed{accelerationRaw + slopeRaw + lateralRaw + mediumRaw};
        OutBudget.Traction.ConsumedTotalRaw = ClampToInt32(consumed);
        const std::int64_t remaining{static_cast<std::int64_t>(OutBudget.Traction.AvailableRaw) - consumed};
        OutBudget.Traction.RemainingRaw = ClampToInt32(remaining);
        if (consumed > static_cast<std::int64_t>(OutBudget.Traction.AvailableRaw))
        {
            flags |= static_cast<std::uint32_t>(EBudgetFlag::TractionOverBudget);
        }
        OutBudget.Traction.Flags = flags;
        OutBudget.Flags = flags;
        return participantCount > 0U;
    }
}  // namespace Cbl::Kernel::Contact
