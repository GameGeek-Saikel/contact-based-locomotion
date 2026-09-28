// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Budget.cpp
 * @brief 接触预算的实现：两帧迟滞的参与集、按模型的 @c N_k 分配与牵引记账（规范 §9.4）。
 */

#include <Cbl/Core/Contacts/Budget.h>

#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>

namespace
{
    using Cbl::Kernel::Contacts::BudgetPoint;
    using Cbl::Kernel::Contacts::ContactBudget;
    using Cbl::Kernel::Contacts::ContactCold;
    using Cbl::Kernel::Contacts::ContactHot;
    using Cbl::Kernel::Contacts::ContactKey;
    using Cbl::Kernel::Contacts::EBudgetFlag;
    using Cbl::Kernel::Contacts::EBudgetModel;
    using Cbl::Kernel::Contacts::ESurfaceFlag;
    using Cbl::Kernel::Contacts::MaxBudgetPoints;
    using Cbl::Kernel::Contacts::MaxSupportedHysteresisSteps;
    using Cbl::Kernel::Contacts::SupportContext;
    using Cbl::Kernel::Contacts::Detail::ClampToInt32;
    using Cbl::Kernel::Contacts::Detail::ContactKeyBefore;
    using Cbl::Kernel::Contacts::Detail::EOneWayGate;
    using Cbl::Kernel::Contacts::Detail::EvaluateOneWayGate;
    using Cbl::Kernel::Contacts::Detail::HasSurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::InsertionSort;
    using Cbl::Kernel::Contacts::Detail::KeyPresentIn;
    using Cbl::Kernel::Contacts::Detail::OneWayGateInput;
    using Cbl::Kernel::Contacts::Detail::ResolveMaterialFriction;

    /** @return 1/2^10 N 刻度下的 μ·N；μ 是 Q0.15。 */
    [[nodiscard]] std::int64_t FrictionForceOf(std::int32_t InNormalForceRaw, std::uint16_t InFrictionRaw) noexcept
    {
        return Cbl::Kernel::Math::MulShiftRound(InNormalForceRaw, InFrictionRaw, 15U);
    }
}  // namespace

namespace Cbl::Kernel::Contacts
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
            upZ = Math::DirectionUnitRaw;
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
            point.FrictionRaw = ResolveMaterialFriction(InInput.Context.MaterialFrictionRaw,
                                                        InInput.Context.MaterialFrictionCount,
                                                        static_cast<std::uint8_t>(cold.Material),
                                                        static_cast<std::uint32_t>(EBudgetFlag::IdentityFriction),
                                                        flags);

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
            const OneWayGateInput gateInput{InInput.Context.ActorVelocityX,
                                            InInput.Context.ActorVelocityY,
                                            InInput.Context.ActorVelocityZ,
                                            InInput.Context.HasActorVelocity};
            bool oneWayOk{true};
            switch (EvaluateOneWayGate(hot, cold, gateInput))
            {
                case EOneWayGate::Gated:
                    flags |= static_cast<std::uint32_t>(EBudgetFlag::OneWayGated);
                    oneWayOk = false;
                    break;
                case EOneWayGate::MissingActorVelocity:
                    flags |= static_cast<std::uint32_t>(EBudgetFlag::MissingActorVelocity);
                    oneWayOk = false;
                    break;
                case EOneWayGate::Open:
                default:
                    break;
            }
            const bool confirmed{KeyPresentIn(InInput.Previous.Hot, previousCount, hot.Key)};
            if (!confirmed && (hysteresisSteps > 1U))
            {
                flags |= static_cast<std::uint32_t>(EBudgetFlag::HysteresisDeferred);
            }
            // 刻意比 AggregateSupport 多两道门：@c facesUp（F4 方向感知，配重只由朝向参考 up 的法线
            // 承担）与 @c confirmed（去抖）。聚合层不承担体重分配，因此不需要这两条；差异是有意的，
            // 不是两份实现漂移。共用的 @c OneWay 相对速度门控由 Detail::EvaluateOneWayGate 单点提供。
            point.GateOpen =
                (supportCapable && oneWayOk && facesUp && (confirmed || (hysteresisSteps <= 1U))) ? 1U : 0U;
        }
        OutBudget.PointCount = currentCount;
        InsertionSort(OutBudget.Points,
                      currentCount,
                      [](const BudgetPoint& InLeft, const BudgetPoint& InRight)
                      { return ContactKeyBefore(InLeft.Key, InRight.Key); });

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
}  // namespace Cbl::Kernel::Contacts
