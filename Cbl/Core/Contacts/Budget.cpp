// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Budget.cpp
 * @brief 接触预算的实现：两帧迟滞的参与集、按模型的 @c N_k 分配与牵引记账。
 */

#include <Cbl/Core/Contacts/Budget.h>

#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/Detail/Algorithm.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>

namespace
{
    using Cbl::Kernel::Contacts::BudgetFlag;
    using Cbl::Kernel::Contacts::BudgetModel;
    using Cbl::Kernel::Contacts::BudgetPoint;
    using Cbl::Kernel::Contacts::ContactBudget;
    using Cbl::Kernel::Contacts::ContactCold;
    using Cbl::Kernel::Contacts::ContactHot;
    using Cbl::Kernel::Contacts::ContactKey;
    using Cbl::Kernel::Contacts::MaxBudgetPoints;
    using Cbl::Kernel::Contacts::MaxSupportedHysteresisSteps;
    using Cbl::Kernel::Contacts::SupportContext;
    using Cbl::Kernel::Contacts::SurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::ContactKeyBefore;
    using Cbl::Kernel::Contacts::Detail::EvaluateOneWayGate;
    using Cbl::Kernel::Contacts::Detail::HasSurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::KeyPresentIn;
    using Cbl::Kernel::Contacts::Detail::OneWayGate;
    using Cbl::Kernel::Contacts::Detail::OneWayGateInput;
    using Cbl::Kernel::Contacts::Detail::ResolveMaterialFriction;
    using Cbl::Kernel::Math::Detail::ClampToInt32;
    using Cbl::Kernel::Math::Detail::InsertionSort;

    /** @return 1/2^10 N 刻度下的 μ·N；μ 是 Q0.15。 */
    [[nodiscard]] std::int64_t FrictionForceOf(std::int32_t InNormalForceRaw, std::uint16_t InFrictionRaw) noexcept
    {
        return Cbl::Kernel::Math::MulShiftRound(InNormalForceRaw, InFrictionRaw, 15U);
    }

    /**
     * @brief 判定一个接触点是否参与预算，并按判定结果累加诊断位。
     *
     * @param InUp 参考 up 的原始分量（非零，调用方已回退）。
     * @return 参与预算返回 true。
     */
    [[nodiscard]] bool EvaluateBudgetGate(const ContactHot& InHot,
                                          const ContactCold& InCold,
                                          const std::int64_t (&InUp)[3],
                                          std::uint32_t InHysteresisSteps,
                                          const ContactHot* InPreviousHot,
                                          std::uint32_t InPreviousCount,
                                          const SupportContext& InContext,
                                          std::uint32_t& InOutFlags) noexcept
    {
        const bool SupportCapable{HasSurfaceFlag(InCold, SurfaceFlag::SupportCapable)};
        if (!SupportCapable)
        {
            InOutFlags |= static_cast<std::uint32_t>(BudgetFlag::NotSupportCapable);
        }

        const std::int64_t facing{(static_cast<std::int64_t>(InHot.NormalX) * InUp[0]) +
                                  (static_cast<std::int64_t>(InHot.NormalY) * InUp[1]) +
                                  (static_cast<std::int64_t>(InHot.NormalZ) * InUp[2])};
        const bool FacesUp{facing > 0};
        if (!FacesUp)
        {
            InOutFlags |= static_cast<std::uint32_t>(BudgetFlag::NormalRejected);
        }

        const OneWayGateInput gateInput{
            InContext.ActorVelocityX, InContext.ActorVelocityY, InContext.ActorVelocityZ, InContext.HasActorVelocity};
        bool OneWayOk{true};
        switch (EvaluateOneWayGate(InHot, InCold, gateInput))
        {
            case OneWayGate::Gated:
                InOutFlags |= static_cast<std::uint32_t>(BudgetFlag::OneWayGated);
                OneWayOk = false;
                break;
            case OneWayGate::MissingActorVelocity:
                InOutFlags |= static_cast<std::uint32_t>(BudgetFlag::MissingActorVelocity);
                OneWayOk = false;
                break;
            case OneWayGate::Open:
            default:
                break;
        }

        const bool Confirmed{KeyPresentIn(InPreviousHot, InPreviousCount, InHot.Key)};
        if (!Confirmed && (InHysteresisSteps > 1U))
        {
            InOutFlags |= static_cast<std::uint32_t>(BudgetFlag::HysteresisDeferred);
        }
        return SupportCapable && OneWayOk && FacesUp && (Confirmed || (InHysteresisSteps <= 1U));
    }

    /** 按模型把 @p InTotalForce 分给参与点；不参与的点保持 0。 */
    void DistributeNormalForce(BudgetModel InModel,
                               std::int64_t InTotalForce,
                               std::uint32_t InParticipantCount,
                               BudgetPoint* InOutPoints,
                               std::uint32_t InCount) noexcept
    {
        if (InParticipantCount == 0U)
        {
            return;
        }
        if (InModel == BudgetModel::StaticallyDeterminate)
        {
            for (std::uint32_t index = 0U; index < InCount; ++index)
            {
                if (InOutPoints[index].GateOpen != 0U)
                {
                    InOutPoints[index].NormalForceRaw = ClampToInt32(InTotalForce);
                }
            }
            return;
        }
        if (InModel == BudgetModel::LoadShare)
        {
            const std::int64_t quotient{InTotalForce / static_cast<std::int64_t>(InParticipantCount)};
            const std::int64_t remainder{InTotalForce % static_cast<std::int64_t>(InParticipantCount)};
            std::uint32_t rank{0U};
            for (std::uint32_t index = 0U; index < InCount; ++index)
            {
                if (InOutPoints[index].GateOpen == 0U)
                {
                    continue;
                }
                const std::int64_t share{quotient + (static_cast<std::int64_t>(rank) < remainder ? 1 : 0)};
                InOutPoints[index].NormalForceRaw = ClampToInt32(share);
                ++rank;
            }
        }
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

        // 方向门控：N_k 是「每点承担体重」的静态配重，只有朝向参考 up 的法线才承担体重；up 全零回退
        // 到内核约定的 +Z。门控只看方向符号，对法线有正 up 分量的正向场景逐位无影响。
        std::int64_t up[3]{InInput.Context.UpX, InInput.Context.UpY, InInput.Context.UpZ};
        if ((up[0] == 0) && (up[1] == 0) && (up[2] == 0))
        {
            up[2] = Math::DirectionUnitRaw;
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
                                                        static_cast<std::uint32_t>(BudgetFlag::IdentityFriction),
                                                        flags);

            // 刻意比 AggregateSupport 多两道门：朝向参考 up 的法线、以及两帧去抖。聚合层不分配体重，不需要。
            point.GateOpen =
                EvaluateBudgetGate(
                    hot, cold, up, hysteresisSteps, InInput.Previous.Hot, previousCount, InInput.Context, flags)
                    ? 1U
                    : 0U;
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
        if ((mass > 0.0) && (participantCount > 0U) && (InInput.Config.Model < BudgetModel::Count))
        {
            totalForce = QuantizeForceRaw(mass * InInput.Config.Gravity);
            if (totalForce < 0)
            {
                totalForce = 0;
            }
        }
        if (InInput.Config.Model >= BudgetModel::Count)
        {
            flags |= static_cast<std::uint32_t>(BudgetFlag::InvalidModel);
        }

        DistributeNormalForce(InInput.Config.Model, totalForce, participantCount, OutBudget.Points, currentCount);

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
            flags |= static_cast<std::uint32_t>(BudgetFlag::NoParticipants);
        }

        // 牵引消耗记账。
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
            flags |= static_cast<std::uint32_t>(BudgetFlag::TractionOverBudget);
        }
        OutBudget.Traction.Flags = flags;
        OutBudget.Flags = flags;
        return participantCount > 0U;
    }

    TractionBudget MakeTractionBudget(const ContactBudget& InBudget,
                                      double InMassKilograms,
                                      double InGravity,
                                      double InAlpha,
                                      double InPatternFriction) noexcept
    {
        TractionBudget budget{};
        if (!std::isfinite(InMassKilograms) || !(InMassKilograms > 0.0))
        {
            return budget;
        }

        budget.ActualTractionNewtons = DequantizeForceRaw(InBudget.TractionForceRaw);

        const double gravity{std::isfinite(InGravity) ? InGravity : 0.0};
        double design{0.0};
        if (std::isfinite(InPatternFriction) && (InPatternFriction > 0.0))
        {
            design = InPatternFriction * InMassKilograms * ((gravity > 0.0) ? gravity : 0.0);
        }
        // 设计牵引至少不低于当前地形：α = 1 时结果与地形无关（规范 §9.6）。
        budget.DesignTractionNewtons = (design > budget.ActualTractionNewtons) ? design : budget.ActualTractionNewtons;

        const double alpha{(std::isfinite(InAlpha) && (InAlpha > 0.0)) ? ((InAlpha > 1.0) ? 1.0 : InAlpha) : 0.0};
        const double effectiveTraction{budget.ActualTractionNewtons +
                                       (alpha * (budget.DesignTractionNewtons - budget.ActualTractionNewtons))};
        budget.EffectiveAccelMps2 = effectiveTraction / InMassKilograms;
        budget.Mutable = ((effectiveTraction + 1.0e-9) < budget.DesignTractionNewtons) ? 1U : 0U;
        return budget;
    }
}  // namespace Cbl::Kernel::Contacts
