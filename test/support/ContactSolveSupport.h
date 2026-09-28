// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactSolveSupport.h
 * @brief B5 接触预算 / 冲量求解测试的公共装配：快照段、支撑帧、授权与配置。
 *
 * 只服务测试：把 @ref ContactList（@ref GeometryGenerators.h 的产物）写进快照的 actor 段，
 * 组装支撑帧与 @ref ContactSolveInput。写段保留调用方给的**物理顺序**，这样顺序无关性用例
 * 才能真正交换池内次序（@c PushActorContact 会就地规范化，无法用来做置换）。
 */

#pragma once

#include <cbl/authority/AuthorityGrant.h>
#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ContactBudget.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/contact/SupportPolicy.h>

#include <support/GeometryGenerators.h>

#include <cstdint>

namespace Cbl::Kernel::Tests
{
    using Contact::CollisionSnapshot;

    /** 测试统一使用的 actor 下标。 */
    inline constexpr std::uint32_t HarnessActor{0U};

    /** 测试统一的物理步长：60 Hz。 */
    inline constexpr std::uint32_t HarnessStepsPerSecond{60U};

    /** 把一段接触**按给定顺序**写进快照的 actor 段（覆盖该段与池前缀）。 */
    inline void WriteSnapshotSegment(CollisionSnapshot& InOutSnapshot,
                                     std::uint32_t InActor,
                                     const Contact::ContactHot* InHot,
                                     const Contact::ContactCold* InCold,
                                     std::uint32_t InCount) noexcept
    {
        InOutSnapshot.SchemaVersion = Contact::CollisionSnapshotSchemaVersion;
        InOutSnapshot.ActorIndex[InActor] = Contact::ActorContactIndex{0U, InCount, 0U, 0U};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            InOutSnapshot.HotPool[index] = InHot[index];
            InOutSnapshot.ColdPool[index] = InCold[index];
        }
        if ((InActor + 1U) > InOutSnapshot.ActorCount)
        {
            InOutSnapshot.ActorCount = InActor + 1U;
        }
        if (InCount > InOutSnapshot.ContactCount)
        {
            InOutSnapshot.ContactCount = InCount;
        }
    }

    /** 把 @ref ContactList 写进快照的 actor 段。 */
    inline void WriteSnapshotSegment(CollisionSnapshot& InOutSnapshot,
                                     std::uint32_t InActor,
                                     const ContactList& InList) noexcept
    {
        WriteSnapshotSegment(InOutSnapshot, InActor, InList.Hot, InList.Cold, InList.Count);
    }

    /** @return 关闭两帧迟滞的策略（单接触用例直接参与）。 */
    [[nodiscard]] inline Contact::SupportPolicy ImmediatePolicy() noexcept
    {
        Contact::SupportPolicy policy{Contact::MakeDefaultSupportPolicy()};
        policy.HysteresisSteps = 1U;
        return policy;
    }

    /** @return 规格允许范围内的中性支撑上下文（空摩擦表 ⇒ mu = 1.0）。 */
    [[nodiscard]] inline Contact::SupportContext NeutralContext() noexcept
    {
        return Contact::SupportContext{};
    }

    /** @return 聚合 current 与 previous 的支撑帧。 */
    [[nodiscard]] inline Contact::SupportFrame MakeSupportFrame(const CollisionSnapshot& InCurrent,
                                                                const CollisionSnapshot& InPrevious,
                                                                std::uint32_t InActor,
                                                                const Contact::SupportPolicy& InPolicy,
                                                                const Contact::SupportContext& InContext) noexcept
    {
        Contact::SupportFrame frame{};
        const bool grounded{Contact::AggregateSupport(Contact::GetActorContacts(InCurrent, InActor),
                                                      Contact::GetActorContacts(InPrevious, InActor),
                                                      InPolicy,
                                                      frame,
                                                      InContext)};
        frame.Grounded = grounded ? 1U : 0U;
        return frame;
    }

    /** @return 一条门控恒开的授权（@c GateKind::Always 旁路两个掩码）。 */
    [[nodiscard]] inline Authority::AuthorityGrant AlwaysGrant() noexcept
    {
        Authority::AuthorityGrant grant{};
        grant.ActId = 1U;
        grant.Priority = Authority::PriorityNormal;
        grant.BudgetScope = Authority::EOwnerBudget::SharedAir;
        grant.Accumulate = Authority::EAccumulateMode::Override;
        grant.GateKind = Authority::EGateKind::Always;
        return grant;
    }

    /** @return 预算配置；默认人形 80 kg、LoadShare。 */
    [[nodiscard]] inline Contact::ContactBudgetConfig MakeBudgetConfig(
        double InMass = 80.0, Contact::EBudgetModel InModel = Contact::EBudgetModel::LoadShare) noexcept
    {
        Contact::ContactBudgetConfig config{};
        config.Model = InModel;
        config.MassKilograms = InMass;
        config.Gravity = 9.81;
        return config;
    }

    /** @return 求解配置；功率预算默认给足以放行支撑冲量的量。 */
    [[nodiscard]] inline Contact::ContactSolveConfig MakeSolveConfig(
        double InMass = 80.0,
        Contact::EBudgetModel InModel = Contact::EBudgetModel::LoadShare,
        double InPowerWatts = 5000.0) noexcept
    {
        Contact::ContactSolveConfig config{};
        config.Budget = MakeBudgetConfig(InMass, InModel);
        config.DeltaSeconds = 1.0 / static_cast<double>(HarnessStepsPerSecond);
        config.PowerBudgetWatts = InPowerWatts;
        return config;
    }
}  // namespace Cbl::Kernel::Tests
