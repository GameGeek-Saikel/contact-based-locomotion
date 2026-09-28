// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactSolveSupport.h
 * @brief 接触预算 / 冲量求解测试的公共装配：快照段、支撑帧、授权、求解输入与物理步输入。
 *
 * 写段保留调用方给的物理顺序，顺序无关性用例才能交换池内次序（@c PushActorContact 会就地规范化）。
 */

#pragma once

#include <Cbl/Tests/GeometryGenerators.h>
#include <Cbl/Tests/KernelAliases.h>

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <cstdint>

namespace Cbl::Tests
{
    using Contacts::CollisionSnapshot;

    inline constexpr std::uint32_t HarnessActor{0U};

    inline constexpr std::uint32_t HarnessStepsPerSecond{60U};

    /** 把一段接触按给定顺序写进快照的 actor 段（覆盖该段与池前缀）。 */
    inline void WriteSnapshotSegment(CollisionSnapshot& InOutSnapshot,
                                     std::uint32_t InActor,
                                     const Contacts::ContactHot* InHot,
                                     const Contacts::ContactCold* InCold,
                                     std::uint32_t InCount) noexcept
    {
        InOutSnapshot.SchemaVersion = Contacts::CollisionSnapshotSchemaVersion;
        InOutSnapshot.ActorIndex[InActor] = Contacts::ActorContactIndex{0U, InCount, 0U, 0U};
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

    inline void WriteSnapshotSegment(CollisionSnapshot& InOutSnapshot,
                                     std::uint32_t InActor,
                                     const ContactList& InList) noexcept
    {
        WriteSnapshotSegment(InOutSnapshot, InActor, InList.Hot, InList.Cold, InList.Count);
    }

    /** @return 关闭两帧迟滞的策略（迟滞取 1 步，单接触用例直接参与）。 */
    [[nodiscard]] inline Contacts::SupportPolicy ImmediatePolicy() noexcept
    {
        Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        policy.HysteresisSteps = 1U;
        return policy;
    }

    /** @return 中性支撑上下文（空摩擦表 ⇒ mu = 1.0）。 */
    [[nodiscard]] inline Contacts::SupportContext NeutralContext() noexcept
    {
        return Contacts::SupportContext{};
    }

    /**
     * @return 聚合 current 与 previous 的支撑帧。
     *
     * @c Grounded 由聚合结果写回，不由调用方填空。
     */
    [[nodiscard]] inline Contacts::SupportFrame MakeSupportFrame(const CollisionSnapshot& InCurrent,
                                                                 const CollisionSnapshot& InPrevious,
                                                                 std::uint32_t InActor,
                                                                 const Contacts::SupportPolicy& InPolicy,
                                                                 const Contacts::SupportContext& InContext) noexcept
    {
        Contacts::SupportFrame frame{};
        const bool grounded{Contacts::AggregateSupport(Contacts::GetActorContacts(InCurrent, InActor),
                                                       Contacts::GetActorContacts(InPrevious, InActor),
                                                       InPolicy,
                                                       frame,
                                                       InContext)};
        frame.Grounded = grounded ? 1U : 0U;
        return frame;
    }

    /** @return 一条门控恒开的授权（@c GateKind::Always 旁路两个掩码）。 */
    [[nodiscard]] inline Locomotion::AuthorityGrant AlwaysGrant() noexcept
    {
        Locomotion::AuthorityGrant grant{};
        grant.ActId = 1U;
        grant.Priority = Locomotion::PriorityNormal;
        grant.BudgetScope = Locomotion::OwnerBudget::SharedAir;
        grant.Accumulate = Locomotion::AccumulateMode::Override;
        grant.GateKind = Locomotion::GateKind::Always;
        return grant;
    }

    [[nodiscard]] inline Contacts::ContactBudgetConfig MakeBudgetConfig(
        double InMass = 80.0, Contacts::BudgetModel InModel = Contacts::BudgetModel::LoadShare) noexcept
    {
        Contacts::ContactBudgetConfig config{};
        config.Model = InModel;
        config.MassKilograms = InMass;
        config.Gravity = 9.81;
        return config;
    }

    /** @return 求解配置；默认功率预算足以放行支撑冲量。 */
    [[nodiscard]] inline Contacts::ContactSolveConfig MakeSolveConfig(
        double InMass = 80.0,
        Contacts::BudgetModel InModel = Contacts::BudgetModel::LoadShare,
        double InPowerWatts = 5000.0) noexcept
    {
        Contacts::ContactSolveConfig config{};
        config.Budget = MakeBudgetConfig(InMass, InModel);
        config.DeltaSeconds = 1.0 / static_cast<double>(HarnessStepsPerSecond);
        config.PowerBudgetWatts = InPowerWatts;
        return config;
    }

    /**
     * @brief 组装接触求解输入。
     *
     * 不变式：@c Frame、@c Support 与 @c Context 由同一对快照与同一策略产生，三者描述的必然是
     * 同一个实体的同一个物理步；两个快照与授权数组的所有权仍在调用方，本函数只存指针。
     */
    [[nodiscard]] inline Contacts::ContactSolveInput MakeSolveInput(
        const CollisionSnapshot& InCurrent,
        const CollisionSnapshot& InPrevious,
        const Physics::VelocityVector& InVelocity = Physics::VelocityVector{},
        const Contacts::ContactSolveConfig& InConfig = MakeSolveConfig(),
        const Locomotion::AuthorityGrant* InGrants = nullptr,
        std::uint32_t InGrantCount = 0U,
        std::uint32_t InActor = HarnessActor) noexcept
    {
        const Contacts::SupportPolicy policy{ImmediatePolicy()};
        const Contacts::SupportContext context{NeutralContext()};
        Contacts::ContactSolveInput input{};
        input.Snapshot = &InCurrent;
        input.PreviousSnapshot = &InPrevious;
        input.ActorIndex = InActor;
        input.PreviousActorIndex = InActor;
        input.Grants = InGrants;
        input.GrantCount = InGrantCount;
        input.Frame = MakeSupportFrame(InCurrent, InPrevious, InActor, policy, context);
        input.Support = policy;
        input.Context = context;
        input.Velocity = InVelocity;
        input.Config = InConfig;
        return input;
    }

    /**
     * @brief 组装物理步输入。
     *
     * 不变式：@c Delta 默认取正好一个 60 Hz 物理步，与 @ref MakeSolveConfig 的 @c DeltaSeconds
     * 同刻度——求解层与积分层必须吃同一个步长，否则力与冲量会差一个 dt。
     */
    [[nodiscard]] inline Physics::StepInput MakeStepInput(
        const Physics::CanonicalState& InState,
        const Physics::WorkingState& InWorking,
        const Physics::ImpulseVector& InImpulse = Physics::ImpulseVector{},
        const Physics::MediumResponse& InMedium = Physics::MediumResponse{},
        double InPowerBudgetWatts = 0.0,
        std::uint64_t InStepIndex = 0U,
        const Time::TickDelta& InDelta = Time::TickDelta{1U, HarnessStepsPerSecond, 0U}) noexcept
    {
        Physics::StepInput input{};
        input.State = InState;
        input.Working = InWorking;
        input.Delta = InDelta;
        input.Impulse = InImpulse;
        input.Medium = InMedium;
        input.PowerBudgetWatts = InPowerBudgetWatts;
        input.StepIndex = InStepIndex;
        return input;
    }

    /**
     * @brief 从已有快照推进一个物理步：支撑聚合 → @c SolveContacts → @c StepAuthorized。
     *
     * 支撑帧不作为出参回传：它只由（本步快照、上一步快照、actor、策略、上下文）决定，
     * 调用点用 @ref MakeSupportFrame 重算即可得到逐位相同的帧。
     */
    [[nodiscard]] inline Physics::StepResult StepFromSnapshot(const CollisionSnapshot& InCurrent,
                                                              const CollisionSnapshot& InPrevious,
                                                              const Physics::CanonicalState& InState,
                                                              const Physics::WorkingState& InWorking,
                                                              const Contacts::SupportPolicy& InPolicy,
                                                              const Contacts::SupportContext& InContext,
                                                              const Physics::ImpulseVector& InImpulse,
                                                              const Physics::MediumResponse& InMedium,
                                                              double InPowerBudgetWatts,
                                                              std::uint64_t InStepIndex,
                                                              const Locomotion::AuthorityGrant* InGrants = nullptr,
                                                              std::uint32_t InGrantCount = 0U) noexcept
    {
        Contacts::ContactSolveInput solve{MakeSolveInput(InCurrent,
                                                         InPrevious,
                                                         Physics::GetVelocity(InState),
                                                         MakeSolveConfig(Math::DequantizeMass(InState.MassGram),
                                                                         Contacts::BudgetModel::LoadShare,
                                                                         InPowerBudgetWatts),
                                                         InGrants,
                                                         InGrantCount)};
        solve.Support = InPolicy;
        solve.Context = InContext;
        solve.Frame = MakeSupportFrame(InCurrent, InPrevious, HarnessActor, InPolicy, InContext);
        solve.BaseImpulse = InImpulse;
        solve.Config.Budget.Gravity = InMedium.Gravity;

        const Physics::StepInput step{
            MakeStepInput(InState, InWorking, InImpulse, InMedium, InPowerBudgetWatts, InStepIndex)};
        return Contacts::StepWithContacts(step, solve);
    }
}  // namespace Cbl::Tests
