// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactSolveSupport.h
 * @brief B5 接触预算 / 冲量求解测试的公共装配：快照段、支撑帧、授权、配置与物理步输入。
 *
 * 只服务测试：把 @ref ContactList（@ref GeometryGenerators.h 的产物）写进快照的 actor 段，
 * 组装支撑帧、@ref ContactSolveInput 与 @ref Physics::StepInput，并把两者拼成
 * @ref StepFromSnapshot。写段保留调用方给的**物理顺序**，这样顺序无关性用例才能真正交换
 * 池内次序（@c PushActorContact 会就地规范化，无法用来做置换）。
 *
 * 本头文件只依赖内核与生成器，**不依赖宿主参考几何**：验收套件用它组装自己的场景，
 * 不需要（也不应该）拉进宿主一致性套件的那套场景构造。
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

    /** 测试统一使用的 actor 下标。 */
    inline constexpr std::uint32_t HarnessActor{0U};

    /** 测试统一的物理步长：60 Hz。 */
    inline constexpr std::uint32_t HarnessStepsPerSecond{60U};

    /** 把一段接触**按给定顺序**写进快照的 actor 段（覆盖该段与池前缀）。 */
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

    /** 把 @ref ContactList 写进快照的 actor 段。 */
    inline void WriteSnapshotSegment(CollisionSnapshot& InOutSnapshot,
                                     std::uint32_t InActor,
                                     const ContactList& InList) noexcept
    {
        WriteSnapshotSegment(InOutSnapshot, InActor, InList.Hot, InList.Cold, InList.Count);
    }

    /** @return 关闭两帧迟滞的策略（单接触用例直接参与）。 */
    [[nodiscard]] inline Contacts::SupportPolicy ImmediatePolicy() noexcept
    {
        Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        policy.HysteresisSteps = 1U;
        return policy;
    }

    /** @return 规格允许范围内的中性支撑上下文（空摩擦表 ⇒ mu = 1.0）。 */
    [[nodiscard]] inline Contacts::SupportContext NeutralContext() noexcept
    {
        return Contacts::SupportContext{};
    }

    /**
     * @return 聚合 current 与 previous 的支撑帧。
     *
     * 不变式：@c Grounded 由 @ref Contacts::AggregateSupport 的返回值写回，不由调用方填空；
     * 因此「帧说没着地、聚合却有着地接触」这种不一致在测试装配里不可能出现。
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
        grant.BudgetScope = Locomotion::EOwnerBudget::SharedAir;
        grant.Accumulate = Locomotion::EAccumulateMode::Override;
        grant.GateKind = Locomotion::EGateKind::Always;
        return grant;
    }

    /** @return 预算配置；默认人形 80 kg、LoadShare。 */
    [[nodiscard]] inline Contacts::ContactBudgetConfig MakeBudgetConfig(
        double InMass = 80.0, Contacts::EBudgetModel InModel = Contacts::EBudgetModel::LoadShare) noexcept
    {
        Contacts::ContactBudgetConfig config{};
        config.Model = InModel;
        config.MassKilograms = InMass;
        config.Gravity = 9.81;
        return config;
    }

    /** @return 求解配置；功率预算默认给足以放行支撑冲量的量。 */
    [[nodiscard]] inline Contacts::ContactSolveConfig MakeSolveConfig(
        double InMass = 80.0,
        Contacts::EBudgetModel InModel = Contacts::EBudgetModel::LoadShare,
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
     * 不变式（一次写清，调用点不必各自重复）：
     *   - @c Frame 由 @ref MakeSupportFrame 从**同一对快照**聚合，@c Support 与 @c Context 与它同源，
     *     因此「帧、段视图、求解策略」三者描述的一定是同一个实体的同一个物理步；
     *   - @c ActorIndex 与 @c PreviousActorIndex 取同一个 actor；
     *   - 两个快照与授权数组的所有权仍在调用方，函数只存指针（生命周期由调用点保证）。
     *
     * @param InCurrent 本步快照。
     * @param InPrevious 上一步快照。
     * @param InVelocity 求解入口速度。
     * @param InConfig 求解与预算配置。
     * @param InGrants 授权数组；@c nullptr 表示无授权。
     * @param InGrantCount 授权条数。
     * @param InActor actor 下标。
     * @return 求解输入。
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
     * 不变式：@c Delta 默认取正好一个 60 Hz 物理步（@c TickDelta{1, 60, 0}），与
     * @ref MakeSolveConfig 的 @c DeltaSeconds 同刻度——求解层与积分层必须吃同一个步长，
     * 否则力与冲量会差一个 dt。
     *
     * @param InState 本步入口状态。
     * @param InWorking 本步入口工位层（含上一步的残差，原样传入而不是重建）。
     * @param InImpulse 主动冲量请求。
     * @param InMedium 介质。
     * @param InPowerBudgetWatts 能量预算。
     * @param InStepIndex 物理步序号。
     * @param InDelta 步长。
     * @return 物理步输入。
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
     * @brief 从**已有快照**推进一个物理步：支撑聚合 → @c SolveContacts → @c StepAuthorized。
     *
     * 这是 @ref HostGeometry::StepReferenceCharacter 的「快照由调用方给出」版本，供接触日志回放
     * （N10）与恶意几何场景（生成器只产接触、不产几何）使用。装配全部经由 @ref MakeSolveInput
     * 与 @ref MakeStepInput，因此这里与生产路径吃的是同一份字段口径。
     *
     * 支撑帧不作为出参回传：它只由（本步快照、上一步快照、actor、策略、上下文）决定，
     * 调用点直接调用 @ref MakeSupportFrame 就能得到**逐位相同**的帧。
     *
     * @param InCurrent 本步快照。
     * @param InPrevious 上一步快照。
     * @param InState 本步入口状态。
     * @param InWorking 本步入口工位层。
     * @param InPolicy 支撑策略。
     * @param InContext 支撑上下文。
     * @param InImpulse 主动冲量请求。
     * @param InMedium 介质。
     * @param InPowerBudgetWatts 能量预算。
     * @param InStepIndex 物理步序号。
     * @param InGrants 授权数组；@c nullptr 表示无授权。
     * @param InGrantCount 授权条数。
     * @return 物理步结果。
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
                                                                         Contacts::EBudgetModel::LoadShare,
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
