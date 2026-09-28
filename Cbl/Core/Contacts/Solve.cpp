// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.cpp
 * @brief 接触冲量求解的实现：预算 → 摩擦锥 / 执行器上限 → 能量预算投影 → 力旋量。
 */

#include <Cbl/Core/Contacts/Solve.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Integrator.h>

namespace
{
    using Cbl::Kernel::Contacts::ActorContacts;
    using Cbl::Kernel::Contacts::BudgetPoint;
    using Cbl::Kernel::Contacts::ContactCold;
    using Cbl::Kernel::Contacts::ContactKey;
    using Cbl::Kernel::Contacts::ContactSolveFlag;
    using Cbl::Kernel::Contacts::ContactSolveInput;
    using Cbl::Kernel::Contacts::ThrustLimit;
    using Cbl::Kernel::Contacts::Detail::ContactKeyEqual;
    using Cbl::Kernel::Contacts::Detail::NormalizeUnitQ15;
    using Cbl::Kernel::Locomotion::AuthorityError;
    using Cbl::Kernel::Locomotion::EvaluateGate;
    using Cbl::Kernel::Physics::ImpulseVector;
    using Cbl::Kernel::Physics::VelocityVector;

    [[nodiscard]] double Length3(double InX, double InY, double InZ) noexcept
    {
        return std::sqrt((InX * InX) + (InY * InY) + (InZ * InZ));
    }

    /** @return 该 actor 段内与 @p InKey 匹配的冷区接触；找不到返回 nullptr。 */
    [[nodiscard]] const ContactCold* FindColdByKey(const ActorContacts& InContacts, const ContactKey& InKey) noexcept
    {
        for (std::uint32_t index = 0U; index < InContacts.Count; ++index)
        {
            if (ContactKeyEqual(InContacts.Hot[index].Key, InKey))
            {
                return &InContacts.Cold[index];
            }
        }
        return nullptr;
    }

    /** @return 探针的执行器上限，单位 N；≤ 0 表示不限。 */
    [[nodiscard]] double MaxForceFor(const ContactSolveInput& InInput, std::uint32_t InProbeIndex) noexcept
    {
        if (InInput.Limits != nullptr)
        {
            for (std::uint32_t index = 0U; index < InInput.LimitCount; ++index)
            {
                if (InInput.Limits[index].ProbeIndex == InProbeIndex)
                {
                    return InInput.Limits[index].MaxForceNewtons;
                }
            }
        }
        return InInput.Config.DefaultMaxForceNewtons;
    }

    /**
     * @brief 门控是否至少有一个开启的授权。
     *
     * 空授权列表表示没有已仲裁的发力权 ⇒ 全部关闭。
     */
    [[nodiscard]] bool AnyGateOpen(const ContactSolveInput& InInput) noexcept
    {
        if ((InInput.Grants == nullptr) || (InInput.GrantCount == 0U))
        {
            return false;
        }
        for (std::uint32_t index = 0U; index < InInput.GrantCount; ++index)
        {
            bool Open{false};
            const AuthorityError error{
                EvaluateGate(InInput.Grants[index], InInput.Config.ContactKind, InInput.Config.Phase, Open)};
            if ((error == AuthorityError::None) && Open)
            {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief 由「投影前后」两个向量还原标量 α。
     *
     * @ref Cbl::Kernel::Physics::ProjectEnergy 只返回 @c α·J（或 0、或原样），不暴露 α。
     * 取 |raw| 最大的分量做除法：该分量非零，且 @c ProjectEnergy 的三种分支都能被精确还原。
     */
    [[nodiscard]] double ComputeProjectionScale(const ImpulseVector& InRaw, const ImpulseVector& InProjected) noexcept
    {
        double magnitudeX{InRaw.X < 0.0 ? -InRaw.X : InRaw.X};
        double magnitudeY{InRaw.Y < 0.0 ? -InRaw.Y : InRaw.Y};
        double magnitudeZ{InRaw.Z < 0.0 ? -InRaw.Z : InRaw.Z};
        if ((magnitudeX >= magnitudeY) && (magnitudeX >= magnitudeZ))
        {
            return magnitudeX > 0.0 ? (InProjected.X / InRaw.X) : 1.0;
        }
        if (magnitudeY >= magnitudeZ)
        {
            return magnitudeY > 0.0 ? (InProjected.Y / InRaw.Y) : 1.0;
        }
        return magnitudeZ > 0.0 ? (InProjected.Z / InRaw.Z) : 1.0;
    }

    [[nodiscard]] bool IsFiniteVector3(double InX, double InY, double InZ) noexcept
    {
        return std::isfinite(InX) && std::isfinite(InY) && std::isfinite(InZ);
    }

    /**
     * @brief 求解入口是否存在非有限（NaN / Inf）双精度输入。
     *
     * 只有这些字段是 @c double 且可能直接进入工位层或能量账本；接触热/冷池本身是定标整数，
     * 宿主侧的非有限值在量化入口已饱和（@c QuantizeNormalAxis 等），不可能到这里还是非有限。
     */
    [[nodiscard]] bool HasNonFiniteSolveInput(const ContactSolveInput& InInput) noexcept
    {
        return !IsFiniteVector3(InInput.Velocity.X, InInput.Velocity.Y, InInput.Velocity.Z) ||
               !IsFiniteVector3(InInput.BaseImpulse.X, InInput.BaseImpulse.Y, InInput.BaseImpulse.Z) ||
               !std::isfinite(InInput.Config.DeltaSeconds) || !std::isfinite(InInput.Config.PowerBudgetWatts) ||
               !std::isfinite(InInput.Config.Budget.MassKilograms) ||
               !std::isfinite(InInput.Config.DefaultMaxForceNewtons) ||
               !IsFiniteVector3(InInput.Config.ComX, InInput.Config.ComY, InInput.Config.ComZ);
    }
}  // namespace

namespace
{
    using Cbl::Kernel::Contacts::BuildContactBudget;
    using Cbl::Kernel::Contacts::ContactBudget;
    using Cbl::Kernel::Contacts::ContactBudgetInput;
    using Cbl::Kernel::Contacts::ContactSolveResult;
    using Cbl::Kernel::Contacts::DequantizeContactPosition;
    using Cbl::Kernel::Contacts::DequantizeForceRaw;
    using Cbl::Kernel::Contacts::DequantizeSurfaceVelocity;
    using Cbl::Kernel::Contacts::GetActorContacts;
    using Cbl::Kernel::Contacts::NormalQuantum;
    using Cbl::Kernel::Math::DirectionUnitRaw;
    using Cbl::Kernel::Physics::EnergyBudgetInput;
    using Cbl::Kernel::Physics::GetEnergyDelta;
    using Cbl::Kernel::Physics::ProjectEnergy;

    /** 主动通道的结果：已投影冲量、投影系数 α、投影前能量增量，以及要追加的诊断位。 */
    struct ActiveChannel
    {
        ImpulseVector Impulse{};
        double Alpha{0.0};
        double EnergyDeltaJoules{0.0};
        std::uint32_t Flags{0U};
    };

    /**
     * @brief 求解主动通道：把已仲裁冲量按功率预算投影（含制动优先）。
     *
     * 门控未开、输入非有限或动力学参数无效时整条通道撤销（冲量为 0、α 置 0），不做投影。
     */
    [[nodiscard]] ActiveChannel SolveActiveChannel(const ContactSolveInput& InInput,
                                                   bool GateOpen,
                                                   bool NonFinite,
                                                   bool DynamicsValid) noexcept
    {
        ActiveChannel channel{};
        channel.Alpha = (GateOpen && !NonFinite) ? 1.0 : 0.0;
        if (!(GateOpen && DynamicsValid && !NonFinite))
        {
            return channel;
        }

        EnergyBudgetInput activeBudget{};
        activeBudget.Velocity = InInput.Velocity;
        activeBudget.MassKilograms = InInput.Config.Budget.MassKilograms;
        activeBudget.Impulse = InInput.BaseImpulse;
        activeBudget.PowerBudgetWatts = InInput.Config.PowerBudgetWatts;
        activeBudget.DeltaSeconds = InInput.Config.DeltaSeconds;
        channel.Impulse = ProjectEnergy(activeBudget);
        channel.Alpha = ComputeProjectionScale(InInput.BaseImpulse, channel.Impulse);
        channel.EnergyDeltaJoules = GetEnergyDelta(activeBudget);
        if (channel.Alpha < 1.0)
        {
            channel.Flags |= static_cast<std::uint32_t>(ContactSolveFlag::EnergyProjected);
        }
        return channel;
    }

    /** @brief 组装并求解接触预算；返回是否存在参与点。 */
    [[nodiscard]] bool BuildSolveBudget(const ContactSolveInput& InInput,
                                        const ActorContacts& InContacts,
                                        ContactBudget& OutBudget) noexcept
    {
        ContactBudgetInput budgetInput{};
        budgetInput.Current = InContacts;
        if (InInput.PreviousSnapshot != nullptr)
        {
            budgetInput.Previous = GetActorContacts(*InInput.PreviousSnapshot, InInput.PreviousActorIndex);
        }
        budgetInput.Policy = InInput.Support;
        budgetInput.Context = InInput.Context;
        budgetInput.Config = InInput.Config.Budget;
        return BuildContactBudget(budgetInput, OutBudget);
    }

    /** 被动通道的单点结算结果：冲量、力矩与三个计数。 */
    struct PointContribution
    {
        ImpulseVector Impulse{};
        ImpulseVector Torque{};
        std::uint32_t Applied{0U};
        std::uint32_t FrictionSaturated{0U};
        std::uint32_t ActuatorSaturated{0U};
    };

    /**
     * @brief 结算一个参与点的被动约束反力。
     *
     * 法向受执行器上限约束；切向是相对速度（角色速度 − 表面速度）的切向分量，摩擦把它压到 0 但受
     * 摩擦锥 @c |J_t| ≤ μ·J_n 限制；力矩按 @c r × J 累积。不参与的点返回全零。
     */
    [[nodiscard]] PointContribution SolvePassivePoint(const BudgetPoint& InPoint,
                                                      const ActorContacts& InContacts,
                                                      const ContactSolveInput& InInput,
                                                      const VelocityVector& InVelocity,
                                                      double InDelta,
                                                      double InMass) noexcept
    {
        PointContribution contribution{};
        if (InPoint.GateOpen == 0U)
        {
            return contribution;
        }

        std::int64_t normalX{InPoint.NormalX};
        std::int64_t normalY{InPoint.NormalY};
        std::int64_t normalZ{InPoint.NormalZ};
        if (!NormalizeUnitQ15(normalX, normalY, normalZ, normalX, normalY, normalZ))
        {
            normalX = DirectionUnitRaw;
            normalY = 0;
            normalZ = 0;
        }
        const double unitX{static_cast<double>(normalX) * NormalQuantum};
        const double unitY{static_cast<double>(normalY) * NormalQuantum};
        const double unitZ{static_cast<double>(normalZ) * NormalQuantum};

        const double armX{DequantizeContactPosition(InPoint.PointX) - InInput.Config.ComX};
        const double armY{DequantizeContactPosition(InPoint.PointY) - InInput.Config.ComY};
        const double armZ{DequantizeContactPosition(InPoint.PointZ) - InInput.Config.ComZ};

        double surfaceX{0.0};
        double surfaceY{0.0};
        double surfaceZ{0.0};
        const ContactCold* cold{FindColdByKey(InContacts, InPoint.Key)};
        if (cold != nullptr)
        {
            surfaceX = DequantizeSurfaceVelocity(cold->SurfaceVelocityX);
            surfaceY = DequantizeSurfaceVelocity(cold->SurfaceVelocityY);
            surfaceZ = DequantizeSurfaceVelocity(cold->SurfaceVelocityZ);
        }

        const double maxForce{MaxForceFor(InInput, InPoint.Key.ProbeIndex)};
        const bool Capped{(maxForce > 0.0) && std::isfinite(maxForce)};
        const double capImpulse{Capped ? (maxForce * InDelta) : 0.0};
        bool HitActuator{false};

        double normalImpulse{DequantizeForceRaw(InPoint.NormalForceRaw) * InDelta};
        if (normalImpulse < 0.0)
        {
            normalImpulse = 0.0;
        }
        if (Capped && (normalImpulse > capImpulse))
        {
            normalImpulse = capImpulse;
            HitActuator = true;
        }

        const double relativeX{InVelocity.X - surfaceX};
        const double relativeY{InVelocity.Y - surfaceY};
        const double relativeZ{InVelocity.Z - surfaceZ};
        const double relativeNormal{(relativeX * unitX) + (relativeY * unitY) + (relativeZ * unitZ)};
        const double tangentX{relativeX - (relativeNormal * unitX)};
        const double tangentY{relativeY - (relativeNormal * unitY)};
        const double tangentZ{relativeZ - (relativeNormal * unitZ)};
        const double tangentSpeed{Length3(tangentX, tangentY, tangentZ)};

        const double friction{static_cast<double>(InPoint.FrictionRaw) * NormalQuantum};
        const double coneLimit{friction * normalImpulse};
        double tangentImpulse{0.0};
        if (tangentSpeed > 0.0)
        {
            const double desired{InMass * tangentSpeed};
            if (desired > coneLimit)
            {
                tangentImpulse = coneLimit;
                ++contribution.FrictionSaturated;
            }
            else
            {
                tangentImpulse = desired;
            }
        }

        double impulseX{normalImpulse * unitX};
        double impulseY{normalImpulse * unitY};
        double impulseZ{normalImpulse * unitZ};
        if (tangentSpeed > 0.0)
        {
            const double scale{tangentImpulse / tangentSpeed};
            impulseX -= scale * tangentX;
            impulseY -= scale * tangentY;
            impulseZ -= scale * tangentZ;
        }

        if (Capped)
        {
            const double magnitude{Length3(impulseX, impulseY, impulseZ)};
            if (magnitude > capImpulse)
            {
                const double scale{(capImpulse > 0.0) ? (capImpulse / magnitude) : 0.0};
                impulseX *= scale;
                impulseY *= scale;
                impulseZ *= scale;
                HitActuator = true;
            }
        }
        if (HitActuator)
        {
            ++contribution.ActuatorSaturated;
        }
        if ((normalImpulse > 0.0) || (tangentImpulse > 0.0))
        {
            ++contribution.Applied;
        }

        contribution.Impulse = ImpulseVector{impulseX, impulseY, impulseZ};
        contribution.Torque = ImpulseVector{(armY * impulseZ) - (armZ * impulseY),
                                            (armZ * impulseX) - (armX * impulseZ),
                                            (armX * impulseY) - (armY * impulseX)};
        return contribution;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    ContactSolveResult SolveContacts(const ContactSolveInput& InInput) noexcept
    {
        ContactSolveResult result{};
        std::uint32_t flags{0U};

        // 非有限输入：整条输入被拒绝并入账。主动通道置零，能量统计归 0，绝不放行到工位层。
        const bool NonFinite{HasNonFiniteSolveInput(InInput)};
        if (NonFinite)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::NonFiniteRejected);
        }

        // ---- 主动通道：来自 grant 的已仲裁冲量，按功率预算投影（含制动优先）----
        const bool GateOpen{AnyGateOpen(InInput)};
        if (!GateOpen)
        {
            // 门控未开：整条主动通道撤销（无授权不加速）；被动支撑反力照常。
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::GateClosed);
        }
        const double delta{InInput.Config.DeltaSeconds};
        const double mass{InInput.Config.Budget.MassKilograms};
        const bool DynamicsValid{(delta > 0.0) && std::isfinite(delta) && (mass > 0.0) && std::isfinite(mass)};
        const ActiveChannel active{SolveActiveChannel(InInput, GateOpen, NonFinite, DynamicsValid)};
        flags |= active.Flags;
        result.JActive = active.Impulse;
        result.Wrench.JActive = active.Impulse;
        result.Ledger.ActiveImpulse = active.Impulse;
        result.Ledger.ProjectedScale = active.Alpha;
        result.Ledger.EnergyDeltaJoules = active.EnergyDeltaJoules;

        // 两条早退路径同样要满足恒等式 JInt = JActive + JPassive（此处被动通道为零），
        // 否则调用方在「无接触」与「有接触但零冲量」两种情况下会读到不同的账本语义。
        result.JInt = active.Impulse;
        result.Wrench.J = active.Impulse;
        result.Ledger.TotalImpulse = active.Impulse;

        if (InInput.Snapshot == nullptr)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::NoContacts);
            result.Ledger.Flags = flags;
            return result;
        }
        const ActorContacts contacts{GetActorContacts(*InInput.Snapshot, InInput.ActorIndex)};
        if (contacts.Count == 0U)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::NoContacts);
            result.Ledger.Flags = flags;
            return result;
        }
        result.Ledger.ContactCount = contacts.Count;

        // ---- 被动通道：接触约束反力，只受物理约束，不受功率预算约束 ----
        const VelocityVector velocity{InInput.Velocity};
        ImpulseVector contactImpulse{};
        ImpulseVector contactTorque{};
        std::uint32_t applied{0U};
        std::uint32_t frictionSaturated{0U};
        std::uint32_t actuatorSaturated{0U};
        if (InInput.Frame.Traction.ContactCount == 0U)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::NoSupportFrame);
        }
        else if (!DynamicsValid)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::NoParticipants);
        }
        else
        {
            const bool HasParticipants{BuildSolveBudget(InInput, contacts, result.Budget)};
            if (!HasParticipants)
            {
                flags |= static_cast<std::uint32_t>(ContactSolveFlag::NoParticipants);
            }
        }

        // 累加顺序 = ContactBudget 的 ContactKey 升序（确定性归约）。
        PointContribution passive{};
        for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
        {
            const PointContribution point{
                SolvePassivePoint(result.Budget.Points[index], contacts, InInput, velocity, delta, mass)};
            passive.Impulse.X += point.Impulse.X;
            passive.Impulse.Y += point.Impulse.Y;
            passive.Impulse.Z += point.Impulse.Z;
            passive.Torque.X += point.Torque.X;
            passive.Torque.Y += point.Torque.Y;
            passive.Torque.Z += point.Torque.Z;
            passive.Applied += point.Applied;
            passive.FrictionSaturated += point.FrictionSaturated;
            passive.ActuatorSaturated += point.ActuatorSaturated;
        }
        contactImpulse = passive.Impulse;
        contactTorque = passive.Torque;
        applied = passive.Applied;
        frictionSaturated = passive.FrictionSaturated;
        actuatorSaturated = passive.ActuatorSaturated;

        // 两通道合成：被动约束反力不投影；JInt = JActive + JPassive 交给 StepAuthorized。
        result.JPassive = contactImpulse;
        result.Wrench.JPassive = contactImpulse;
        result.Wrench.TPassive = contactTorque;
        result.Wrench.J = ImpulseVector{active.Impulse.X + contactImpulse.X,
                                        active.Impulse.Y + contactImpulse.Y,
                                        active.Impulse.Z + contactImpulse.Z};
        result.Wrench.T = contactTorque;
        result.JInt = result.Wrench.J;
        result.Ledger.PassiveImpulse = contactImpulse;
        result.Ledger.TotalImpulse = result.JInt;
        result.Ledger.TotalTorque = contactTorque;
        if (DynamicsValid)
        {
            Cbl::Kernel::Physics::EnergyBudgetInput passiveBudget{};
            passiveBudget.Velocity = velocity;
            passiveBudget.MassKilograms = mass;
            passiveBudget.Impulse = contactImpulse;
            passiveBudget.PowerBudgetWatts = 0.0;
            passiveBudget.DeltaSeconds = delta;
            result.Ledger.PassiveEnergyDeltaJoules = Cbl::Kernel::Physics::GetEnergyDelta(passiveBudget);
        }
        result.Ledger.AppliedCount = applied;
        if (frictionSaturated > 0U)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::FrictionSaturated);
        }
        if (actuatorSaturated > 0U)
        {
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::ActuatorSaturated);
        }
        result.Ledger.FrictionSaturatedCount = frictionSaturated;
        result.Ledger.ActuatorSaturatedCount = actuatorSaturated;
        result.Ledger.Flags = flags;
        return result;
    }

    Physics::StepResult StepWithContacts(const Physics::StepInput& InStep, const ContactSolveInput& InSolve) noexcept
    {
        if (InSolve.Snapshot == nullptr)
        {
            return Physics::Step(InStep);
        }
        const ActorContacts contacts{GetActorContacts(*InSolve.Snapshot, InSolve.ActorIndex)};
        if (contacts.Count == 0U)
        {
            return Physics::Step(InStep);
        }
        ContactSolveInput input{InSolve};
        Physics::WorkingState working{InStep.Working};
        Physics::LoadFromCanonical(InStep.State, working);
        input.Velocity = VelocityVector{working.VelocityX, working.VelocityY, working.VelocityZ};
        input.Config.Budget.MassKilograms = Math::DequantizeMass(InStep.State.MassGram);
        input.Config.DeltaSeconds = Time::GetDeltaSeconds(InStep.Delta);
        input.BaseImpulse = InStep.Impulse;

        // 主动通道已在求解内投影；被动约束反力不再二次投影。
        const ContactSolveResult solved{SolveContacts(input)};
        Physics::StepInput step{InStep};
        step.Impulse = solved.JInt;
        return Physics::StepAuthorized(step);
    }
}  // namespace Cbl::Kernel::Contacts
