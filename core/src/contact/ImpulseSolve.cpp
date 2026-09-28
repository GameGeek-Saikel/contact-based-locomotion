// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseSolve.cpp
 * @brief 接触冲量求解的实现：预算 → 摩擦锥 / 执行器上限 → 能量预算投影 → 力旋量（规范 §9.9、§7.1）。
 */

#include <cbl/contact/ImpulseSolve.h>

#include <cbl/fixed/FixedMath.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/EnergyBudget.h>
#include <cbl/impulse/Integrator.h>

#include <cmath>
#include <cstdint>

namespace
{
    using Cbl::Kernel::Authority::EAuthorityError;
    using Cbl::Kernel::Authority::EvaluateGate;
    using Cbl::Kernel::Contact::ActorContacts;
    using Cbl::Kernel::Contact::BudgetPoint;
    using Cbl::Kernel::Contact::ContactCold;
    using Cbl::Kernel::Contact::ContactKey;
    using Cbl::Kernel::Contact::ContactSolveInput;
    using Cbl::Kernel::Contact::EContactSolveFlag;
    using Cbl::Kernel::Contact::ThrustLimit;
    using Cbl::Kernel::Impulse::ImpulseVector;
    using Cbl::Kernel::State::VelocityVector;

    /** Q0.15 的单位长度原始值。 */
    constexpr std::int64_t DirectionUnitRaw{32768};

    /** @return 两个键是否相等。 */
    [[nodiscard]] bool KeyEqual(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        return (InLeft.ProbeIndex == InRight.ProbeIndex) && (InLeft.PrimitiveId == InRight.PrimitiveId);
    }

    /** @return 三维模长。 */
    [[nodiscard]] double Length3(double InX, double InY, double InZ) noexcept
    {
        return std::sqrt((InX * InX) + (InY * InY) + (InZ * InZ));
    }

    /**
     * @brief 把 Q0.15 向量归一化为单位方向（整数平方根 + 舍入乘除，全程无浮点）。
     *
     * @return 非退化时为 true；零向量返回 false 且不写输出。
     */
    [[nodiscard]] bool NormalizeUnitQ15(std::int64_t InX,
                                        std::int64_t InY,
                                        std::int64_t InZ,
                                        std::int64_t& OutX,
                                        std::int64_t& OutY,
                                        std::int64_t& OutZ) noexcept
    {
        const std::uint64_t lengthSquared{static_cast<std::uint64_t>((InX * InX) + (InY * InY) + (InZ * InZ))};
        if (lengthSquared == 0U)
        {
            return false;
        }
        const std::uint64_t magnitude{Cbl::Kernel::Fixed::IntegerSqrt(lengthSquared)};
        if (magnitude == 0U)
        {
            return false;
        }
        const std::int64_t divisor{static_cast<std::int64_t>(magnitude)};
        OutX = Cbl::Kernel::Fixed::MulDivRound(InX, DirectionUnitRaw, divisor);
        OutY = Cbl::Kernel::Fixed::MulDivRound(InY, DirectionUnitRaw, divisor);
        OutZ = Cbl::Kernel::Fixed::MulDivRound(InZ, DirectionUnitRaw, divisor);
        return true;
    }

    /** @return 该 actor 段内与 @p InKey 匹配的冷区接触；找不到返回 nullptr。 */
    [[nodiscard]] const ContactCold* FindColdByKey(const ActorContacts& InContacts, const ContactKey& InKey) noexcept
    {
        for (std::uint32_t index = 0U; index < InContacts.Count; ++index)
        {
            if (KeyEqual(InContacts.Hot[index].Key, InKey))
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
     * 空授权列表表示没有已仲裁的发力权 ⇒ 全部关闭（规范 §9.10 的 @c ThrustPoint.gate）。
     */
    [[nodiscard]] bool AnyGateOpen(const ContactSolveInput& InInput) noexcept
    {
        if ((InInput.Grants == nullptr) || (InInput.GrantCount == 0U))
        {
            return false;
        }
        for (std::uint32_t index = 0U; index < InInput.GrantCount; ++index)
        {
            bool open{false};
            const EAuthorityError error{
                EvaluateGate(InInput.Grants[index], InInput.Config.ContactKind, InInput.Config.Phase, open)};
            if ((error == EAuthorityError::None) && open)
            {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief 由「投影前后」两个向量还原标量 α。
     *
     * @ref Cbl::Kernel::Impulse::ProjectEnergy 只返回 @c α·J（或 0、或原样），不暴露 α。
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

    /** @return 有理步长的实数形式；分母非正时返回 0。 */
    [[nodiscard]] double DeltaSecondsOf(const Cbl::Kernel::Time::TickDelta& InDelta) noexcept
    {
        if (InDelta.Denominator == 0U)
        {
            return 0.0;
        }
        return static_cast<double>(InDelta.Numerator) / static_cast<double>(InDelta.Denominator);
    }

    /** @return 三分量是否全部有限。 */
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
    using Cbl::Kernel::Contact::BuildContactBudget;
    using Cbl::Kernel::Contact::ContactBudgetInput;
    using Cbl::Kernel::Contact::ContactSolveResult;
    using Cbl::Kernel::Contact::DequantizeContactPosition;
    using Cbl::Kernel::Contact::DequantizeForceRaw;
    using Cbl::Kernel::Contact::DequantizeSurfaceVelocity;
    using Cbl::Kernel::Contact::GetActorContacts;
    using Cbl::Kernel::Contact::NormalQuantum;
}  // namespace

namespace Cbl::Kernel::Contact
{
    ContactSolveResult SolveContacts(const ContactSolveInput& InInput) noexcept
    {
        ContactSolveResult result{};
        std::uint32_t flags{0U};

        // 非有限输入：整条输入被拒绝并入账。主动通道置零，能量统计归 0，绝不放行到工位层。
        const bool nonFinite{HasNonFiniteSolveInput(InInput)};
        if (nonFinite)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::NonFiniteRejected);
        }

        // ---- 主动通道：来自 grant 的已仲裁冲量，按 §7.1 投影（含制动优先）----
        const bool gateOpen{AnyGateOpen(InInput)};
        if (!gateOpen)
        {
            // 门控未开：整条主动通道撤销（无授权不加速）；被动支撑反力照常。
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::GateClosed);
        }
        const double delta{InInput.Config.DeltaSeconds};
        const double mass{InInput.Config.Budget.MassKilograms};
        const bool dynamicsValid{(delta > 0.0) && std::isfinite(delta) && (mass > 0.0) && std::isfinite(mass)};
        ImpulseVector activeImpulse{};
        double alpha{(gateOpen && !nonFinite) ? 1.0 : 0.0};
        double activeEnergy{0.0};
        if (gateOpen && dynamicsValid && !nonFinite)
        {
            Cbl::Kernel::Impulse::EnergyBudgetInput activeBudget{};
            activeBudget.Velocity = InInput.Velocity;
            activeBudget.MassKilograms = mass;
            activeBudget.Impulse = InInput.BaseImpulse;
            activeBudget.PowerBudgetWatts = InInput.Config.PowerBudgetWatts;
            activeBudget.DeltaSeconds = delta;
            activeImpulse = Cbl::Kernel::Impulse::ProjectEnergy(activeBudget);
            alpha = ComputeProjectionScale(InInput.BaseImpulse, activeImpulse);
            activeEnergy = Cbl::Kernel::Impulse::GetEnergyDelta(activeBudget);
            if (alpha < 1.0)
            {
                flags |= static_cast<std::uint32_t>(EContactSolveFlag::EnergyProjected);
            }
        }
        result.JActive = activeImpulse;
        result.Wrench.JActive = activeImpulse;
        result.Ledger.ActiveImpulse = activeImpulse;
        result.Ledger.ProjectedScale = alpha;
        result.Ledger.EnergyDeltaJoules = activeEnergy;

        if (InInput.Snapshot == nullptr)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::NoContacts);
            result.Ledger.Flags = flags;
            return result;
        }
        const ActorContacts contacts{GetActorContacts(*InInput.Snapshot, InInput.ActorIndex)};
        if (contacts.Count == 0U)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::NoContacts);
            result.Ledger.Flags = flags;
            return result;
        }
        result.Ledger.ContactCount = contacts.Count;

        // ---- 被动通道：接触约束反力，只受物理约束，不受 §7.1 功率预算约束 ----
        const VelocityVector velocity{InInput.Velocity};
        ImpulseVector contactImpulse{};
        ImpulseVector contactTorque{};
        std::uint32_t applied{0U};
        std::uint32_t frictionSaturated{0U};
        std::uint32_t actuatorSaturated{0U};
        if (InInput.Frame.Traction.ContactCount == 0U)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::NoSupportFrame);
        }
        else if (!dynamicsValid)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::NoParticipants);
        }
        else
        {
            ContactBudgetInput budgetInput{};
            budgetInput.Current = contacts;
            if (InInput.PreviousSnapshot != nullptr)
            {
                budgetInput.Previous = GetActorContacts(*InInput.PreviousSnapshot, InInput.PreviousActorIndex);
            }
            budgetInput.Policy = InInput.Support;
            budgetInput.Context = InInput.Context;
            budgetInput.Config = InInput.Config.Budget;
            const bool hasParticipants{BuildContactBudget(budgetInput, result.Budget)};
            if (!hasParticipants)
            {
                flags |= static_cast<std::uint32_t>(EContactSolveFlag::NoParticipants);
            }
        }

        // 累加顺序 = ContactBudget 的 ContactKey 升序（规范 §9.9 的确定性归约）。
        for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
        {
            const BudgetPoint& point{result.Budget.Points[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }

            std::int64_t normalX{point.NormalX};
            std::int64_t normalY{point.NormalY};
            std::int64_t normalZ{point.NormalZ};
            if (!NormalizeUnitQ15(normalX, normalY, normalZ, normalX, normalY, normalZ))
            {
                normalX = DirectionUnitRaw;
                normalY = 0;
                normalZ = 0;
            }
            const double unitX{static_cast<double>(normalX) * NormalQuantum};
            const double unitY{static_cast<double>(normalY) * NormalQuantum};
            const double unitZ{static_cast<double>(normalZ) * NormalQuantum};

            const double armX{DequantizeContactPosition(point.PointX) - InInput.Config.ComX};
            const double armY{DequantizeContactPosition(point.PointY) - InInput.Config.ComY};
            const double armZ{DequantizeContactPosition(point.PointZ) - InInput.Config.ComZ};

            double surfaceX{0.0};
            double surfaceY{0.0};
            double surfaceZ{0.0};
            const ContactCold* cold{FindColdByKey(contacts, point.Key)};
            if (cold != nullptr)
            {
                surfaceX = DequantizeSurfaceVelocity(cold->SurfaceVelocityX);
                surfaceY = DequantizeSurfaceVelocity(cold->SurfaceVelocityY);
                surfaceZ = DequantizeSurfaceVelocity(cold->SurfaceVelocityZ);
            }

            const double maxForce{MaxForceFor(InInput, point.Key.ProbeIndex)};
            const bool capped{(maxForce > 0.0) && std::isfinite(maxForce)};
            const double capImpulse{capped ? (maxForce * delta) : 0.0};
            bool hitActuator{false};

            // 法向冲量：N_k·dt，再受执行器上限。
            double normalImpulse{DequantizeForceRaw(point.NormalForceRaw) * delta};
            if (normalImpulse < 0.0)
            {
                normalImpulse = 0.0;
            }
            if (capped && (normalImpulse > capImpulse))
            {
                normalImpulse = capImpulse;
                hitActuator = true;
            }

            // 切向：相对速度（角色速度 − 表面速度）的切向分量，摩擦把它压到 0，受锥限制。
            const double relativeX{velocity.X - surfaceX};
            const double relativeY{velocity.Y - surfaceY};
            const double relativeZ{velocity.Z - surfaceZ};
            const double relativeNormal{(relativeX * unitX) + (relativeY * unitY) + (relativeZ * unitZ)};
            const double tangentX{relativeX - (relativeNormal * unitX)};
            const double tangentY{relativeY - (relativeNormal * unitY)};
            const double tangentZ{relativeZ - (relativeNormal * unitZ)};
            const double tangentSpeed{Length3(tangentX, tangentY, tangentZ)};

            const double friction{static_cast<double>(point.FrictionRaw) * NormalQuantum};
            const double coneLimit{friction * normalImpulse};
            double tangentImpulse{0.0};
            if (tangentSpeed > 0.0)
            {
                const double desired{mass * tangentSpeed};
                if (desired > coneLimit)
                {
                    tangentImpulse = coneLimit;
                    ++frictionSaturated;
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

            if (capped)
            {
                const double magnitude{Length3(impulseX, impulseY, impulseZ)};
                if (magnitude > capImpulse)
                {
                    const double scale{(capImpulse > 0.0) ? (capImpulse / magnitude) : 0.0};
                    impulseX *= scale;
                    impulseY *= scale;
                    impulseZ *= scale;
                    hitActuator = true;
                }
            }
            if (hitActuator)
            {
                ++actuatorSaturated;
            }
            if ((normalImpulse > 0.0) || (tangentImpulse > 0.0))
            {
                ++applied;
            }

            contactImpulse.X += impulseX;
            contactImpulse.Y += impulseY;
            contactImpulse.Z += impulseZ;
            contactTorque.X += (armY * impulseZ) - (armZ * impulseY);
            contactTorque.Y += (armZ * impulseX) - (armX * impulseZ);
            contactTorque.Z += (armX * impulseY) - (armY * impulseX);
        }

        // 两通道合成：被动约束反力不投影；JInt = JActive + JPassive 交给 StepAuthorized。
        result.JPassive = contactImpulse;
        result.Wrench.JPassive = contactImpulse;
        result.Wrench.TPassive = contactTorque;
        result.Wrench.J = ImpulseVector{
            activeImpulse.X + contactImpulse.X, activeImpulse.Y + contactImpulse.Y, activeImpulse.Z + contactImpulse.Z};
        result.Wrench.T = contactTorque;
        result.JInt = result.Wrench.J;
        result.Ledger.PassiveImpulse = contactImpulse;
        result.Ledger.TotalImpulse = result.JInt;
        result.Ledger.TotalTorque = contactTorque;
        if (dynamicsValid)
        {
            Cbl::Kernel::Impulse::EnergyBudgetInput passiveBudget{};
            passiveBudget.Velocity = velocity;
            passiveBudget.MassKilograms = mass;
            passiveBudget.Impulse = contactImpulse;
            passiveBudget.PowerBudgetWatts = 0.0;
            passiveBudget.DeltaSeconds = delta;
            result.Ledger.PassiveEnergyDeltaJoules = Cbl::Kernel::Impulse::GetEnergyDelta(passiveBudget);
        }
        result.Ledger.AppliedCount = applied;
        if (frictionSaturated > 0U)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::FrictionSaturated);
        }
        if (actuatorSaturated > 0U)
        {
            flags |= static_cast<std::uint32_t>(EContactSolveFlag::ActuatorSaturated);
        }
        result.Ledger.FrictionSaturatedCount = frictionSaturated;
        result.Ledger.ActuatorSaturatedCount = actuatorSaturated;
        result.Ledger.Flags = flags;
        return result;
    }

    Impulse::StepResult StepWithContacts(const Impulse::StepInput& InStep, const ContactSolveInput& InSolve) noexcept
    {
        if (InSolve.Snapshot == nullptr)
        {
            return Impulse::Step(InStep);
        }
        const ActorContacts contacts{GetActorContacts(*InSolve.Snapshot, InSolve.ActorIndex)};
        if (contacts.Count == 0U)
        {
            return Impulse::Step(InStep);
        }
        ContactSolveInput input{InSolve};
        Numeric::WorkingState working{InStep.Working};
        Impulse::LoadFromCanonical(InStep.State, working);
        input.Velocity = VelocityVector{working.VelocityX, working.VelocityY, working.VelocityZ};
        input.Config.Budget.MassKilograms = Fixed::DequantizeMass(InStep.State.MassGram);
        input.Config.DeltaSeconds = DeltaSecondsOf(InStep.Delta);
        input.BaseImpulse = InStep.Impulse;

        // 主动通道已在求解内按 §7.1 投影；被动约束反力不再二次投影。
        const ContactSolveResult solved{SolveContacts(input)};
        Impulse::StepInput step{InStep};
        step.Impulse = solved.JInt;
        return Impulse::StepAuthorized(step);
    }
}  // namespace Cbl::Kernel::Contact
