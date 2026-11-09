// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.cpp
 * @brief 接触冲量求解的实现：预算 → 摩擦锥 / 执行器上限 → 能量预算投影 → 力旋量。
 */

#include <Cbl/Core/Contacts/Solve.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Core/Contacts/Equilibrium.h>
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
                EvaluateGate(InInput.Grants[index], InInput.Config.Kind, InInput.Config.Phase, Open)};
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
     * 统一接触法则：@c J_d = min(J_hold + m·max(0, −v_d), cap_d)，法向与切向**同形**——
     * 法向 @c J_hold = N_k·dt、容量是执行器上限；切向 @c J_hold = 0、容量是摩擦锥 @c |J_t| ≤ μ·J_n。
     * 法向的入射动量按静力预算份额分摊（@p InTotalNormalImpulse 是参与点的 @c Σ j_n），
     * **分离（v_n ≥ 0）时不吸收**：接触只能推、不能拉。力矩按 @c r × J 累积；不参与的点返回全零。
     *
     * **切向容量要扣掉主动通道本步已消耗的牵引**（规范 §9.4 的消耗源第 1 项 @c m·a_requested、
     * §9.6 的牵引混合）：主动通道是本步真正在做功的驱动，被动摩擦只能使用**剩余**的地面反力预算。
     * 旧实现让被动摩擦按整条摩擦锥 @c μ·N·dt 抵消相对切向速度，把主动通道刚加的切向速度整条吃掉，
     * 于是驱动永远起不来（实测主动 4.21 vs 被动 14.56 kg·m/s）。这里把 @p InActiveImpulse 投到该点
     * 切平面，再按本点静力摩擦容量占全部参与点容量之比分摊，从锥容量里扣掉、下限 0。
     * 之所以不用 @c ContactBudget::Traction::RemainingRaw：那是**全角色**总量、且按 @c a_requested
     * 记账而不是按本步**实际投影后**的主动冲量，无法逐点扣减；逐点分摊的总量恰好等于实际主动切向冲量。
     *
     * @param InActiveImpulse 本步主动通道**投影后**的冲量（kg·m/s），已降为零时本参数为零向量。
     * @param InTotalStaticConeImpulse 全部参与点的静力摩擦锥总量 @c Σ μ_k·N_k·dt（kg·m/s）；
     *        非正时不做扣减（此时被动锥本来也是 0）。
     */
    [[nodiscard]] PointContribution SolvePassivePoint(const BudgetPoint& InPoint,
                                                      const ActorContacts& InContacts,
                                                      const ContactSolveInput& InInput,
                                                      const VelocityVector& InVelocity,
                                                      double InDelta,
                                                      double InMass,
                                                      double InTotalNormalImpulse,
                                                      const ImpulseVector& InActiveImpulse,
                                                      double InTotalStaticConeImpulse,
                                                      double InGeometryCount,
                                                      double InStaticNormalForceNewtons) noexcept
    {
        PointContribution contribution{};
        // **几何有效的点也要解**（第 5 项）：它们不发静力，但要**分摊落地入射动量**，否则动量全压在那一个
        // 已确认的点上，单点冲量产生力矩把身体掀起来（实测台阶侧移是 8 步一循环的"单点落地小跳"）。
        if ((InPoint.GateOpen == 0U) && (InPoint.GeometryValid == 0U))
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

        const double relativeX{InVelocity.X - surfaceX};
        const double relativeY{InVelocity.Y - surfaceY};
        const double relativeZ{InVelocity.Z - surfaceZ};
        const double relativeNormal{(relativeX * unitX) + (relativeY * unitY) + (relativeZ * unitZ)};

        const double maxForce{MaxForceFor(InInput, InPoint.Key.ProbeIndex)};
        const bool Capped{(maxForce > 0.0) && std::isfinite(maxForce)};
        const double capImpulse{Capped ? (maxForce * InDelta) : 0.0};
        bool HitActuator{false};

        // 统一接触法则：两个方向**同形**——容量受限地抵消相对速度，外加静力托底。
        //     J_d = min( J_hold + m·max(0, −v_d) , cap_d )
        //     法向：J_hold = N_k·dt（托住重力）  cap = 执行器上限·dt
        //     切向：J_hold = 0（静止不需要摩擦）  cap = μ·J_n（摩擦锥）
        // 法向曾经缺 m·max(0, −v_n) 这一项，于是接触层**只能**抵消本 step 的重力增量，
        // 结构上永远吸收不了落地的法向动量（0.817 m/s 要 65.4 N·s，而 j_n 只有 m·g·dt = 13.08 N·s）。
        // 静力托底部分（N_k·dt）单独留一份：摩擦锥的**分摊分母**必须与它同口径；落地的入射动量吸收
        // 项（下面加的 m·|v_n| 份额）不属于静力牵引预算，不参与主动消耗的分摊。
        // 静力托底只来自**已确认**的点；几何有效但未确认的点发不了静力（N_k = 0）。
        // 用未量化的法向力：力量子 1/1024 N 的舍入残差若进入速度，会对轻角色累积成可测漂移。
        // NormalForceRaw 仍由预算层输出，供宿主诊断与回放；它不参与本步的物理演算。
        double staticNormalImpulse{(InPoint.GateOpen != 0U) ? (std::max(0.0, InStaticNormalForceNewtons) * InDelta)
                                                            : 0.0};
        if (staticNormalImpulse < 0.0)
        {
            staticNormalImpulse = 0.0;
        }
        double normalImpulse{staticNormalImpulse};
        if ((relativeNormal < 0.0) && (InGeometryCount > 0.0))
        {
            // **落地入射动量按几何接触点等分**（第 5 项）：Σ 分摊量仍恒等于 m·|v_n|（与预算模型无关），
            // 但不再集中在"恰好先满足两帧确认"的那一个点上。等分而不是按 N_k 分摊，是因为未确认的点
            // N_k = 0，按 N_k 分摊会把份额全推给已确认点——那正是要修的病。
            const double share{1.0 / InGeometryCount};
            normalImpulse += share * InMass * (-relativeNormal);
        }
        if (Capped && (normalImpulse > capImpulse))
        {
            normalImpulse = capImpulse;
            HitActuator = true;
        }

        // 本步**重力在切平面上的增量**必须计入摩擦目标（ContractGaps 第 43 条）。
        // @c InVelocity 是**步首（重力之前）**的速度，所以旧目标 @c m·v_t 只抵消上一步累积的切向增量、
        // 永远漏掉当前步的 @c m·g·sinθ·dt：切向速度因此稳定停在 @c g·sinθ·dt 量级、永不归零（溜坡），
        // 且摩擦的法向分量与只有 @c m·g·cosθ 的托底叠加后竖直账不平（缓慢抬高）。
        // 重力沿内核 −Z：其切向分量 = @c g·dt·(n_z·n − ẑ)；把目标补上它以后，@c μ ≥ tanθ 时
        // 端态切向速度恰好归零，摩擦锥判据也回到规范 §9.4 的 @c tanθ ≤ μ。
        const double gravityStep{InInput.Config.Budget.Gravity * InDelta};
        const double gravityTangentX{gravityStep * unitZ * unitX};
        const double gravityTangentY{gravityStep * unitZ * unitY};
        const double gravityTangentZ{gravityStep * ((unitZ * unitZ) - 1.0)};
        const double tangentX{relativeX - (relativeNormal * unitX) + gravityTangentX};
        const double tangentY{relativeY - (relativeNormal * unitY) + gravityTangentY};
        const double tangentZ{relativeZ - (relativeNormal * unitZ) + gravityTangentZ};
        const double tangentSpeed{Length3(tangentX, tangentY, tangentZ)};

        const double friction{static_cast<double>(InPoint.FrictionRaw) * NormalQuantum};
        double coneLimit{friction * normalImpulse};
        // **能力 C2（规范 §6.1 各向异性摩擦）**：μ₂ 非 0 且主轴给定时，锥是**椭圆锥**
        //     (J₁/μ₁)² + (J₂/μ₂)² ≤ N²
        // 沿摩擦要抵消的方向 t̂（分量 c = t̂·ê₁、s = t̂·ê₂）的容量是
        //     μ_eff = 1 / √((c/μ₁)² + (s/μ₂)²)   ⇒   coneLimit = N / √((c/μ₁)² + (s/μ₂)²)
        // μ₂ = 0（默认）或主轴退化时保留上面的圆容量，因此既有配置**逐位不变**。
        if ((InPoint.FrictionSecondaryRaw != 0U) && (tangentSpeed > 0.0) &&
            ((InPoint.GrainAxisX != 0) || (InPoint.GrainAxisY != 0) || (InPoint.GrainAxisZ != 0)))
        {
            const double friction2{static_cast<double>(InPoint.FrictionSecondaryRaw) * NormalQuantum};
            const double axisX{static_cast<double>(InPoint.GrainAxisX)};
            const double axisY{static_cast<double>(InPoint.GrainAxisY)};
            const double axisZ{static_cast<double>(InPoint.GrainAxisZ)};
            // 主轴投影到切平面（去掉法向分量）再归一化。
            const double axisDotNormal{(axisX * unitX) + (axisY * unitY) + (axisZ * unitZ)};
            double e1X{axisX - (axisDotNormal * unitX)};
            double e1Y{axisY - (axisDotNormal * unitY)};
            double e1Z{axisZ - (axisDotNormal * unitZ)};
            const double e1Length{Length3(e1X, e1Y, e1Z)};
            if ((e1Length > 1.0e-9) && (friction > 0.0) && (friction2 > 0.0))
            {
                e1X /= e1Length;
                e1Y /= e1Length;
                e1Z /= e1Length;
                const double inverseTangent{1.0 / tangentSpeed};
                const double cosine{(tangentX * inverseTangent * e1X) + (tangentY * inverseTangent * e1Y) +
                                    (tangentZ * inverseTangent * e1Z)};
                const double cosineSquared{cosine * cosine};
                const double sineSquared{1.0 - cosineSquared};  // 两单位向量 ⇒ s² = 1 − c²
                const double inverseMu{
                    std::sqrt((cosineSquared / (friction * friction)) + (sineSquared / (friction2 * friction2)))};
                if (inverseMu > 0.0)
                {
                    coneLimit = normalImpulse / inverseMu;
                }
            }
        }
        // 扣除主动通道本步已消耗的切向牵引（函数头注释；规范 §9.4 消耗源第 1 项、§9.6 牵引混合）：
        // 把**投影后**的主动冲量投到该点切平面，再按本点静力摩擦容量占全部参与点容量之比分摊。
        // Σ 分摊量 = |A_t|，因此扣减与接触点数、法线朝向无关，只由实际主动冲量决定。
        if ((InTotalStaticConeImpulse > 0.0) && (staticNormalImpulse > 0.0))
        {
            const double activeAlongNormal{(InActiveImpulse.X * unitX) + (InActiveImpulse.Y * unitY) +
                                           (InActiveImpulse.Z * unitZ)};
            const double activeTangentX{InActiveImpulse.X - (activeAlongNormal * unitX)};
            const double activeTangentY{InActiveImpulse.Y - (activeAlongNormal * unitY)};
            const double activeTangentZ{InActiveImpulse.Z - (activeAlongNormal * unitZ)};
            const double activeTangential{Length3(activeTangentX, activeTangentY, activeTangentZ)};
            if (activeTangential > 0.0)
            {
                const double staticCone{friction * staticNormalImpulse};
                const double share{staticCone / InTotalStaticConeImpulse};
                coneLimit -= activeTangential * share;
                if (coneLimit < 0.0)
                {
                    coneLimit = 0.0;
                }
            }
        }
        double tangentImpulse{0.0};
        if (tangentSpeed > 0.0)
        {
            // 切向目标 = **该点的份额质量** × 切向速度。份额取该点静力法向冲量占全部参与点的比例，
            // 与法向入射项 @c m·max(0,−v_n) 的分摊同一口径。
            //
            // 旧实现用**整个角色的质量**：C > 1 时 Σ 各点目标被放大约 C 倍。高速段被摩擦锥盖住看不出
            // 来；低速段则**过冲**——本步把速度冲过零、下一步反向再冲，形成 1–2 个速度量子的极限环，
            // 永远停不到 0。按份额分摊后 Σ 各点切向冲量恰好抵消切向动量 @c m·v_t。
            const double massShare{(InTotalNormalImpulse > 0.0) ? (staticNormalImpulse / InTotalNormalImpulse) : 0.0};
            const double desired{InMass * massShare * tangentSpeed};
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

        // 能力 C1：吸附档的反作用沿 **−n**（法线背向 up，指向子体；托住天花板下的身体要往 +up 推）。
        // 默认档 normalSign = +1，与旧行为**逐位相同**。
        const double normalSign{(InInput.Support.Reaction == Cbl::Kernel::Contacts::SupportReaction::Attract) ? -1.0
                                                                                                              : 1.0};

        // ===== 规范 §9.4 统一接触法则（契约开关 @c SupportPolicy::NormalFromKinematics）=====
        //
        // 默认 0 = 旧口径（法向 = 预算份额 m·g·cosθ），**逐位不变**。
        // 置 1 时法向由**竖直恒等式**反解，与切向同源：
        //     normalSign·λ_k·n_z + β_k,z = m_k·(g·dt − v_z)
        // 其中 β_k,z 是切向分量的竖直分量、v_z 是**刚体自身**的竖直速度（不含表面速度：移动平台的
        // 竖直速度由摩擦的切向通道承载，不该进竖直托底）。
        //
        // 为何必需：静止在斜面上时竖直账靠摩擦的竖直分量偶然闭合（法向竖直 m·g·cos²θ·dt = 12.687
        // 加上摩擦朝上坡的 +0.388 = 13.075 ✓）；一旦移动，摩擦转去抵抗运动、竖直分量改变，而法向被
        // 写死 ⇒ 等高线移动缺 0.225（身体每步下陷，累积到 1.81 m/s 后被吸收项以 144.93 = 11 倍体重
        // 回顶 ⇒ 弹飞 ⇒ 自由落体 ⇒ 循环），上坡移动多 0.112（缓慢起漂）。本式让竖直账在移动时也自洽。
        bool kinematicCorrected{false};
        if ((InInput.Support.NormalFromKinematics != 0U) && (unitZ > 0.0) && (InMass > 0.0) &&
            (InTotalNormalImpulse > 0.0) && (staticNormalImpulse > 0.0))
        {
            kinematicCorrected = true;
            const double kinematicLoadShare{staticNormalImpulse / InTotalNormalImpulse};
            const double frictionZ{(tangentSpeed > 0.0) ? (-(tangentImpulse / tangentSpeed) * tangentZ) : 0.0};
            const double wanted{(InMass * kinematicLoadShare * (gravityStep - InVelocity.Z)) - frictionZ};
            const double corrected{wanted / (normalSign * unitZ)};
            if (corrected < 0.0)
            {
                normalImpulse = 0.0;
            }
            else if (Capped && (corrected > capImpulse))
            {
                normalImpulse = capImpulse;
                HitActuator = true;
            }
            else
            {
                normalImpulse = corrected;
            }
        }

        // 运动学法向会在上面按竖直恒等式**改写**法向，而切向容量是按改写前的法向
        // (coneLimit = μ·normalImpulse) 定的：改写把法向压到 0 时，残余切向冲量会让
        // |Jt| > μ·Jn，违反被动通道的摩擦锥契约。改写后按新法向重新夹一次。
        if (kinematicCorrected && (tangentImpulse > 0.0))
        {
            const double coneAfterCorrection{friction * normalImpulse};
            if (tangentImpulse > coneAfterCorrection)
            {
                // 不再 ++contribution.FrictionSaturated：上面的按份额钳位已经计过一次，
                // 同一个接触点被计两次会让 Ledger.FrictionSaturatedCount 大于参与数。
                tangentImpulse = coneAfterCorrection;
            }
        }

        double impulseX{normalSign * normalImpulse * unitX};
        double impulseY{normalSign * normalImpulse * unitY};
        double impulseZ{normalSign * normalImpulse * unitZ};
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
    static ContactSolveResult SolveContactsInternal(const ContactSolveInput& InInput,
                                                    const ChannelImpulse* InChannels,
                                                    std::uint32_t InChannelCount) noexcept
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

        // **几何接触点数**（第 5 项）：落地入射动量按它等分，而不是按"已确认点"的 N_k 分摊。
        // QP 档同样要用它补入射吸收，因此提到分档之前算。
        double geometryCount{0.0};
        for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
        {
            if (result.Budget.Points[index].GeometryValid != 0U)
            {
                geometryCount += 1.0;
            }
        }

        // Stage A opt-in: 静力均衡 QP。它直接满足合力/合力矩平衡与摩擦锥，替代逐点静力份额。
        //
        // 静力以外的项由本层补齐：QP 的目标与速度无关，**结构上不可能**吸收入射动量，落地时
        // 只剩下 m·g·dt 的托底（实测 v_z = −5 m/s 时 Jz 13.08，而统一法则要 413.08）。因此逐点
        // 在 QP 静力冲量之外再加一份按几何接触点等分的 m·max(0, −v_n)，与 SolvePassivePoint 的
        // 第 5 项同一口径；速度为零时该项恒零，静力平衡与力矩平衡因此**逐位不变**。
        // 切向的相对速度修正仍不在此路径（它需要与 QP 的静力摩擦统一验收），见 Docs/Research/。
        if ((result.Budget.Model == BudgetModel::Equilibrium) && (result.Budget.ParticipantCount > 0U))
        {
            ContactEquilibriumInput equilibrium{};
            equilibrium.Points = result.Budget.Points;
            equilibrium.PointCount = result.Budget.PointCount;
            equilibrium.ComX = InInput.Config.ComX;
            equilibrium.ComY = InInput.Config.ComY;
            equilibrium.ComZ = InInput.Config.ComZ;
            equilibrium.MassKilograms = mass;
            equilibrium.Gravity = InInput.Config.Budget.Gravity;
            equilibrium.UpX = static_cast<double>(InInput.Context.UpX);
            equilibrium.UpY = static_cast<double>(InInput.Context.UpY);
            equilibrium.UpZ = static_cast<double>(InInput.Context.UpZ);
            const ContactEquilibriumResult balanced{SolveContactEquilibrium(equilibrium)};
            const bool Failed{HasEquilibriumFlag(balanced.Flags, EquilibriumFlag::NoContacts) ||
                              HasEquilibriumFlag(balanced.Flags, EquilibriumFlag::NonFinite) ||
                              HasEquilibriumFlag(balanced.Flags, EquilibriumFlag::NotConverged) ||
                              HasEquilibriumFlag(balanced.Flags, EquilibriumFlag::Infeasible)};
            if (!Failed)
            {
                ImpulseVector passive{};
                ImpulseVector torque{};
                std::uint32_t usedPoints{0U};
                // QP 分配的是**静力**载荷，没有任何执行器上限概念；这里把逐点冲量
                // 按 MaxForceFor 夹一遍，否则 Equilibrium 档会绕过 Solve.h 承诺的
                // 被动力上限（逐点夹紧，账本仍按实际施加值累计）。
                std::uint32_t equilibriumSaturated{0U};
                for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
                {
                    const BudgetPoint& point{result.Budget.Points[index]};
                    if (point.GateOpen == 0U)
                    {
                        continue;
                    }

                    const double nx{static_cast<double>(point.NormalX) * NormalQuantum};
                    const double ny{static_cast<double>(point.NormalY) * NormalQuantum};
                    const double nz{static_cast<double>(point.NormalZ) * NormalQuantum};
                    const double normalLength{std::sqrt((nx * nx) + (ny * ny) + (nz * nz))};
                    if (!(normalLength > 0.0))
                    {
                        continue;
                    }
                    const double scale{1.0 / normalLength};
                    const double unitX{nx * scale};
                    const double unitY{ny * scale};
                    const double unitZ{nz * scale};

                    // 入射吸收：速度相关的法向项，按几何接触点等分。
                    double absorb{0.0};
                    const double normalVelocity{(velocity.X * unitX) + (velocity.Y * unitY) + (velocity.Z * unitZ)};
                    if ((normalVelocity < 0.0) && (geometryCount > 0.0))
                    {
                        absorb = (mass * (-normalVelocity)) / geometryCount;
                    }

                    const double impulseX{((balanced.NormalForce[index] * unitX) + balanced.FrictionForceX[index]) *
                                              delta +
                                          (absorb * unitX)};
                    const double impulseY{((balanced.NormalForce[index] * unitY) + balanced.FrictionForceY[index]) *
                                              delta +
                                          (absorb * unitY)};
                    const double impulseZ{((balanced.NormalForce[index] * unitZ) + balanced.FrictionForceZ[index]) *
                                              delta +
                                          (absorb * unitZ)};
                    double cappedX{impulseX};
                    double cappedY{impulseY};
                    double cappedZ{impulseZ};
                    const double maxForce{MaxForceFor(InInput, point.Key.ProbeIndex)};
                    if ((maxForce > 0.0) && std::isfinite(maxForce))
                    {
                        const double capImpulse{maxForce * delta};
                        const double magnitude{
                            std::sqrt((impulseX * impulseX) + (impulseY * impulseY) + (impulseZ * impulseZ))};
                        if ((capImpulse > 0.0) && std::isfinite(magnitude) && (magnitude > capImpulse))
                        {
                            const double capScale{capImpulse / magnitude};
                            cappedX *= capScale;
                            cappedY *= capScale;
                            cappedZ *= capScale;
                            ++equilibriumSaturated;
                        }
                    }
                    passive.X += cappedX;
                    passive.Y += cappedY;
                    passive.Z += cappedZ;

                    const double armX{DequantizeContactPosition(point.PointX) - InInput.Config.ComX};
                    const double armY{DequantizeContactPosition(point.PointY) - InInput.Config.ComY};
                    const double armZ{DequantizeContactPosition(point.PointZ) - InInput.Config.ComZ};
                    torque.X += (armY * cappedZ) - (armZ * cappedY);
                    torque.Y += (armZ * cappedX) - (armX * cappedZ);
                    torque.Z += (armX * cappedY) - (armY * cappedX);
                    if ((std::fabs(cappedX) + std::fabs(cappedY) + std::fabs(cappedZ)) > 0.0)
                    {
                        ++usedPoints;
                    }
                }

                result.JPassive = passive;
                result.Wrench.JPassive = passive;
                result.Wrench.TPassive = torque;
                result.Wrench.J = ImpulseVector{
                    active.Impulse.X + passive.X, active.Impulse.Y + passive.Y, active.Impulse.Z + passive.Z};
                result.Wrench.T = torque;
                result.JInt = result.Wrench.J;
                result.Ledger.PassiveImpulse = passive;
                result.Ledger.TotalImpulse = result.JInt;
                result.Ledger.TotalTorque = torque;
                result.Ledger.AppliedCount = usedPoints;
                EnergyBudgetInput passiveEnergy{};
                passiveEnergy.Velocity = velocity;
                passiveEnergy.MassKilograms = mass;
                passiveEnergy.Impulse = passive;
                passiveEnergy.PowerBudgetWatts = 0.0;
                passiveEnergy.DeltaSeconds = delta;
                result.Ledger.PassiveEnergyDeltaJoules = GetEnergyDelta(passiveEnergy);
                if (equilibriumSaturated > 0U)
                {
                    flags |= static_cast<std::uint32_t>(ContactSolveFlag::ActuatorSaturated);
                    result.Ledger.ActuatorSaturatedCount = equilibriumSaturated;
                }
                flags |= static_cast<std::uint32_t>(ContactSolveFlag::EquilibriumActive);
                result.Ledger.Flags = flags;
                return result;
            }
            flags |= static_cast<std::uint32_t>(ContactSolveFlag::EquilibriumFallback);
        }
        // 法向"抵消入射动量"项按各点的静力预算份额分摊，因此先统计参与点的 Σ j_n。
        // 用 Σ 做分母（而不是假设 ΣN = m·g）⇒ 与预算模型无关。
        // 同时统计全部参与点的**静力摩擦锥总量** @c Σ μ_k·N_k·dt：SolvePassivePoint 用它把主动通道
        // 本步消耗的切向牵引按点分摊扣减（规范 §9.4 / §9.6），分母与逐点口径必须来自同一行数据。
        double totalNormalImpulse{0.0};
        double totalStaticConeImpulse{0.0};
        double normalForces[Cbl::Kernel::Contacts::MaxBudgetPoints]{};
        const bool bidirectional{InInput.Support.Reaction == Cbl::Kernel::Contacts::SupportReaction::Attract};
        for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
        {
            const BudgetPoint& point{result.Budget.Points[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }
            const double normalForce{ComputeNormalLoadNewtons(point,
                                                              InInput.Context,
                                                              mass,
                                                              InInput.Config.Budget.Gravity,
                                                              result.Budget.ParticipantCount,
                                                              bidirectional)};
            normalForces[index] = normalForce;
            const double impulse{normalForce * delta};
            if (impulse > 0.0)
            {
                totalNormalImpulse += impulse;
                // 各向异性点时用 max(μ₁, μ₂) 作为**方向无关的上界**（保守）；各向同性点 max == μ₁，
                // 因此既有配置的这处分摊分母**逐位不变**。
                const double mu1{static_cast<double>(point.FrictionRaw) * NormalQuantum};
                const double mu2{static_cast<double>(point.FrictionSecondaryRaw) * NormalQuantum};
                totalStaticConeImpulse += ((mu2 > mu1) ? mu2 : mu1) * impulse;
            }
        }

        // **第 5 项竖直闭合**（两遍）：第一遍按预算解出各点冲量，量出「法向竖直分量」与「摩擦竖直
        // 分量」；若两者之和偏离体重需求 @c m·g·dt，第二遍把**法向**整体缩放一次补齐。
        //
        // 为什么需要：预算把每点法向固定为 @c m·g·cosθ 的份额，摩擦再加在其上。摩擦在切平面内、自带
        // 竖直分量——静止在斜面上时它朝上托住身体（竖直账恰好闭合），移动上坡时它改为抵抗运动、朝下坡
        // 压，竖直账就欠了。实测台阶/斜面侧移 `JPassive.Z` = 13.19（需求 13.08）⇒ 每步多 0.11 kg·m/s，
        // 以 ≈0.09 m/s² 缓慢把身体抬到腿够不到支撑（IK 可达 1.097）⇒ 脚悬空 ⇒ 自由落体。
        //
        // 平地上摩擦竖直分量恒为 0 ⇒ 缩放因子恒为 1 ⇒ **逐位不变**；斜面静止时摩擦恰为 m·g·sinθ，
        // 因子 ≈1.0004，与既有行为一致。
        // 累加顺序 = ContactBudget 的 ContactKey 升序（确定性归约）。
        PointContribution passive{};
        for (std::uint32_t index = 0U; index < result.Budget.PointCount; ++index)
        {
            PointContribution point{SolvePassivePoint(result.Budget.Points[index],
                                                      contacts,
                                                      InInput,
                                                      velocity,
                                                      delta,
                                                      mass,
                                                      totalNormalImpulse,
                                                      active.Impulse,
                                                      totalStaticConeImpulse,
                                                      geometryCount,
                                                      normalForces[index])};
            // 非有限输入（例如 NaN 速度）会让被动通道解出 NaN 冲量；入口虽然已置
            // NonFiniteRejected，但没有任何一处把它当成闸门。这里逐点兜底：非有限的
            // 贡献整点丢弃，绝不进账本。
            if (!std::isfinite(point.Impulse.X) || !std::isfinite(point.Impulse.Y) || !std::isfinite(point.Impulse.Z) ||
                !std::isfinite(point.Torque.X) || !std::isfinite(point.Torque.Y) || !std::isfinite(point.Torque.Z))
            {
                point = PointContribution{};
                flags |= static_cast<std::uint32_t>(ContactSolveFlag::NonFiniteRejected);
            }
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

        // 5.4b 锚点驱动：逐通道主动冲量施加在该探针的接触点（锚点）上，产生绕质心的
        // 主动力矩 Σ r_k × J_k。通道力差因此会变成偏航力矩（S4），而不是全部压在质心。
        ImpulseVector activeTorque{};
        if ((InChannels != nullptr) && (InChannelCount > 0U) && (result.Budget.PointCount > 0U))
        {
            for (std::uint32_t channelIndex{0U}; channelIndex < InChannelCount; ++channelIndex)
            {
                const ChannelImpulse& channel{InChannels[channelIndex]};
                for (std::uint32_t index{0U}; index < result.Budget.PointCount; ++index)
                {
                    const BudgetPoint& point{result.Budget.Points[index]};
                    if ((point.GateOpen == 0U) || (point.Key.ProbeIndex != channel.ProbeIndex))
                    {
                        continue;
                    }
                    const double rx{DequantizeContactPosition(point.PointX) - InInput.Config.ComX};
                    const double ry{DequantizeContactPosition(point.PointY) - InInput.Config.ComY};
                    const double rz{DequantizeContactPosition(point.PointZ) - InInput.Config.ComZ};
                    const double jx{channel.Impulse.X * active.Alpha};
                    const double jy{channel.Impulse.Y * active.Alpha};
                    const double jz{channel.Impulse.Z * active.Alpha};
                    activeTorque.X += (ry * jz) - (rz * jy);
                    activeTorque.Y += (rz * jx) - (rx * jz);
                    activeTorque.Z += (rx * jy) - (ry * jx);
                    break;
                }
            }
        }

        // 两通道合成：被动约束反力不投影；JInt = JActive + JPassive 交给 StepAuthorized。
        result.JPassive = contactImpulse;
        result.Wrench.JPassive = contactImpulse;
        result.Wrench.TPassive = contactTorque;
        result.Wrench.TActive = activeTorque;
        result.Wrench.J = ImpulseVector{active.Impulse.X + contactImpulse.X,
                                        active.Impulse.Y + contactImpulse.Y,
                                        active.Impulse.Z + contactImpulse.Z};
        result.Wrench.T = ImpulseVector{
            activeTorque.X + contactTorque.X, activeTorque.Y + contactTorque.Y, activeTorque.Z + contactTorque.Z};
        result.JInt = result.Wrench.J;
        result.Ledger.PassiveImpulse = contactImpulse;
        result.Ledger.TotalImpulse = result.JInt;
        result.Ledger.TotalTorque = result.Wrench.T;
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

    ContactSolveResult SolveContacts(const ContactSolveInput& InInput) noexcept
    {
        return SolveContactsInternal(InInput, nullptr, 0U);
    }

    ContactSolveResult SolveContacts(const ContactSolveInput& InInput,
                                     const ChannelImpulse* InChannels,
                                     std::uint32_t InChannelCount) noexcept
    {
        return SolveContactsInternal(InInput, InChannels, InChannelCount);
    }

    static Physics::StepResult StepWithContactsInternal(const Physics::StepInput& InStep,
                                                        const ContactSolveInput& InSolve,
                                                        const ChannelImpulse* InChannels,
                                                        std::uint32_t InChannelCount) noexcept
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
        const ContactSolveResult solved{SolveContactsInternal(input, InChannels, InChannelCount)};
        Physics::StepInput step{InStep};

        // 按**来源**分一次通道，而不是按法向 / 切向切：
        //   主动 = 真正的瞬时冲量（推进、蹬地、击飞）→ 步首作用，位置拿全量；
        //   被动 = 接触约束反力（法向支撑 + 摩擦）→ 力，摊在整步，位置只拿半量。
        // 混在一条通道里按瞬时算，静止支撑每步会多算 ½·g·dt² 的抬升（1.36 mm/步）。
        step.Impulse = solved.JActive;
        step.SustainedImpulse = solved.JPassive;
        return Physics::StepAuthorized(step);
    }

    Physics::StepResult StepWithContacts(const Physics::StepInput& InStep, const ContactSolveInput& InSolve) noexcept
    {
        return StepWithContactsInternal(InStep, InSolve, nullptr, 0U);
    }

    Physics::StepResult StepWithContacts(const Physics::StepInput& InStep,
                                         const ContactSolveInput& InSolve,
                                         const ChannelImpulse* InChannels,
                                         std::uint32_t InChannelCount) noexcept
    {
        return StepWithContactsInternal(InStep, InSolve, InChannels, InChannelCount);
    }
}  // namespace Cbl::Kernel::Contacts
