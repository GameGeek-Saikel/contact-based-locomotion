// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Budget.cpp
 * @brief 接触预算的实现：两帧迟滞的参与集、按模型的 @c N_k 分配与牵引记账。
 */

#include <Cbl/Core/Contacts/Budget.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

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
    using Cbl::Kernel::Contacts::SupportReaction;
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

    /** 归一化后的单位方向（仅本文件内部使用）。 */
    struct Unit3
    {
        double X{0.0};
        double Y{0.0};
        double Z{0.0};
    };

    /**
     * @brief 解析参考 up 的单位方向。
     *
     * 全零 up 回退到内核约定的**精确 +Z**（与 @c AggregateSupport 同口径）。
     *
     * **归一化用除以模长，而不是乘倒数**：模长精确可表示时（如 32767）除法给出精确的 1.0，
     * 而 `x * (1/length)` 会因倒数不可精确表示而残留误差。这是"平地恰好 1.0"的前提
     * （见 @ref BudgetPoint::NormalForceRaw）。
     */
    [[nodiscard]] Unit3 ResolveUnitUp(const std::int64_t (&InUp)[3]) noexcept
    {
        Unit3 up{static_cast<double>(InUp[0]), static_cast<double>(InUp[1]), static_cast<double>(InUp[2])};
        const double lengthSquared{(up.X * up.X) + (up.Y * up.Y) + (up.Z * up.Z)};
        if (!(lengthSquared > 0.0))
        {
            return Unit3{0.0, 0.0, 1.0};
        }
        const double length{std::sqrt(lengthSquared)};
        up.X /= length;
        up.Y /= length;
        up.Z /= length;
        return up;
    }

    /**
     * @brief 接触法线与参考 up 的夹角余弦 @c cos(theta_k)。
     *
     * **平地恰好 1.0**：法线为 @c (0,0,32767) 时模长精确等于 32767，除法归一化给出精确的
     * @c (0,0,1)；与 up 的内积精确为 1.0。因此平地的 @c N_k 与"不含 @c cos(theta) 的旧口径"
     * **逐位相同**（规范 §9.4 的不变量）。
     *
     * @return @c cos(theta_k)，钳到 [0, 1]；法线退化（模长为 0）时返回 0。
     */
    [[nodiscard]] double CosineWithUp(std::int16_t InNormalX,
                                      std::int16_t InNormalY,
                                      std::int16_t InNormalZ,
                                      const Unit3& InUp,
                                      bool InBidirectional = false) noexcept
    {
        double x{static_cast<double>(InNormalX)};
        double y{static_cast<double>(InNormalY)};
        double z{static_cast<double>(InNormalZ)};
        const double lengthSquared{(x * x) + (y * y) + (z * z)};
        if (!(lengthSquared > 0.0))
        {
            return 0.0;
        }
        const double length{std::sqrt(lengthSquared)};
        x /= length;
        y /= length;
        z /= length;
        double cosine{(x * InUp.X) + (y * InUp.Y) + (z * InUp.Z)};
        if (InBidirectional)
        {
            // 吸附档：载荷按 |cos| 计入（法线背向 up 时 cos < 0，但载荷大小仍是 |cos|·m·g）。
            return std::fabs(cosine);
        }
        if (cosine < 0.0)
        {
            cosine = 0.0;
        }
        if (cosine > 1.0)
        {
            cosine = 1.0;
        }
        return cosine;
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
                                          SupportReaction InReaction,
                                          bool& OutGeometryValid,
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
        // 能力 C1：Attract 档接受**背向** up 的法线（天花板 / 壁面吸附）；默认档仍是 facing > 0，
        // 因此既有配置的门控结果**逐位不变**。
        const bool attract{InReaction == SupportReaction::Attract};
        const bool FacesUp{attract ? (facing < 0) : (facing > 0)};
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
        // **几何有效**与**去抖确认**分离（第 5 项）：前者决定入射动量的分摊集合，后者决定是否发静力。
        OutGeometryValid = SupportCapable && OneWayOk && FacesUp;
        return OutGeometryValid && (Confirmed || (InHysteresisSteps <= 1U));
    }

    /**
     * @brief 把 @c m·g 按 **@c cos(theta_k) 加权份额** 分给参与点：@c N_k = m·g·cos(theta_k)·s_k。
     *
     * 权重由 @ref CosineWithUp 给出（见 @ref BudgetPoint::NormalForceRaw 的闭式）。分配先向零截断，
     * 余数**按 @c ContactKey 升序**逐点 +1 补齐（条目已排序），因此 @c Sum(N_k) == InTotalForce
     * 且结果与输入顺序无关（规范 §5.1 A3）。
     *
     * **与旧口径的兼容性**：权重全部相等时本式退化为"等分 + 余数补前 r 个点"，与引入
     * @c cos(theta) 之前**逐位相同**——平地上正是这种情形。两种 @c BudgetModel 因此给出**同一个**
     * @c N_k：物理载荷不因"分布是否静定"而改变（见 @ref BudgetFlag::TractionUpperBound）。
     *
     * @param InWeights 逐点权重（长度 = @p InCount）；未参与点为 0。
     */
    void DistributeNormalForce(std::int64_t InTotalForce,
                               std::uint32_t InParticipantCount,
                               const double* InWeights,
                               BudgetPoint* InOutPoints,
                               std::uint32_t InCount) noexcept
    {
        if (InParticipantCount == 0U)
        {
            return;
        }

        // N_k = (m·g / C) · cos(theta_k)：**按点数等分后再乘各自的余弦**。
        // 不能按 cos(theta) 归一化份额——那样单点情形下 w/W == 1，cos(theta) 会被约掉
        // （这正是发现本错误的用例抓到的问题）。
        const double count{static_cast<double>(InParticipantCount)};

        double intended{0.0};
        std::int64_t assigned{0};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            BudgetPoint& point{InOutPoints[index]};
            if (point.GateOpen == 0U)
            {
                point.NormalForceRaw = 0;
                continue;
            }
            double share{(static_cast<double>(InTotalForce) * InWeights[index]) / count};
            if (share < 0.0)
            {
                share = 0.0;
            }
            intended += share;
            const std::int64_t value{static_cast<std::int64_t>(share)};
            point.NormalForceRaw = ClampToInt32(value);
            assigned += value;
        }

        // 余数只补**舍入**误差，不补余弦缺口：目标是 round(Σ (m·g/C)·cos(theta_k))，
        // 而不是 InTotalForce。对全部 cos(theta) = 1 的平地，两者相等 ⇒ 与旧口径逐位相同。
        std::int64_t remainder{static_cast<std::int64_t>(intended + 0.5) - assigned};
        if (remainder < 0)
        {
            remainder = 0;
        }
        for (std::uint32_t index = 0U; (index < InCount) && (remainder > 0); ++index)
        {
            BudgetPoint& point{InOutPoints[index]};
            if (point.GateOpen == 0U)
            {
                continue;
            }
            point.NormalForceRaw = ClampToInt32(static_cast<std::int64_t>(point.NormalForceRaw) + 1);
            --remainder;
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

        // 非法模型必须在分配前失败关闭：继续走会让“有参与点但全零载荷”的预算被当作成功。
        if (InInput.Config.Model >= BudgetModel::Count)
        {
            OutBudget.Flags = static_cast<std::uint32_t>(BudgetFlag::InvalidModel) |
                              static_cast<std::uint32_t>(BudgetFlag::NoParticipants);
            OutBudget.Traction.Flags = OutBudget.Flags;
            return false;
        }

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
        // 单位 up：用于逐点方向余弦 cos(theta_k)（规范 §9.4）。
        const Unit3 unitUp{ResolveUnitUp(up)};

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
            const bool materialTableMissing{(InInput.Context.MaterialFrictionRaw == nullptr) ||
                                            (InInput.Context.MaterialFrictionCount == 0U)};
            // 材质下标是 16 位的（ContactCold::Material），不要先截到 8 位：截断会让
            // μ₂ / 主轴（按完整下标读）与 μ₁（按截断下标读）指向不同材质。
            const std::uint32_t materialIndex{static_cast<std::uint32_t>(cold.Material)};
            point.FrictionRaw = ResolveMaterialFriction(InInput.Context.MaterialFrictionRaw,
                                                        InInput.Context.MaterialFrictionCount,
                                                        materialIndex,
                                                        static_cast<std::uint32_t>(BudgetFlag::IdentityFriction),
                                                        flags);
            // **C2 各向异性摩擦**：逐材质第二摩擦系数与主轴（可选表；不提供 = 各向同性，
            // 因此既有宿主的 FrictionSecondaryRaw / GrainAxis* 保持默认 0）。
            if ((InInput.Context.MaterialFrictionSecondaryRaw != nullptr) &&
                (materialIndex < InInput.Context.MaterialFrictionSecondaryCount))
            {
                point.FrictionSecondaryRaw = InInput.Context.MaterialFrictionSecondaryRaw[materialIndex];
            }
            // MaterialGrainAxisCount 是**元素个数**（材质数 × 3），不是材质数：
            // 拿材质下标直接和它比较会让下标落在 [材质数, 3×材质数) 的材质通过检查，
            // 随后 base = 3·下标 读到表尾之外。按元素数换算成材质数再判断。
            const std::uint32_t grainAxisMaterials{InInput.Context.MaterialGrainAxisCount / 3U};
            if ((InInput.Context.MaterialGrainAxisRaw != nullptr) && (materialIndex < grainAxisMaterials))
            {
                const std::size_t base{static_cast<std::size_t>(materialIndex) * 3U};
                point.GrainAxisX = InInput.Context.MaterialGrainAxisRaw[base + 0U];
                point.GrainAxisY = InInput.Context.MaterialGrainAxisRaw[base + 1U];
                point.GrainAxisZ = InInput.Context.MaterialGrainAxisRaw[base + 2U];
            }

            // 拆开"表缺失"（配置错误，宿主应断言）与"索引越界"（数据缺口，通常只警告）。
            if (materialTableMissing)
            {
                flags |= static_cast<std::uint32_t>(BudgetFlag::MaterialTableMissing);
            }
            else if (static_cast<std::uint32_t>(cold.Material) >= InInput.Context.MaterialFrictionCount)
            {
                flags |= static_cast<std::uint32_t>(BudgetFlag::MaterialIndexOutOfRange);
            }

            // 刻意比 AggregateSupport 多两道门：朝向参考 up 的法线、以及两帧去抖。聚合层不分配体重，不需要。
            bool geometryValid{false};
            point.GateOpen = EvaluateBudgetGate(hot,
                                                cold,
                                                up,
                                                hysteresisSteps,
                                                InInput.Previous.Hot,
                                                previousCount,
                                                InInput.Context,
                                                InInput.Policy.Reaction,
                                                geometryValid,
                                                flags)
                                 ? 1U
                                 : 0U;
            // 几何有效 = 只过几何门槛（SupportCapable / 朝上 / OneWay），**与去抖无关**（第 5 项）。
            point.GeometryValid = geometryValid ? 1U : 0U;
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

        if (InInput.Config.Model == BudgetModel::StaticallyDeterminate)
        {
            // 静不定模型的载荷分布不可观测：它**不再改变 N_k**，只置诊断位，
            // 让宿主据此自行推算"单点牵引上界"（mu_k·m·g·cos(theta)）。
            flags |= static_cast<std::uint32_t>(BudgetFlag::TractionUpperBound);
        }

        // 逐点权重 = 体重在接触法线上的方向余弦 cos(theta_k)。
        // 法线取自 OutBudget.Points 而**不是** Hot：Points 已按 ContactKey 排序，索引不再与 Hot 对齐。
        double weights[MaxBudgetPoints]{};
        for (std::uint32_t index = 0U; index < currentCount; ++index)
        {
            const bool bidirectional{InInput.Policy.Reaction == SupportReaction::Attract};
            weights[index] = (OutBudget.Points[index].GateOpen != 0U) ? CosineWithUp(OutBudget.Points[index].NormalX,
                                                                                     OutBudget.Points[index].NormalY,
                                                                                     OutBudget.Points[index].NormalZ,
                                                                                     unitUp,
                                                                                     bidirectional)
                                                                      : 0.0;
        }

        DistributeNormalForce(totalForce, participantCount, weights, OutBudget.Points, currentCount);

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
        // 牵引消耗是力的**大小**：负值不能反过来“增加”剩余牵引。非有限值按 0 记账。
        const double requestedAcceleration{std::isfinite(InInput.Config.RequestedAcceleration) &&
                                                   (InInput.Config.RequestedAcceleration > 0.0)
                                               ? InInput.Config.RequestedAcceleration
                                               : 0.0};
        const double slopeSinTheta{
            std::isfinite(InInput.Config.SlopeSinTheta) ? std::clamp(InInput.Config.SlopeSinTheta, 0.0, 1.0) : 0.0};
        const double lateralAcceleration{std::isfinite(InInput.Config.LateralAcceleration) &&
                                                 (InInput.Config.LateralAcceleration > 0.0)
                                             ? InInput.Config.LateralAcceleration
                                             : 0.0};
        const double mediumDragNewtons{std::isfinite(InInput.Config.MediumDragNewtons) &&
                                               (InInput.Config.MediumDragNewtons > 0.0)
                                           ? InInput.Config.MediumDragNewtons
                                           : 0.0};
        const std::int64_t accelerationRaw{QuantizeForceRaw(mass > 0.0 ? mass * requestedAcceleration : 0.0)};
        const std::int64_t slopeRaw{QuantizeForceRaw(mass > 0.0 ? mass * gravity * slopeSinTheta : 0.0)};
        const std::int64_t lateralRaw{QuantizeForceRaw(mass > 0.0 ? mass * lateralAcceleration : 0.0)};
        const std::int64_t mediumRaw{QuantizeForceRaw(mediumDragNewtons)};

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

    double ComputeNormalLoadNewtons(const BudgetPoint& InPoint,
                                    const SupportContext& InContext,
                                    double InMassKilograms,
                                    double InGravity,
                                    std::uint32_t InParticipantCount,
                                    bool InBidirectional) noexcept
    {
        if ((InParticipantCount == 0U) || !std::isfinite(InMassKilograms) || !std::isfinite(InGravity) ||
            !(InMassKilograms > 0.0))
        {
            return 0.0;
        }

        std::int64_t up[3]{InContext.UpX, InContext.UpY, InContext.UpZ};
        if ((up[0] == 0) && (up[1] == 0) && (up[2] == 0))
        {
            up[2] = Math::DirectionUnitRaw;
        }
        const Unit3 unitUp{ResolveUnitUp(up)};
        const double cosine{CosineWithUp(InPoint.NormalX, InPoint.NormalY, InPoint.NormalZ, unitUp, InBidirectional)};
        const double load{(InMassKilograms * InGravity * cosine) / static_cast<double>(InParticipantCount)};
        return (load > 0.0) ? load : 0.0;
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
