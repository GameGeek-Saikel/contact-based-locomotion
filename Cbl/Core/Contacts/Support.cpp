// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SupportFrame.cpp
 * @brief 接触聚合与支撑判定的实现（无状态纯函数）。
 */

#include <Cbl/Core/Contacts/Support.h>

#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>

namespace
{
    using Cbl::Kernel::Contacts::ActorContacts;
    using Cbl::Kernel::Contacts::ContactCold;
    using Cbl::Kernel::Contacts::ContactHot;
    using Cbl::Kernel::Contacts::ContactKey;
    using Cbl::Kernel::Contacts::ESupportFlag;
    using Cbl::Kernel::Contacts::ESupportQuality;
    using Cbl::Kernel::Contacts::ESurfaceFlag;
    using Cbl::Kernel::Contacts::IdentityFrictionRaw;
    using Cbl::Kernel::Contacts::MaxSupportContacts;
    using Cbl::Kernel::Contacts::MaxSupportedHysteresisSteps;
    using Cbl::Kernel::Contacts::MaxSupportPolygonVertices;
    using Cbl::Kernel::Contacts::SupportContext;
    using Cbl::Kernel::Contacts::SupportFrame;
    using Cbl::Kernel::Contacts::Detail::ClampToInt32;
    using Cbl::Kernel::Contacts::Detail::ContactKeyBefore;
    using Cbl::Kernel::Contacts::Detail::ContactKeyEqual;
    using Cbl::Kernel::Contacts::Detail::EOneWayGate;
    using Cbl::Kernel::Contacts::Detail::EvaluateOneWayGate;
    using Cbl::Kernel::Contacts::Detail::HasSurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::InsertionSort;
    using Cbl::Kernel::Contacts::Detail::KeyPresentIn;
    using Cbl::Kernel::Contacts::Detail::NormalizeUnitQ15;
    using Cbl::Kernel::Contacts::Detail::OneWayGateInput;
    using Cbl::Kernel::Contacts::Detail::ResolveMaterialFriction;

    /** 方向分量的合法区间：Q0.15 的 [-1, 1]。 */
    constexpr std::int64_t DirectionMinRaw{-32768};
    constexpr std::int64_t DirectionMaxRaw{32767};

    /** 支撑多边形顶点坐标的钳制幅度：±2^28（约 ±16 m，1/2^24 m 刻度），保证 int64 叉积不溢出。 */
    constexpr std::int64_t PolygonCoordinateLimitRaw{1LL << 28};

    /** 投影前把位置差钳到 ±2^40，避免大世界坐标乘 Q0.15 基向量时溢出。 */
    constexpr std::int64_t ProjectionDifferenceLimitRaw{1LL << 40};

    /** 单调链栈容量：2 × 顶点上限。 */
    constexpr std::uint32_t HullStackCapacity{2U * MaxSupportPolygonVertices};

    /** 一条参与聚合的接触：热/冷配对指针。 */
    struct Participant
    {
        const ContactHot* Hot;
        const ContactCold* Cold;
    };

    /** 切平面内的二维点。 */
    struct ProjectedPoint
    {
        std::int64_t U;
        std::int64_t V;
        std::uint32_t Index;
    };

    /** @return 夹到 Q0.15 分量区间 [-32768, 32767]。 */
    [[nodiscard]] std::int16_t ClampDirectionRaw(std::int64_t InValue) noexcept
    {
        return static_cast<std::int16_t>(std::clamp(InValue, DirectionMinRaw, DirectionMaxRaw));
    }

    /** @return 三点叉积（> 0 为逆时针左转）。 */
    [[nodiscard]] std::int64_t Cross(const ProjectedPoint& InOrigin,
                                     const ProjectedPoint& InLeft,
                                     const ProjectedPoint& InRight) noexcept
    {
        return ((InLeft.U - InOrigin.U) * (InRight.V - InOrigin.V)) -
               ((InLeft.V - InOrigin.V) * (InRight.U - InOrigin.U));
    }

    /** @return 接触是否带动态语义：Dynamic 标志或非零表面速度。 */
    [[nodiscard]] bool IsDynamicSurface(const ContactCold& InCold) noexcept
    {
        if (HasSurfaceFlag(InCold, ESurfaceFlag::Dynamic))
        {
            return true;
        }
        return (InCold.SurfaceVelocityX != 0) || (InCold.SurfaceVelocityY != 0) || (InCold.SurfaceVelocityZ != 0);
    }

    /** 从聚合法线导出切平面正交基（右手：V = Normal × U）。 */
    void ComputeTangentBasis(std::int64_t InNx,
                             std::int64_t InNy,
                             std::int64_t InNz,
                             std::int64_t& OutUx,
                             std::int64_t& OutUy,
                             std::int64_t& OutUz,
                             std::int64_t& OutVx,
                             std::int64_t& OutVy,
                             std::int64_t& OutVz) noexcept
    {
        // 取绝对值最小的分量作叉乘轴：|Normal × axis| = 该分量到轴的夹角正弦，必然远离 0。
        const std::int64_t absX{InNx < 0 ? -InNx : InNx};
        const std::int64_t absY{InNy < 0 ? -InNy : InNy};
        const std::int64_t absZ{InNz < 0 ? -InNz : InNz};

        std::int64_t axisX{0};
        std::int64_t axisY{0};
        std::int64_t axisZ{0};
        if ((absX <= absY) && (absX <= absZ))
        {
            axisX = 1;
        }
        else if (absY <= absZ)
        {
            axisY = 1;
        }
        else
        {
            axisZ = 1;
        }

        const std::int64_t rawUx{(InNy * axisZ) - (InNz * axisY)};
        const std::int64_t rawUy{(InNz * axisX) - (InNx * axisZ)};
        const std::int64_t rawUz{(InNx * axisY) - (InNy * axisX)};
        if (!NormalizeUnitQ15(rawUx, rawUy, rawUz, OutUx, OutUy, OutUz))
        {
            OutUx = rawUx;
            OutUy = rawUy;
            OutUz = rawUz;
        }

        const std::int64_t rawVx{(InNy * OutUz) - (InNz * OutUy)};
        const std::int64_t rawVy{(InNz * OutUx) - (InNx * OutUz)};
        const std::int64_t rawVz{(InNx * OutUy) - (InNy * OutUx)};
        if (!NormalizeUnitQ15(rawVx, rawVy, rawVz, OutVx, OutVy, OutVz))
        {
            OutVx = rawVx;
            OutVy = rawVy;
            OutVz = rawVz;
        }
    }

    /**
     * @brief 构造支撑多边形：取最深的至多 8 个参与接触，投影到切平面做单调链凸包。
     *
     * 顶点的 U/V 是相对投影质心的 1/2^24 m 坐标，钳到 ±2^28；面积是 1/2^48 m^2 的定点。
     */
    void BuildSupportPolygon(const Participant* InParticipants,
                             std::uint32_t InCount,
                             std::int64_t InNx,
                             std::int64_t InNy,
                             std::int64_t InNz,
                             SupportFrame& OutFrame) noexcept
    {
        // 选取顺序确定：穿透降序、同深度 ContactKey 升序（IsContactBefore 的全序）。
        std::uint32_t order[MaxSupportContacts]{};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            order[index] = index;
        }
        InsertionSort(order,
                      InCount,
                      [InParticipants](std::uint32_t InLeft, std::uint32_t InRight)
                      { return IsContactBefore(*InParticipants[InLeft].Hot, *InParticipants[InRight].Hot); });

        const std::uint32_t selectedCount{InCount < MaxSupportPolygonVertices ? InCount : MaxSupportPolygonVertices};

        std::int64_t sumX{0};
        std::int64_t sumY{0};
        std::int64_t sumZ{0};
        for (std::uint32_t index = 0U; index < selectedCount; ++index)
        {
            const ContactCold& cold{*InParticipants[order[index]].Cold};
            sumX += cold.PointX;
            sumY += cold.PointY;
            sumZ += cold.PointZ;
        }
        const std::int64_t originX{Cbl::Kernel::Math::MulDivRound(sumX, 1, selectedCount)};
        const std::int64_t originY{Cbl::Kernel::Math::MulDivRound(sumY, 1, selectedCount)};
        const std::int64_t originZ{Cbl::Kernel::Math::MulDivRound(sumZ, 1, selectedCount)};
        OutFrame.OriginX = originX;
        OutFrame.OriginY = originY;
        OutFrame.OriginZ = originZ;

        std::int64_t ux{0};
        std::int64_t uy{0};
        std::int64_t uz{0};
        std::int64_t vx{0};
        std::int64_t vy{0};
        std::int64_t vz{0};
        ComputeTangentBasis(InNx, InNy, InNz, ux, uy, uz, vx, vy, vz);
        OutFrame.TangentUX = ClampDirectionRaw(ux);
        OutFrame.TangentUY = ClampDirectionRaw(uy);
        OutFrame.TangentUZ = ClampDirectionRaw(uz);
        OutFrame.TangentVX = ClampDirectionRaw(vx);
        OutFrame.TangentVY = ClampDirectionRaw(vy);
        OutFrame.TangentVZ = ClampDirectionRaw(vz);

        ProjectedPoint points[MaxSupportPolygonVertices]{};
        for (std::uint32_t index = 0U; index < selectedCount; ++index)
        {
            const ContactCold& cold{*InParticipants[order[index]].Cold};
            const std::int64_t dx{
                std::clamp(cold.PointX - originX, -ProjectionDifferenceLimitRaw, ProjectionDifferenceLimitRaw)};
            const std::int64_t dy{
                std::clamp(cold.PointY - originY, -ProjectionDifferenceLimitRaw, ProjectionDifferenceLimitRaw)};
            const std::int64_t dz{
                std::clamp(cold.PointZ - originZ, -ProjectionDifferenceLimitRaw, ProjectionDifferenceLimitRaw)};
            const std::int64_t u{Cbl::Kernel::Math::ShiftRightRound((ux * dx) + (uy * dy) + (uz * dz), 15U)};
            const std::int64_t v{Cbl::Kernel::Math::ShiftRightRound((vx * dx) + (vy * dy) + (vz * dz), 15U)};
            points[index].U = std::clamp(u, -PolygonCoordinateLimitRaw, PolygonCoordinateLimitRaw);
            points[index].V = std::clamp(v, -PolygonCoordinateLimitRaw, PolygonCoordinateLimitRaw);
            points[index].Index = index;
        }

        // 词法序排序（稳定插入排序，n ≤ 8）：同 (U, V) 时按选取序号保持原有次序。
        InsertionSort(points,
                      selectedCount,
                      [](const ProjectedPoint& InLeft, const ProjectedPoint& InRight)
                      {
                          if (InLeft.U != InRight.U)
                          {
                              return InLeft.U < InRight.U;
                          }
                          if (InLeft.V != InRight.V)
                          {
                              return InLeft.V < InRight.V;
                          }
                          return InLeft.Index < InRight.Index;
                      });

        std::uint32_t hullStack[HullStackCapacity]{};
        std::uint32_t stackSize{0U};
        if (selectedCount < 3U)
        {
            for (std::uint32_t index = 0U; index < selectedCount; ++index)
            {
                hullStack[index] = index;
            }
            stackSize = selectedCount;
        }
        else
        {
            for (std::uint32_t index = 0U; index < selectedCount; ++index)
            {
                while (
                    (stackSize >= 2U) &&
                    (Cross(points[hullStack[stackSize - 2U]], points[hullStack[stackSize - 1U]], points[index]) <= 0))
                {
                    --stackSize;
                }
                hullStack[stackSize] = index;
                ++stackSize;
            }
            const std::uint32_t lowerSize{stackSize + 1U};
            for (std::uint32_t step = selectedCount - 1U; step > 0U; --step)
            {
                const std::uint32_t index{step - 1U};
                while (
                    (stackSize >= lowerSize) &&
                    (Cross(points[hullStack[stackSize - 2U]], points[hullStack[stackSize - 1U]], points[index]) <= 0))
                {
                    --stackSize;
                }
                hullStack[stackSize] = index;
                ++stackSize;
            }
            // 栈尾与栈首重复，去掉一个。
            if (stackSize > 1U)
            {
                --stackSize;
            }
        }

        if (stackSize > MaxSupportPolygonVertices)
        {
            stackSize = MaxSupportPolygonVertices;
        }
        OutFrame.PolygonVertexCount = static_cast<std::uint8_t>(stackSize);
        for (std::uint32_t index = 0U; index < stackSize; ++index)
        {
            OutFrame.PolygonU[index] = ClampToInt32(points[hullStack[index]].U);
            OutFrame.PolygonV[index] = ClampToInt32(points[hullStack[index]].V);
        }

        if (stackSize < 3U)
        {
            OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::PolygonDegenerate);
            return;
        }

        std::int64_t doubledArea{0};
        for (std::uint32_t index = 0U; index < stackSize; ++index)
        {
            const ProjectedPoint& current{points[hullStack[index]]};
            const ProjectedPoint& next{points[hullStack[(index + 1U) % stackSize]]};
            doubledArea += (current.U * next.V) - (current.V * next.U);
        }
        if (doubledArea < 0)
        {
            doubledArea = -doubledArea;
        }
        OutFrame.PolygonAreaRaw = doubledArea / 2;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    void ResetSupportFrame(SupportFrame& OutFrame) noexcept
    {
        OutFrame = SupportFrame{};
        OutFrame.SupportQuality = static_cast<std::uint8_t>(ESupportQuality::Unsupported);
    }

    bool AggregateSupport(const ActorContacts& InCurrent,
                          const ActorContacts& InPrevious,
                          const SupportPolicy& InPolicy,
                          SupportFrame& OutFrame,
                          const SupportContext& InContext) noexcept
    {
        ResetSupportFrame(OutFrame);
        OutFrame.Reaction = static_cast<std::uint8_t>(InPolicy.Reaction);

        const std::uint32_t hysteresisSteps{InPolicy.HysteresisSteps < MaxSupportedHysteresisSteps
                                                ? InPolicy.HysteresisSteps
                                                : MaxSupportedHysteresisSteps};
        if (InPolicy.HysteresisSteps > MaxSupportedHysteresisSteps)
        {
            OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::HysteresisStepsClamped);
        }

        // 两侧都允许为空段：当前为空时仍可从上一帧的深接触做一帧迟滞保留。
        std::uint32_t currentCount{0U};
        std::uint32_t previousCount{0U};
        if ((InCurrent.Hot != nullptr) && (InCurrent.Cold != nullptr))
        {
            currentCount = InCurrent.Count < MaxSupportContacts ? InCurrent.Count : MaxSupportContacts;
        }
        if ((InPrevious.Hot != nullptr) && (InPrevious.Cold != nullptr))
        {
            previousCount = InPrevious.Count < MaxSupportContacts ? InPrevious.Count : MaxSupportContacts;
        }

        std::uint32_t previousOrder[MaxSupportContacts]{};
        for (std::uint32_t index = 0U; index < previousCount; ++index)
        {
            previousOrder[index] = index;
        }
        InsertionSort(previousOrder,
                      previousCount,
                      [&InPrevious](std::uint32_t InLeft, std::uint32_t InRight)
                      { return ContactKeyBefore(InPrevious.Hot[InLeft].Key, InPrevious.Hot[InRight].Key); });

        Participant participants[MaxSupportContacts]{};
        std::uint32_t participantCount{0U};
        for (std::uint32_t index = 0U; (index < currentCount) && (participantCount < MaxSupportContacts); ++index)
        {
            const ContactHot& hot{InCurrent.Hot[index]};
            bool matched{false};
            for (std::uint32_t slot = 0U; slot < previousCount; ++slot)
            {
                if (ContactKeyEqual(hot.Key, InPrevious.Hot[previousOrder[slot]].Key))
                {
                    matched = true;
                    break;
                }
            }
            if (matched || (hysteresisSteps <= 1U))
            {
                participants[participantCount].Hot = &hot;
                participants[participantCount].Cold = &InCurrent.Cold[index];
                ++participantCount;
            }
        }

        if ((hysteresisSteps >= 2U) && (previousCount > 0U) && (participantCount < MaxSupportContacts))
        {
            for (std::uint32_t slot = 0U; (slot < previousCount) && (participantCount < MaxSupportContacts); ++slot)
            {
                const std::uint32_t previousIndex{previousOrder[slot]};
                const ContactHot& hot{InPrevious.Hot[previousIndex]};
                if (KeyPresentIn(InCurrent.Hot, currentCount, hot.Key))
                {
                    continue;
                }
                if (hot.Penetration < InPolicy.HysteresisDepth)
                {
                    continue;
                }
                participants[participantCount].Hot = &hot;
                participants[participantCount].Cold = &InPrevious.Cold[previousIndex];
                ++participantCount;
                OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::Retained);
            }
        }

        if (participantCount == 0U)
        {
            return false;
        }

        InsertionSort(participants,
                      participantCount,
                      [](const Participant& InLeft, const Participant& InRight)
                      { return ContactKeyBefore(InLeft.Hot->Key, InRight.Hot->Key); });

        // OneWay 门控：按相对速度判定，放行者从聚合中剔除（与预算层共用同一份判定）。
        const OneWayGateInput gateInput{
            InContext.ActorVelocityX, InContext.ActorVelocityY, InContext.ActorVelocityZ, InContext.HasActorVelocity};
        Participant kept[MaxSupportContacts]{};
        std::uint32_t keptCount{0U};
        for (std::uint32_t index = 0U; index < participantCount; ++index)
        {
            const Participant& participant{participants[index]};
            switch (EvaluateOneWayGate(*participant.Hot, *participant.Cold, gateInput))
            {
                case EOneWayGate::Gated:
                    OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::OneWayGated);
                    continue;
                case EOneWayGate::MissingActorVelocity:
                    OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::MissingActorVelocity);
                    continue;
                case EOneWayGate::Open:
                default:
                    break;
            }
            kept[keptCount] = participant;
            ++keptCount;
        }

        if (keptCount == 0U)
        {
            return false;
        }
        OutFrame.ContactCount = keptCount;
        OutFrame.Grounded = 1U;

        const std::int64_t depthCap{InPolicy.SkinWidth > 0 ? static_cast<std::int64_t>(InPolicy.SkinWidth) : 0};
        std::int64_t rawWeight[MaxSupportContacts]{};
        std::int64_t totalWeight{0};
        for (std::uint32_t index = 0U; index < keptCount; ++index)
        {
            const std::int64_t depth{
                std::clamp(static_cast<std::int64_t>(kept[index].Hot->Penetration), std::int64_t{0}, depthCap)};
            rawWeight[index] = depth + 1;
            totalWeight += rawWeight[index];
        }
        OutFrame.SumWeightRaw = ClampToInt32(totalWeight);

        // N11：严格正权重的凸组合；全同法线时逐位精确等于输入法线。
        const std::int64_t firstX{kept[0].Hot->NormalX};
        const std::int64_t firstY{kept[0].Hot->NormalY};
        const std::int64_t firstZ{kept[0].Hot->NormalZ};
        bool identical{true};
        for (std::uint32_t index = 1U; index < keptCount; ++index)
        {
            if ((kept[index].Hot->NormalX != firstX) || (kept[index].Hot->NormalY != firstY) ||
                (kept[index].Hot->NormalZ != firstZ))
            {
                identical = false;
                break;
            }
        }

        std::int64_t normalX{firstX};
        std::int64_t normalY{firstY};
        std::int64_t normalZ{firstZ};
        if (!identical)
        {
            std::int64_t accumulatorX{0};
            std::int64_t accumulatorY{0};
            std::int64_t accumulatorZ{0};
            for (std::uint32_t index = 0U; index < keptCount; ++index)
            {
                accumulatorX += rawWeight[index] * kept[index].Hot->NormalX;
                accumulatorY += rawWeight[index] * kept[index].Hot->NormalY;
                accumulatorZ += rawWeight[index] * kept[index].Hot->NormalZ;
            }
            const std::int64_t aggregateX{Math::MulDivRound(accumulatorX, 1, totalWeight)};
            const std::int64_t aggregateY{Math::MulDivRound(accumulatorY, 1, totalWeight)};
            const std::int64_t aggregateZ{Math::MulDivRound(accumulatorZ, 1, totalWeight)};
            std::int64_t unitX{0};
            std::int64_t unitY{0};
            std::int64_t unitZ{0};
            if (NormalizeUnitQ15(aggregateX, aggregateY, aggregateZ, unitX, unitY, unitZ))
            {
                normalX = unitX;
                normalY = unitY;
                normalZ = unitZ;
            }
        }

        // 锥兜底：正权重已保证在锥内，这里只兜住定点舍入造成的越界。
        std::int64_t axisX{0};
        std::int64_t axisY{0};
        std::int64_t axisZ{0};
        for (std::uint32_t index = 0U; index < keptCount; ++index)
        {
            axisX += kept[index].Hot->NormalX;
            axisY += kept[index].Hot->NormalY;
            axisZ += kept[index].Hot->NormalZ;
        }
        std::int64_t unitAxisX{0};
        std::int64_t unitAxisY{0};
        std::int64_t unitAxisZ{0};
        if (NormalizeUnitQ15(axisX, axisY, axisZ, unitAxisX, unitAxisY, unitAxisZ))
        {
            std::int64_t minCos{0};
            for (std::uint32_t index = 0U; index < keptCount; ++index)
            {
                const std::int64_t cosine{(kept[index].Hot->NormalX * unitAxisX) +
                                          (kept[index].Hot->NormalY * unitAxisY) +
                                          (kept[index].Hot->NormalZ * unitAxisZ)};
                if ((index == 0U) || (cosine < minCos))
                {
                    minCos = cosine;
                }
            }
            const std::int64_t aggregateCos{(normalX * unitAxisX) + (normalY * unitAxisY) + (normalZ * unitAxisZ)};
            if (aggregateCos < minCos)
            {
                std::uint32_t bestIndex{0U};
                std::int64_t bestCos{0};
                for (std::uint32_t index = 0U; index < keptCount; ++index)
                {
                    const std::int64_t cosine{(normalX * kept[index].Hot->NormalX) +
                                              (normalY * kept[index].Hot->NormalY) +
                                              (normalZ * kept[index].Hot->NormalZ)};
                    if ((index == 0U) || (cosine > bestCos))
                    {
                        bestCos = cosine;
                        bestIndex = index;
                    }
                }
                normalX = kept[bestIndex].Hot->NormalX;
                normalY = kept[bestIndex].Hot->NormalY;
                normalZ = kept[bestIndex].Hot->NormalZ;
                OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::ConeClamped);
            }
        }

        OutFrame.NormalX = ClampDirectionRaw(normalX);
        OutFrame.NormalY = ClampDirectionRaw(normalY);
        OutFrame.NormalZ = ClampDirectionRaw(normalZ);

        // 坡度余弦：参考 up 必须显式给出；全零回退到内核约定的 +Z。
        std::int64_t upX{InContext.UpX};
        std::int64_t upY{InContext.UpY};
        std::int64_t upZ{InContext.UpZ};
        if ((upX == 0) && (upY == 0) && (upZ == 0))
        {
            upZ = Math::DirectionUnitRaw;
        }
        std::int64_t unitUpX{0};
        std::int64_t unitUpY{0};
        std::int64_t unitUpZ{0};
        if (!NormalizeUnitQ15(upX, upY, upZ, unitUpX, unitUpY, unitUpZ))
        {
            unitUpX = 0;
            unitUpY = 0;
            unitUpZ = Math::DirectionUnitRaw;
        }
        std::int64_t slopeCos{Math::ShiftRightRound(
            (OutFrame.NormalX * unitUpX) + (OutFrame.NormalY * unitUpY) + (OutFrame.NormalZ * unitUpZ), 15U)};
        slopeCos = std::clamp(slopeCos, std::int64_t{0}, DirectionMaxRaw);
        OutFrame.MaxSlopeCosRaw = static_cast<std::int16_t>(slopeCos);
        const bool slopeOk{slopeCos >= InPolicy.MaxSlopeCosRaw};
        if (!slopeOk)
        {
            OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::SlopeRejected);
        }

        // 支撑计数与支撑质量。
        std::uint32_t supportCount{0U};
        std::uint32_t dynamicSupportCount{0U};
        std::uint32_t staticSupportCount{0U};
        for (std::uint32_t index = 0U; index < keptCount; ++index)
        {
            const ContactCold& cold{*kept[index].Cold};
            const bool dynamic{IsDynamicSurface(cold)};
            if (dynamic)
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::DynamicSurface);
            }
            if (HasSurfaceFlag(cold, ESurfaceFlag::Slippery))
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::Slippery);
            }
            if (!HasSurfaceFlag(cold, ESurfaceFlag::SupportCapable))
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(ESupportFlag::NotSupportCapable);
                continue;
            }
            ++supportCount;
            if (dynamic)
            {
                ++dynamicSupportCount;
            }
            else
            {
                ++staticSupportCount;
            }
        }
        OutFrame.SupportContactCount = supportCount;

        ESupportQuality quality{ESupportQuality::Marginal};
        if (supportCount == 0U)
        {
            quality = ESupportQuality::Unsupported;
        }
        else if (dynamicSupportCount == supportCount)
        {
            quality = ESupportQuality::Dynamic;
        }
        else if ((staticSupportCount >= 3U) && slopeOk)
        {
            quality = ESupportQuality::Stable;
        }
        OutFrame.SupportQuality = static_cast<std::uint8_t>(quality);

        // 牵引基：只统计可牵引接触，份额归一化到 Q0.15，摩擦项 Q0.30。N_k 属 B5。
        std::int64_t sumWeight{0};
        std::int64_t sumFrictionWeight{0};
        std::uint32_t tractionCount{0U};
        for (std::uint32_t index = 0U; index < keptCount; ++index)
        {
            const ContactCold& cold{*kept[index].Cold};
            if (!HasSurfaceFlag(cold, ESurfaceFlag::SupportCapable))
            {
                continue;
            }
            const std::int64_t weight{Math::MulDivRound(rawWeight[index], IdentityFrictionRaw, totalWeight)};
            const std::uint16_t friction{
                ResolveMaterialFriction(InContext.MaterialFrictionRaw,
                                        InContext.MaterialFrictionCount,
                                        static_cast<std::uint8_t>(cold.Material),
                                        static_cast<std::uint32_t>(ESupportFlag::IdentityFriction),
                                        OutFrame.Flags)};
            sumWeight += weight;
            sumFrictionWeight += weight * friction;
            ++tractionCount;
        }
        OutFrame.Traction.SumWeightRaw = ClampToInt32(sumWeight);
        OutFrame.Traction.SumFrictionWeightRaw = ClampToInt32(sumFrictionWeight);
        OutFrame.Traction.ContactCount = tractionCount;
        OutFrame.Traction.ParticipantCount = keptCount;

        if (keptCount >= 3U)
        {
            BuildSupportPolygon(kept, keptCount, OutFrame.NormalX, OutFrame.NormalY, OutFrame.NormalZ, OutFrame);
        }

        return OutFrame.Grounded != 0U;
    }
}  // namespace Cbl::Kernel::Contacts
