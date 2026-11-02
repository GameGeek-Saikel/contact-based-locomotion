// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Support.cpp
 * @brief 接触聚合与支撑判定的实现。
 */

#include <Cbl/Core/Contacts/Support.h>

#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/Detail/Algorithm.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Math/Quanta.h>

namespace
{
    using Cbl::Kernel::Contacts::ActorContacts;
    using Cbl::Kernel::Contacts::ContactCold;
    using Cbl::Kernel::Contacts::ContactHot;
    using Cbl::Kernel::Contacts::ContactKey;
    using Cbl::Kernel::Contacts::IdentityFrictionRaw;
    using Cbl::Kernel::Contacts::MaxSupportContacts;
    using Cbl::Kernel::Contacts::MaxSupportedHysteresisSteps;
    using Cbl::Kernel::Contacts::MaxSupportPolygonVertices;
    using Cbl::Kernel::Contacts::SupportContext;
    using Cbl::Kernel::Contacts::SupportFlag;
    using Cbl::Kernel::Contacts::SupportFrame;
    using Cbl::Kernel::Contacts::SupportPolicy;
    using Cbl::Kernel::Contacts::SupportQuality;
    using Cbl::Kernel::Contacts::SurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::ContactKeyBefore;
    using Cbl::Kernel::Contacts::Detail::ContactKeyEqual;
    using Cbl::Kernel::Contacts::Detail::EvaluateOneWayGate;
    using Cbl::Kernel::Contacts::Detail::HasSurfaceFlag;
    using Cbl::Kernel::Contacts::Detail::KeyPresentIn;
    using Cbl::Kernel::Contacts::Detail::NormalizeUnitQ15;
    using Cbl::Kernel::Contacts::Detail::OneWayGate;
    using Cbl::Kernel::Contacts::Detail::OneWayGateInput;
    using Cbl::Kernel::Contacts::Detail::ResolveMaterialFriction;
    using Cbl::Kernel::Math::Detail::ClampToInt32;
    using Cbl::Kernel::Math::Detail::InsertionSort;

    using Cbl::Kernel::Math::DirectionMaxRaw;
    using Cbl::Kernel::Math::DirectionUnitRaw;
    using Cbl::Kernel::Math::MulDivRound;
    using Cbl::Kernel::Math::ShiftRightRound;
    using Cbl::Kernel::Math::Detail::ClampDirectionRaw;
    /** 支撑多边形顶点坐标的钳制幅度：±2^28（约 ±16 m，1/2^24 m 刻度），保证 int64 叉积不溢出。 */
    constexpr std::int64_t PolygonCoordinateLimitRaw{1LL << 28};

    /** 投影前把位置差钳到 ±2^40，避免大世界坐标乘 Q0.15 基向量时溢出。 */
    constexpr std::int64_t ProjectionDifferenceLimitRaw{1LL << 40};

    constexpr std::uint32_t HullStackCapacity{2U * MaxSupportPolygonVertices};

    struct Participant
    {
        const ContactHot* Hot;
        const ContactCold* Cold;
    };

    struct ProjectedPoint
    {
        std::int64_t U;
        std::int64_t V;
        std::uint32_t Index;
    };

    /** @return 三点叉积（> 0 为逆时针左转）。 */
    [[nodiscard]] std::int64_t Cross(const ProjectedPoint& InOrigin,
                                     const ProjectedPoint& InLeft,
                                     const ProjectedPoint& InRight) noexcept
    {
        return ((InLeft.U - InOrigin.U) * (InRight.V - InOrigin.V)) -
               ((InLeft.V - InOrigin.V) * (InRight.U - InOrigin.U));
    }

    [[nodiscard]] bool IsDynamicSurface(const ContactCold& InCold) noexcept
    {
        if (HasSurfaceFlag(InCold, SurfaceFlag::Dynamic))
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
            OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::PolygonDegenerate);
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

    /**
     * @brief 选出参与聚合的接触：当前帧全部接触 + 上一帧仍未消失且足够深的接触（两帧迟滞）。
     *
     * @return 参与数；输出已按 @ref ContactKey 升序排好。
     */
    [[nodiscard]] std::uint32_t CollectParticipants(const ActorContacts& InCurrent,
                                                    const ActorContacts& InPrevious,
                                                    const SupportPolicy& InPolicy,
                                                    std::uint32_t InHysteresisSteps,
                                                    std::uint32_t InCurrentCount,
                                                    std::uint32_t InPreviousCount,
                                                    SupportFrame& OutFrame,
                                                    Participant* OutParticipants) noexcept
    {
        std::uint32_t previousOrder[MaxSupportContacts]{};
        for (std::uint32_t index = 0U; index < InPreviousCount; ++index)
        {
            previousOrder[index] = index;
        }
        InsertionSort(previousOrder,
                      InPreviousCount,
                      [&InPrevious](std::uint32_t InLeft, std::uint32_t InRight)
                      { return ContactKeyBefore(InPrevious.Hot[InLeft].Key, InPrevious.Hot[InRight].Key); });

        std::uint32_t participantCount{0U};
        for (std::uint32_t index = 0U; (index < InCurrentCount) && (participantCount < MaxSupportContacts); ++index)
        {
            const ContactHot& hot{InCurrent.Hot[index]};
            bool Matched{false};
            for (std::uint32_t slot = 0U; slot < InPreviousCount; ++slot)
            {
                if (ContactKeyEqual(hot.Key, InPrevious.Hot[previousOrder[slot]].Key))
                {
                    Matched = true;
                    break;
                }
            }
            if (Matched || (InHysteresisSteps <= 1U))
            {
                OutParticipants[participantCount].Hot = &hot;
                OutParticipants[participantCount].Cold = &InCurrent.Cold[index];
                ++participantCount;
            }
        }

        if ((InHysteresisSteps >= 2U) && (InPreviousCount > 0U) && (participantCount < MaxSupportContacts))
        {
            for (std::uint32_t slot = 0U; (slot < InPreviousCount) && (participantCount < MaxSupportContacts); ++slot)
            {
                const std::uint32_t previousIndex{previousOrder[slot]};
                const ContactHot& hot{InPrevious.Hot[previousIndex]};
                if (KeyPresentIn(InCurrent.Hot, InCurrentCount, hot.Key))
                {
                    continue;
                }
                if (hot.Penetration < InPolicy.HysteresisDepth)
                {
                    continue;
                }
                OutParticipants[participantCount].Hot = &hot;
                OutParticipants[participantCount].Cold = &InPrevious.Cold[previousIndex];
                ++participantCount;
                OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::Retained);
            }
        }

        InsertionSort(OutParticipants,
                      participantCount,
                      [](const Participant& InLeft, const Participant& InRight)
                      { return ContactKeyBefore(InLeft.Hot->Key, InRight.Hot->Key); });
        return participantCount;
    }

    /** @brief OneWay 相对速度门控：放行的接触从聚合中剔除；返回保留数。 */
    [[nodiscard]] std::uint32_t FilterOneWay(const Participant* InParticipants,
                                             std::uint32_t InCount,
                                             const SupportContext& InContext,
                                             SupportFrame& OutFrame,
                                             Participant* OutKept) noexcept
    {
        const OneWayGateInput gateInput{
            InContext.ActorVelocityX, InContext.ActorVelocityY, InContext.ActorVelocityZ, InContext.HasActorVelocity};
        std::uint32_t keptCount{0U};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            const Participant& participant{InParticipants[index]};
            switch (EvaluateOneWayGate(*participant.Hot, *participant.Cold, gateInput))
            {
                case OneWayGate::Gated:
                    OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::OneWayGated);
                    continue;
                case OneWayGate::MissingActorVelocity:
                    OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::MissingActorVelocity);
                    continue;
                case OneWayGate::Open:
                default:
                    break;
            }
            OutKept[keptCount] = participant;
            ++keptCount;
        }
        return keptCount;
    }

    /** @brief 计算各接触的深度权重（穿透钳到皮肤厚度后 +1）；返回总权重。 */
    [[nodiscard]] std::int64_t WeightParticipants(const Participant* InKept,
                                                  std::uint32_t InCount,
                                                  std::int32_t InSkinWidth,
                                                  std::int64_t* OutRawWeight) noexcept
    {
        const std::int64_t depthCap{InSkinWidth > 0 ? static_cast<std::int64_t>(InSkinWidth) : 0};
        std::int64_t totalWeight{0};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            const std::int64_t depth{
                std::clamp(static_cast<std::int64_t>(InKept[index].Hot->Penetration), std::int64_t{0}, depthCap)};
            OutRawWeight[index] = depth + 1;
            totalWeight += OutRawWeight[index];
        }
        return totalWeight;
    }

    /** 聚合后的支撑法线，Q0.15 原始分量。 */
    struct AggregateNormal
    {
        std::int64_t X{0};
        std::int64_t Y{0};
        std::int64_t Z{0};
    };

    /**
     * @brief 用严格正权重把各接触法线做成凸组合；越界时回退到最贴近的接触法线。
     *
     * 全同法线时逐位等于输入法线（不做无用归一化）。定点舍入造成的锥外越界置
     * @c SupportFlag::ConeClamped。
     */
    [[nodiscard]] AggregateNormal AggregateNormalQ15(const Participant* InKept,
                                                     std::uint32_t InCount,
                                                     const std::int64_t* InRawWeight,
                                                     std::int64_t InTotalWeight,
                                                     SupportFrame& OutFrame) noexcept
    {
        const std::int64_t firstX{InKept[0].Hot->NormalX};
        const std::int64_t firstY{InKept[0].Hot->NormalY};
        const std::int64_t firstZ{InKept[0].Hot->NormalZ};
        bool Identical{true};
        for (std::uint32_t index = 1U; index < InCount; ++index)
        {
            if ((InKept[index].Hot->NormalX != firstX) || (InKept[index].Hot->NormalY != firstY) ||
                (InKept[index].Hot->NormalZ != firstZ))
            {
                Identical = false;
                break;
            }
        }

        AggregateNormal normal{};
        normal.X = firstX;
        normal.Y = firstY;
        normal.Z = firstZ;
        if (!Identical)
        {
            std::int64_t accumulatorX{0};
            std::int64_t accumulatorY{0};
            std::int64_t accumulatorZ{0};
            for (std::uint32_t index = 0U; index < InCount; ++index)
            {
                accumulatorX += InRawWeight[index] * InKept[index].Hot->NormalX;
                accumulatorY += InRawWeight[index] * InKept[index].Hot->NormalY;
                accumulatorZ += InRawWeight[index] * InKept[index].Hot->NormalZ;
            }
            const std::int64_t aggregateX{MulDivRound(accumulatorX, 1, InTotalWeight)};
            const std::int64_t aggregateY{MulDivRound(accumulatorY, 1, InTotalWeight)};
            const std::int64_t aggregateZ{MulDivRound(accumulatorZ, 1, InTotalWeight)};
            std::int64_t unitX{0};
            std::int64_t unitY{0};
            std::int64_t unitZ{0};
            if (NormalizeUnitQ15(aggregateX, aggregateY, aggregateZ, unitX, unitY, unitZ))
            {
                normal.X = unitX;
                normal.Y = unitY;
                normal.Z = unitZ;
            }
        }

        std::int64_t axisX{0};
        std::int64_t axisY{0};
        std::int64_t axisZ{0};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            axisX += InKept[index].Hot->NormalX;
            axisY += InKept[index].Hot->NormalY;
            axisZ += InKept[index].Hot->NormalZ;
        }
        std::int64_t unitAxisX{0};
        std::int64_t unitAxisY{0};
        std::int64_t unitAxisZ{0};
        if (NormalizeUnitQ15(axisX, axisY, axisZ, unitAxisX, unitAxisY, unitAxisZ))
        {
            std::int64_t minCos{0};
            for (std::uint32_t index = 0U; index < InCount; ++index)
            {
                const std::int64_t cosine{(InKept[index].Hot->NormalX * unitAxisX) +
                                          (InKept[index].Hot->NormalY * unitAxisY) +
                                          (InKept[index].Hot->NormalZ * unitAxisZ)};
                if ((index == 0U) || (cosine < minCos))
                {
                    minCos = cosine;
                }
            }
            const std::int64_t aggregateCos{(normal.X * unitAxisX) + (normal.Y * unitAxisY) + (normal.Z * unitAxisZ)};
            if (aggregateCos < minCos)
            {
                std::uint32_t bestIndex{0U};
                std::int64_t bestCos{0};
                for (std::uint32_t index = 0U; index < InCount; ++index)
                {
                    const std::int64_t cosine{(normal.X * InKept[index].Hot->NormalX) +
                                              (normal.Y * InKept[index].Hot->NormalY) +
                                              (normal.Z * InKept[index].Hot->NormalZ)};
                    if ((index == 0U) || (cosine > bestCos))
                    {
                        bestCos = cosine;
                        bestIndex = index;
                    }
                }
                normal.X = InKept[bestIndex].Hot->NormalX;
                normal.Y = InKept[bestIndex].Hot->NormalY;
                normal.Z = InKept[bestIndex].Hot->NormalZ;
                OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::ConeClamped);
            }
        }
        return normal;
    }

    /** @brief 统计支撑接触（区分动态与静态）并给出支撑质量。 */
    void EvaluateSupportQuality(const Participant* InKept,
                                std::uint32_t InCount,
                                bool SlopeOk,
                                SupportFrame& OutFrame) noexcept
    {
        std::uint32_t supportCount{0U};
        std::uint32_t dynamicSupportCount{0U};
        std::uint32_t staticSupportCount{0U};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            const ContactCold& cold{*InKept[index].Cold};
            const bool Dynamic{IsDynamicSurface(cold)};
            if (Dynamic)
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::DynamicSurface);
            }
            if (HasSurfaceFlag(cold, SurfaceFlag::Slippery))
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::Slippery);
            }
            if (!HasSurfaceFlag(cold, SurfaceFlag::SupportCapable))
            {
                OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::NotSupportCapable);
                continue;
            }
            ++supportCount;
            if (Dynamic)
            {
                ++dynamicSupportCount;
            }
            else
            {
                ++staticSupportCount;
            }
        }
        OutFrame.SupportContactCount = supportCount;

        SupportQuality quality{SupportQuality::Marginal};
        if (supportCount == 0U)
        {
            quality = SupportQuality::Unsupported;
        }
        else if (dynamicSupportCount == supportCount)
        {
            quality = SupportQuality::Dynamic;
        }
        else if ((staticSupportCount >= 3U) && SlopeOk)
        {
            quality = SupportQuality::Stable;
        }
        OutFrame.SupportQuality = static_cast<std::uint8_t>(quality);
    }

    /** @brief 只统计可牵引接触：份额归一化到 Q0.15，摩擦项 Q0.30。 */
    void AccumulateTraction(const Participant* InKept,
                            std::uint32_t InCount,
                            const std::int64_t* InRawWeight,
                            std::int64_t InTotalWeight,
                            const SupportContext& InContext,
                            SupportFrame& OutFrame) noexcept
    {
        std::int64_t sumWeight{0};
        std::int64_t sumFrictionWeight{0};
        std::uint32_t tractionCount{0U};
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            const ContactCold& cold{*InKept[index].Cold};
            if (!HasSurfaceFlag(cold, SurfaceFlag::SupportCapable))
            {
                continue;
            }
            const std::int64_t weight{MulDivRound(InRawWeight[index], IdentityFrictionRaw, InTotalWeight)};
            const std::uint16_t friction{
                ResolveMaterialFriction(InContext.MaterialFrictionRaw,
                                        InContext.MaterialFrictionCount,
                                        static_cast<std::uint32_t>(cold.Material),
                                        static_cast<std::uint32_t>(SupportFlag::IdentityFriction),
                                        OutFrame.Flags)};
            sumWeight += weight;
            sumFrictionWeight += weight * friction;
            ++tractionCount;
        }
        OutFrame.Traction.SumWeightRaw = ClampToInt32(sumWeight);
        OutFrame.Traction.SumFrictionWeightRaw = ClampToInt32(sumFrictionWeight);
        OutFrame.Traction.ContactCount = tractionCount;
        OutFrame.Traction.ParticipantCount = InCount;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    void ResetSupportFrame(SupportFrame& OutFrame) noexcept
    {
        OutFrame = SupportFrame{};
        OutFrame.SupportQuality = static_cast<std::uint8_t>(SupportQuality::Unsupported);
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
            OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::HysteresisStepsClamped);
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

        Participant participants[MaxSupportContacts]{};
        const std::uint32_t participantCount{CollectParticipants(
            InCurrent, InPrevious, InPolicy, hysteresisSteps, currentCount, previousCount, OutFrame, participants)};
        if (participantCount == 0U)
        {
            return false;
        }

        // OneWay 门控：按相对速度判定，放行者从聚合中剔除（与预算层共用同一份判定）。
        Participant kept[MaxSupportContacts]{};
        const std::uint32_t keptCount{FilterOneWay(participants, participantCount, InContext, OutFrame, kept)};
        if (keptCount == 0U)
        {
            return false;
        }
        OutFrame.ContactCount = keptCount;
        OutFrame.Grounded = 1U;

        std::int64_t rawWeight[MaxSupportContacts]{};
        const std::int64_t totalWeight{WeightParticipants(kept, keptCount, InPolicy.SkinWidth, rawWeight)};
        OutFrame.SumWeightRaw = ClampToInt32(totalWeight);

        const AggregateNormal aggregate{AggregateNormalQ15(kept, keptCount, rawWeight, totalWeight, OutFrame)};
        OutFrame.NormalX = ClampDirectionRaw(aggregate.X);
        OutFrame.NormalY = ClampDirectionRaw(aggregate.Y);
        OutFrame.NormalZ = ClampDirectionRaw(aggregate.Z);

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
        slopeCos = std::clamp(slopeCos, std::int64_t{0}, Math::DirectionMaxRaw);
        OutFrame.MaxSlopeCosRaw = static_cast<std::int16_t>(slopeCos);
        const bool SlopeOk{slopeCos >= InPolicy.MaxSlopeCosRaw};
        if (!SlopeOk)
        {
            OutFrame.Flags |= static_cast<std::uint32_t>(SupportFlag::SlopeRejected);
        }

        EvaluateSupportQuality(kept, keptCount, SlopeOk, OutFrame);

        AccumulateTraction(kept, keptCount, rawWeight, totalWeight, InContext, OutFrame);

        if (keptCount >= 3U)
        {
            BuildSupportPolygon(kept, keptCount, OutFrame.NormalX, OutFrame.NormalY, OutFrame.NormalZ, OutFrame);
        }

        return OutFrame.Grounded != 0U;
    }
}  // namespace Cbl::Kernel::Contacts
