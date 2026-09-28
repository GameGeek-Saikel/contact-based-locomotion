// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Peer.cpp
 * @brief 对等耦合三档的实现：规范化边、对称分担、位置外推与失效检测。
 */

#include <Cbl/Core/Contacts/Peer.h>

#include <cstdint>

#include <Cbl/Core/Contacts/Detail/ContactMath.h>
#include <Cbl/Math/Detail/Algorithm.h>
#include <Cbl/Math/FixedMath.h>

namespace
{
    using Cbl::Kernel::Contacts::HasPeerBodyFlag;
    using Cbl::Kernel::Contacts::MaxPeerBodies;
    using Cbl::Kernel::Contacts::MaxPeerEdges;
    using Cbl::Kernel::Contacts::PeerBodyCorrection;
    using Cbl::Kernel::Contacts::PeerBodyFlag;
    using Cbl::Kernel::Contacts::PeerBodyState;
    using Cbl::Kernel::Contacts::PeerCouplingFlag;
    using Cbl::Kernel::Contacts::PeerCouplingInput;
    using Cbl::Kernel::Contacts::PeerCouplingResult;
    using Cbl::Kernel::Contacts::PeerEdge;
    using Cbl::Kernel::Contacts::PeerEdgeCorrection;
    using Cbl::Kernel::Contacts::PeerEdgeFlag;
    using Cbl::Kernel::Contacts::PeerTier;
    using Cbl::Kernel::Math::Magnitude;
    using Cbl::Kernel::Math::MulShiftRound;
    using Cbl::Kernel::Math::ShiftRightRound;
    using Cbl::Kernel::Math::Detail::InsertionSort;

    constexpr std::uint32_t Q15Shift{15U};

    /** @return Q0.15 分量取反，INT16 最小值饱和到最大值而不是回绕。 */
    [[nodiscard]] std::int16_t NegateQ15(std::int16_t InValue) noexcept
    {
        return InValue == -32768 ? static_cast<std::int16_t>(32767) : static_cast<std::int16_t>(-InValue);
    }

    /** @return 速度原始值乘以 dt（有理数）；分母为 0 时返回 0。 */
    [[nodiscard]] std::int64_t AdvanceByDelta(std::int64_t InRaw,
                                              const std::int64_t InNumerator,
                                              const std::int64_t InDenominator) noexcept
    {
        if (InDenominator <= 0)
        {
            return 0;
        }
        return Cbl::Kernel::Math::MulDivRound(InRaw, InNumerator, InDenominator);
    }

    /** @return 两个 actor 状态的确定性全序（id 优先，其余字段逐项兜底）。 */
    [[nodiscard]] bool BodyBefore(const PeerBodyState& InLeft, const PeerBodyState& InRight) noexcept
    {
        if (InLeft.ActorId != InRight.ActorId)
        {
            return InLeft.ActorId < InRight.ActorId;
        }
        const std::int64_t leftPositions[6]{InLeft.PrevPositionX,
                                            InLeft.PrevPositionY,
                                            InLeft.PrevPositionZ,
                                            InLeft.ActualPositionX,
                                            InLeft.ActualPositionY,
                                            InLeft.ActualPositionZ};
        const std::int64_t rightPositions[6]{InRight.PrevPositionX,
                                             InRight.PrevPositionY,
                                             InRight.PrevPositionZ,
                                             InRight.ActualPositionX,
                                             InRight.ActualPositionY,
                                             InRight.ActualPositionZ};
        for (int index = 0; index < 6; ++index)
        {
            if (leftPositions[index] != rightPositions[index])
            {
                return leftPositions[index] < rightPositions[index];
            }
        }
        const std::int32_t leftVelocities[3]{InLeft.PrevVelocityX, InLeft.PrevVelocityY, InLeft.PrevVelocityZ};
        const std::int32_t rightVelocities[3]{InRight.PrevVelocityX, InRight.PrevVelocityY, InRight.PrevVelocityZ};
        for (int index = 0; index < 3; ++index)
        {
            if (leftVelocities[index] != rightVelocities[index])
            {
                return leftVelocities[index] < rightVelocities[index];
            }
        }
        return InLeft.Flags < InRight.Flags;
    }

    /** @return 规范化边（lo id, hi id, 法线, 分离量）的确定性全序。 */
    [[nodiscard]] bool EdgeBefore(const PeerEdge& InLeft, const PeerEdge& InRight) noexcept
    {
        if (InLeft.ActorA != InRight.ActorA)
        {
            return InLeft.ActorA < InRight.ActorA;
        }
        if (InLeft.ActorB != InRight.ActorB)
        {
            return InLeft.ActorB < InRight.ActorB;
        }
        if (InLeft.NormalX != InRight.NormalX)
        {
            return InLeft.NormalX < InRight.NormalX;
        }
        if (InLeft.NormalY != InRight.NormalY)
        {
            return InLeft.NormalY < InRight.NormalY;
        }
        if (InLeft.NormalZ != InRight.NormalZ)
        {
            return InLeft.NormalZ < InRight.NormalZ;
        }
        if (InLeft.Separation != InRight.Separation)
        {
            return InLeft.Separation < InRight.Separation;
        }
        return InLeft.Flags < InRight.Flags;
    }

    /** @return actor 在结果表里的下标；找不到返回 -1。 */
    [[nodiscard]] std::int32_t FindBodyIndex(const PeerCouplingResult& InResult, std::uint32_t InActorId) noexcept
    {
        for (std::uint32_t index = 0U; index < InResult.BodyCount; ++index)
        {
            if (InResult.Bodies[index].ActorId == InActorId)
            {
                return static_cast<std::int32_t>(index);
            }
        }
        return -1;
    }

    /**
     * @brief 归一化并按确定性全序排列 actor。
     *
     * @return 有效 actor 数；输入超出容量时置 @c PeerCouplingFlag::BodyOverflow。
     */
    [[nodiscard]] std::uint32_t NormalizeBodies(const PeerCouplingInput& InInput,
                                                PeerBodyState (&OutBodies)[MaxPeerBodies],
                                                std::uint32_t& InOutFlags) noexcept
    {
        if (InInput.Bodies == nullptr)
        {
            return 0U;
        }
        const std::uint32_t count{InInput.BodyCount < MaxPeerBodies ? InInput.BodyCount : MaxPeerBodies};
        if (InInput.BodyCount > MaxPeerBodies)
        {
            InOutFlags |= static_cast<std::uint32_t>(PeerCouplingFlag::BodyOverflow);
        }
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            OutBodies[index] = InInput.Bodies[index];
        }
        InsertionSort(OutBodies,
                      count,
                      [](const PeerBodyState& InLeft, const PeerBodyState& InRight)
                      { return BodyBefore(InLeft, InRight); });
        return count;
    }

    /** 求解过程中的只读上下文：输入、已排序 actor、档位与有理步长。 */
    struct PeerSolveContext
    {
        const PeerCouplingInput* Input{nullptr};
        const PeerBodyState* Bodies{nullptr};
        PeerTier Tier{PeerTier::M1};
        bool Extrapolate{false};
        std::int64_t Numerator{0};
        std::int64_t Denominator{1};
    };

    /** @brief 逐 actor 做位置外推与失效检测，结果写入 @p InOutResult。 */
    void ExtrapolateBodies(const PeerBodyState (&InBodies)[MaxPeerBodies],
                           std::uint32_t InBodyCount,
                           const PeerSolveContext& InContext,
                           PeerCouplingResult& InOutResult,
                           std::uint32_t& InOutFlags) noexcept
    {
        for (std::uint32_t index = 0U; index < InBodyCount; ++index)
        {
            const PeerBodyState& body{InBodies[index]};
            PeerBodyCorrection& correction{InOutResult.Bodies[index]};
            correction.ActorId = body.ActorId;

            std::int64_t predictedX{body.PrevPositionX};
            std::int64_t predictedY{body.PrevPositionY};
            std::int64_t predictedZ{body.PrevPositionZ};
            if (InContext.Extrapolate)
            {
                predictedX += AdvanceByDelta(body.PrevVelocityX, InContext.Numerator, InContext.Denominator);
                predictedY += AdvanceByDelta(body.PrevVelocityY, InContext.Numerator, InContext.Denominator);
                predictedZ += AdvanceByDelta(body.PrevVelocityZ, InContext.Numerator, InContext.Denominator);
            }
            correction.PredictedX = predictedX;
            correction.PredictedY = predictedY;
            correction.PredictedZ = predictedZ;

            const std::int64_t errorX{static_cast<std::int64_t>(Magnitude(predictedX - body.ActualPositionX))};
            const std::int64_t errorY{static_cast<std::int64_t>(Magnitude(predictedY - body.ActualPositionY))};
            const std::int64_t errorZ{static_cast<std::int64_t>(Magnitude(predictedZ - body.ActualPositionZ))};
            std::int64_t error{errorX};
            if (errorY > error)
            {
                error = errorY;
            }
            if (errorZ > error)
            {
                error = errorZ;
            }
            correction.ExtrapolationError = error;
            if ((InContext.Input->FailureThreshold > 0) && (error > InContext.Input->FailureThreshold))
            {
                correction.Flags |= static_cast<std::uint32_t>(PeerBodyFlag::ExtrapolationFailed);
                InOutFlags |= static_cast<std::uint32_t>(PeerCouplingFlag::FailureDetected);
            }
        }
        InOutResult.BodyCount = InBodyCount;
    }

    /**
     * @brief 归一化为 @c (min id, max id) 并把法线定向，使 swap(A, B) 逐位等价。
     *
     * @return 有效边数；输入超出容量时置 @c PeerCouplingFlag::EdgeOverflow。
     */
    [[nodiscard]] std::uint32_t NormalizeEdges(const PeerCouplingInput& InInput,
                                               PeerEdge (&OutEdges)[MaxPeerEdges],
                                               std::uint32_t& InOutFlags) noexcept
    {
        if (InInput.Edges == nullptr)
        {
            return 0U;
        }
        const std::uint32_t count{InInput.EdgeCount < MaxPeerEdges ? InInput.EdgeCount : MaxPeerEdges};
        if (InInput.EdgeCount > MaxPeerEdges)
        {
            InOutFlags |= static_cast<std::uint32_t>(PeerCouplingFlag::EdgeOverflow);
        }
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            const PeerEdge& input{InInput.Edges[index]};
            PeerEdge& edge{OutEdges[index]};
            if (input.ActorA <= input.ActorB)
            {
                edge.ActorA = input.ActorA;
                edge.ActorB = input.ActorB;
                edge.NormalX = input.NormalX;
                edge.NormalY = input.NormalY;
                edge.NormalZ = input.NormalZ;
            }
            else
            {
                edge.ActorA = input.ActorB;
                edge.ActorB = input.ActorA;
                edge.NormalX = NegateQ15(input.NormalX);
                edge.NormalY = NegateQ15(input.NormalY);
                edge.NormalZ = NegateQ15(input.NormalZ);
            }
            edge.Separation = input.Separation;
            edge.Flags = input.Flags;
        }
        InsertionSort(OutEdges,
                      count,
                      [](const PeerEdge& InLeft, const PeerEdge& InRight) { return EdgeBefore(InLeft, InRight); });
        return count;
    }

    /**
     * @brief 逐边求解位置修正并写入 @p InOutResult。
     *
     * M1 档冻结；其余档位按「真实重叠优先，否则推测性非穿透」求修正量，两半逐位互为相反数。
     *
     * @return 输出的边数。
     */
    [[nodiscard]] std::uint32_t ApplyEdgeCorrections(const PeerEdge (&InEdges)[MaxPeerEdges],
                                                     std::uint32_t InEdgeCount,
                                                     const PeerSolveContext& InContext,
                                                     PeerCouplingResult& InOutResult,
                                                     std::uint32_t& InOutFlags) noexcept
    {
        std::uint32_t outputEdges{0U};
        for (std::uint32_t index = 0U; index < InEdgeCount; ++index)
        {
            const PeerEdge& edge{InEdges[index]};
            PeerEdgeCorrection& correction{InOutResult.Edges[outputEdges]};
            correction.ActorA = edge.ActorA;
            correction.ActorB = edge.ActorB;
            ++outputEdges;

            // 自环没有可求解的相对运动，两半修正互相抵消却仍会占用边数；跳过并置诊断位。
            if (edge.ActorA == edge.ActorB)
            {
                correction.Flags |= static_cast<std::uint32_t>(PeerEdgeFlag::SelfEdge);
                InOutFlags |= static_cast<std::uint32_t>(PeerCouplingFlag::SelfEdge);
                continue;
            }

            const std::int32_t bodyA{FindBodyIndex(InOutResult, edge.ActorA)};
            const std::int32_t bodyB{FindBodyIndex(InOutResult, edge.ActorB)};
            if ((bodyA < 0) || (bodyB < 0))
            {
                correction.Flags |= static_cast<std::uint32_t>(PeerEdgeFlag::MissingBody);
                continue;
            }

            std::uint32_t edgeFlags{edge.Flags & static_cast<std::uint32_t>(PeerEdgeFlag::SameTick)};
            const PeerTier edgeTier{((InContext.Tier == PeerTier::M3) ||
                                     ((edgeFlags & static_cast<std::uint32_t>(PeerEdgeFlag::SameTick)) != 0U))
                                        ? PeerTier::M3
                                        : InContext.Tier};
            std::int64_t amount{0};
            if (edgeTier == PeerTier::M1)
            {
                edgeFlags |= static_cast<std::uint32_t>(PeerEdgeFlag::Frozen);
            }
            else
            {
                const bool Conservative{
                    HasPeerBodyFlag(InOutResult.Bodies[bodyA].Flags, PeerBodyFlag::ExtrapolationFailed) ||
                    HasPeerBodyFlag(InOutResult.Bodies[bodyB].Flags, PeerBodyFlag::ExtrapolationFailed)};
                if (Conservative)
                {
                    edgeFlags |= static_cast<std::uint32_t>(PeerEdgeFlag::Conservative);
                }
                if (edge.Separation < 0)
                {
                    amount = -static_cast<std::int64_t>(edge.Separation);
                }
                else if (!Conservative && InContext.Extrapolate)
                {
                    const PeerBodyState& bodyAState{InContext.Bodies[static_cast<std::uint32_t>(bodyA)]};
                    const PeerBodyState& bodyBState{InContext.Bodies[static_cast<std::uint32_t>(bodyB)]};
                    const std::int64_t relativeX{static_cast<std::int64_t>(bodyAState.PrevVelocityX) -
                                                 bodyBState.PrevVelocityX};
                    const std::int64_t relativeY{static_cast<std::int64_t>(bodyAState.PrevVelocityY) -
                                                 bodyBState.PrevVelocityY};
                    const std::int64_t relativeZ{static_cast<std::int64_t>(bodyAState.PrevVelocityZ) -
                                                 bodyBState.PrevVelocityZ};
                    const std::int64_t closing{
                        -((relativeX * edge.NormalX) + (relativeY * edge.NormalY) + (relativeZ * edge.NormalZ))};
                    if (closing > 0)
                    {
                        const std::int64_t closingSpeed{ShiftRightRound(closing, Q15Shift)};
                        const std::int64_t approach{
                            AdvanceByDelta(closingSpeed, InContext.Numerator, InContext.Denominator)};
                        const std::int64_t target{approach + static_cast<std::int64_t>(InContext.Input->SkinWidth)};
                        if (target > edge.Separation)
                        {
                            amount = target - edge.Separation;
                            edgeFlags |= static_cast<std::uint32_t>(PeerEdgeFlag::Speculative);
                        }
                    }
                }
            }

            if ((amount > 0) && (edgeTier != PeerTier::M1))
            {
                std::int64_t cap{
                    AdvanceByDelta(InContext.Input->MaxRecoverySpeed, InContext.Numerator, InContext.Denominator)};
                if (cap < 0)
                {
                    cap = 0;
                }
                if (amount > cap)
                {
                    amount = cap;
                }
                const std::int64_t half{ShiftRightRound(amount, 1U)};
                const std::int64_t correctionX{MulShiftRound(half, edge.NormalX, Q15Shift)};
                const std::int64_t correctionY{MulShiftRound(half, edge.NormalY, Q15Shift)};
                const std::int64_t correctionZ{MulShiftRound(half, edge.NormalZ, Q15Shift)};
                correction.CorrectionAX = correctionX;
                correction.CorrectionAY = correctionY;
                correction.CorrectionAZ = correctionZ;
                correction.CorrectionBX = -correctionX;
                correction.CorrectionBY = -correctionY;
                correction.CorrectionBZ = -correctionZ;
                InOutResult.Bodies[bodyA].CorrectionX += correctionX;
                InOutResult.Bodies[bodyA].CorrectionY += correctionY;
                InOutResult.Bodies[bodyA].CorrectionZ += correctionZ;
                InOutResult.Bodies[bodyB].CorrectionX -= correctionX;
                InOutResult.Bodies[bodyB].CorrectionY -= correctionY;
                InOutResult.Bodies[bodyB].CorrectionZ -= correctionZ;
                InOutResult.Bodies[bodyA].EdgeCount += 1U;
                InOutResult.Bodies[bodyB].EdgeCount += 1U;
                if ((edgeFlags & static_cast<std::uint32_t>(PeerEdgeFlag::Speculative)) != 0U)
                {
                    InOutFlags |= static_cast<std::uint32_t>(PeerCouplingFlag::Speculative);
                }
            }
            correction.Flags = edgeFlags;
        }
        return outputEdges;
    }
}  // namespace

namespace Cbl::Kernel::Contacts
{
    PeerCouplingResult SolvePeerCoupling(const PeerCouplingInput& InInput) noexcept
    {
        PeerCouplingResult result{};
        std::uint32_t flags{0U};
        const bool Extrapolate{InInput.Extrapolate != 0U};
        if (!Extrapolate)
        {
            flags |= static_cast<std::uint32_t>(PeerCouplingFlag::ExtrapolationDisabled);
        }

        PeerTier tier{InInput.Tier};
        if (static_cast<std::uint8_t>(tier) >= static_cast<std::uint8_t>(PeerTier::Count))
        {
            tier = PeerTier::M1;
            flags |= static_cast<std::uint32_t>(PeerCouplingFlag::InvalidTier);
        }

        PeerSolveContext context{};
        context.Input = &InInput;
        context.Tier = tier;
        context.Extrapolate = Extrapolate;
        context.Numerator = static_cast<std::int64_t>(InInput.Delta.Numerator);
        context.Denominator = static_cast<std::int64_t>(InInput.Delta.Denominator);

        PeerBodyState bodies[MaxPeerBodies]{};
        const std::uint32_t bodyCount{NormalizeBodies(InInput, bodies, flags)};
        context.Bodies = bodies;
        ExtrapolateBodies(bodies, bodyCount, context, result, flags);

        PeerEdge edges[MaxPeerEdges]{};
        const std::uint32_t edgeCount{NormalizeEdges(InInput, edges, flags)};

        result.EdgeCount = ApplyEdgeCorrections(edges, edgeCount, context, result, flags);
        result.Flags = flags;
        return result;
    }
}  // namespace Cbl::Kernel::Contacts
