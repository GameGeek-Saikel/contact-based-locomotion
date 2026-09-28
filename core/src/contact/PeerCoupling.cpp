// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PeerCoupling.cpp
 * @brief 对等耦合三档的实现：规范化边、对称分担、位置外推与失效检测（计划 §3 D13 / N19–N21）。
 */

#include <cbl/contact/PeerCoupling.h>

#include <cbl/fixed/FixedMath.h>

#include <cstdint>

namespace
{
    using Cbl::Kernel::Contact::EPeerBodyFlag;
    using Cbl::Kernel::Contact::EPeerCouplingFlag;
    using Cbl::Kernel::Contact::EPeerEdgeFlag;
    using Cbl::Kernel::Contact::EPeerTier;
    using Cbl::Kernel::Contact::MaxPeerBodies;
    using Cbl::Kernel::Contact::MaxPeerEdges;
    using Cbl::Kernel::Contact::PeerBodyCorrection;
    using Cbl::Kernel::Contact::PeerBodyState;
    using Cbl::Kernel::Contact::PeerCouplingInput;
    using Cbl::Kernel::Contact::PeerCouplingResult;
    using Cbl::Kernel::Contact::PeerEdge;
    using Cbl::Kernel::Contact::PeerEdgeCorrection;

    /** Q0.15 的小数位数。 */
    constexpr std::uint32_t Q15Shift{15U};

    /** @return 绝对值。 */
    [[nodiscard]] std::int64_t Magnitude(std::int64_t InValue) noexcept
    {
        return InValue < 0 ? -InValue : InValue;
    }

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
        return Cbl::Kernel::Fixed::MulDivRound(InRaw, InNumerator, InDenominator);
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
}  // namespace

namespace Cbl::Kernel::Contact
{
    PeerCouplingResult SolvePeerCoupling(const PeerCouplingInput& InInput) noexcept
    {
        PeerCouplingResult result{};
        std::uint32_t flags{0U};
        const bool extrapolate{InInput.Extrapolate != 0U};
        if (!extrapolate)
        {
            flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::ExtrapolationDisabled);
        }

        EPeerTier tier{InInput.Tier};
        if (static_cast<std::uint8_t>(tier) >= static_cast<std::uint8_t>(EPeerTier::Count))
        {
            tier = EPeerTier::M1;
            flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::InvalidTier);
        }

        const std::int64_t numerator{static_cast<std::int64_t>(InInput.Delta.Numerator)};
        const std::int64_t denominator{static_cast<std::int64_t>(InInput.Delta.Denominator)};

        // actor：按确定性全序排序，使结果与输入顺序、线程划分无关。
        std::uint32_t bodyCount{0U};
        if (InInput.Bodies != nullptr)
        {
            bodyCount = InInput.BodyCount < MaxPeerBodies ? InInput.BodyCount : MaxPeerBodies;
            if (InInput.BodyCount > MaxPeerBodies)
            {
                flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::BodyOverflow);
            }
        }
        PeerBodyState bodies[MaxPeerBodies]{};
        for (std::uint32_t index = 0U; index < bodyCount; ++index)
        {
            bodies[index] = InInput.Bodies[index];
        }
        for (std::uint32_t index = 1U; index < bodyCount; ++index)
        {
            const PeerBodyState value{bodies[index]};
            std::uint32_t slot{index};
            while ((slot > 0U) && BodyBefore(value, bodies[slot - 1U]))
            {
                bodies[slot] = bodies[slot - 1U];
                --slot;
            }
            bodies[slot] = value;
        }

        for (std::uint32_t index = 0U; index < bodyCount; ++index)
        {
            const PeerBodyState& body{bodies[index]};
            PeerBodyCorrection& correction{result.Bodies[index]};
            correction.ActorId = body.ActorId;

            std::int64_t predictedX{body.PrevPositionX};
            std::int64_t predictedY{body.PrevPositionY};
            std::int64_t predictedZ{body.PrevPositionZ};
            if (extrapolate)
            {
                predictedX += AdvanceByDelta(body.PrevVelocityX, numerator, denominator);
                predictedY += AdvanceByDelta(body.PrevVelocityY, numerator, denominator);
                predictedZ += AdvanceByDelta(body.PrevVelocityZ, numerator, denominator);
            }
            correction.PredictedX = predictedX;
            correction.PredictedY = predictedY;
            correction.PredictedZ = predictedZ;

            const std::int64_t errorX{Magnitude(predictedX - body.ActualPositionX)};
            const std::int64_t errorY{Magnitude(predictedY - body.ActualPositionY)};
            const std::int64_t errorZ{Magnitude(predictedZ - body.ActualPositionZ)};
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
            if ((InInput.FailureThreshold > 0) && (error > InInput.FailureThreshold))
            {
                correction.Flags |= static_cast<std::uint32_t>(EPeerBodyFlag::ExtrapolationFailed);
                flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::FailureDetected);
            }
        }
        result.BodyCount = bodyCount;

        // 边：规范化为 (min id, max id) 并把法线定向，使 swap(A,B) 给出逐位相同的结果。
        std::uint32_t edgeCount{0U};
        if (InInput.Edges != nullptr)
        {
            edgeCount = InInput.EdgeCount < MaxPeerEdges ? InInput.EdgeCount : MaxPeerEdges;
            if (InInput.EdgeCount > MaxPeerEdges)
            {
                flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::EdgeOverflow);
            }
        }
        PeerEdge edges[MaxPeerEdges]{};
        for (std::uint32_t index = 0U; index < edgeCount; ++index)
        {
            const PeerEdge& input{InInput.Edges[index]};
            PeerEdge& edge{edges[index]};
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
        for (std::uint32_t index = 1U; index < edgeCount; ++index)
        {
            const PeerEdge value{edges[index]};
            std::uint32_t slot{index};
            while ((slot > 0U) && EdgeBefore(value, edges[slot - 1U]))
            {
                edges[slot] = edges[slot - 1U];
                --slot;
            }
            edges[slot] = value;
        }

        std::uint32_t outputEdges{0U};
        for (std::uint32_t index = 0U; index < edgeCount; ++index)
        {
            const PeerEdge& edge{edges[index]};
            PeerEdgeCorrection& correction{result.Edges[outputEdges]};
            correction.ActorA = edge.ActorA;
            correction.ActorB = edge.ActorB;
            ++outputEdges;

            const std::int32_t bodyA{FindBodyIndex(result, edge.ActorA)};
            const std::int32_t bodyB{FindBodyIndex(result, edge.ActorB)};
            if ((bodyA < 0) || (bodyB < 0))
            {
                correction.Flags |= static_cast<std::uint32_t>(EPeerEdgeFlag::MissingBody);
                continue;
            }

            std::uint32_t edgeFlags{edge.Flags & static_cast<std::uint32_t>(EPeerEdgeFlag::SameTick)};
            const EPeerTier edgeTier{
                ((tier == EPeerTier::M3) || ((edgeFlags & static_cast<std::uint32_t>(EPeerEdgeFlag::SameTick)) != 0U))
                    ? EPeerTier::M3
                    : tier};
            std::int64_t amount{0};
            if (edgeTier == EPeerTier::M1)
            {
                edgeFlags |= static_cast<std::uint32_t>(EPeerEdgeFlag::Frozen);
            }
            else
            {
                const bool conservative{
                    HasPeerBodyFlag(result.Bodies[bodyA].Flags, EPeerBodyFlag::ExtrapolationFailed) ||
                    HasPeerBodyFlag(result.Bodies[bodyB].Flags, EPeerBodyFlag::ExtrapolationFailed)};
                if (conservative)
                {
                    edgeFlags |= static_cast<std::uint32_t>(EPeerEdgeFlag::Conservative);
                }
                if (edge.Separation < 0)
                {
                    amount = -static_cast<std::int64_t>(edge.Separation);
                }
                else if (!conservative && extrapolate)
                {
                    const PeerBodyState& bodyAState{bodies[static_cast<std::uint32_t>(bodyA)]};
                    const PeerBodyState& bodyBState{bodies[static_cast<std::uint32_t>(bodyB)]};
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
                        const std::int64_t closingSpeed{Cbl::Kernel::Fixed::ShiftRightRound(closing, Q15Shift)};
                        const std::int64_t approach{AdvanceByDelta(closingSpeed, numerator, denominator)};
                        const std::int64_t target{approach + static_cast<std::int64_t>(InInput.SkinWidth)};
                        if (target > edge.Separation)
                        {
                            amount = target - edge.Separation;
                            edgeFlags |= static_cast<std::uint32_t>(EPeerEdgeFlag::Speculative);
                        }
                    }
                }
            }

            if ((amount > 0) && (edgeTier != EPeerTier::M1))
            {
                std::int64_t cap{AdvanceByDelta(InInput.MaxRecoverySpeed, numerator, denominator)};
                if (cap < 0)
                {
                    cap = 0;
                }
                if (amount > cap)
                {
                    amount = cap;
                }
                const std::int64_t half{Cbl::Kernel::Fixed::ShiftRightRound(amount, 1U)};
                const std::int64_t correctionX{Cbl::Kernel::Fixed::MulShiftRound(half, edge.NormalX, Q15Shift)};
                const std::int64_t correctionY{Cbl::Kernel::Fixed::MulShiftRound(half, edge.NormalY, Q15Shift)};
                const std::int64_t correctionZ{Cbl::Kernel::Fixed::MulShiftRound(half, edge.NormalZ, Q15Shift)};
                correction.CorrectionAX = correctionX;
                correction.CorrectionAY = correctionY;
                correction.CorrectionAZ = correctionZ;
                correction.CorrectionBX = -correctionX;
                correction.CorrectionBY = -correctionY;
                correction.CorrectionBZ = -correctionZ;
                result.Bodies[bodyA].CorrectionX += correctionX;
                result.Bodies[bodyA].CorrectionY += correctionY;
                result.Bodies[bodyA].CorrectionZ += correctionZ;
                result.Bodies[bodyB].CorrectionX -= correctionX;
                result.Bodies[bodyB].CorrectionY -= correctionY;
                result.Bodies[bodyB].CorrectionZ -= correctionZ;
                result.Bodies[bodyA].EdgeCount += 1U;
                result.Bodies[bodyB].EdgeCount += 1U;
                if ((edgeFlags & static_cast<std::uint32_t>(EPeerEdgeFlag::Speculative)) != 0U)
                {
                    flags |= static_cast<std::uint32_t>(EPeerCouplingFlag::Speculative);
                }
            }
            correction.Flags = edgeFlags;
        }
        result.EdgeCount = outputEdges;
        result.Flags = flags;
        return result;
    }
}  // namespace Cbl::Kernel::Contact
