// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PeerCouplingTest.cpp
 * @brief 对等耦合三档（M1 / M2 / M3）的验收测试。
 */

#include <Cbl/Core/Contacts/Peer.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <utility>
#include <Cbl/Tests/BitEquality.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::HasPeerBodyFlag;
    using Contacts::HasPeerEdgeFlag;
    using Contacts::HasPeerFlag;
    using Contacts::MaxPeerBodies;
    using Contacts::MaxPeerEdges;
    using Contacts::PeerBodyCorrection;
    using Contacts::PeerBodyFlag;
    using Contacts::PeerBodyState;
    using Contacts::PeerCouplingFlag;
    using Contacts::PeerCouplingInput;
    using Contacts::PeerCouplingResult;
    using Contacts::PeerEdge;
    using Contacts::PeerEdgeCorrection;
    using Contacts::PeerEdgeFlag;
    using Contacts::PeerTier;
    using Contacts::SolvePeerCoupling;

    namespace
    {
        /** 1 m/s 的 1/2^24 m/s 原始值。 */
        constexpr std::int32_t MeterPerSecondRaw{1 << 24};

        /** 60 Hz 步长。 */
        [[nodiscard]] Time::TickDelta Delta60() noexcept
        {
            return Time::TickDelta{1U, 60U, 0U};
        }

        /** @return 一条干净的对等边；法线默认 +Z（指向 ActorA）。 */
        [[nodiscard]] PeerEdge MakeEdge(std::uint32_t InA,
                                        std::uint32_t InB,
                                        std::int16_t InNormalZ,
                                        std::int32_t InSeparation) noexcept
        {
            PeerEdge edge{};
            edge.ActorA = InA;
            edge.ActorB = InB;
            edge.NormalZ = InNormalZ;
            edge.Separation = InSeparation;
            return edge;
        }

        /** @return 默认输入：外推开启、M2、4 m/s 去穿透上限、无失效检测。 */
        [[nodiscard]] PeerCouplingInput MakeInput(const PeerBodyState* InBodies,
                                                  std::uint32_t InBodyCount,
                                                  const PeerEdge* InEdges,
                                                  std::uint32_t InEdgeCount) noexcept
        {
            PeerCouplingInput input{};
            input.Bodies = InBodies;
            input.BodyCount = InBodyCount;
            input.Edges = InEdges;
            input.EdgeCount = InEdgeCount;
            input.Tier = PeerTier::M2;
            input.Extrapolate = 1U;
            input.Delta = Delta60();
            input.SkinWidth = 0;
            input.MaxRecoverySpeed = 4 * MeterPerSecondRaw;
            input.FailureThreshold = 0;
            return input;
        }

    }  // namespace

    TEST(PeerCouplingContract, LayoutIsFrozen)
    {
        static_assert(sizeof(PeerBodyState) == 72U);
        static_assert(sizeof(PeerEdge) == 28U);
        static_assert(sizeof(PeerCouplingInput) == 64U);
        static_assert(sizeof(PeerEdgeCorrection) == 64U);
        static_assert(sizeof(PeerBodyCorrection) == 72U);
        static_assert(sizeof(PeerCouplingResult) == 3216U);
        static_assert(MaxPeerBodies == 16U);
        static_assert(MaxPeerEdges == 32U);
        static_assert(std::is_trivially_copyable_v<PeerCouplingResult>);
        static_assert(std::is_standard_layout_v<PeerCouplingResult>);

        EXPECT_EQ(offsetof(PeerBodyState, PrevPositionX), 8U);
        EXPECT_EQ(offsetof(PeerBodyState, ActualPositionX), 32U);
        EXPECT_EQ(offsetof(PeerBodyState, PrevVelocityX), 56U);
        EXPECT_EQ(offsetof(PeerEdge, NormalX), 8U);
        EXPECT_EQ(offsetof(PeerEdge, Separation), 16U);
        EXPECT_EQ(offsetof(PeerCouplingInput, Delta), 32U);
        EXPECT_EQ(offsetof(PeerEdgeCorrection, CorrectionBX), 32U);
        EXPECT_EQ(offsetof(PeerBodyCorrection, ExtrapolationError), 56U);
        EXPECT_EQ(offsetof(PeerCouplingResult, Edges), 1152U);
    }

    // M1：延迟不变化，位置修正冻结（摩擦由相对速度在求解层处理）。
    TEST(PeerCoupling, M1FreezesPositionCorrection)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[1].ActorId = 2U;
        const PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, -1000)};

        PeerCouplingInput input{MakeInput(bodies, 2U, edges, 1U)};
        input.Tier = PeerTier::M1;
        const PeerCouplingResult result{SolvePeerCoupling(input)};

        ASSERT_EQ(result.EdgeCount, 1U);
        EXPECT_TRUE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::Frozen));
        EXPECT_EQ(result.Edges[0].CorrectionAZ, 0);
        EXPECT_EQ(result.Bodies[0].CorrectionZ, 0);
        EXPECT_EQ(result.Bodies[1].CorrectionZ, 0);
        EXPECT_EQ(result.Bodies[0].EdgeCount, 0U);
    }

    // M2：两个 actor 各承担一半，修正逐位互为相反数。
    TEST(PeerCoupling, M2SplitsOverlapSymmetrically)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[1].ActorId = 2U;
        const PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, -1000)};

        const PeerCouplingResult result{SolvePeerCoupling(MakeInput(bodies, 2U, edges, 1U))};

        ASSERT_EQ(result.BodyCount, 2U);
        ASSERT_EQ(result.EdgeCount, 1U);
        EXPECT_EQ(result.Edges[0].ActorA, 1U);
        EXPECT_EQ(result.Edges[0].ActorB, 2U);
        EXPECT_EQ(result.Edges[0].CorrectionAZ, 500);
        EXPECT_EQ(result.Edges[0].CorrectionBZ, -500);
        EXPECT_EQ(result.Edges[0].CorrectionBX, 0);
        EXPECT_EQ(result.Bodies[0].CorrectionZ, 500);
        EXPECT_EQ(result.Bodies[1].CorrectionZ, -500);
        EXPECT_EQ(result.Bodies[0].EdgeCount, 1U);
        EXPECT_EQ(result.Bodies[1].EdgeCount, 1U);
        EXPECT_FALSE(HasPeerFlag(result.Flags, PeerCouplingFlag::Speculative));
    }

    // 自环边没有可求解的相对运动：跳过并置诊断位，不产生任何修正，也不计入边数。
    TEST(PeerCoupling, SelfEdgeIsSkippedAndFlagged)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[1].ActorId = 2U;
        const PeerEdge edges[1]{MakeEdge(1U, 1U, 32767, -1000)};

        const PeerCouplingResult result{SolvePeerCoupling(MakeInput(bodies, 2U, edges, 1U))};

        EXPECT_TRUE(HasPeerFlag(result.Flags, PeerCouplingFlag::SelfEdge));
        ASSERT_EQ(result.EdgeCount, 1U);
        EXPECT_TRUE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::SelfEdge));
        EXPECT_EQ(result.Bodies[0].CorrectionZ, 0);
        EXPECT_EQ(result.Bodies[0].EdgeCount, 0U);
    }

    // swap(A,B)（含法线取反）给出逐位相同的结果。
    TEST(PeerCoupling, SwapIsBitIdentical)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[1].ActorId = 2U;
        const PeerEdge forward[1]{MakeEdge(1U, 2U, 32767, -1000)};
        const PeerEdge reversed[1]{MakeEdge(2U, 1U, -32767, -1000)};

        const PeerCouplingResult a{SolvePeerCoupling(MakeInput(bodies, 2U, forward, 1U))};
        const PeerCouplingResult b{SolvePeerCoupling(MakeInput(bodies, 2U, reversed, 1U))};

        EXPECT_TRUE(AreBitIdentical(a, b));
        EXPECT_EQ(a.Edges[0].CorrectionAZ, -a.Edges[0].CorrectionBZ);
        EXPECT_EQ(a.Edges[0].CorrectionAX, -a.Edges[0].CorrectionBX);
        EXPECT_EQ(a.Edges[0].CorrectionAY, -a.Edges[0].CorrectionBY);
    }

    // 任意处理顺序（边的输入次序置换）都不改变结果。
    TEST(PeerCoupling, EdgeOrderDoesNotChangeResult)
    {
        PeerBodyState bodies[4]{};
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            bodies[index].ActorId = index + 1U;
        }
        const PeerEdge ordered[2]{MakeEdge(1U, 2U, 32767, -1000), MakeEdge(3U, 4U, 32767, -2000)};
        const PeerEdge reversed[2]{MakeEdge(3U, 4U, 32767, -2000), MakeEdge(1U, 2U, 32767, -1000)};

        const PeerCouplingResult a{SolvePeerCoupling(MakeInput(bodies, 4U, ordered, 2U))};
        const PeerCouplingResult b{SolvePeerCoupling(MakeInput(bodies, 4U, reversed, 2U))};

        EXPECT_TRUE(AreBitIdentical(a, b));
        ASSERT_EQ(a.EdgeCount, 2U);
        EXPECT_EQ(a.Edges[0].ActorA, 1U);
        EXPECT_EQ(a.Edges[1].ActorA, 3U);
        EXPECT_EQ(a.Bodies[0].CorrectionZ, 500);
        EXPECT_EQ(a.Bodies[1].CorrectionZ, -500);
        EXPECT_EQ(a.Bodies[2].CorrectionZ, 1000);
        EXPECT_EQ(a.Bodies[3].CorrectionZ, -1000);
    }

    // 位置外推只作用于位置；开关外推不改变速度、也不注入能量。
    TEST(PeerCoupling, N19ExtrapolationToggleDoesNotInjectEnergy)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[0].PrevVelocityX = 5 * MeterPerSecondRaw;
        bodies[0].ActualPositionX = 1398101;  // = round(5 m/s · dt) 的 1/2^24 m
        bodies[1].ActorId = 2U;
        // 逐元素拷贝代替 memcpy 到类类型数组：PeerBodyState 默认构造非平凡，
        // GCC -Wclass-memaccess 会拒绝类类型目标上的裸内存函数。
        PeerBodyState before[2]{};
        before[0] = bodies[0];
        before[1] = bodies[1];
        bodies[0] = before[0];
        bodies[1] = before[1];

        const PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, -1000)};

        PeerCouplingInput on{MakeInput(bodies, 2U, edges, 1U)};
        on.Extrapolate = 1U;
        PeerCouplingInput off{MakeInput(bodies, 2U, edges, 1U)};
        off.Extrapolate = 0U;

        const PeerCouplingResult withExtrapolation{SolvePeerCoupling(on)};
        const PeerCouplingResult withoutExtrapolation{SolvePeerCoupling(off)};

        // 外推位置：开 ⇒ x(t−1) + v(t−1)·dt；关 ⇒ x(t−1)。
        EXPECT_EQ(withExtrapolation.Bodies[0].PredictedX, 1398101);
        EXPECT_EQ(withoutExtrapolation.Bodies[0].PredictedX, 0);
        EXPECT_EQ(withExtrapolation.Bodies[0].ExtrapolationError, 0);
        EXPECT_TRUE(HasPeerFlag(withoutExtrapolation.Flags, PeerCouplingFlag::ExtrapolationDisabled));
        EXPECT_FALSE(HasPeerFlag(withExtrapolation.Flags, PeerCouplingFlag::ExtrapolationDisabled));

        // 纯重叠修正与速度无关，两次运行给出同一修正。
        EXPECT_EQ(withExtrapolation.Bodies[0].CorrectionZ, 500);
        EXPECT_EQ(withoutExtrapolation.Bodies[0].CorrectionZ, 500);

        // 输入速度与位置修正相互独立：调用后输入体逐位未变，速度平方和不变。
        EXPECT_EQ(std::memcmp(bodies, before, sizeof(bodies)), 0);
        const std::int64_t speedSquaredA{static_cast<std::int64_t>(bodies[0].PrevVelocityX) * bodies[0].PrevVelocityX};
        const std::int64_t speedSquaredB{static_cast<std::int64_t>(before[0].PrevVelocityX) * before[0].PrevVelocityX};
        EXPECT_EQ(speedSquaredA, speedSquaredB);
        EXPECT_EQ(withExtrapolation.Edges[0].CorrectionAX, withoutExtrapolation.Edges[0].CorrectionAX);
        EXPECT_EQ(withExtrapolation.Edges[0].CorrectionBX, withoutExtrapolation.Edges[0].CorrectionBX);
    }

    // 推测性接触：未重叠但 margin = |v_rel|·dt + skin 推断本步会重叠时提前做非穿透投影。
    TEST(PeerCoupling, SpeculativeProjectsBeforeOverlap)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[0].PrevVelocityZ = -5 * MeterPerSecondRaw;
        bodies[1].ActorId = 2U;
        const PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, 1000)};

        PeerCouplingInput speculative{MakeInput(bodies, 2U, edges, 1U)};
        const PeerCouplingResult projected{SolvePeerCoupling(speculative)};
        ASSERT_EQ(projected.EdgeCount, 1U);
        EXPECT_TRUE(HasPeerEdgeFlag(projected.Edges[0].Flags, PeerEdgeFlag::Speculative));
        EXPECT_TRUE(HasPeerFlag(projected.Flags, PeerCouplingFlag::Speculative));
        EXPECT_GT(projected.Bodies[0].CorrectionZ, 0);
        EXPECT_EQ(projected.Bodies[0].CorrectionZ, -projected.Bodies[1].CorrectionZ);

        PeerCouplingInput disabled{speculative};
        disabled.Extrapolate = 0U;
        const PeerCouplingResult plain{SolvePeerCoupling(disabled)};
        EXPECT_FALSE(HasPeerEdgeFlag(plain.Edges[0].Flags, PeerEdgeFlag::Speculative));
        EXPECT_EQ(plain.Bodies[0].CorrectionZ, 0);
    }

    // 高速对向下外推误差有界；急停（实际位置偏离预测超过阈值）触发失效检测，
    // 该对退化为保守模式，且不影响其它对。
    TEST(PeerCoupling, FailureDetectionDegradesOnlyThatPair)
    {
        PeerBodyState bodies[4]{};
        bodies[0].ActorId = 1U;
        bodies[0].PrevVelocityX = 5 * MeterPerSecondRaw;
        bodies[0].ActualPositionX = 0;  // 急停：实际位置没跟上预测 ⇒ 失效
        bodies[1].ActorId = 2U;
        bodies[2].ActorId = 3U;
        bodies[2].PrevVelocityZ = -5 * MeterPerSecondRaw;
        bodies[2].ActualPositionZ = -1398101;  // 与预测一致 ⇒ 不失效
        bodies[3].ActorId = 4U;

        const PeerEdge edges[2]{MakeEdge(1U, 2U, 32767, -1000), MakeEdge(3U, 4U, 32767, 1000)};
        PeerCouplingInput input{MakeInput(bodies, 4U, edges, 2U)};
        input.FailureThreshold = 1000;
        const PeerCouplingResult result{SolvePeerCoupling(input)};

        ASSERT_EQ(result.BodyCount, 4U);
        ASSERT_EQ(result.EdgeCount, 2U);
        EXPECT_TRUE(HasPeerBodyFlag(result.Bodies[0].Flags, PeerBodyFlag::ExtrapolationFailed));
        EXPECT_EQ(result.Bodies[0].ExtrapolationError, 1398101);
        EXPECT_FALSE(HasPeerBodyFlag(result.Bodies[2].Flags, PeerBodyFlag::ExtrapolationFailed));
        EXPECT_TRUE(HasPeerFlag(result.Flags, PeerCouplingFlag::FailureDetected));

        EXPECT_TRUE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::Conservative));
        EXPECT_FALSE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::Speculative));
        EXPECT_EQ(result.Bodies[0].CorrectionZ, 500);  // 真实重叠仍然去穿透
        EXPECT_EQ(result.Bodies[1].CorrectionZ, -500);

        EXPECT_FALSE(HasPeerEdgeFlag(result.Edges[1].Flags, PeerEdgeFlag::Conservative));
        EXPECT_TRUE(HasPeerEdgeFlag(result.Edges[1].Flags, PeerEdgeFlag::Speculative));
        EXPECT_GT(result.Bodies[2].CorrectionZ, 0);
    }

    // 高速对向：误差在阈值内时不失效（误差 = |x_pred − x_actual| 有界）。
    TEST(PeerCoupling, HighSpeedClosingErrorStaysBounded)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[0].PrevVelocityX = 5 * MeterPerSecondRaw;
        bodies[0].ActualPositionX = 1398101 + 500;  // 阈值内
        bodies[1].ActorId = 2U;

        const PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, -1000)};
        PeerCouplingInput input{MakeInput(bodies, 2U, edges, 1U)};
        input.FailureThreshold = 1000;
        const PeerCouplingResult bounded{SolvePeerCoupling(input)};
        EXPECT_EQ(bounded.Bodies[0].ExtrapolationError, 500);
        EXPECT_FALSE(HasPeerBodyFlag(bounded.Bodies[0].Flags, PeerBodyFlag::ExtrapolationFailed));
        EXPECT_FALSE(HasPeerFlag(bounded.Flags, PeerCouplingFlag::FailureDetected));

        bodies[0].ActualPositionX = 1398101 + 5000;  // 阈值外
        const PeerCouplingResult failed{SolvePeerCoupling(input)};
        EXPECT_EQ(failed.Bodies[0].ExtrapolationError, 5000);
        EXPECT_TRUE(HasPeerBodyFlag(failed.Bodies[0].Flags, PeerBodyFlag::ExtrapolationFailed));
        EXPECT_TRUE(HasPeerFlag(failed.Flags, PeerCouplingFlag::FailureDetected));
        EXPECT_TRUE(HasPeerEdgeFlag(failed.Edges[0].Flags, PeerEdgeFlag::Conservative));
    }

    // M3：宿主声明的对走零延迟档（仍与处理顺序无关）。
    TEST(PeerCoupling, M3SameTickPairUsesDeclaredFlag)
    {
        PeerBodyState bodies[2]{};
        bodies[0].ActorId = 1U;
        bodies[1].ActorId = 2U;
        PeerEdge edges[1]{MakeEdge(1U, 2U, 32767, -400)};
        edges[0].Flags = static_cast<std::uint32_t>(PeerEdgeFlag::SameTick);

        PeerCouplingInput input{MakeInput(bodies, 2U, edges, 1U)};
        input.Tier = PeerTier::M2;
        const PeerCouplingResult result{SolvePeerCoupling(input)};

        ASSERT_EQ(result.EdgeCount, 1U);
        EXPECT_TRUE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::SameTick));
        EXPECT_EQ(result.Edges[0].CorrectionAZ, 200);
        EXPECT_EQ(result.Edges[0].CorrectionBZ, -200);
        EXPECT_FALSE(HasPeerEdgeFlag(result.Edges[0].Flags, PeerEdgeFlag::Frozen));

        input.Tier = PeerTier::M3;
        const PeerCouplingResult whole{SolvePeerCoupling(input)};
        EXPECT_EQ(whole.Edges[0].CorrectionAZ, 200);
    }
}  // namespace Cbl::Tests
