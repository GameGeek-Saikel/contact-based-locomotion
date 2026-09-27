// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SupportFrameTest.cpp
 * @brief M0-B / B3 接触聚合与支撑判定的验收测试。
 *
 * 覆盖：布局冻结、N11 法线不越锥（含「平面输入 ⇒ 聚合法线精确等于平面法线」与「斜面不被 up 污染」）、
 * N12 可解释可回放、N14 微法线噪声稳定、N15 坡度滑落与 OneWay 门控、支撑多边形的顶点/面积、
 * 迟滞进入/退出与无状态上限、输入顺序置换与回放逐位一致、动态支撑的支撑质量与牵引基。
 */

#include <cbl/consistency/HashBytes.h>
#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/contact/SupportPolicy.h>

#include <support/GeometryGenerators.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace Cbl::Kernel::Tests
{
    using Contact::ActorContacts;
    using Contact::AggregateSupport;
    using Contact::ContactCold;
    using Contact::ContactHot;
    using Contact::ESupportFlag;
    using Contact::ESupportQuality;
    using Contact::ESurfaceFlag;
    using Contact::HasSupportFlag;
    using Contact::MaxSupportContacts;
    using Contact::MaxSupportPolygonVertices;
    using Contact::SupportContext;
    using Contact::SupportFrame;
    using Contact::SupportPolicy;
    using Contact::TractionBasis;

    namespace
    {
        /** @return 生成器列表的接触段视图。 */
        [[nodiscard]] ActorContacts View(const ContactList& InList) noexcept
        {
            return ActorContacts{InList.Hot, InList.Cold, InList.Count};
        }

        /** @return 空接触段。 */
        [[nodiscard]] ActorContacts EmptyView() noexcept
        {
            return ActorContacts{nullptr, nullptr, 0U};
        }

        /** @return 默认策略（2 帧去抖、2 cm 迟滞、45 度坡、皮肤厚 0.03 m）。 */
        [[nodiscard]] SupportPolicy DefaultPolicy() noexcept
        {
            return Contact::MakeDefaultSupportPolicy();
        }

        /** @return 帧的字节哈希，用于逐位比较。 */
        [[nodiscard]] std::uint64_t HashFrame(const SupportFrame& InFrame) noexcept
        {
            return Consistency::HashBytes(&InFrame, sizeof(SupportFrame), 0U);
        }

        /** @return 两个帧是否逐位相同（含显式保留字段，无隐式填充）。 */
        [[nodiscard]] bool FramesAreBitIdentical(const SupportFrame& InLeft, const SupportFrame& InRight) noexcept
        {
            return std::memcmp(&InLeft, &InRight, sizeof(SupportFrame)) == 0;
        }

        /** @return 反量化并归一化后的法线方向（测试侧浮点，仅用于几何断言）。 */
        [[nodiscard]] void DequantizeNormal(const ContactHot& InHot, double& OutX, double& OutY, double& OutZ) noexcept
        {
            OutX = Contact::DequantizeNormalAxis(InHot.NormalX);
            OutY = Contact::DequantizeNormalAxis(InHot.NormalY);
            OutZ = Contact::DequantizeNormalAxis(InHot.NormalZ);
            const double length{std::sqrt((OutX * OutX) + (OutY * OutY) + (OutZ * OutZ))};
            if (length > 0.0)
            {
                OutX /= length;
                OutY /= length;
                OutZ /= length;
            }
        }

        /** @return 帧法线（反量化并归一化）。 */
        [[nodiscard]] void FrameNormal(const SupportFrame& InFrame, double& OutX, double& OutY, double& OutZ) noexcept
        {
            OutX = static_cast<double>(InFrame.NormalX) * Contact::NormalQuantum;
            OutY = static_cast<double>(InFrame.NormalY) * Contact::NormalQuantum;
            OutZ = static_cast<double>(InFrame.NormalZ) * Contact::NormalQuantum;
            const double length{std::sqrt((OutX * OutX) + (OutY * OutY) + (OutZ * OutZ))};
            if (length > 0.0)
            {
                OutX /= length;
                OutY /= length;
                OutZ /= length;
            }
        }

        /** @return 单位化后的生成器法线。 */
        [[nodiscard]] void UnitNormalOf(const ContactHot& InHot, double& OutX, double& OutY, double& OutZ) noexcept
        {
            DequantizeNormal(InHot, OutX, OutY, OutZ);
        }

        /**
         * @brief 断言聚合法线落在接触法线的凸锥内。
         *
         * 锥 = 各接触法线射线张成的凸锥；用「对称轴 + 最大半顶角」描述：聚合法线到轴的夹角不得超过
         * 各接触法线到轴的最大夹角（浮点容差 0.02 rad 覆盖 Q0.15 量化）。
         */
        void ExpectNormalInsideCone(const ContactList& InList, const SupportFrame& InFrame)
        {
            double axisX{0.0};
            double axisY{0.0};
            double axisZ{0.0};
            for (std::uint32_t index = 0U; index < InList.Count; ++index)
            {
                double x{0.0};
                double y{0.0};
                double z{0.0};
                UnitNormalOf(InList.Hot[index], x, y, z);
                axisX += x;
                axisY += y;
                axisZ += z;
            }
            const double axisLength{std::sqrt((axisX * axisX) + (axisY * axisY) + (axisZ * axisZ))};
            ASSERT_GT(axisLength, 0.0);
            axisX /= axisLength;
            axisY /= axisLength;
            axisZ /= axisLength;

            double halfAngle{0.0};
            for (std::uint32_t index = 0U; index < InList.Count; ++index)
            {
                double x{0.0};
                double y{0.0};
                double z{0.0};
                UnitNormalOf(InList.Hot[index], x, y, z);
                const double cosine{(x * axisX) + (y * axisY) + (z * axisZ)};
                const double angle{std::acos(cosine < -1.0 ? -1.0 : (cosine > 1.0 ? 1.0 : cosine))};
                if (angle > halfAngle)
                {
                    halfAngle = angle;
                }
            }

            double normalX{0.0};
            double normalY{0.0};
            double normalZ{0.0};
            FrameNormal(InFrame, normalX, normalY, normalZ);
            const double cosine{(normalX * axisX) + (normalY * axisY) + (normalZ * axisZ)};
            const double angle{std::acos(cosine < -1.0 ? -1.0 : (cosine > 1.0 ? 1.0 : cosine))};
            EXPECT_LE(angle, halfAngle + 0.02);
        }

        /** @return 一条 OneWay 接触列表：法线 +Z，带 SupportCapable。 */
        [[nodiscard]] ContactList MakeOneWayList(std::uint32_t InCount, std::int32_t InPenetration) noexcept
        {
            ContactList list{};
            list.Count = InCount;
            for (std::uint32_t index = 0U; index < InCount; ++index)
            {
                list.Hot[index] = MakeGeneratorHot(0.0, 0.0, 1.0, InPenetration, index, 700U + index);
                list.Cold[index] = MakeGeneratorCold(0.2 * static_cast<double>(index),
                                                     0.0,
                                                     0.0,
                                                     0.0,
                                                     0.0,
                                                     0.0,
                                                     0U,
                                                     static_cast<std::uint16_t>(FlagSupportCapable | FlagOneWay));
            }
            return list;
        }
    }  // namespace

    TEST(SupportFrameContract, LayoutIsFrozen)
    {
        static_assert(sizeof(SupportFrame) == 160U);
        static_assert(alignof(SupportFrame) == 8U);
        static_assert(std::is_trivially_copyable_v<SupportFrame>);
        static_assert(std::is_standard_layout_v<SupportFrame>);
        static_assert(sizeof(TractionBasis) == 16U);
        static_assert(MaxSupportPolygonVertices == 8U);
        static_assert(MaxSupportContacts == 32U);

        EXPECT_EQ(sizeof(SupportFrame), 160U);
        EXPECT_EQ(alignof(SupportFrame), 8U);
        EXPECT_EQ(offsetof(SupportFrame, NormalX), 0U);
        EXPECT_EQ(offsetof(SupportFrame, NormalY), 2U);
        EXPECT_EQ(offsetof(SupportFrame, NormalZ), 4U);
        EXPECT_EQ(offsetof(SupportFrame, MaxSlopeCosRaw), 6U);
        EXPECT_EQ(offsetof(SupportFrame, SumWeightRaw), 8U);
        EXPECT_EQ(offsetof(SupportFrame, ContactCount), 12U);
        EXPECT_EQ(offsetof(SupportFrame, SupportContactCount), 16U);
        EXPECT_EQ(offsetof(SupportFrame, Flags), 20U);
        EXPECT_EQ(offsetof(SupportFrame, TangentUX), 24U);
        EXPECT_EQ(offsetof(SupportFrame, TangentVX), 32U);
        EXPECT_EQ(offsetof(SupportFrame, OriginX), 40U);
        EXPECT_EQ(offsetof(SupportFrame, OriginY), 48U);
        EXPECT_EQ(offsetof(SupportFrame, OriginZ), 56U);
        EXPECT_EQ(offsetof(SupportFrame, Traction), 64U);
        EXPECT_EQ(offsetof(SupportFrame, PolygonU), 80U);
        EXPECT_EQ(offsetof(SupportFrame, PolygonV), 112U);
        EXPECT_EQ(offsetof(SupportFrame, PolygonAreaRaw), 144U);
        EXPECT_EQ(offsetof(SupportFrame, Grounded), 152U);
        EXPECT_EQ(offsetof(SupportFrame, SupportQuality), 153U);
        EXPECT_EQ(offsetof(SupportFrame, PolygonVertexCount), 154U);
        EXPECT_EQ(offsetof(SupportFrame, Reaction), 155U);
        EXPECT_EQ(offsetof(SupportFrame, Reserved3), 156U);
        EXPECT_EQ(sizeof(TractionBasis), 16U);
        EXPECT_EQ(offsetof(TractionBasis, SumFrictionWeightRaw), 4U);
    }

    TEST(SupportFrameContract, EmptyInputsProduceUnsupportedFrame)
    {
        SupportFrame frame{};
        const bool grounded{AggregateSupport(EmptyView(), EmptyView(), DefaultPolicy(), frame)};
        EXPECT_FALSE(grounded);
        EXPECT_EQ(frame.Grounded, 0U);
        EXPECT_EQ(frame.ContactCount, 0U);
        EXPECT_EQ(frame.SupportContactCount, 0U);
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Unsupported));
        EXPECT_EQ(frame.Flags, 0U);
        EXPECT_EQ(frame.PolygonVertexCount, 0U);
    }

    TEST(SupportFrameContract, FlatPlaneNormalIsExactAndNotContaminatedByUp)
    {
        const ContactList list{MakeFlatPlane(0.6, 0.0, 0.8, 4U, 4194304)};
        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.NormalX, Contact::QuantizeNormalAxis(0.6));
        EXPECT_EQ(frame.NormalY, 0);
        EXPECT_EQ(frame.NormalZ, Contact::QuantizeNormalAxis(0.8));
        EXPECT_NE(frame.NormalZ, Contact::QuantizeNormalAxis(1.0));
        EXPECT_EQ(frame.ContactCount, 4U);
        EXPECT_EQ(frame.SupportContactCount, 4U);
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Stable));
        // up 取内核 +Z：坡度余弦应为 0.8 而不是 1.0，证明聚合法线没有被 up 污染。
        EXPECT_EQ(frame.MaxSlopeCosRaw, Contact::QuantizeNormalAxis(0.8));
    }

    TEST(SupportFrameContract, AggregateNormalStaysInsideContactCone)
    {
        const SupportPolicy policy{DefaultPolicy()};
        const ContactList ridge{MakeRidgedSlope(0.7, 8U)};
        const ContactList pebbles{MakePebbleField(11U, 9U, 0.0)};
        const ContactList noisyPebbles{MakePebbleField(11U, 9U, 0.01, 4242U)};
        const ContactList moving{MakeMovingSupport(65536, 0, 0, 1000, 5U, 4U)};
        const ContactList lists[]{ridge, pebbles, noisyPebbles, moving};

        for (const ContactList& list : lists)
        {
            SupportFrame frame{};
            ASSERT_TRUE(AggregateSupport(View(list), View(list), policy, frame));
            ExpectNormalInsideCone(list, frame);
        }
    }

    TEST(SupportFrameContract, RidgedSlopeStaysGroundedWithoutPerFrameFlips)
    {
        const SupportPolicy policy{DefaultPolicy()};
        std::uint32_t flips{0U};
        bool previousGrounded{false};
        ContactList previous{MakeRidgedSlope(0.0, 8U)};
        for (std::uint32_t tick = 0U; tick < 40U; ++tick)
        {
            const ContactList current{MakeRidgedSlope(0.31 * static_cast<double>(tick), 8U)};
            SupportFrame frame{};
            const bool grounded{AggregateSupport(View(current), View(previous), policy, frame)};
            if ((tick > 0U) && (grounded != previousGrounded))
            {
                ++flips;
            }
            previousGrounded = grounded;
            previous = current;
        }
        std::printf("SUPPORT_FLIPS ridge = %u\n", static_cast<unsigned>(flips));
        EXPECT_LE(flips, 1U);
        EXPECT_TRUE(previousGrounded);
    }

    TEST(SupportFrameContract, PebbleFieldIsStableUnderEpsilonNormalNoise)
    {
        const SupportPolicy policy{DefaultPolicy()};
        std::uint32_t flips{0U};
        bool previousGrounded{false};
        std::int32_t referenceX{0};
        std::int32_t referenceY{0};
        std::int32_t referenceZ{0};
        std::int32_t maxDelta{0};
        ContactList previous{MakePebbleField(7U, 9U, 0.004, 0U)};
        for (std::uint32_t tick = 0U; tick < 32U; ++tick)
        {
            const ContactList current{MakePebbleField(7U, 9U, 0.004, 1000U + tick)};
            SupportFrame frame{};
            const bool grounded{AggregateSupport(View(current), View(previous), policy, frame)};
            if ((tick > 0U) && (grounded != previousGrounded))
            {
                ++flips;
            }
            if (tick == 0U)
            {
                referenceX = frame.NormalX;
                referenceY = frame.NormalY;
                referenceZ = frame.NormalZ;
            }
            else
            {
                const std::int32_t deltaX{frame.NormalX - referenceX};
                const std::int32_t deltaY{frame.NormalY - referenceY};
                const std::int32_t deltaZ{frame.NormalZ - referenceZ};
                const std::int32_t magnitude{(deltaX < 0 ? -deltaX : deltaX) + (deltaY < 0 ? -deltaY : deltaY) +
                                             (deltaZ < 0 ? -deltaZ : deltaZ)};
                if (magnitude > maxDelta)
                {
                    maxDelta = magnitude;
                }
            }
            previousGrounded = grounded;
            previous = current;
        }
        std::printf("SUPPORT_NOISE max normal delta (quanta) = %d\n", static_cast<int>(maxDelta));
        std::printf("SUPPORT_FLIPS pebble = %u\n", static_cast<unsigned>(flips));
        EXPECT_LE(flips, 1U);
        EXPECT_TRUE(previousGrounded);
        EXPECT_LE(maxDelta, 200);
    }

    TEST(SupportFrameContract, HysteresisRequiresTwoConsecutiveFramesToEnter)
    {
        const SupportPolicy policy{DefaultPolicy()};
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 4194304)};

        SupportFrame firstFrame{};
        EXPECT_FALSE(AggregateSupport(View(list), EmptyView(), policy, firstFrame));
        EXPECT_EQ(firstFrame.ContactCount, 0U);
        EXPECT_EQ(firstFrame.Grounded, 0U);

        SupportFrame secondFrame{};
        EXPECT_TRUE(AggregateSupport(View(list), View(list), policy, secondFrame));
        EXPECT_EQ(secondFrame.ContactCount, 3U);
    }

    TEST(SupportFrameContract, HysteresisRetainsOneFrameThenReleases)
    {
        const SupportPolicy policy{DefaultPolicy()};
        const ContactList deep{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 4194304)};

        SupportFrame retained{};
        ASSERT_TRUE(AggregateSupport(EmptyView(), View(deep), policy, retained));
        EXPECT_EQ(retained.ContactCount, 3U);
        EXPECT_TRUE(HasSupportFlag(retained.Flags, ESupportFlag::Retained));

        SupportFrame released{};
        EXPECT_FALSE(AggregateSupport(EmptyView(), EmptyView(), policy, released));
        EXPECT_EQ(released.ContactCount, 0U);
    }

    TEST(SupportFrameContract, ShallowPreviousContactIsNotRetained)
    {
        SupportPolicy policy{DefaultPolicy()};
        const ContactList shallow{MakeFlatPlane(0.0, 0.0, 1.0, 3U, policy.HysteresisDepth - 1)};
        SupportFrame frame{};
        EXPECT_FALSE(AggregateSupport(EmptyView(), View(shallow), policy, frame));
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::Retained));
    }

    TEST(SupportFrameContract, HysteresisStepsAboveTwoIsClampedWithDiagnostic)
    {
        SupportPolicy policy{DefaultPolicy()};
        policy.HysteresisSteps = 5U;
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 4194304)};

        SupportFrame firstFrame{};
        EXPECT_FALSE(AggregateSupport(View(list), EmptyView(), policy, firstFrame));
        EXPECT_TRUE(HasSupportFlag(firstFrame.Flags, ESupportFlag::HysteresisStepsClamped));

        SupportFrame secondFrame{};
        EXPECT_TRUE(AggregateSupport(View(list), View(list), policy, secondFrame));
        EXPECT_TRUE(HasSupportFlag(secondFrame.Flags, ESupportFlag::HysteresisStepsClamped));
    }

    TEST(SupportFrameContract, SupportPolygonSquareHasFourVerticesAndUnitArea)
    {
        ContactList list{};
        list.Count = 4U;
        const double corners[4][2]{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}};
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            list.Hot[index] = MakeGeneratorHot(0.0, 0.0, 1.0, 4194304, index, 800U + index);
            list.Cold[index] =
                MakeGeneratorCold(corners[index][0], corners[index][1], 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        }

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.PolygonVertexCount, 4U);
        EXPECT_EQ(frame.PolygonAreaRaw, 1LL << 48);
        EXPECT_EQ(frame.OriginZ, 0LL);
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::PolygonDegenerate));
    }

    TEST(SupportFrameContract, SupportPolygonExcludesInteriorPoint)
    {
        ContactList list{};
        list.Count = 5U;
        const double points[5][2]{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {0.5, 0.5}};
        for (std::uint32_t index = 0U; index < 5U; ++index)
        {
            list.Hot[index] = MakeGeneratorHot(0.0, 0.0, 1.0, 4194304, index, 900U + index);
            list.Cold[index] =
                MakeGeneratorCold(points[index][0], points[index][1], 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        }

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.PolygonVertexCount, 4U);
        EXPECT_EQ(frame.PolygonAreaRaw, 1LL << 48);
    }

    TEST(SupportFrameContract, SupportPolygonIncludesOutlier)
    {
        ContactList list{};
        list.Count = 5U;
        // 离群点取 (3.0, 0.5)：既扩大凸包，又不会把任何角点吞进边内（仍是 5 个顶点）。
        const double points[5][2]{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {3.0, 0.5}};
        for (std::uint32_t index = 0U; index < 5U; ++index)
        {
            list.Hot[index] = MakeGeneratorHot(0.0, 0.0, 1.0, 4194304, index, 1000U + index);
            list.Cold[index] =
                MakeGeneratorCold(points[index][0], points[index][1], 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        }

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.PolygonVertexCount, 5U);
        EXPECT_EQ(frame.PolygonAreaRaw, 2LL << 48);
        EXPECT_GT(frame.PolygonAreaRaw, 1LL << 48);
    }

    TEST(SupportFrameContract, SupportPolygonDegeneratesForCollinearPoints)
    {
        ContactList list{};
        list.Count = 3U;
        for (std::uint32_t index = 0U; index < 3U; ++index)
        {
            list.Hot[index] = MakeGeneratorHot(0.0, 0.0, 1.0, 4194304, index, 1100U + index);
            list.Cold[index] =
                MakeGeneratorCold(0.5 * static_cast<double>(index), 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        }

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_LT(frame.PolygonVertexCount, 3U);
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::PolygonDegenerate));
        EXPECT_EQ(frame.PolygonAreaRaw, 0LL);
    }

    TEST(SupportFrameContract, SupportPolygonAbsentBelowThreeContacts)
    {
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 2U, 4194304)};
        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.PolygonVertexCount, 0U);
        EXPECT_EQ(frame.PolygonAreaRaw, 0LL);
        EXPECT_EQ(frame.OriginX, 0LL);
    }

    TEST(SupportFrameContract, SteepSlopeIsRejectedAndMarginal)
    {
        const ContactList list{MakeFlatPlane(0.8, 0.0, 0.6, 4U, 4194304)};
        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(frame.MaxSlopeCosRaw, Contact::QuantizeNormalAxis(0.6));
        EXPECT_LT(frame.MaxSlopeCosRaw, DefaultPolicy().MaxSlopeCosRaw);
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::SlopeRejected));
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Marginal));
    }

    TEST(SupportFrameContract, GentleSlopeIsStable)
    {
        const ContactList list{MakeFlatPlane(0.5, 0.0, 0.8660254037844386, 4U, 4194304)};
        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_GT(frame.MaxSlopeCosRaw, DefaultPolicy().MaxSlopeCosRaw);
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::SlopeRejected));
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Stable));
    }

    TEST(SupportFrameContract, OneWayGateBlocksWhenActorApproaches)
    {
        const ContactList list{MakeOneWayList(3U, 4194304)};
        SupportContext context{};
        context.ActorVelocityZ = -65536;
        context.HasActorVelocity = 1U;

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame, context));
        EXPECT_EQ(frame.ContactCount, 3U);
        EXPECT_EQ(frame.Grounded, 1U);
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::OneWayGated));
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::MissingActorVelocity));
    }

    TEST(SupportFrameContract, OneWayGatePassesThroughWhenActorRecedes)
    {
        const ContactList list{MakeOneWayList(3U, 4194304)};
        SupportContext context{};
        context.ActorVelocityZ = 65536;
        context.HasActorVelocity = 1U;

        SupportFrame frame{};
        EXPECT_FALSE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame, context));
        EXPECT_EQ(frame.ContactCount, 0U);
        EXPECT_EQ(frame.Grounded, 0U);
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::OneWayGated));
    }

    TEST(SupportFrameContract, OneWayWithoutActorVelocityIsConservativelyRejected)
    {
        const ContactList list{MakeOneWayList(3U, 4194304)};
        SupportFrame frame{};
        EXPECT_FALSE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame, SupportContext{}));
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::MissingActorVelocity));
        EXPECT_EQ(frame.ContactCount, 0U);
    }

    TEST(SupportFrameContract, OneWayUsesRelativeVelocityAgainstSurfaceMotion)
    {
        const ContactList list{MakeOneWayList(3U, 4194304)};
        SupportContext context{};
        context.ActorVelocityZ = 65536;
        context.HasActorVelocity = 1U;
        // 表面以 2 m/s 沿 +Z 运动：相对速度变为 -1 m/s，应重新变为阻挡。
        ContactList moving{list};
        for (std::uint32_t index = 0U; index < moving.Count; ++index)
        {
            moving.Cold[index].SurfaceVelocityZ = 131072;
        }

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(moving), View(moving), DefaultPolicy(), frame, context));
        EXPECT_EQ(frame.ContactCount, 3U);
        EXPECT_FALSE(HasSupportFlag(frame.Flags, ESupportFlag::OneWayGated));
    }

    TEST(SupportFrameContract, DynamicSupportHasDynamicQualityAndTractionBasis)
    {
        const ContactList list{MakeMovingSupport(65536, 0, 0, 1000, 7U, 4U)};
        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Dynamic));
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::DynamicSurface));
        EXPECT_EQ(frame.Traction.ContactCount, 4U);
        EXPECT_EQ(frame.Traction.ParticipantCount, frame.ContactCount);
        EXPECT_GT(frame.Traction.SumWeightRaw, 0);
        EXPECT_GT(frame.Traction.SumFrictionWeightRaw, 0);
        // 没有材质表：mu 取中性占位并置诊断位。
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::IdentityFriction));
        EXPECT_NEAR(static_cast<double>(frame.Traction.SumWeightRaw) * Contact::NormalQuantum, 1.0, 0.01);
    }

    TEST(SupportFrameContract, MaterialFrictionTableFeedsTractionBasis)
    {
        ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 4U, 4194304)};
        for (std::uint32_t index = 0U; index < list.Count; ++index)
        {
            list.Cold[index].Material = static_cast<std::uint16_t>(index % 2U);
        }

        SupportFrame identityFrame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), identityFrame));
        EXPECT_TRUE(HasSupportFlag(identityFrame.Flags, ESupportFlag::IdentityFriction));

        const std::uint16_t friction[2]{32767U, 8192U};
        SupportContext context{};
        context.MaterialFrictionRaw = friction;
        context.MaterialFrictionCount = 2U;
        SupportFrame tableFrame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), tableFrame, context));
        EXPECT_FALSE(HasSupportFlag(tableFrame.Flags, ESupportFlag::IdentityFriction));
        EXPECT_EQ(tableFrame.Traction.SumWeightRaw, identityFrame.Traction.SumWeightRaw);
        EXPECT_LT(tableFrame.Traction.SumFrictionWeightRaw, identityFrame.Traction.SumFrictionWeightRaw);
        EXPECT_GT(tableFrame.Traction.SumFrictionWeightRaw, 0);
    }

    TEST(SupportFrameContract, SlipperyAndNotSupportCapableAreReported)
    {
        ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 4U, 4194304)};
        list.Cold[0].Flags = static_cast<std::uint16_t>(FlagSupportCapable | FlagSlippery);
        list.Cold[1].Flags = 0U;

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(View(list), View(list), DefaultPolicy(), frame));
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::Slippery));
        EXPECT_TRUE(HasSupportFlag(frame.Flags, ESupportFlag::NotSupportCapable));
        EXPECT_EQ(frame.SupportContactCount, 3U);
        EXPECT_EQ(frame.ContactCount, 4U);
        EXPECT_EQ(static_cast<int>(frame.SupportQuality), static_cast<int>(ESupportQuality::Stable));
    }

    TEST(SupportFrameContract, SupportReactionIsPassedThroughUnchanged)
    {
        const ContactList list{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 4194304)};
        for (const Contact::ESupportReaction reaction :
             {Contact::ESupportReaction::None, Contact::ESupportReaction::Impulse})
        {
            SupportPolicy policy{DefaultPolicy()};
            policy.Reaction = reaction;
            SupportFrame frame{};
            ASSERT_TRUE(AggregateSupport(View(list), View(list), policy, frame));
            EXPECT_EQ(frame.Reaction, static_cast<std::uint8_t>(reaction));
        }
    }

    TEST(SupportFrameContract, InputOrderPermutationIsBitIdentical)
    {
        const ContactList canonical{MakePebbleField(23U, 9U, 0.005, 99U)};
        SupportFrame reference{};
        ASSERT_TRUE(AggregateSupport(View(canonical), View(canonical), DefaultPolicy(), reference));

        const std::uint32_t strides[]{2U, 4U, 5U, 7U, 8U};
        for (const std::uint32_t stride : strides)
        {
            ContactList permuted{};
            permuted.Count = canonical.Count;
            for (std::uint32_t step = 0U; step < canonical.Count; ++step)
            {
                const std::uint32_t source{(step * stride) % canonical.Count};
                permuted.Hot[step] = canonical.Hot[source];
                permuted.Cold[step] = canonical.Cold[source];
            }
            SupportFrame frame{};
            ASSERT_TRUE(AggregateSupport(View(permuted), View(permuted), DefaultPolicy(), frame));
            EXPECT_TRUE(FramesAreBitIdentical(reference, frame)) << "stride=" << stride;
            EXPECT_EQ(HashFrame(frame), HashFrame(reference)) << "stride=" << stride;
        }
        std::printf("SUPPORT_FRAME_HASH permuted reference = 0x%016llX\n",
                    static_cast<unsigned long long>(HashFrame(reference)));
    }

    TEST(SupportFrameContract, ReplayTwiceIsBitIdentical)
    {
        const ContactList current{MakeRidgedSlope(1.25, 9U)};
        const ContactList previous{MakeRidgedSlope(0.95, 9U)};
        SupportFrame first{};
        SupportFrame second{};
        ASSERT_TRUE(AggregateSupport(View(current), View(previous), DefaultPolicy(), first));
        ASSERT_TRUE(AggregateSupport(View(current), View(previous), DefaultPolicy(), second));
        EXPECT_TRUE(FramesAreBitIdentical(first, second));
        EXPECT_EQ(HashFrame(first), HashFrame(second));
        std::printf("SUPPORT_FRAME_HASH replay = 0x%016llX\n", static_cast<unsigned long long>(HashFrame(first)));
    }

    TEST(SupportFrameContract, SingleSnapshotHysteresisBridgesExactlyOneDropoutFrame)
    {
        // 只有一份历史快照，所以迟滞的**保证**是：进入需连续两帧、退出保留 1 帧；
        // 而「丢失 1 帧后的重新获取」需要再次连续两帧——单快照无法跨过丢失帧记住更早的确认。
        // 这是本层明确的上限（ESupportFlag::HysteresisStepsClamped 已说明 >2 需多帧历史）。
        const SupportPolicy policy{DefaultPolicy()};
        const ContactList present{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 4194304)};
        const ContactList absent{};

        struct Step
        {
            const ContactList* Current;
            const ContactList* Previous;
            bool ExpectedGrounded;
            bool ExpectedRetained;
        };
        const Step steps[]{{&present, &absent, false, false},
                           {&present, &present, true, false},
                           {&absent, &present, true, true},
                           {&present, &absent, false, false},
                           {&present, &present, true, false}};

        std::uint32_t retainedFrames{0U};
        for (const Step& step : steps)
        {
            SupportFrame frame{};
            const bool grounded{AggregateSupport(View(*step.Current), View(*step.Previous), policy, frame)};
            EXPECT_EQ(grounded, step.ExpectedGrounded);
            EXPECT_EQ(HasSupportFlag(frame.Flags, ESupportFlag::Retained), step.ExpectedRetained);
            if (HasSupportFlag(frame.Flags, ESupportFlag::Retained))
            {
                ++retainedFrames;
            }
        }
        std::printf("SUPPORT_HYSTERESIS retained frames = %u\n", static_cast<unsigned>(retainedFrames));
        EXPECT_EQ(retainedFrames, 1U);
    }
}  // namespace Cbl::Kernel::Tests
