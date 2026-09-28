// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactBudgetTest.cpp
 * @brief M0-B / B5 接触预算的验收测试（规范 §9.4）。
 *
 * 覆盖：布局冻结；两种模型的 N_k 分配与 Σ N_k 语义；两帧迟滞；F_traction = Σ μ_k·N_k；
 * OneWay 门控；牵引消耗记账；输入顺序置换逐位一致。
 */

#include <cbl/contact/ContactBudget.h>
#include <cbl/contact/ContactTypes.h>

#include <support/ContactSolveSupport.h>
#include <support/GeometryGenerators.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <type_traits>
#include <utility>

namespace Cbl::Kernel::Tests
{
    using Contact::BudgetPoint;
    using Contact::BuildContactBudget;
    using Contact::ContactBudget;
    using Contact::ContactBudgetConfig;
    using Contact::ContactBudgetInput;
    using Contact::DequantizeForceRaw;
    using Contact::EBudgetFlag;
    using Contact::EBudgetModel;
    using Contact::HasBudgetFlag;
    using Contact::MaxBudgetPoints;
    using Contact::QuantizeForceRaw;
    using Contact::SupportContext;
    using Contact::SupportPolicy;
    using Contact::TractionAccount;

    namespace
    {
        /** 60 Hz 下的标准质量与重力。 */
        constexpr double StandardMass{80.0};
        constexpr double StandardGravity{9.81};

        /** @return 三条水平支撑接触（法线 +Z、SupportCapable、材质 0）。 */
        [[nodiscard]] ContactList FlatContacts(std::uint32_t InCount) noexcept
        {
            return MakeFlatPlane(0.0, 0.0, 1.0, InCount, 2097152);
        }

        /** @return 空段视图。 */
        [[nodiscard]] Contact::ActorContacts EmptyContacts() noexcept
        {
            return Contact::ActorContacts{nullptr, nullptr, 0U};
        }

        /** @return 基于给定快照段的预算输入。 */
        [[nodiscard]] ContactBudgetInput MakeInput(const CollisionSnapshot& InCurrent,
                                                   const CollisionSnapshot& InPrevious,
                                                   const SupportPolicy& InPolicy,
                                                   const SupportContext& InContext,
                                                   Contact::EBudgetModel InModel) noexcept
        {
            ContactBudgetInput input{};
            input.Current = Contact::GetActorContacts(InCurrent, HarnessActor);
            input.Previous = Contact::GetActorContacts(InPrevious, HarnessActor);
            input.Policy = InPolicy;
            input.Context = InContext;
            input.Config = MakeBudgetConfig(StandardMass, InModel);
            return input;
        }

        /** @return 两个预算是否逐位相同（无隐式填充，直接 memcmp）。 */
        [[nodiscard]] bool BudgetsAreBitIdentical(const ContactBudget& InLeft, const ContactBudget& InRight) noexcept
        {
            return std::memcmp(&InLeft, &InRight, sizeof(ContactBudget)) == 0;
        }
    }  // namespace

    TEST(ContactBudgetContract, LayoutIsFrozen)
    {
        static_assert(sizeof(BudgetPoint) == 56U);
        static_assert(sizeof(TractionAccount) == 32U);
        static_assert(sizeof(ContactBudget) == 1848U);
        static_assert(sizeof(ContactBudgetConfig) == 56U);
        static_assert(alignof(ContactBudget) == 8U);
        static_assert(MaxBudgetPoints == 32U);
        static_assert(std::is_trivially_copyable_v<ContactBudget>);
        static_assert(std::is_standard_layout_v<ContactBudget>);

        EXPECT_EQ(sizeof(BudgetPoint), 56U);
        EXPECT_EQ(offsetof(BudgetPoint, Key), 0U);
        EXPECT_EQ(offsetof(BudgetPoint, PointX), 8U);
        EXPECT_EQ(offsetof(BudgetPoint, NormalX), 32U);
        EXPECT_EQ(offsetof(BudgetPoint, FrictionRaw), 38U);
        EXPECT_EQ(offsetof(BudgetPoint, GateOpen), 40U);
        EXPECT_EQ(offsetof(BudgetPoint, NormalForceRaw), 44U);
        EXPECT_EQ(offsetof(BudgetPoint, FrictionForceRaw), 48U);
        EXPECT_EQ(offsetof(ContactBudget, Points), 56U);
        EXPECT_EQ(offsetof(ContactBudget, Traction), 24U);
        EXPECT_EQ(offsetof(ContactBudget, Flags), 20U);
        EXPECT_EQ(offsetof(TractionAccount, AvailableRaw), 0U);
        EXPECT_EQ(offsetof(TractionAccount, Flags), 28U);
        EXPECT_EQ(offsetof(ContactBudgetConfig, MassKilograms), 8U);
        EXPECT_EQ(Contact::ForceFractionBits, 10);
        EXPECT_NEAR(DequantizeForceRaw(QuantizeForceRaw(784.8)), 784.8, 1.0 / 1024.0);
    }

    // LoadShare：N_k = m·g / C，余数按 ContactKey 升序补给前 r 个点，Σ N_k 严格等于 m·g。
    TEST(ContactBudget, LoadShareSplitsWeightAndKeepsSumExact)
    {
        ContactList list{FlatContacts(3U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        ContactBudget budget{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), budget));

        const std::int32_t total{QuantizeForceRaw(StandardMass * StandardGravity)};
        EXPECT_EQ(budget.ParticipantCount, 3U);
        EXPECT_EQ(budget.Model, EBudgetModel::LoadShare);
        EXPECT_EQ(budget.TotalForceRaw, total);
        EXPECT_EQ(budget.TotalForceRaw,
                  budget.Points[0].NormalForceRaw + budget.Points[1].NormalForceRaw + budget.Points[2].NormalForceRaw);

        const std::int32_t quotient{total / 3};
        EXPECT_EQ(budget.Points[0].NormalForceRaw, quotient + 1);
        EXPECT_EQ(budget.Points[1].NormalForceRaw, quotient);
        EXPECT_EQ(budget.Points[2].NormalForceRaw, quotient);
        EXPECT_GT(budget.Points[0].NormalForceRaw, 0);

        // 中性摩擦系数 mu = 1.0（Q0.15 的 32767）下 F_traction 略小于 N_total。
        EXPECT_GT(budget.TractionForceRaw, 0);
        EXPECT_LE(budget.TractionForceRaw, budget.TotalForceRaw);
    }

    // StaticallyDeterminate：每点承担全重，N_total = C·m·g。
    TEST(ContactBudget, StaticallyDeterminateGivesEachPointFullWeight)
    {
        ContactList list{FlatContacts(4U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        ContactBudget budget{};
        ASSERT_TRUE(BuildContactBudget(
            MakeInput(snapshot, snapshot, policy, context, EBudgetModel::StaticallyDeterminate), budget));

        const std::int32_t perPoint{QuantizeForceRaw(StandardMass * StandardGravity)};
        EXPECT_EQ(budget.ParticipantCount, 4U);
        EXPECT_EQ(budget.TotalForceRaw, 4 * perPoint);
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            EXPECT_EQ(budget.Points[index].NormalForceRaw, perPoint) << "index=" << index;
        }
        EXPECT_NEAR(DequantizeForceRaw(budget.Points[0].NormalForceRaw), 784.8, 1.0 / 1024.0);
    }

    // 迟滞：参与集的变化需要两帧确认（规范 §9.7 的去抖 2 帧同口径）。
    TEST(ContactBudget, HysteresisRequiresTwoFrames)
    {
        ContactList current{FlatContacts(3U)};
        CollisionSnapshot now{};
        WriteSnapshotSegment(now, HarnessActor, current);
        CollisionSnapshot empty{};

        const SupportPolicy policy{Contact::MakeDefaultSupportPolicy()};
        const SupportContext context{NeutralContext()};

        ContactBudget first{};
        EXPECT_FALSE(BuildContactBudget(MakeInput(now, empty, policy, context, EBudgetModel::LoadShare), first));
        EXPECT_EQ(first.ParticipantCount, 0U);
        EXPECT_TRUE(HasBudgetFlag(first.Flags, EBudgetFlag::HysteresisDeferred));
        EXPECT_TRUE(HasBudgetFlag(first.Flags, EBudgetFlag::NoParticipants));

        ContactList previous{};
        previous.Hot[0] = current.Hot[0];
        previous.Cold[0] = current.Cold[0];
        previous.Hot[1] = current.Hot[1];
        previous.Cold[1] = current.Cold[1];
        previous.Count = 2U;
        CollisionSnapshot before{};
        WriteSnapshotSegment(before, HarnessActor, previous);

        ContactBudget mixed{};
        ASSERT_TRUE(BuildContactBudget(MakeInput(now, before, policy, context, EBudgetModel::LoadShare), mixed));
        EXPECT_EQ(mixed.ParticipantCount, 2U);
        EXPECT_TRUE(HasBudgetFlag(mixed.Flags, EBudgetFlag::HysteresisDeferred));
        EXPECT_EQ(mixed.Points[0].GateOpen, 1U);
        EXPECT_EQ(mixed.Points[1].GateOpen, 1U);
        EXPECT_EQ(mixed.Points[2].GateOpen, 0U);
        EXPECT_EQ(mixed.Points[2].NormalForceRaw, 0);
        EXPECT_EQ(mixed.TotalForceRaw, QuantizeForceRaw(StandardMass * StandardGravity));

        ContactBudget settled{};
        ASSERT_TRUE(BuildContactBudget(MakeInput(now, now, policy, context, EBudgetModel::LoadShare), settled));
        EXPECT_EQ(settled.ParticipantCount, 3U);
        EXPECT_FALSE(HasBudgetFlag(settled.Flags, EBudgetFlag::HysteresisDeferred));
    }

    // OneWay 门控按相对速度判定；未提供角色速度时保守剔除。
    TEST(ContactBudget, OneWayGateUsesRelativeVelocity)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 900U);
        list.Cold[0] = MakeGeneratorCold(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable | FlagOneWay);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const SupportPolicy policy{ImmediatePolicy()};
        SupportContext context{NeutralContext()};

        ContactBudget noVelocity{};
        EXPECT_FALSE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), noVelocity));
        EXPECT_TRUE(HasBudgetFlag(noVelocity.Flags, EBudgetFlag::MissingActorVelocity));

        context.HasActorVelocity = 1U;
        context.ActorVelocityZ = Contact::QuantizeSurfaceVelocity(-2.0);
        ContactBudget approaching{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), approaching));
        EXPECT_EQ(approaching.ParticipantCount, 1U);
        EXPECT_FALSE(HasBudgetFlag(approaching.Flags, EBudgetFlag::OneWayGated));

        context.ActorVelocityZ = Contact::QuantizeSurfaceVelocity(2.0);
        ContactBudget leaving{};
        EXPECT_FALSE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), leaving));
        EXPECT_TRUE(HasBudgetFlag(leaving.Flags, EBudgetFlag::OneWayGated));
    }

    // F_traction = Σ μ_k·N_k；材质摩擦表缺失时取中性占位 mu = 1.0 并置诊断位。
    TEST(ContactBudget, FrictionTableScalesTraction)
    {
        ContactList list{FlatContacts(2U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const SupportPolicy policy{ImmediatePolicy()};
        SupportContext context{NeutralContext()};

        ContactBudget identity{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), identity));
        EXPECT_TRUE(HasBudgetFlag(identity.Flags, EBudgetFlag::IdentityFriction));

        const std::uint16_t halfFriction[1]{16384U};
        context.MaterialFrictionRaw = halfFriction;
        context.MaterialFrictionCount = 1U;
        ContactBudget halved{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, EBudgetModel::LoadShare), halved));
        EXPECT_FALSE(HasBudgetFlag(halved.Flags, EBudgetFlag::IdentityFriction));

        std::int64_t expected{0};
        for (std::uint32_t index = 0U; index < halved.PointCount; ++index)
        {
            const std::int32_t normal{halved.Points[index].NormalForceRaw};
            EXPECT_EQ(halved.Points[index].FrictionRaw, 16384U);
            EXPECT_EQ(halved.Points[index].FrictionForceRaw, (normal + 1) / 2) << "index=" << index;
            expected += halved.Points[index].FrictionForceRaw;
        }
        EXPECT_EQ(halved.TractionForceRaw, static_cast<std::int32_t>(expected));
        EXPECT_LT(halved.TractionForceRaw, identity.TractionForceRaw);
    }

    // 牵引消耗记账（规范 §9.4 表）：F_acc / F_slope / F_lat / R_medium。
    TEST(ContactBudget, TractionAccountMatchesSpecFormulas)
    {
        ContactList list{FlatContacts(1U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        ContactBudgetConfig config{MakeBudgetConfig(StandardMass, EBudgetModel::LoadShare)};
        config.RequestedAcceleration = 2.0;
        config.SlopeSinTheta = 0.1;
        config.LateralAcceleration = 1.0;
        config.MediumDragNewtons = 10.0;

        ContactBudgetInput input{};
        input.Current = Contact::GetActorContacts(snapshot, HarnessActor);
        input.Previous = EmptyContacts();
        input.Policy = ImmediatePolicy();
        input.Context = NeutralContext();
        input.Config = config;

        ContactBudget budget{};
        ASSERT_TRUE(BuildContactBudget(input, budget));
        const std::int32_t acceleration{QuantizeForceRaw(StandardMass * config.RequestedAcceleration)};
        const std::int32_t slope{QuantizeForceRaw(StandardMass * StandardGravity * config.SlopeSinTheta)};
        const std::int32_t lateral{QuantizeForceRaw(StandardMass * config.LateralAcceleration)};
        const std::int32_t medium{QuantizeForceRaw(config.MediumDragNewtons)};
        const std::int32_t consumed{acceleration + slope + lateral + medium};

        EXPECT_EQ(budget.Traction.AvailableRaw, budget.TractionForceRaw);
        EXPECT_EQ(budget.Traction.ConsumedAccelerationRaw, acceleration);
        EXPECT_EQ(budget.Traction.ConsumedSlopeRaw, slope);
        EXPECT_EQ(budget.Traction.ConsumedLateralRaw, lateral);
        EXPECT_EQ(budget.Traction.ConsumedMediumRaw, medium);
        EXPECT_EQ(budget.Traction.ConsumedTotalRaw, consumed);
        EXPECT_EQ(budget.Traction.RemainingRaw, budget.Traction.AvailableRaw - consumed);
        EXPECT_FALSE(HasBudgetFlag(budget.Flags, EBudgetFlag::TractionOverBudget));

        config.RequestedAcceleration = 100.0;
        input.Config = config;
        ContactBudget overdrawn{};
        ASSERT_TRUE(BuildContactBudget(input, overdrawn));
        EXPECT_TRUE(HasBudgetFlag(overdrawn.Flags, EBudgetFlag::TractionOverBudget));
        EXPECT_LT(overdrawn.Traction.RemainingRaw, 0);
    }

    // 段内接触的物理顺序不改变预算（条目录入恒按 ContactKey 升序）。
    TEST(ContactBudget, InputOrderDoesNotChangeBudget)
    {
        ContactList ordered{FlatContacts(4U)};
        ContactList shuffled{ordered};
        std::swap(shuffled.Hot[0], shuffled.Hot[3]);
        std::swap(shuffled.Cold[0], shuffled.Cold[3]);
        std::swap(shuffled.Hot[1], shuffled.Hot[2]);
        std::swap(shuffled.Cold[1], shuffled.Cold[2]);

        CollisionSnapshot first{};
        CollisionSnapshot second{};
        WriteSnapshotSegment(first, HarnessActor, ordered);
        WriteSnapshotSegment(second, HarnessActor, shuffled);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        ContactBudget budgetA{};
        ContactBudget budgetB{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(first, first, policy, context, EBudgetModel::StaticallyDeterminate), budgetA));
        ASSERT_TRUE(BuildContactBudget(MakeInput(second, second, policy, context, EBudgetModel::StaticallyDeterminate),
                                       budgetB));
        EXPECT_TRUE(BudgetsAreBitIdentical(budgetA, budgetB));
        EXPECT_EQ(budgetA.Points[0].Key.ProbeIndex, 0U);
        EXPECT_EQ(budgetA.Points[3].Key.ProbeIndex, 3U);
    }
}  // namespace Cbl::Kernel::Tests
