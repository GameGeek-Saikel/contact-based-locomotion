// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactBudgetTest.cpp
 * @brief 接触预算的验收测试。
 */

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Types.h>

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/GeometryGenerators.h>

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
    using Contacts::BudgetFlag;
    using Contacts::BudgetModel;
    using Contacts::BudgetPoint;
    using Contacts::BuildContactBudget;
    using Contacts::ContactBudget;
    using Contacts::ContactBudgetConfig;
    using Contacts::ContactBudgetInput;
    using Contacts::DequantizeForceRaw;
    using Contacts::HasBudgetFlag;
    using Contacts::MaxBudgetPoints;
    using Contacts::QuantizeForceRaw;
    using Contacts::SupportContext;
    using Contacts::SupportPolicy;
    using Contacts::TractionAccount;

    namespace
    {
        /** 标准质量（kg）与重力（m/s²）。 */
        constexpr double StandardMass{80.0};
        constexpr double StandardGravity{9.81};

        /** @return 法线 +Z、SupportCapable、材质 0 的水平接触段。 */
        [[nodiscard]] ContactList FlatContacts(std::uint32_t InCount) noexcept
        {
            return MakeFlatPlane(0.0, 0.0, 1.0, InCount, 2097152);
        }

        [[nodiscard]] Contacts::ActorContacts EmptyContacts() noexcept
        {
            return Contacts::ActorContacts{nullptr, nullptr, 0U};
        }

        [[nodiscard]] ContactBudgetInput MakeInput(const CollisionSnapshot& InCurrent,
                                                   const CollisionSnapshot& InPrevious,
                                                   const SupportPolicy& InPolicy,
                                                   const SupportContext& InContext,
                                                   Contacts::BudgetModel InModel) noexcept
        {
            ContactBudgetInput input{};
            input.Current = Contacts::GetActorContacts(InCurrent, HarnessActor);
            input.Previous = Contacts::GetActorContacts(InPrevious, HarnessActor);
            input.Policy = InPolicy;
            input.Context = InContext;
            input.Config = MakeBudgetConfig(StandardMass, InModel);
            return input;
        }

    }  // namespace

    TEST(ContactBudgetContract, LayoutIsFrozen)
    {
        static_assert(sizeof(BudgetPoint) == 64U);
        static_assert(sizeof(TractionAccount) == 32U);
        static_assert(sizeof(ContactBudget) == 2104U);
        static_assert(sizeof(ContactBudgetConfig) == 56U);
        static_assert(alignof(ContactBudget) == 8U);
        static_assert(MaxBudgetPoints == 32U);
        static_assert(std::is_trivially_copyable_v<ContactBudget>);
        static_assert(std::is_standard_layout_v<ContactBudget>);

        EXPECT_EQ(sizeof(BudgetPoint), 64U);
        EXPECT_EQ(offsetof(BudgetPoint, Key), 0U);
        EXPECT_EQ(offsetof(BudgetPoint, PointX), 8U);
        EXPECT_EQ(offsetof(BudgetPoint, NormalX), 32U);
        EXPECT_EQ(offsetof(BudgetPoint, FrictionRaw), 38U);
        EXPECT_EQ(offsetof(BudgetPoint, GateOpen), 40U);
        EXPECT_EQ(offsetof(BudgetPoint, NormalForceRaw), 44U);
        EXPECT_EQ(offsetof(BudgetPoint, FrictionForceRaw), 48U);
        EXPECT_EQ(offsetof(BudgetPoint, FrictionSecondaryRaw), 56U);
        EXPECT_EQ(offsetof(BudgetPoint, GrainAxisX), 58U);
        EXPECT_EQ(offsetof(ContactBudget, Points), 56U);
        EXPECT_EQ(offsetof(ContactBudget, Traction), 24U);
        EXPECT_EQ(offsetof(ContactBudget, Flags), 20U);
        EXPECT_EQ(offsetof(TractionAccount, AvailableRaw), 0U);
        EXPECT_EQ(offsetof(TractionAccount, Flags), 28U);
        EXPECT_EQ(offsetof(ContactBudgetConfig, MassKilograms), 8U);
        EXPECT_EQ(Contacts::ForceFractionBits, 10);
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
        ASSERT_TRUE(BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), budget));

        const std::int32_t total{QuantizeForceRaw(StandardMass * StandardGravity)};
        EXPECT_EQ(budget.ParticipantCount, 3U);
        EXPECT_EQ(budget.Model, BudgetModel::LoadShare);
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

    // StaticallyDeterminate：载荷分布**静不定**，但它**不再改变 N_k**——两个模型给出同一口径
    // ΣN_k = m·g·cosθ（规范 §9.4），因此该模型只置 TractionUpperBound 诊断位。
    //
    // **修正记录（vNext Stage 1）**：本用例原名 `StaticallyDeterminateGivesEachPointFullWeight`，
    // 断言"每点承担全重、N_total = C·m·g"。那违反平衡（ΣN 是体重的 C 倍），等于把"法向托底过量
    // C 倍 + 摩擦容量虚高 C 倍"锁成期望行为——这是 D-2 长期未被发现的直接原因。
    // 见 Docs/Reference/KernelArchitecture.md §29 与 Docs/Reference/KernelArchitecture.md 第 27 条。
    TEST(ContactBudget, StaticallyDeterminateSharesWeightAndFlagsItself)
    {
        ContactList list{FlatContacts(4U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const SupportPolicy policy{ImmediatePolicy()};
        const SupportContext context{NeutralContext()};
        ContactBudget budget{};
        ASSERT_TRUE(BuildContactBudget(
            MakeInput(snapshot, snapshot, policy, context, BudgetModel::StaticallyDeterminate), budget));

        const std::int32_t total{QuantizeForceRaw(StandardMass * StandardGravity)};
        EXPECT_EQ(budget.ParticipantCount, 4U);
        // ΣN_k = m·g·cosθ；平地 cosθ = 1 ⇒ 等于 m·g，**不是** C·m·g。
        EXPECT_EQ(budget.TotalForceRaw, total);
        std::int32_t sum{0};
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            sum += budget.Points[index].NormalForceRaw;
        }
        EXPECT_EQ(sum, total);
        EXPECT_TRUE(HasBudgetFlag(budget.Flags, BudgetFlag::TractionUpperBound));
    }

    // vNext Stage 1（**S17** 与 **S15 的载荷半边**）：@c N_k 必须携带坡度余弦。
    //
    // 旧实现取 @c N_k = m·g（或 m·g/C），**没有投影到接触法线**，于是锥容量变成 @c mu·m·g 而非
    // @c mu·m·g·cos(theta)，站 / 滑判据退化为 @c sin(theta) <= mu（μ = 0.9 时 64.16°，正确值 41.99°）。
    // 修正后 @c N_k = m·g·cos(theta)·s_k，判据恢复为 @c tan(theta) <= mu。
    TEST(ContactBudget, NormalLoadCarriesTheCosineOfTheSlopeAngle)
    {
        constexpr double kPi{3.14159265358979323846};
        const double angles[] = {0.0, 10.0, 26.5651, 45.0, 60.0};
        for (const double degrees : angles)
        {
            const double theta{degrees * kPi / 180.0};
            ContactList list{MakeFlatPlane(std::sin(theta), 0.0, std::cos(theta), 1U, 2097152)};
            CollisionSnapshot snapshot{};
            WriteSnapshotSegment(snapshot, HarnessActor, list);

            ContactBudget budget{};
            ASSERT_TRUE(BuildContactBudget(
                MakeInput(snapshot, snapshot, ImmediatePolicy(), NeutralContext(), BudgetModel::LoadShare), budget));
            ASSERT_EQ(budget.ParticipantCount, 1U);

            // 容差要容纳两层量化：力 1/2^10 N，以及**法线的 Q0.15**（1/32768 ≈ 3e-5 相对量，
            // 在 m·g ≈ 784.8 N 上约 0.024 N）。2/1024 N 只够覆盖力量子，不够覆盖法线量子。
            const double expected{StandardMass * StandardGravity * std::cos(theta)};
            EXPECT_NEAR(DequantizeForceRaw(budget.Points[0].NormalForceRaw), expected, 0.1) << "theta=" << degrees;
        }

        // **平地恰好性（S17）**：法线 = (0,0,32767) 时 @c cos(theta) 恰好为 1.0（除法归一化精确），
        // 因此 @c N_k 与"不含 cos(theta) 的旧口径"**逐位相同**——旧口径即"等分 + 余数按 ContactKey
        // 升序补前 r 个点"。这条断言与 LoadShareSplitsWeightAndKeepsSumExact 一起构成平地回归锁。
        ContactList flat{FlatContacts(3U)};
        CollisionSnapshot flatSnapshot{};
        WriteSnapshotSegment(flatSnapshot, HarnessActor, flat);
        ContactBudget flatBudget{};
        ASSERT_TRUE(BuildContactBudget(
            MakeInput(flatSnapshot, flatSnapshot, ImmediatePolicy(), NeutralContext(), BudgetModel::LoadShare),
            flatBudget));
        const std::int32_t total{QuantizeForceRaw(StandardMass * StandardGravity)};
        EXPECT_EQ(flatBudget.Points[0].NormalForceRaw, (total / 3) + 1);
        EXPECT_EQ(flatBudget.Points[1].NormalForceRaw, total / 3);
        EXPECT_EQ(flatBudget.Points[2].NormalForceRaw, total / 3);
        EXPECT_EQ(flatBudget.TotalForceRaw, total);
    }

    // vNext Stage 1（**S15**）：**站 / 滑的翻转点必须落在摩擦角 @c atan(mu) 上**。
    //
    // 判据（规范 §9.4）：锥容量 @c Sum(mu_k·N_k) 与每步重力切向冲量 @c m·g·sin(theta)·dt 的大小关系。
    // 两边同除 @c dt 后是力的比较：@c mu·m·g·cos(theta) >= m·g·sin(theta)  ⟺  @c tan(theta) <= mu。
    TEST(ContactBudget, StandOrSlideFlipsAtTheFrictionAngle)
    {
        constexpr double kPi{3.14159265358979323846};
        constexpr double mu{0.5};
        const std::uint16_t table[1]{static_cast<std::uint16_t>(mu * 32768.0)};  // Q0.15
        Contacts::SupportContext context{};
        context.MaterialFrictionCount = 1U;
        context.MaterialFrictionRaw = table;

        const auto holds = [&context](double InDegrees) -> bool
        {
            const double theta{InDegrees * kPi / 180.0};
            ContactList list{MakeFlatPlane(std::sin(theta), 0.0, std::cos(theta), 4U, 2097152)};
            CollisionSnapshot snapshot{};
            WriteSnapshotSegment(snapshot, HarnessActor, list);
            ContactBudget budget{};
            if (!BuildContactBudget(MakeInput(snapshot, snapshot, ImmediatePolicy(), context, BudgetModel::LoadShare),
                                    budget))
            {
                return false;
            }
            const double cone{DequantizeForceRaw(budget.TractionForceRaw)};
            const double required{StandardMass * StandardGravity * std::sin(theta)};
            return cone >= required;
        };

        const double critical{std::atan(mu) * 180.0 / kPi};  // ≈ 26.5651°
        EXPECT_TRUE(holds(critical - 5.0)) << "21.57° 应站得住";
        EXPECT_TRUE(holds(critical - 0.5)) << "26.07° 应站得住";
        EXPECT_FALSE(holds(critical + 0.5)) << "27.07° 应下滑";
        EXPECT_FALSE(holds(critical + 5.0)) << "31.57° 应下滑";
        EXPECT_FALSE(holds(45.0)) << "45° 应下滑（tan 45° = 1 > mu）";
        EXPECT_FALSE(holds(60.0)) << "60° 应下滑";

        // **反例锁**：修正前的判据是 sin(theta) <= mu，在 μ = 0.5 时临界角会是 30°。
        // 若 N_k 漏掉 cos(theta)，上一条 26.07° 的断言就会失败——这就是本用例的防回归作用。
        const double wrongCritical{std::asin(mu) * 180.0 / kPi};  // ≈ 30°
        EXPECT_GT(wrongCritical - critical, 3.0) << "正确与错误判据的临界角必须可区分";
    }

    // 迟滞：参与集的变化需要两帧确认。
    TEST(ContactBudget, HysteresisRequiresTwoFrames)
    {
        ContactList current{FlatContacts(3U)};
        CollisionSnapshot now{};
        WriteSnapshotSegment(now, HarnessActor, current);
        CollisionSnapshot empty{};

        const SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        const SupportContext context{NeutralContext()};

        ContactBudget first{};
        EXPECT_FALSE(BuildContactBudget(MakeInput(now, empty, policy, context, BudgetModel::LoadShare), first));
        EXPECT_EQ(first.ParticipantCount, 0U);
        EXPECT_TRUE(HasBudgetFlag(first.Flags, BudgetFlag::HysteresisDeferred));
        EXPECT_TRUE(HasBudgetFlag(first.Flags, BudgetFlag::NoParticipants));

        ContactList previous{};
        previous.Hot[0] = current.Hot[0];
        previous.Cold[0] = current.Cold[0];
        previous.Hot[1] = current.Hot[1];
        previous.Cold[1] = current.Cold[1];
        previous.Count = 2U;
        CollisionSnapshot before{};
        WriteSnapshotSegment(before, HarnessActor, previous);

        ContactBudget mixed{};
        ASSERT_TRUE(BuildContactBudget(MakeInput(now, before, policy, context, BudgetModel::LoadShare), mixed));
        EXPECT_EQ(mixed.ParticipantCount, 2U);
        EXPECT_TRUE(HasBudgetFlag(mixed.Flags, BudgetFlag::HysteresisDeferred));
        EXPECT_EQ(mixed.Points[0].GateOpen, 1U);
        EXPECT_EQ(mixed.Points[1].GateOpen, 1U);
        EXPECT_EQ(mixed.Points[2].GateOpen, 0U);
        EXPECT_EQ(mixed.Points[2].NormalForceRaw, 0);
        EXPECT_EQ(mixed.TotalForceRaw, QuantizeForceRaw(StandardMass * StandardGravity));

        ContactBudget settled{};
        ASSERT_TRUE(BuildContactBudget(MakeInput(now, now, policy, context, BudgetModel::LoadShare), settled));
        EXPECT_EQ(settled.ParticipantCount, 3U);
        EXPECT_FALSE(HasBudgetFlag(settled.Flags, BudgetFlag::HysteresisDeferred));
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
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), noVelocity));
        EXPECT_TRUE(HasBudgetFlag(noVelocity.Flags, BudgetFlag::MissingActorVelocity));

        context.HasActorVelocity = 1U;
        context.ActorVelocityZ = Contacts::QuantizeSurfaceVelocity(-2.0);
        ContactBudget approaching{};
        ASSERT_TRUE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), approaching));
        EXPECT_EQ(approaching.ParticipantCount, 1U);
        EXPECT_FALSE(HasBudgetFlag(approaching.Flags, BudgetFlag::OneWayGated));

        context.ActorVelocityZ = Contacts::QuantizeSurfaceVelocity(2.0);
        ContactBudget leaving{};
        EXPECT_FALSE(
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), leaving));
        EXPECT_TRUE(HasBudgetFlag(leaving.Flags, BudgetFlag::OneWayGated));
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
            BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), identity));
        EXPECT_TRUE(HasBudgetFlag(identity.Flags, BudgetFlag::IdentityFriction));

        const std::uint16_t halfFriction[1]{16384U};
        context.MaterialFrictionRaw = halfFriction;
        context.MaterialFrictionCount = 1U;
        ContactBudget halved{};
        ASSERT_TRUE(BuildContactBudget(MakeInput(snapshot, snapshot, policy, context, BudgetModel::LoadShare), halved));
        EXPECT_FALSE(HasBudgetFlag(halved.Flags, BudgetFlag::IdentityFriction));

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

    // 牵引消耗记账：F_acc / F_slope / F_lat / R_medium。
    TEST(ContactBudget, TractionAccountMatchesSpecFormulas)
    {
        ContactList list{FlatContacts(1U)};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        ContactBudgetConfig config{MakeBudgetConfig(StandardMass, BudgetModel::LoadShare)};
        config.RequestedAcceleration = 2.0;
        config.SlopeSinTheta = 0.1;
        config.LateralAcceleration = 1.0;
        config.MediumDragNewtons = 10.0;

        ContactBudgetInput input{};
        input.Current = Contacts::GetActorContacts(snapshot, HarnessActor);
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
        EXPECT_FALSE(HasBudgetFlag(budget.Flags, BudgetFlag::TractionOverBudget));

        config.RequestedAcceleration = 100.0;
        input.Config = config;
        ContactBudget overdrawn{};
        ASSERT_TRUE(BuildContactBudget(input, overdrawn));
        EXPECT_TRUE(HasBudgetFlag(overdrawn.Flags, BudgetFlag::TractionOverBudget));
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
            BuildContactBudget(MakeInput(first, first, policy, context, BudgetModel::StaticallyDeterminate), budgetA));
        ASSERT_TRUE(BuildContactBudget(MakeInput(second, second, policy, context, BudgetModel::StaticallyDeterminate),
                                       budgetB));
        EXPECT_TRUE(AreBitIdentical(budgetA, budgetB));
        EXPECT_EQ(budgetA.Points[0].Key.ProbeIndex, 0U);
        EXPECT_EQ(budgetA.Points[3].Key.ProbeIndex, 3U);
    }
}  // namespace Cbl::Tests
