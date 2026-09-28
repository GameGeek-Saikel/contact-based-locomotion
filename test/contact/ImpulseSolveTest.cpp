// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseSolveTest.cpp
 * @brief M0-B / B5 接触冲量求解的验收测试（规范 §9.9、§7.1、§4 步骤 5.3–5.5）。
 *
 * 覆盖：布局冻结；摩擦锥恰好饱和；锥内摩擦抵消相对切向速度；执行器上限；能量预算投影（含
 * 制动分支优先）；力旋量 T 与 J 自洽；按 ContactKey 升序的确定性归约；移动平台表面速度语义；
 * 门控；StepWithContacts 的空接触回归锁。
 */

#include <cbl/consistency/HashBytes.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/contact/SupportPolicy.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/state/StateOps.h>

#include <support/ContactSolveSupport.h>
#include <support/GeometryGenerators.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <utility>

namespace Cbl::Kernel::Tests
{
    using Authority::AuthorityGrant;
    using Contact::ContactLedger;
    using Contact::ContactSolveConfig;
    using Contact::ContactSolveInput;
    using Contact::ContactSolveResult;
    using Contact::ContactWrench;
    using Contact::DequantizeForceRaw;
    using Contact::EContactSolveFlag;
    using Contact::HasContactSolveFlag;
    using Contact::SolveContacts;
    using Contact::StepWithContacts;
    using Contact::SupportContext;
    using Contact::SupportPolicy;
    using Contact::ThrustLimit;
    using Impulse::ImpulseVector;
    using Impulse::Step;
    using Impulse::StepInput;
    using Impulse::StepResult;
    using State::CanonicalState;
    using State::VelocityVector;

    namespace
    {
        /** 中性摩擦系数 Q0.15（mu = 32767/32768）。 */
        constexpr double IdentityMu{32767.0 / 32768.0};

        /** @return 单条水平支撑接触（法线 +Z、SupportCapable、材质 0）。 */
        [[nodiscard]] ContactList SingleFlatContact() noexcept
        {
            ContactList list{};
            list.Count = 1U;
            list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1000U);
            list.Cold[0] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
            return list;
        }

        /** @return 组装好的求解输入；@p InGrant 与两个快照由调用方持有。 */
        [[nodiscard]] ContactSolveInput MakeSolve(const CollisionSnapshot& InCurrent,
                                                  const CollisionSnapshot& InPrevious,
                                                  const AuthorityGrant* InGrant,
                                                  const ContactSolveConfig& InConfig,
                                                  const VelocityVector& InVelocity) noexcept
        {
            const SupportPolicy policy{ImmediatePolicy()};
            const SupportContext context{NeutralContext()};
            ContactSolveInput input{};
            input.Snapshot = &InCurrent;
            input.PreviousSnapshot = &InPrevious;
            input.ActorIndex = HarnessActor;
            input.PreviousActorIndex = HarnessActor;
            input.Grants = InGrant;
            input.GrantCount = (InGrant != nullptr) ? 1U : 0U;
            input.Frame = MakeSupportFrame(InCurrent, InPrevious, HarnessActor, policy, context);
            input.Support = policy;
            input.Context = context;
            input.Velocity = InVelocity;
            input.Config = InConfig;
            return input;
        }

        /** @return 两个结果是否逐位相同。 */
        [[nodiscard]] bool ResultsAreBitIdentical(const ContactSolveResult& InLeft,
                                                  const ContactSolveResult& InRight) noexcept
        {
            return std::memcmp(&InLeft, &InRight, sizeof(ContactSolveResult)) == 0;
        }

        /** @return 80 kg 的规范化状态；速度由 @p InVelocity 给出。 */
        [[nodiscard]] CanonicalState MakeState(const VelocityVector& InVelocity) noexcept
        {
            State::CanonicalStateSpec spec{};
            spec.Velocity = InVelocity;
            spec.MassKilograms = 80.0;
            return State::MakeCanonicalState(spec);
        }
    }  // namespace

    TEST(ImpulseSolveContract, LayoutIsFrozen)
    {
        static_assert(sizeof(ThrustLimit) == 16U);
        static_assert(sizeof(ContactSolveConfig) == 112U);
        static_assert(sizeof(ContactSolveInput) == 440U);
        static_assert(sizeof(ContactWrench) == 144U);
        static_assert(sizeof(ContactLedger) == 144U);
        static_assert(sizeof(ContactSolveResult) == 2208U);
        static_assert(std::is_trivially_copyable_v<ContactSolveResult>);
        static_assert(std::is_standard_layout_v<ContactSolveResult>);

        EXPECT_EQ(offsetof(ThrustLimit, MaxForceNewtons), 8U);
        EXPECT_EQ(offsetof(ContactSolveConfig, DeltaSeconds), 56U);
        EXPECT_EQ(offsetof(ContactSolveInput, Frame), 56U);
        EXPECT_EQ(offsetof(ContactSolveInput, Velocity), 280U);
        EXPECT_EQ(offsetof(ContactSolveInput, Config), 328U);
        EXPECT_EQ(offsetof(ContactWrench, JActive), 48U);
        EXPECT_EQ(offsetof(ContactWrench, JPassive), 96U);
        EXPECT_EQ(offsetof(ContactLedger, ActiveImpulse), 24U);
        EXPECT_EQ(offsetof(ContactLedger, TotalTorque), 72U);
        EXPECT_EQ(offsetof(ContactLedger, Flags), 136U);
        EXPECT_EQ(offsetof(ContactSolveResult, Wrench), 1848U);
        EXPECT_EQ(offsetof(ContactSolveResult, Ledger), 1992U);
        EXPECT_EQ(offsetof(ContactSolveResult, JInt), 2184U);
    }

    // 摩擦锥边界：切向需求远超锥上限时恰好饱和在 |J_t| = mu·Jn（规范 §9.9 约束 2）。
    TEST(ImpulseSolve, FrictionConeSaturatesExactlyAtMuN)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{5.0, 0.0, 0.0}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        ASSERT_EQ(solved.Budget.ParticipantCount, 1U);
        EXPECT_EQ(solved.Ledger.FrictionSaturatedCount, 1U);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::FrictionSaturated));
        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 1.0);

        const double normalImpulse{DequantizeForceRaw(solved.Budget.Points[0].NormalForceRaw) /
                                   static_cast<double>(HarnessStepsPerSecond)};
        const double cone{IdentityMu * normalImpulse};
        EXPECT_NEAR(-solved.JInt.X, cone, 1.0e-12);
        EXPECT_NEAR(solved.JInt.Y, 0.0, 1.0e-12);
        EXPECT_NEAR(solved.JInt.Z, normalImpulse, 1.0e-12);
        EXPECT_LT(-solved.JInt.X, 80.0 * 5.0);
    }

    // 锥内摩擦按相对速度把切向速度压到零（J_t = m·v_t）。
    TEST(ImpulseSolve, FrictionInsideConeCancelsRelativeTangent)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.01, 0.0, 0.0}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        EXPECT_EQ(solved.Ledger.FrictionSaturatedCount, 0U);
        EXPECT_FALSE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::FrictionSaturated));
        EXPECT_NEAR(-solved.JInt.X, 80.0 * 0.01, 1.0e-12);
    }

    // 执行器上限（规范 §9.2 SubBody::F_max）：|J_k| ≤ F_max·dt。
    TEST(ImpulseSolve, ActuatorLimitCapsImpulse)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const ThrustLimit limits[1]{{0U, 0U, 100.0}};

        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        input.Limits = limits;
        input.LimitCount = 1U;
        const ContactSolveResult solved{SolveContacts(input)};

        const double cap{100.0 / static_cast<double>(HarnessStepsPerSecond)};
        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        EXPECT_GT(solved.Ledger.ActuatorSaturatedCount, 0U);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::ActuatorSaturated));
        EXPECT_NEAR(solved.JInt.Z, cap, 1.0e-12);
        EXPECT_LE(std::sqrt((solved.JInt.X * solved.JInt.X) + (solved.JInt.Y * solved.JInt.Y) +
                            (solved.JInt.Z * solved.JInt.Z)),
                  cap + 1.0e-12);
    }

    // 能量预算投影（规范 §7.1）：α 使主动通道的 ΔE(αJ) 恰好等于 P·dt；被动通道不受影响。
    TEST(ImpulseSolve, EnergyProjectionScalesActiveImpulseToBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0)};
        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        input.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};  // 主动通道：10 kg·m/s
        const ContactSolveResult solved{SolveContacts(input)};

        const double budget{config.PowerBudgetWatts * config.DeltaSeconds};
        ASSERT_LT(solved.Ledger.ProjectedScale, 1.0);
        ASSERT_GT(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::EnergyProjected));
        EXPECT_NEAR(solved.Ledger.ProjectedScale, std::sqrt(2.0 * 80.0 * budget) / 10.0, 1.0e-12);
        EXPECT_NEAR(solved.Ledger.EnergyDeltaJoules, (10.0 * 10.0) / (2.0 * 80.0), 1.0e-12);

        Impulse::EnergyBudgetInput activeEnergy{};
        activeEnergy.Velocity = VelocityVector{};
        activeEnergy.MassKilograms = 80.0;
        activeEnergy.Impulse = solved.JActive;
        EXPECT_NEAR(Impulse::GetEnergyDelta(activeEnergy), budget, 1.0e-12);

        // 被动支撑冲量照原样保留（不受 α 影响）。
        const double normalImpulse{DequantizeForceRaw(solved.Budget.Points[0].NormalForceRaw) /
                                   static_cast<double>(HarnessStepsPerSecond)};
        EXPECT_NEAR(solved.JPassive.Z, normalImpulse, 1.0e-12);
        EXPECT_NEAR(solved.Wrench.J.Z, solved.JActive.Z + solved.JPassive.Z, 0.0);
    }

    // 制动分支优先（规范 §7.1）**只作用于主动通道**：被动支撑反力不受影响。
    TEST(ImpulseSolve, BrakingBranchOnlyAffectsActiveChannel)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 10.0)};
        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.0, 0.0, -5.0})};
        input.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};  // 主动制动，与速度反向
        const ContactSolveResult solved{SolveContacts(input)};

        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.X, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.Y, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.Z, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::EnergyProjected));

        const double normalImpulse{DequantizeForceRaw(solved.Budget.Points[0].NormalForceRaw) /
                                   static_cast<double>(HarnessStepsPerSecond)};
        EXPECT_NEAR(solved.JPassive.Z, normalImpulse, 1.0e-12);
        EXPECT_GT(solved.JPassive.Z, 0.0);
        EXPECT_NEAR(solved.JInt.Z, normalImpulse, 1.0e-12);
    }

    // 两通道之和与账本自洽；账本只记主动通道能耗，被动反力不受预算约束。
    TEST(ImpulseSolve, TwoChannelsSumMatchesLedgerAndBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 2.0)};
        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        input.BaseImpulse = ImpulseVector{0.0, 0.0, 6.0};
        const ContactSolveResult solved{SolveContacts(input)};

        EXPECT_DOUBLE_EQ(solved.JInt.X, solved.JActive.X + solved.JPassive.X);
        EXPECT_DOUBLE_EQ(solved.JInt.Y, solved.JActive.Y + solved.JPassive.Y);
        EXPECT_DOUBLE_EQ(solved.JInt.Z, solved.JActive.Z + solved.JPassive.Z);
        EXPECT_DOUBLE_EQ(solved.Wrench.J.Z, solved.JInt.Z);
        EXPECT_DOUBLE_EQ(solved.Ledger.TotalImpulse.Z, solved.JInt.Z);
        EXPECT_DOUBLE_EQ(solved.Ledger.ActiveImpulse.Z, solved.JActive.Z);
        EXPECT_DOUBLE_EQ(solved.Ledger.PassiveImpulse.Z, solved.JPassive.Z);
        EXPECT_DOUBLE_EQ(solved.Ledger.EnergyDeltaJoules, (6.0 * 6.0) / (2.0 * 80.0));

        Impulse::EnergyBudgetInput activeEnergy{};
        activeEnergy.Velocity = VelocityVector{};
        activeEnergy.MassKilograms = 80.0;
        activeEnergy.Impulse = solved.JActive;
        EXPECT_LE(Impulse::GetEnergyDelta(activeEnergy), (config.PowerBudgetWatts * config.DeltaSeconds) + 1.0e-12);

        // 被动通道的 ΔE 明显超出主动预算，却仍被完整保留。
        EXPECT_GT(solved.Ledger.PassiveEnergyDeltaJoules, config.PowerBudgetWatts * config.DeltaSeconds);
    }

    // 「主动 0 + 预算 0」时被动支撑照旧生效：角色不会掉穿地面。
    TEST(ImpulseSolve, PassiveSupportSurvivesZeroPowerBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 0.0)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};

        EXPECT_EQ(solved.Ledger.ActiveImpulse.Z, 0.0);
        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, EContactSolveFlag::GateClosed));
        ASSERT_EQ(solved.Budget.ParticipantCount, 1U);

        const double normalImpulse{DequantizeForceRaw(solved.Budget.Points[0].NormalForceRaw) /
                                   static_cast<double>(HarnessStepsPerSecond)};
        EXPECT_NEAR(solved.JPassive.Z, normalImpulse, 1.0e-12);
        EXPECT_NEAR(solved.JInt.Z, normalImpulse, 1.0e-12);

        // 静止站姿：自由落体本步位移向下，被动支撑把它抬平（P = 0 也不例外）。
        StepInput stepInput{};
        stepInput.State = MakeState(VelocityVector{});
        stepInput.Delta = Time::TickDelta{1U, HarnessStepsPerSecond, 0U};
        stepInput.PowerBudgetWatts = 0.0;
        const StepResult freeFall{Step(stepInput)};
        const StepResult supported{
            StepWithContacts(stepInput, MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};

        EXPECT_LT(freeFall.EffectiveVelocity.Z, 0.0);
        EXPECT_GT(supported.EffectiveVelocity.Z, 0.0);
        EXPECT_NEAR(supported.EffectiveVelocity.Z - freeFall.EffectiveVelocity.Z, normalImpulse / 80.0, 1.0e-9);
    }

    // 力旋量自洽：T = Σ r_k × J_k，J = Σ J_k（规范 §15.2、§9.9）。
    TEST(ImpulseSolve, WrenchTorqueIsConsistentWithImpulse)
    {
        ContactList list{};
        list.Count = 2U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1100U);
        list.Cold[0] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        list.Hot[1] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 1U, 1101U);
        list.Cold[1] = MakeGeneratorCold(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 2U);
        ASSERT_EQ(solved.Budget.ParticipantCount, 2U);
        const double normalA{DequantizeForceRaw(solved.Budget.Points[0].NormalForceRaw) /
                             static_cast<double>(HarnessStepsPerSecond)};
        const double normalB{DequantizeForceRaw(solved.Budget.Points[1].NormalForceRaw) /
                             static_cast<double>(HarnessStepsPerSecond)};
        // r1 = (1,0,0) × (0,0,J1) = (0,−J1,0)；r2 = (0,1,0) × (0,0,J2) = (J2,0,0)。
        EXPECT_NEAR(solved.Wrench.T.X, normalB, 1.0e-12);
        EXPECT_NEAR(solved.Wrench.T.Y, -normalA, 1.0e-12);
        EXPECT_NEAR(solved.Wrench.T.Z, 0.0, 1.0e-12);
        EXPECT_NEAR(solved.Wrench.J.Z, normalA + normalB, 1.0e-12);
        EXPECT_NEAR(solved.JInt.Z, solved.Wrench.J.Z, 0.0);
    }

    // 确定性归约：段内物理顺序置换后结果逐位相同（累加恒按 ContactKey 升序）。
    TEST(ImpulseSolve, AccumulationIsKeyOrderDeterministic)
    {
        ContactList ordered{MakeFlatPlane(0.0, 0.0, 1.0, 3U, 2097152)};
        ContactList shuffled{ordered};
        std::swap(shuffled.Hot[0], shuffled.Hot[2]);
        std::swap(shuffled.Cold[0], shuffled.Cold[2]);

        CollisionSnapshot first{};
        CollisionSnapshot second{};
        WriteSnapshotSegment(first, HarnessActor, ordered);
        WriteSnapshotSegment(second, HarnessActor, shuffled);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const VelocityVector velocity{1.0, 2.0, 0.0};
        const ContactSolveResult a{SolveContacts(MakeSolve(first, first, &grant, config, velocity))};
        const ContactSolveResult b{SolveContacts(MakeSolve(second, second, &grant, config, velocity))};

        EXPECT_TRUE(ResultsAreBitIdentical(a, b));
        EXPECT_EQ(Consistency::HashBytes(&a, sizeof(a), 0U), Consistency::HashBytes(&b, sizeof(b), 0U));
        EXPECT_EQ(a.Budget.Points[0].Key.ProbeIndex, 0U);
        EXPECT_EQ(a.Budget.Points[1].Key.ProbeIndex, 1U);
        EXPECT_EQ(a.Budget.Points[2].Key.ProbeIndex, 2U);
        EXPECT_EQ(a.Ledger.AppliedCount, 3U);
    }

    // 移动平台表面速度语义（规范 §9.16 的 N13/§9.4）：被平台带走，不吸附。
    TEST(ImpulseSolve, SurfaceVelocityCarriesActorWithoutSticking)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1200U);
        list.Cold[0] = MakeGeneratorCold(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};

        const ContactSolveResult carried{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{}))};
        ASSERT_EQ(carried.Ledger.AppliedCount, 1U);
        EXPECT_GT(carried.JInt.X, 0.0);
        EXPECT_NEAR(carried.JInt.X, IdentityMu * carried.JInt.Z, 1.0e-12);

        const ContactSolveResult matching{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{5.0, 0.0, 0.0}))};
        EXPECT_NEAR(matching.JInt.X, 0.0, 1.0e-12);

        const ContactSolveResult faster{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{6.0, 0.0, 0.0}))};
        EXPECT_LT(faster.JInt.X, 0.0);
    }

    // 门控只作用于**主动通道**：没有已仲裁授权时主动发力为 0，被动支撑照常。
    TEST(ImpulseSolve, GrantsGateActiveThrustOnly)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult closed{
            SolveContacts(MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};
        EXPECT_TRUE(HasContactSolveFlag(closed.Ledger.Flags, EContactSolveFlag::GateClosed));
        EXPECT_DOUBLE_EQ(closed.Ledger.ActiveImpulse.Z, 0.0);
        EXPECT_DOUBLE_EQ(closed.Ledger.ProjectedScale, 0.0);
        EXPECT_GT(closed.JPassive.Z, 0.0);
        EXPECT_GT(closed.JInt.Z, 0.0);

        const AuthorityGrant grant{AlwaysGrant()};
        ContactSolveInput withActive{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        withActive.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};
        const ContactSolveResult open{SolveContacts(withActive)};
        EXPECT_FALSE(HasContactSolveFlag(open.Ledger.Flags, EContactSolveFlag::GateClosed));
        EXPECT_NEAR(open.JActive.Z, 10.0, 1.0e-12);
        EXPECT_GT(open.JPassive.Z, 0.0);
    }

    // 回归锁：空接触路径（null 快照 / actor 无接触）与 Impulse::Step 逐位相同。
    TEST(ImpulseSolve, EmptyContactPathIsBitIdenticalToStep)
    {
        CollisionSnapshot emptyActor{};
        emptyActor.SchemaVersion = Contact::CollisionSnapshotSchemaVersion;
        emptyActor.ActorCount = 1U;

        ContactSolveInput nullSnapshot{};
        nullSnapshot.Config = MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 5000.0);

        ContactSolveInput noContacts{};
        noContacts.Snapshot = &emptyActor;
        noContacts.Config = nullSnapshot.Config;

        const ContactSolveInput* scenarios[2]{&nullSnapshot, &noContacts};
        for (int scenario = 0; scenario < 2; ++scenario)
        {
            CanonicalState state{MakeState(VelocityVector{0.0, 0.0, 0.0})};
            Numeric::WorkingState working{};
            std::uint64_t stepHash{0U};
            std::uint64_t contactHash{0U};
            for (std::uint32_t stepIndex = 0U; stepIndex < 30U; ++stepIndex)
            {
                StepInput input{};
                input.State = state;
                input.Working = working;
                input.Delta = Time::TickDelta{1U, HarnessStepsPerSecond, 0U};
                input.Impulse = ImpulseVector{0.5, 0.0, 0.25};
                input.PowerBudgetWatts = 5000.0;
                input.StepIndex = stepIndex;
                const StepResult reference{Step(input)};
                const StepResult withContacts{StepWithContacts(input, *scenarios[scenario])};
                ASSERT_EQ(std::memcmp(&reference, &withContacts, sizeof(StepResult)), 0)
                    << "scenario=" << scenario << " step=" << stepIndex;
                state = reference.State;
                working = reference.Working;
                stepHash = Consistency::HashBytes(&reference.State, sizeof(reference.State), stepHash);
                contactHash = Consistency::HashBytes(&withContacts.State, sizeof(withContacts.State), contactHash);
            }
            EXPECT_EQ(stepHash, contactHash);
        }
    }
}  // namespace Cbl::Kernel::Tests
