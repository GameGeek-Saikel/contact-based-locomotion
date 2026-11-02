// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseSolveTest.cpp
 * @brief 接触冲量求解的验收测试。
 */

#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>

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
    using Contacts::ComputeNormalLoadNewtons;
    using Contacts::ContactLedger;
    using Contacts::ContactSolveConfig;
    using Contacts::ContactSolveFlag;
    using Contacts::ContactSolveInput;
    using Contacts::ContactSolveResult;
    using Contacts::ContactWrench;
    using Contacts::HasContactSolveFlag;
    using Contacts::SolveContacts;
    using Contacts::StepWithContacts;
    using Contacts::SupportContext;
    using Contacts::SupportPolicy;
    using Contacts::ThrustLimit;
    using Locomotion::AuthorityGrant;
    using Physics::CanonicalState;
    using Physics::ImpulseVector;
    using Physics::Step;
    using Physics::StepInput;
    using Physics::StepResult;
    using Physics::VelocityVector;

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

        [[nodiscard]] CanonicalState MakeState(const VelocityVector& InVelocity) noexcept
        {
            Physics::CanonicalStateSpec spec{};
            spec.Velocity = InVelocity;
            spec.MassKilograms = 80.0;
            return Physics::MakeCanonicalState(spec);
        }

        /** @return 与求解器同口径的未量化法向冲量，单位 kg·m/s。 */
        [[nodiscard]] double NormalImpulseOf(const Contacts::ContactBudget& InBudget, std::uint32_t InIndex) noexcept
        {
            return ComputeNormalLoadNewtons(
                       InBudget.Points[InIndex], Contacts::SupportContext{}, 80.0, 9.81, InBudget.ParticipantCount) /
                   static_cast<double>(HarnessStepsPerSecond);
        }
    }  // namespace

    TEST(ImpulseSolveContract, LayoutIsFrozen)
    {
        static_assert(sizeof(ThrustLimit) == 16U);
        static_assert(sizeof(ContactSolveConfig) == 112U);
        static_assert(sizeof(ContactSolveInput) == 464U);
        static_assert(sizeof(ContactWrench) == 144U);
        static_assert(sizeof(ContactLedger) == 144U);
        static_assert(sizeof(ContactSolveResult) == 2464U);
        static_assert(std::is_trivially_copyable_v<ContactSolveResult>);
        static_assert(std::is_standard_layout_v<ContactSolveResult>);

        EXPECT_EQ(offsetof(ThrustLimit, MaxForceNewtons), 8U);
        EXPECT_EQ(offsetof(ContactSolveConfig, DeltaSeconds), 56U);
        EXPECT_EQ(offsetof(ContactSolveInput, Frame), 56U);
        EXPECT_EQ(offsetof(ContactSolveInput, Velocity), 304U);
        EXPECT_EQ(offsetof(ContactSolveInput, Config), 352U);
        EXPECT_EQ(offsetof(ContactWrench, JActive), 48U);
        EXPECT_EQ(offsetof(ContactWrench, JPassive), 96U);
        EXPECT_EQ(offsetof(ContactLedger, ActiveImpulse), 24U);
        EXPECT_EQ(offsetof(ContactLedger, TotalTorque), 72U);
        EXPECT_EQ(offsetof(ContactLedger, Flags), 136U);
        EXPECT_EQ(offsetof(ContactSolveResult, Wrench), 2104U);
        EXPECT_EQ(offsetof(ContactSolveResult, Ledger), 2248U);
        EXPECT_EQ(offsetof(ContactSolveResult, JInt), 2440U);
    }

    // 摩擦锥边界：切向需求远超锥上限时恰好饱和在 |J_t| = mu·Jn。
    TEST(ImpulseSolve, FrictionConeSaturatesExactlyAtMuN)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{5.0, 0.0, 0.0}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        ASSERT_EQ(solved.Budget.ParticipantCount, 1U);
        EXPECT_EQ(solved.Ledger.FrictionSaturatedCount, 1U);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::FrictionSaturated));
        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 1.0);

        const double normalImpulse{NormalImpulseOf(solved.Budget, 0U)};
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
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.01, 0.0, 0.0}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        EXPECT_EQ(solved.Ledger.FrictionSaturatedCount, 0U);
        EXPECT_FALSE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::FrictionSaturated));
        EXPECT_NEAR(-solved.JInt.X, 80.0 * 0.01, 1.0e-12);
    }

    // 执行器上限：|J_k| ≤ F_max·dt。
    TEST(ImpulseSolve, ActuatorLimitCapsImpulse)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const ThrustLimit limits[1]{{0U, 0U, 100.0}};

        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        input.Limits = limits;
        input.LimitCount = 1U;
        const ContactSolveResult solved{SolveContacts(input)};

        const double cap{100.0 / static_cast<double>(HarnessStepsPerSecond)};
        ASSERT_EQ(solved.Ledger.AppliedCount, 1U);
        EXPECT_GT(solved.Ledger.ActuatorSaturatedCount, 0U);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::ActuatorSaturated));
        EXPECT_NEAR(solved.JInt.Z, cap, 1.0e-12);
        EXPECT_LE(std::sqrt((solved.JInt.X * solved.JInt.X) + (solved.JInt.Y * solved.JInt.Y) +
                            (solved.JInt.Z * solved.JInt.Z)),
                  cap + 1.0e-12);
    }

    // 能量预算投影：α 使主动通道的 ΔE(αJ) 恰好等于 P·dt；被动通道不受影响。
    TEST(ImpulseSolve, EnergyProjectionScalesActiveImpulseToBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0)};
        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        input.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};  // 主动通道：10 kg·m/s
        const ContactSolveResult solved{SolveContacts(input)};

        const double budget{config.PowerBudgetWatts * config.DeltaSeconds};
        ASSERT_LT(solved.Ledger.ProjectedScale, 1.0);
        ASSERT_GT(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::EnergyProjected));
        EXPECT_NEAR(solved.Ledger.ProjectedScale, std::sqrt(2.0 * 80.0 * budget) / 10.0, 1.0e-12);
        EXPECT_NEAR(solved.Ledger.EnergyDeltaJoules, (10.0 * 10.0) / (2.0 * 80.0), 1.0e-12);

        Physics::EnergyBudgetInput activeEnergy{};
        activeEnergy.Velocity = VelocityVector{};
        activeEnergy.MassKilograms = 80.0;
        activeEnergy.Impulse = solved.JActive;
        EXPECT_NEAR(Physics::GetEnergyDelta(activeEnergy), budget, 1.0e-12);

        // 被动支撑冲量照原样保留（不受 α 影响）。
        const double normalImpulse{NormalImpulseOf(solved.Budget, 0U)};
        EXPECT_NEAR(solved.JPassive.Z, normalImpulse, 1.0e-12);
        EXPECT_NEAR(solved.Wrench.J.Z, solved.JActive.Z + solved.JPassive.Z, 0.0);
    }

    // 制动分支只作用于主动通道：被动支撑反力不受影响。
    TEST(ImpulseSolve, BrakingBranchOnlyAffectsActiveChannel)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 10.0)};
        ContactSolveInput input{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.0, 0.0, -5.0})};
        input.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};  // 主动制动，与速度反向
        const ContactSolveResult solved{SolveContacts(input)};

        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.X, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.Y, 0.0);
        EXPECT_DOUBLE_EQ(solved.JActive.Z, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::EnergyProjected));

        const double normalImpulse{NormalImpulseOf(solved.Budget, 0U)};
        // 统一接触法则：本场景速度向下 5 m/s，法向分支除静力托底外还会吸收**入射的法向动量**
        // m·|v_n| = 80 × 5 = 400 N·s。这正是"制动只作用于主动通道"之外新增的那部分，
        // 与制动分支无关（上面的 α = 0 与 JActive = 0 才是本用例的主体）。
        constexpr double IncidentNormalMomentum{80.0 * 5.0};
        EXPECT_NEAR(solved.JPassive.Z, normalImpulse + IncidentNormalMomentum, 1.0e-12);
        EXPECT_GT(solved.JPassive.Z, 0.0);
        EXPECT_NEAR(solved.JInt.Z, normalImpulse + IncidentNormalMomentum, 1.0e-12);
    }

    // 统一接触法则的法向分支：接近时吸收入射动量，**分离时不得吸收**（接触只能推、不能拉）。
    TEST(ImpulseSolve, PassiveNormalBranchAbsorbsOnlyWhenApproaching)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 10.0)};

        const ContactSolveResult approaching{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.0, 0.0, -5.0}))};
        const ContactSolveResult separating{
            SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{0.0, 0.0, 5.0}))};

        const auto budgetNormalImpulse = [&](const ContactSolveResult& InResult) noexcept
        { return NormalImpulseOf(InResult.Budget, 0U); };

        // 接近：静力托底 + 入射法向动量 m·|v_n| = 80 × 5 = 400 N·s。
        EXPECT_NEAR(approaching.JPassive.Z, budgetNormalImpulse(approaching) + 400.0, 1.0e-9);
        // 分离：只剩静力托底，一个牛顿秒都不多吸。
        EXPECT_NEAR(separating.JPassive.Z, budgetNormalImpulse(separating), 1.0e-9);
    }

    // 两通道之和与账本自洽；账本只记主动通道能耗，被动反力不受预算约束。
    TEST(ImpulseSolve, TwoChannelsSumMatchesLedgerAndBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 2.0)};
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

        Physics::EnergyBudgetInput activeEnergy{};
        activeEnergy.Velocity = VelocityVector{};
        activeEnergy.MassKilograms = 80.0;
        activeEnergy.Impulse = solved.JActive;
        EXPECT_LE(Physics::GetEnergyDelta(activeEnergy), (config.PowerBudgetWatts * config.DeltaSeconds) + 1.0e-12);

        // 被动通道的 ΔE 明显超出主动预算，却仍被完整保留。
        EXPECT_GT(solved.Ledger.PassiveEnergyDeltaJoules, config.PowerBudgetWatts * config.DeltaSeconds);
    }

    // 「主动 0 + 预算 0」时被动支撑照旧生效：角色不会掉穿地面。
    TEST(ImpulseSolve, PassiveSupportSurvivesZeroPowerBudget)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 0.0)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};

        EXPECT_EQ(solved.Ledger.ActiveImpulse.Z, 0.0);
        EXPECT_DOUBLE_EQ(solved.Ledger.ProjectedScale, 0.0);
        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::GateClosed));
        ASSERT_EQ(solved.Budget.ParticipantCount, 1U);

        const double normalImpulse{NormalImpulseOf(solved.Budget, 0U)};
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

        // 被动支撑走的是**持续**通道（力，摊在整步），所以它对有效速度（= 本步位移 / dt）的贡献是
        // **半量** ½·(J/m)，而不是瞬时冲量的全量。静止站姿因此被恰好抬平到 0：
        //   freeFall  的有效速度 = ½·(0 + (−g·dt)) = −½·g·dt
        //   supported 的有效速度 = ½·(0 + (J/m − g·dt)) = 0（J/m = g·dt）
        // 差值正好是 ½·(J/m)。若把力当瞬时冲量（旧行为），差值会是 J/m，每步多算 ½·g·dt² 的抬升。
        EXPECT_LT(freeFall.EffectiveVelocity.Z, 0.0);
        EXPECT_NEAR(supported.EffectiveVelocity.Z, 0.0, 1.0e-7);
        EXPECT_NEAR(supported.EffectiveVelocity.Z - freeFall.EffectiveVelocity.Z, (normalImpulse / 80.0) * 0.5, 1.0e-7);
    }

    // **第 43 条回归**：坡上静摩擦必须抵消**本步重力切向增量** m·g·sinθ·dt。
    //
    // @c InInput.Velocity 是**步首（重力之前）**的速度。旧实现把切向目标取成 m·v_t，于是每一步的
    // m·g·sinθ·dt 都无人抵消 ⇒ 切向速度稳定停在 g·sinθ·dt（坡上永远溜）。本用例在 μ = 0.9 ≥ tanθ 的
    // 30° 坡上从静止起**一步**：修正后末态切向速度恰为 0；退回到旧目标会留下 g·sinθ·dt 量级的速度。
    TEST(ImpulseSolve, SlopeStaticFrictionCancelsTheInStepGravityIncrement)
    {
        // 30° 坡：n = (−sin30°, 0, cos30°) = (−0.5, 0, 0.8660254)；tanθ = 0.5774 < μ = 0.9 ⇒ 应当站住。
        constexpr double SinTheta{0.5};
        constexpr double CosTheta{0.86602540378443864676};
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(-SinTheta, 0.0, CosTheta, 2097152, 0U, 1200U);
        list.Cold[0] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 0.0)};
        StepInput stepInput{};
        stepInput.State = MakeState(VelocityVector{});
        stepInput.Delta = Time::TickDelta{1U, HarnessStepsPerSecond, 0U};
        stepInput.PowerBudgetWatts = 0.0;

        const StepResult supported{
            StepWithContacts(stepInput, MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};

        // 切向单位向量（沿坡向下 = (−cosθ, 0, −sinθ)）。
        const double tangentSpeed{(-supported.EffectiveVelocity.X * CosTheta) -
                                  (supported.EffectiveVelocity.Z * SinTheta)};
        const double gravityIncrement{9.81 * SinTheta / static_cast<double>(HarnessStepsPerSecond)};
        EXPECT_NEAR(tangentSpeed, 0.0, 1.0e-6);
        EXPECT_LT(std::abs(tangentSpeed), 0.25 * gravityIncrement);
    }

    // **能力 C1（规范 §6.1 双向法线）**：吸附档接受**背向** up 的法线，反作用沿 **−n**。
    //
    // 天花板接触：法线指向子体（向下，facing = n·up < 0）。默认档把它整条剔除
    // （NormalRejected、无参与者）；Attract 档开门，且被动冲量把身体往 **+Z** 推（沿 −n）。
    TEST(ImpulseSolve, AttractReactionAcceptsACeilingContactAndPullsUpward)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, -1.0, 2097152, 0U, 1300U);
        list.Cold[0] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};

        // 对照：默认档（Impulse）只看朝上的法线 ⇒ 天花板接触被整条剔除。
        const ContactSolveResult rejected{
            SolveContacts(MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};
        EXPECT_EQ(rejected.Budget.ParticipantCount, 0U);
        EXPECT_NE((rejected.Budget.Flags & static_cast<std::uint32_t>(Contacts::BudgetFlag::NormalRejected)), 0U);

        // 吸附档：进门、分配到载荷、被动冲量沿 −n = +Z。
        ContactSolveInput attached{MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{})};
        attached.Support.Reaction = Contacts::SupportReaction::Attract;
        const ContactSolveResult solved{SolveContacts(attached)};
        ASSERT_EQ(solved.Budget.ParticipantCount, 1U);
        EXPECT_GT(solved.Budget.Points[0].NormalForceRaw, 0);
        EXPECT_GT(solved.JPassive.Z, 0.0);
        EXPECT_NEAR(solved.JPassive.X, 0.0, 1.0e-12);
        EXPECT_NEAR(solved.JPassive.Y, 0.0, 1.0e-12);
    }

    // **能力 C2（规范 §6.1 各向异性摩擦）**：μ₂ 非 0 且给出主轴时锥是**椭圆锥**。
    // 主轴 = +X、μ₁ ≈ 1.0、μ₂ = 0.1：沿 +Y（副轴）的容量 ≈ μ₂·N，沿 +X（主轴）≈ μ₁·N。
    TEST(ImpulseSolve, AnisotropicConeSaturatesPerGrainAxis)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1400U);
        list.Cold[0] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const std::uint16_t secondary[1]{3277U};       // μ₂ = 0.1（Q0.15）
        const std::int16_t grainAxis[3]{32767, 0, 0};  // ê₁ = +X
        const auto solve = [&](const VelocityVector& InVelocity)
        {
            ContactSolveInput input{MakeSolve(snapshot, snapshot, nullptr, config, InVelocity)};
            input.Context.MaterialFrictionSecondaryRaw = secondary;
            input.Context.MaterialFrictionSecondaryCount = 1U;
            input.Context.MaterialGrainAxisRaw = grainAxis;
            // 字段是**元素个数**（材质数 × 3，见 Support.h / CblAbi.h），不是材质数：
            // 一张 1 个材质的主轴表长度是 3。写 1 会被内核按「0 个材质」处理而静默失效。
            input.Context.MaterialGrainAxisCount = 3U;
            return SolveContacts(input);
        };

        const ContactSolveResult alongSecondary{solve(VelocityVector{0.0, 5.0, 0.0})};
        const ContactSolveResult alongPrimary{solve(VelocityVector{5.0, 0.0, 0.0})};

        const double normalImpulse{NormalImpulseOf(alongSecondary.Budget, 0U)};
        ASSERT_GT(normalImpulse, 0.0);
        const double mu1{32767.0 / 32768.0};
        const double mu2{3277.0 / 32768.0};
        const double tangentSecondary{std::sqrt((alongSecondary.JPassive.X * alongSecondary.JPassive.X) +
                                                (alongSecondary.JPassive.Y * alongSecondary.JPassive.Y))};
        const double tangentPrimary{std::sqrt((alongPrimary.JPassive.X * alongPrimary.JPassive.X) +
                                              (alongPrimary.JPassive.Y * alongPrimary.JPassive.Y))};
        EXPECT_NEAR(tangentSecondary, mu2 * normalImpulse, 1.0e-6);
        EXPECT_NEAR(tangentPrimary, mu1 * normalImpulse, 1.0e-6);
        EXPECT_GT(tangentPrimary, 5.0 * tangentSecondary);
    }

    // 力旋量自洽：T = Σ r_k × J_k，J = Σ J_k。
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
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{SolveContacts(MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{}))};

        ASSERT_EQ(solved.Ledger.AppliedCount, 2U);
        ASSERT_EQ(solved.Budget.ParticipantCount, 2U);
        const double normalA{NormalImpulseOf(solved.Budget, 0U)};
        const double normalB{NormalImpulseOf(solved.Budget, 1U)};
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
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const VelocityVector velocity{1.0, 2.0, 0.0};
        const ContactSolveResult a{SolveContacts(MakeSolve(first, first, &grant, config, velocity))};
        const ContactSolveResult b{SolveContacts(MakeSolve(second, second, &grant, config, velocity))};

        EXPECT_TRUE(AreBitIdentical(a, b));
        EXPECT_EQ(Replay::HashBytes(&a, sizeof(a), 0U), Replay::HashBytes(&b, sizeof(b), 0U));
        EXPECT_EQ(a.Budget.Points[0].Key.ProbeIndex, 0U);
        EXPECT_EQ(a.Budget.Points[1].Key.ProbeIndex, 1U);
        EXPECT_EQ(a.Budget.Points[2].Key.ProbeIndex, 2U);
        EXPECT_EQ(a.Ledger.AppliedCount, 3U);
    }

    // 移动平台表面速度语义：被平台带走，不吸附。
    TEST(ImpulseSolve, SurfaceVelocityCarriesActorWithoutSticking)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1200U);
        list.Cold[0] = MakeGeneratorCold(0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0U, FlagSupportCapable);
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const AuthorityGrant grant{AlwaysGrant()};
        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};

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

    // 门控只作用于主动通道：没有已仲裁授权时主动发力为 0，被动支撑照常。
    TEST(ImpulseSolve, GrantsGateActiveThrustOnly)
    {
        ContactList list{SingleFlatContact()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult closed{
            SolveContacts(MakeSolve(snapshot, snapshot, nullptr, config, VelocityVector{}))};
        EXPECT_TRUE(HasContactSolveFlag(closed.Ledger.Flags, ContactSolveFlag::GateClosed));
        EXPECT_DOUBLE_EQ(closed.Ledger.ActiveImpulse.Z, 0.0);
        EXPECT_DOUBLE_EQ(closed.Ledger.ProjectedScale, 0.0);
        EXPECT_GT(closed.JPassive.Z, 0.0);
        EXPECT_GT(closed.JInt.Z, 0.0);

        const AuthorityGrant grant{AlwaysGrant()};
        ContactSolveInput withActive{MakeSolve(snapshot, snapshot, &grant, config, VelocityVector{})};
        withActive.BaseImpulse = ImpulseVector{0.0, 0.0, 10.0};
        const ContactSolveResult open{SolveContacts(withActive)};
        EXPECT_FALSE(HasContactSolveFlag(open.Ledger.Flags, ContactSolveFlag::GateClosed));
        EXPECT_NEAR(open.JActive.Z, 10.0, 1.0e-12);
        EXPECT_GT(open.JPassive.Z, 0.0);
    }

    // 空接触路径（null 快照 / actor 无接触）必须与 Physics::Step 逐位相同。
    TEST(ImpulseSolve, EmptyContactPathIsBitIdenticalToStep)
    {
        CollisionSnapshot emptyActor{};
        emptyActor.SchemaVersion = Contacts::CollisionSnapshotSchemaVersion;
        emptyActor.ActorCount = 1U;

        ContactSolveInput nullSnapshot{};
        nullSnapshot.Config = MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 5000.0);

        ContactSolveInput noContacts{};
        noContacts.Snapshot = &emptyActor;
        noContacts.Config = nullSnapshot.Config;

        const ContactSolveInput* scenarios[2]{&nullSnapshot, &noContacts};
        for (int scenario = 0; scenario < 2; ++scenario)
        {
            CanonicalState state{MakeState(VelocityVector{0.0, 0.0, 0.0})};
            Physics::WorkingState working{};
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
                ASSERT_TRUE(AreBitIdentical(reference, withContacts))
                    << "scenario=" << scenario << " step=" << stepIndex;
                state = reference.State;
                working = reference.Working;
                stepHash = Replay::HashBytes(&reference.State, sizeof(reference.State), stepHash);
                contactHash = Replay::HashBytes(&withContacts.State, sizeof(withContacts.State), contactHash);
            }
            EXPECT_EQ(stepHash, contactHash);
        }
    }
}  // namespace Cbl::Tests
