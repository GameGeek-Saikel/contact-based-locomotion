// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RobustnessTest.cpp
 * @brief 入口健壮性：非有限输入一律在入口拒绝，以及配重模型只认朝上的法线。
 *
 * 非有限冲量经投影后置零并置 @c ContactSolveFlag::NonFiniteRejected，绝不透传进工位层，
 * 且不污染其后的有限步（复跑哈希一致）。配重只分配 @c dot(n, up) > 0 的接触，朝下与水平
 * 法线被剔除并置 @c BudgetFlag::NormalRejected，不会沿错误方向注入 @c m·g。
 */

#include <Cbl/Tests/AcceptanceSupport.h>

#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Integrator.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        using namespace Acceptance;

        constexpr double NotANumber{std::numeric_limits<double>::quiet_NaN()};
        constexpr double Infinity{std::numeric_limits<double>::infinity()};

        [[nodiscard]] bool IsZeroImpulse(const Physics::ImpulseVector& InImpulse) noexcept
        {
            return (InImpulse.X == 0.0) && (InImpulse.Y == 0.0) && (InImpulse.Z == 0.0);
        }

        [[nodiscard]] bool IsFiniteImpulse(const Physics::ImpulseVector& InImpulse) noexcept
        {
            return std::isfinite(InImpulse.X) && std::isfinite(InImpulse.Y) && std::isfinite(InImpulse.Z);
        }

        inline void PushNormalContact(Contacts::CollisionSnapshot& InOutSnapshot,
                                      std::int16_t InNormalX,
                                      std::int16_t InNormalY,
                                      std::int16_t InNormalZ,
                                      std::uint32_t InProbeIndex,
                                      std::uint16_t InFlags) noexcept
        {
            Contacts::ContactHot hot{};
            hot.Key.ProbeIndex = InProbeIndex;
            hot.Key.PrimitiveId = 100U + InProbeIndex;
            hot.NormalX = InNormalX;
            hot.NormalY = InNormalY;
            hot.NormalZ = InNormalZ;
            hot.Penetration = AcceptancePenetrationRaw();
            hot.Tau = 1U << 20U;
            Contacts::ContactCold cold{};
            cold.Material = 0U;
            cold.Flags = InFlags;
            (void)Contacts::PushActorContact(InOutSnapshot, 0U, hot, cold);
        }

        /** @return 一条零功率预算的接触求解输入（纯被动通道）。 */
        [[nodiscard]] Contacts::ContactSolveInput MakePassiveSolveInput(const Contacts::CollisionSnapshot& InCurrent,
                                                                        const Contacts::CollisionSnapshot& InPrevious,
                                                                        double InMassKilograms = 80.0) noexcept
        {
            return MakeSolveInput(InCurrent,
                                  InPrevious,
                                  Physics::VelocityVector{},
                                  MakeSolveConfig(InMassKilograms, Contacts::BudgetModel::LoadShare, 0.0));
        }

        [[nodiscard]] Physics::EnergyBudgetInput MakeBudgetInput(const Physics::ImpulseVector& InImpulse,
                                                                 const Physics::VelocityVector& InVelocity,
                                                                 double InMass,
                                                                 double InBudget,
                                                                 double InDelta) noexcept
        {
            Physics::EnergyBudgetInput input{};
            input.Impulse = InImpulse;
            input.Velocity = InVelocity;
            input.MassKilograms = InMass;
            input.PowerBudgetWatts = InBudget;
            input.DeltaSeconds = InDelta;
            return input;
        }

        /** 跑一次平地接触加零主动冲量的物理步，返回状态哈希；供污染复跑对照。 */
        [[nodiscard]] std::uint64_t RunFiniteContactScene(bool InWithNaNFirst) noexcept
        {
            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = Physics::VelocityVector{2.0, 0.0, 0.0};
            spec.MassKilograms = 80.0;
            Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
            Physics::WorkingState working{};
            Physics::LoadFromCanonical(state, working);

            Contacts::CollisionSnapshot current{};
            Contacts::CollisionSnapshot previous{};
            WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
            WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

            // 两个变体都先跑一个「首步」（NaN 或有限零冲量），再跑同样多的后续步：比较的是
            // 「NaN 输入 ≡ 零输入」，而不是差一个步数的两条轨迹。
            Physics::ImpulseVector first{};
            if (InWithNaNFirst)
            {
                first.X = NotANumber;
            }
            StepAttack(state, working, current, previous, nullptr, 0U, first, MakeAcceptanceGravity(), 0.0, 0U);

            for (std::uint32_t step = 1U; step <= 60U; ++step)
            {
                StepAttack(state,
                           working,
                           current,
                           previous,
                           nullptr,
                           0U,
                           Physics::ImpulseVector{},
                           MakeAcceptanceGravity(),
                           0.0,
                           step);
            }
            return Replay::HashState(state, 0U);
        }
    }  // namespace

    TEST(Robustness, F1ProjectEnergyRejectsEveryNonFiniteField)
    {
        const Physics::ImpulseVector FiniteImpulse{10.0, 0.0, 0.0};
        const Physics::VelocityVector FiniteVelocity{1.0, 0.0, 0.0};
        const Physics::EnergyBudgetInput finite{
            MakeBudgetInput(FiniteImpulse, FiniteVelocity, 80.0, 1000.0, AcceptanceDeltaSeconds)};
        EXPECT_FALSE(IsZeroImpulse(Physics::ProjectEnergy(finite)));
        EXPECT_TRUE(std::isfinite(Physics::GetEnergyDelta(finite)));

        Physics::EnergyBudgetInput NanX{finite};
        NanX.Impulse.X = NotANumber;
        Physics::EnergyBudgetInput InfY{finite};
        InfY.Impulse.Y = Infinity;
        Physics::EnergyBudgetInput NegInfZ{finite};
        NegInfZ.Impulse.Z = -Infinity;
        Physics::EnergyBudgetInput NanVelocity{finite};
        NanVelocity.Velocity.X = NotANumber;
        Physics::EnergyBudgetInput InfVelocity{finite};
        InfVelocity.Velocity.Z = Infinity;
        Physics::EnergyBudgetInput InfMass{finite};
        InfMass.MassKilograms = Infinity;
        Physics::EnergyBudgetInput NanMass{finite};
        NanMass.MassKilograms = NotANumber;
        Physics::EnergyBudgetInput InfBudget{finite};
        InfBudget.PowerBudgetWatts = Infinity;
        Physics::EnergyBudgetInput InfDelta{finite};
        InfDelta.DeltaSeconds = Infinity;

        // (J, v, m) 任一非有限：投影与能量增量都必须归零。
        const Physics::EnergyBudgetInput StateCases[7U]{
            NanX, InfY, NegInfZ, NanVelocity, InfVelocity, InfMass, NanMass};
        for (const Physics::EnergyBudgetInput& input : StateCases)
        {
            EXPECT_TRUE(IsZeroImpulse(Physics::ProjectEnergy(input)));
            EXPECT_DOUBLE_EQ(Physics::GetEnergyDelta(input), 0.0);
        }
        // 预算 / 步长非有限：投影入口拒绝并置零；GetEnergyDelta 与它们无关，仍是有限值。
        const Physics::EnergyBudgetInput BudgetCases[2U]{InfBudget, InfDelta};
        for (const Physics::EnergyBudgetInput& input : BudgetCases)
        {
            EXPECT_TRUE(IsZeroImpulse(Physics::ProjectEnergy(input)));
            EXPECT_TRUE(std::isfinite(Physics::GetEnergyDelta(input)));
        }

        // 非正但有限的质量仍透传：过滤只针对非有限值。
        Physics::EnergyBudgetInput ZeroMass{finite};
        ZeroMass.MassKilograms = 0.0;
        EXPECT_DOUBLE_EQ(Physics::ProjectEnergy(ZeroMass).X, 10.0);
    }

    TEST(Robustness, F1NonFiniteImpulseLeavesWorkingAndCanonicalStateFinite)
    {
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{4.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
        Physics::WorkingState working{};
        Physics::LoadFromCanonical(state, working);
        const double initial{WorkingSpeedOf(working)};

        const double poison[3U]{NotANumber, Infinity, -Infinity};
        for (const double value : poison)
        {
            Physics::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Physics::ImpulseVector{value, value, value};
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = 500.0;
            input.StepIndex = 0U;
            const Physics::StepResult result{Physics::Step(input)};
            state = result.State;
            working = result.Working;
            EXPECT_TRUE(std::isfinite(Math::DequantizeSpeed(state.Speed)));
            EXPECT_TRUE(std::isfinite(WorkingSpeedOf(working)));
        }
        const double FinalSpeed{WorkingSpeedOf(working)};
        std::printf("ROBUST f1_step initial=%.9f final=%.9f finite=%d\n",
                    initial,
                    FinalSpeed,
                    std::isfinite(FinalSpeed) ? 1 : 0);
        EXPECT_NEAR(FinalSpeed, initial, 1.0e-6);
    }

    TEST(Robustness, F1SolveContactsFlagsAndFiniteForEveryNonFiniteField)
    {
        Contacts::CollisionSnapshot current{};
        Contacts::CollisionSnapshot previous{};
        WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
        WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

        const Contacts::ContactSolveInput finite{MakePassiveSolveInput(current, previous)};
        const Contacts::ContactSolveResult baseline{Contacts::SolveContacts(finite)};
        EXPECT_FALSE(HasContactSolveFlag(baseline.Ledger.Flags, Contacts::ContactSolveFlag::NonFiniteRejected));
        EXPECT_TRUE(std::isfinite(baseline.JInt.Z));

        Contacts::ContactSolveInput NanImpulse{finite};
        NanImpulse.BaseImpulse.X = NotANumber;
        Contacts::ContactSolveInput InfVelocity{finite};
        InfVelocity.Velocity.Y = Infinity;
        Contacts::ContactSolveInput NanDelta{finite};
        NanDelta.Config.DeltaSeconds = NotANumber;
        Contacts::ContactSolveInput InfPower{finite};
        InfPower.Config.PowerBudgetWatts = Infinity;
        Contacts::ContactSolveInput InfMass{finite};
        InfMass.Config.Budget.MassKilograms = Infinity;
        Contacts::ContactSolveInput InfForce{finite};
        InfForce.Config.DefaultMaxForceNewtons = Infinity;
        Contacts::ContactSolveInput InfCom{finite};
        InfCom.Config.ComZ = Infinity;

        const Contacts::ContactSolveInput cases[7U]{
            NanImpulse, InfVelocity, NanDelta, InfPower, InfMass, InfForce, InfCom};
        for (const Contacts::ContactSolveInput& input : cases)
        {
            const Contacts::ContactSolveResult result{Contacts::SolveContacts(input)};
            EXPECT_TRUE(HasContactSolveFlag(result.Ledger.Flags, Contacts::ContactSolveFlag::NonFiniteRejected));
            EXPECT_TRUE(IsFiniteImpulse(result.JInt));
            EXPECT_TRUE(IsFiniteImpulse(result.JPassive));
            EXPECT_TRUE(IsFiniteImpulse(result.JActive));
            EXPECT_TRUE(std::isfinite(result.Ledger.EnergyDeltaJoules));
            EXPECT_TRUE(std::isfinite(result.Ledger.PassiveEnergyDeltaJoules));
            EXPECT_TRUE(std::isfinite(result.Ledger.ProjectedScale));
        }
    }

    TEST(Robustness, F1NonFiniteContactFieldsSaturateAtQuantizationAndStayFinite)
    {
        // 接触热 / 冷池是定标整数：宿主侧 NaN / Inf 在量化入口饱和（既有惯例），
        // 内核求解因此永远看到合法整数，工位层保持有限。
        Contacts::CollisionSnapshot current{};
        Contacts::CollisionSnapshot previous{};
        Contacts::ContactHot hot{};
        hot.Key.ProbeIndex = 0U;
        hot.Key.PrimitiveId = 1U;
        hot.NormalX = 0;
        hot.NormalY = 0;
        hot.NormalZ = Contacts::QuantizeNormalAxis(NotANumber);
        hot.Penetration = Contacts::QuantizePenetration(Infinity);
        hot.Tau = Contacts::QuantizeTau(NotANumber);
        Contacts::ContactCold cold{};
        cold.SurfaceVelocityX = Contacts::QuantizeSurfaceVelocity(Infinity);
        cold.SurfaceVelocityY = Contacts::QuantizeSurfaceVelocity(-Infinity);
        cold.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
        (void)Contacts::PushActorContact(current, 0U, hot, cold);
        (void)Contacts::PushActorContact(previous, 0U, hot, cold);

        const Contacts::ContactSolveResult result{Contacts::SolveContacts(MakePassiveSolveInput(current, previous))};
        std::printf("ROBUST f1_quantized normal=(%d,%d,%d) penetration=%d tau=%u finite=%d\n",
                    hot.NormalX,
                    hot.NormalY,
                    hot.NormalZ,
                    hot.Penetration,
                    hot.Tau,
                    IsFiniteImpulse(result.JInt) ? 1 : 0);
        EXPECT_TRUE(IsFiniteImpulse(result.JInt));
        EXPECT_TRUE(IsFiniteImpulse(result.JPassive));
    }

    TEST(Robustness, F1NonFiniteDoesNotPoisonSubsequentFiniteSteps)
    {
        const std::uint64_t clean{RunFiniteContactScene(false)};
        const std::uint64_t AfterPoison{RunFiniteContactScene(true)};
        std::printf("ROBUST f1_replay clean=0x%016llX after_poison=0x%016llX\n",
                    static_cast<unsigned long long>(clean),
                    static_cast<unsigned long long>(AfterPoison));
        EXPECT_EQ(clean, AfterPoison);
    }

    TEST(Robustness, F4NarrowGapUsesOnlyTheUpwardContact)
    {
        Contacts::CollisionSnapshot current{};
        Contacts::CollisionSnapshot previous{};
        PushNormalContact(current, 0, 0, 32767, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        PushNormalContact(current,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          1U,
                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        PushNormalContact(previous, 0, 0, 32767, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        PushNormalContact(previous,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          1U,
                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));

        Contacts::ContactSolveInput input{MakePassiveSolveInput(current, previous)};
        const Contacts::ContactSolveResult result{Contacts::SolveContacts(input)};
        std::printf("ROBUST f4_narrow_gap participants=%u normal_rejected=%d passive_z=%.9f total_force=%.6f\n",
                    result.Budget.ParticipantCount,
                    HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected) ? 1 : 0,
                    result.JPassive.Z,
                    Contacts::DequantizeForceRaw(result.Budget.TotalForceRaw));
        // 只有朝上的那个接触参与：C=1，N_total = m·g，被动冲量为纯 +Z。
        EXPECT_EQ(result.Budget.ParticipantCount, 1U);
        EXPECT_TRUE(HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected));
        EXPECT_NEAR(Contacts::DequantizeForceRaw(result.Budget.TotalForceRaw), 80.0 * 9.81, 0.1);
        EXPECT_GT(result.JPassive.Z, 0.0);
        EXPECT_DOUBLE_EQ(result.JPassive.X, 0.0);
        EXPECT_DOUBLE_EQ(result.JPassive.Y, 0.0);
    }

    TEST(Robustness, F4DownwardContactContributesNothingVersusNoContact)
    {
        // 朝下法线被剔除后，角色在重力下的运动必须与「完全没有接触」逐位相同——
        // 这才是「不被注入向下速度」的可判定形式（自由落体本身是介质做功，不算注入）。
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 2.0;
        spec.Velocity = Physics::VelocityVector{0.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const Physics::CanonicalState initial{Physics::MakeCanonicalState(spec)};

        Contacts::CollisionSnapshot downward{};
        Contacts::CollisionSnapshot DownwardPrevious{};
        PushNormalContact(downward,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          0U,
                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        PushNormalContact(DownwardPrevious,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          0U,
                          static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        const Contacts::CollisionSnapshot empty{};
        const Contacts::CollisionSnapshot EmptyPrevious{};

        auto run = [&](const Contacts::CollisionSnapshot& InCurrent, const Contacts::CollisionSnapshot& InPrevious)
        {
            Physics::CanonicalState state{initial};
            Physics::WorkingState working{};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                StepAttack(state,
                           working,
                           InCurrent,
                           InPrevious,
                           nullptr,
                           0U,
                           Physics::ImpulseVector{},
                           MakeAcceptanceGravity(),
                           0.0,
                           step);
            }
            return Replay::HashState(state, 0U);
        };

        const std::uint64_t WithDownward{run(downward, DownwardPrevious)};
        const std::uint64_t WithoutContact{run(empty, EmptyPrevious)};
        std::printf("ROBUST f4_downward_vs_none downward=0x%016llX none=0x%016llX\n",
                    static_cast<unsigned long long>(WithDownward),
                    static_cast<unsigned long long>(WithoutContact));
        EXPECT_EQ(WithDownward, WithoutContact);
    }

    TEST(Robustness, F4ForwardScenariosKeepExactWeightDistribution)
    {
        struct TNormalCase
        {
            std::int16_t NormalX;
            std::int16_t NormalY;
            std::int16_t NormalZ;
            const char* Name;
        };
        const TNormalCase cases[3U]{
            {0, 0, 32767, "flat"},
            {Contacts::QuantizeNormalAxis(0.7071067811865476),
             0,
             Contacts::QuantizeNormalAxis(0.7071067811865476),
             "45deg"},
            {Contacts::QuantizeNormalAxis(0.5), 0, Contacts::QuantizeNormalAxis(0.8660254037844386), "30deg"},
        };
        for (const TNormalCase& TestCase : cases)
        {
            Contacts::CollisionSnapshot current{};
            Contacts::CollisionSnapshot previous{};
            for (std::uint32_t index = 0U; index < 4U; ++index)
            {
                PushNormalContact(current,
                                  TestCase.NormalX,
                                  TestCase.NormalY,
                                  TestCase.NormalZ,
                                  index,
                                  static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
                PushNormalContact(previous,
                                  TestCase.NormalX,
                                  TestCase.NormalY,
                                  TestCase.NormalZ,
                                  index,
                                  static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
            }
            const Contacts::ContactSolveResult result{
                Contacts::SolveContacts(MakePassiveSolveInput(current, previous))};
            std::printf("ROBUST f4_forward case=%s participants=%u total_force=%.6f normal_rejected=%d\n",
                        TestCase.Name,
                        result.Budget.ParticipantCount,
                        Contacts::DequantizeForceRaw(result.Budget.TotalForceRaw),
                        HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected) ? 1 : 0);
            EXPECT_EQ(result.Budget.ParticipantCount, 4U);
            EXPECT_FALSE(HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected));
            // **不变量（vNext Stage 1 修正）**：Σ N_k = m·g·cos(theta) —— 体重在支撑法线上的分量；
            // 余数按 ContactKey 升序补齐，因此总和对量化后的余弦是精确的。
            //
            // 本行原先断言 Σ N_k == m·g，即"不含 cos(theta)"的旧口径——在 45° / 30° 两个非平坦场景里
            // 那等于要求法向托底过量 1/cos(theta) 倍，既是 D-1 的表现也是它的回归锁被写成错误方向的原因
            // （见 Docs/Reference/KernelArchitecture.md §29）。
            const double nx{static_cast<double>(TestCase.NormalX)};
            const double nz{static_cast<double>(TestCase.NormalZ)};
            const double length{std::sqrt((nx * nx) + (nz * nz))};
            const double cosine{(length > 0.0) ? (nz / length) : 0.0};  // up = 内核精确 +Z
            EXPECT_NEAR(Contacts::DequantizeForceRaw(result.Budget.TotalForceRaw), 80.0 * 9.81 * cosine, 2.0 / 1024.0)
                << "case=" << TestCase.Name;
        }
    }

    TEST(Robustness, F4HorizontalWallNormalIsRejected)
    {
        Contacts::CollisionSnapshot current{};
        Contacts::CollisionSnapshot previous{};
        PushNormalContact(current, 32767, 0, 0, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        PushNormalContact(previous, 32767, 0, 0, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
        const Contacts::ContactSolveResult result{Contacts::SolveContacts(MakePassiveSolveInput(current, previous))};
        std::printf("ROBUST f4_wall participants=%u normal_rejected=%d\n",
                    result.Budget.ParticipantCount,
                    HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected) ? 1 : 0);
        EXPECT_EQ(result.Budget.ParticipantCount, 0U);
        EXPECT_TRUE(HasBudgetFlag(result.Budget.Flags, Contacts::BudgetFlag::NormalRejected));
        EXPECT_DOUBLE_EQ(result.JPassive.Z, 0.0);
    }
}  // namespace Cbl::Tests
