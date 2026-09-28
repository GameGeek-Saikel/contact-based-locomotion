// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file RobustnessTest.cpp
 * @brief M0 退出门槛（M0-B / B7）：F1 与 F4 的健壮性回归锁。
 *
 * **F1（非有限冲量）**：ProjectEnergy / GetEnergyDelta / SolveContacts 的入口对 NaN / Inf 一律
 * 拒绝——置零并置 @c EContactSolveFlag::NonFiniteRejected——绝不透传进工位层；既有无 NaN 路径
 * 逐位不变（finite -> nonfinite -> finite 复跑哈希一致，另有黄金向量与 ABI 哈希兜底）。
 *
 * **F4（法线朝向）**：@c N_k 是「每点承担体重」的静态配重，只有 @c dot(n, up) > 0 的法线参与分配；
 * 朝下（天花板 / 缝隙）与水平（竖直墙）法线被剔除并置 @c EBudgetFlag::NormalRejected，被动通道
 * 不再沿错误方向注入 @c m·g。任何正向场景（平地 / 斜坡 / 台阶）的分配逐位不变。
 */

#include <acceptance/AcceptanceSupport.h>

#include <cbl/consistency/StateHash.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/impulse/EnergyBudget.h>
#include <cbl/impulse/Integrator.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        using namespace Acceptance;

        /** 非有限字面量。 */
        constexpr double NotANumber{std::numeric_limits<double>::quiet_NaN()};
        constexpr double Infinity{std::numeric_limits<double>::infinity()};

        /** @return 冲量三分量是否全为零。 */
        [[nodiscard]] bool IsZeroImpulse(const Impulse::ImpulseVector& InImpulse) noexcept
        {
            return (InImpulse.X == 0.0) && (InImpulse.Y == 0.0) && (InImpulse.Z == 0.0);
        }

        /** @return 冲量三分量是否全部有限。 */
        [[nodiscard]] bool IsFiniteImpulse(const Impulse::ImpulseVector& InImpulse) noexcept
        {
            return std::isfinite(InImpulse.X) && std::isfinite(InImpulse.Y) && std::isfinite(InImpulse.Z);
        }

        /** 把一条指定法线的接触写进快照的 actor 段。 */
        inline void PushNormalContact(Contact::CollisionSnapshot& InOutSnapshot,
                                      std::int16_t InNormalX,
                                      std::int16_t InNormalY,
                                      std::int16_t InNormalZ,
                                      std::uint32_t InProbeIndex,
                                      std::uint16_t InFlags) noexcept
        {
            Contact::ContactHot hot{};
            hot.Key.ProbeIndex = InProbeIndex;
            hot.Key.PrimitiveId = 100U + InProbeIndex;
            hot.NormalX = InNormalX;
            hot.NormalY = InNormalY;
            hot.NormalZ = InNormalZ;
            hot.Penetration = AcceptancePenetrationRaw();
            hot.Tau = 1U << 20U;
            Contact::ContactCold cold{};
            cold.Material = 0U;
            cold.Flags = InFlags;
            (void)Contact::PushActorContact(InOutSnapshot, 0U, hot, cold);
        }

        /** @return 一条已装配支撑帧与求解配置的接触求解输入。 */
        [[nodiscard]] Contact::ContactSolveInput MakeSolveInput(const Contact::CollisionSnapshot& InCurrent,
                                                                const Contact::CollisionSnapshot& InPrevious,
                                                                double InMassKilograms = 80.0) noexcept
        {
            Contact::ContactSolveInput input{};
            input.Snapshot = &InCurrent;
            input.PreviousSnapshot = &InPrevious;
            input.Frame = MakeSupportFrame(InCurrent, InPrevious, HarnessActor, ImmediatePolicy(), NeutralContext());
            input.Support = ImmediatePolicy();
            input.Context = NeutralContext();
            input.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
            input.Config = MakeSolveConfig(InMassKilograms, Contact::EBudgetModel::LoadShare, 0.0);
            return input;
        }

        /** @return 一个有限、可放行的能量投影输入。 */
        [[nodiscard]] Impulse::EnergyBudgetInput MakeBudgetInput(const Impulse::ImpulseVector& InImpulse,
                                                                 const State::VelocityVector& InVelocity,
                                                                 double InMass,
                                                                 double InBudget,
                                                                 double InDelta) noexcept
        {
            Impulse::EnergyBudgetInput input{};
            input.Impulse = InImpulse;
            input.Velocity = InVelocity;
            input.MassKilograms = InMass;
            input.PowerBudgetWatts = InBudget;
            input.DeltaSeconds = InDelta;
            return input;
        }

        /** 跑一次「平地接触 + 零主动冲量」的物理步，返回状态哈希；供 F1 污染复跑对照。 */
        [[nodiscard]] std::uint64_t RunFiniteContactScene(bool InWithNaNFirst) noexcept
        {
            State::CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = State::VelocityVector{2.0, 0.0, 0.0};
            spec.MassKilograms = 80.0;
            State::CanonicalState state{State::MakeCanonicalState(spec)};
            Numeric::WorkingState working{};
            Impulse::LoadFromCanonical(state, working);

            Contact::CollisionSnapshot current{};
            Contact::CollisionSnapshot previous{};
            WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
            WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

            // 两个变体都先跑一个「首步」（NaN 或有限零冲量），再跑同样多的后续步：比较的是
            // 「NaN 输入 ≡ 零输入」，而不是差一个步数的两条轨迹。
            Impulse::ImpulseVector first{};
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
                           Impulse::ImpulseVector{},
                           MakeAcceptanceGravity(),
                           0.0,
                           step);
            }
            return Consistency::HashState(state, 0U);
        }
    }  // namespace

    // ===== F1：非有限输入在入口被拒绝 =====

    TEST(Robustness, F1ProjectEnergyRejectsEveryNonFiniteField)
    {
        const Impulse::ImpulseVector finite_impulse{10.0, 0.0, 0.0};
        const State::VelocityVector finite_velocity{1.0, 0.0, 0.0};
        const Impulse::EnergyBudgetInput finite{
            MakeBudgetInput(finite_impulse, finite_velocity, 80.0, 1000.0, AcceptanceDeltaSeconds)};
        EXPECT_FALSE(IsZeroImpulse(Impulse::ProjectEnergy(finite)));
        EXPECT_TRUE(std::isfinite(Impulse::GetEnergyDelta(finite)));

        Impulse::EnergyBudgetInput nan_x{finite};
        nan_x.Impulse.X = NotANumber;
        Impulse::EnergyBudgetInput inf_y{finite};
        inf_y.Impulse.Y = Infinity;
        Impulse::EnergyBudgetInput neg_inf_z{finite};
        neg_inf_z.Impulse.Z = -Infinity;
        Impulse::EnergyBudgetInput nan_velocity{finite};
        nan_velocity.Velocity.X = NotANumber;
        Impulse::EnergyBudgetInput inf_velocity{finite};
        inf_velocity.Velocity.Z = Infinity;
        Impulse::EnergyBudgetInput inf_mass{finite};
        inf_mass.MassKilograms = Infinity;
        Impulse::EnergyBudgetInput nan_mass{finite};
        nan_mass.MassKilograms = NotANumber;
        Impulse::EnergyBudgetInput inf_budget{finite};
        inf_budget.PowerBudgetWatts = Infinity;
        Impulse::EnergyBudgetInput inf_delta{finite};
        inf_delta.DeltaSeconds = Infinity;

        // (J, v, m) 任一非有限：投影与能量增量都必须归零。
        const Impulse::EnergyBudgetInput state_cases[7U]{
            nan_x, inf_y, neg_inf_z, nan_velocity, inf_velocity, inf_mass, nan_mass};
        for (const Impulse::EnergyBudgetInput& input : state_cases)
        {
            EXPECT_TRUE(IsZeroImpulse(Impulse::ProjectEnergy(input)));
            EXPECT_DOUBLE_EQ(Impulse::GetEnergyDelta(input), 0.0);
        }
        // 预算 / 步长非有限：投影入口拒绝并置零；GetEnergyDelta 与它们无关，仍是有限值。
        const Impulse::EnergyBudgetInput budget_cases[2U]{inf_budget, inf_delta};
        for (const Impulse::EnergyBudgetInput& input : budget_cases)
        {
            EXPECT_TRUE(IsZeroImpulse(Impulse::ProjectEnergy(input)));
            EXPECT_TRUE(std::isfinite(Impulse::GetEnergyDelta(input)));
        }

        // 既有语义保留：非正但有限的质量仍然透传（不是非有限）。
        Impulse::EnergyBudgetInput zero_mass{finite};
        zero_mass.MassKilograms = 0.0;
        EXPECT_DOUBLE_EQ(Impulse::ProjectEnergy(zero_mass).X, 10.0);
    }

    TEST(Robustness, F1NonFiniteImpulseLeavesWorkingAndCanonicalStateFinite)
    {
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{4.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Impulse::LoadFromCanonical(state, working);
        const double initial{WorkingSpeedOf(working)};

        const double poison[3U]{NotANumber, Infinity, -Infinity};
        for (const double value : poison)
        {
            Impulse::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Impulse::ImpulseVector{value, value, value};
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = 500.0;
            input.StepIndex = 0U;
            const Impulse::StepResult result{Impulse::Step(input)};
            state = result.State;
            working = result.Working;
            EXPECT_TRUE(std::isfinite(Fixed::DequantizeSpeed(state.Speed)));
            EXPECT_TRUE(std::isfinite(WorkingSpeedOf(working)));
        }
        const double final_speed{WorkingSpeedOf(working)};
        std::printf("ROBUST f1_step initial=%.9f final=%.9f finite=%d\n",
                    initial,
                    final_speed,
                    std::isfinite(final_speed) ? 1 : 0);
        EXPECT_NEAR(final_speed, initial, 1.0e-6);
    }

    TEST(Robustness, F1SolveContactsFlagsAndFiniteForEveryNonFiniteField)
    {
        Contact::CollisionSnapshot current{};
        Contact::CollisionSnapshot previous{};
        WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
        WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

        const Contact::ContactSolveInput finite{MakeSolveInput(current, previous)};
        const Contact::ContactSolveResult baseline{Contact::SolveContacts(finite)};
        EXPECT_FALSE(HasContactSolveFlag(baseline.Ledger.Flags, Contact::EContactSolveFlag::NonFiniteRejected));
        EXPECT_TRUE(std::isfinite(baseline.JInt.Z));

        Contact::ContactSolveInput nan_impulse{finite};
        nan_impulse.BaseImpulse.X = NotANumber;
        Contact::ContactSolveInput inf_velocity{finite};
        inf_velocity.Velocity.Y = Infinity;
        Contact::ContactSolveInput nan_delta{finite};
        nan_delta.Config.DeltaSeconds = NotANumber;
        Contact::ContactSolveInput inf_power{finite};
        inf_power.Config.PowerBudgetWatts = Infinity;
        Contact::ContactSolveInput inf_mass{finite};
        inf_mass.Config.Budget.MassKilograms = Infinity;
        Contact::ContactSolveInput inf_force{finite};
        inf_force.Config.DefaultMaxForceNewtons = Infinity;
        Contact::ContactSolveInput inf_com{finite};
        inf_com.Config.ComZ = Infinity;

        const Contact::ContactSolveInput cases[7U]{
            nan_impulse, inf_velocity, nan_delta, inf_power, inf_mass, inf_force, inf_com};
        for (const Contact::ContactSolveInput& input : cases)
        {
            const Contact::ContactSolveResult result{Contact::SolveContacts(input)};
            EXPECT_TRUE(HasContactSolveFlag(result.Ledger.Flags, Contact::EContactSolveFlag::NonFiniteRejected));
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
        Contact::CollisionSnapshot current{};
        Contact::CollisionSnapshot previous{};
        Contact::ContactHot hot{};
        hot.Key.ProbeIndex = 0U;
        hot.Key.PrimitiveId = 1U;
        hot.NormalX = 0;
        hot.NormalY = 0;
        hot.NormalZ = Contact::QuantizeNormalAxis(NotANumber);
        hot.Penetration = Contact::QuantizePenetration(Infinity);
        hot.Tau = Contact::QuantizeTau(NotANumber);
        Contact::ContactCold cold{};
        cold.SurfaceVelocityX = Contact::QuantizeSurfaceVelocity(Infinity);
        cold.SurfaceVelocityY = Contact::QuantizeSurfaceVelocity(-Infinity);
        cold.Flags = static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable);
        (void)Contact::PushActorContact(current, 0U, hot, cold);
        (void)Contact::PushActorContact(previous, 0U, hot, cold);

        const Contact::ContactSolveResult result{Contact::SolveContacts(MakeSolveInput(current, previous))};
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
        const std::uint64_t after_poison{RunFiniteContactScene(true)};
        std::printf("ROBUST f1_replay clean=0x%016llX after_poison=0x%016llX\n",
                    static_cast<unsigned long long>(clean),
                    static_cast<unsigned long long>(after_poison));
        EXPECT_EQ(clean, after_poison);
    }

    // ===== F4：配重模型方向感知 =====

    TEST(Robustness, F4NarrowGapUsesOnlyTheUpwardContact)
    {
        Contact::CollisionSnapshot current{};
        Contact::CollisionSnapshot previous{};
        PushNormalContact(current, 0, 0, 32767, 0U, static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        PushNormalContact(current,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          1U,
                          static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        PushNormalContact(previous, 0, 0, 32767, 0U, static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        PushNormalContact(previous,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          1U,
                          static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));

        Contact::ContactSolveInput input{MakeSolveInput(current, previous)};
        const Contact::ContactSolveResult result{Contact::SolveContacts(input)};
        std::printf("ROBUST f4_narrow_gap participants=%u normal_rejected=%d passive_z=%.9f total_force=%.6f\n",
                    result.Budget.ParticipantCount,
                    HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected) ? 1 : 0,
                    result.JPassive.Z,
                    Contact::DequantizeForceRaw(result.Budget.TotalForceRaw));
        // 只有朝上的那个接触参与：C=1，N_total = m·g，被动冲量为纯 +Z。
        EXPECT_EQ(result.Budget.ParticipantCount, 1U);
        EXPECT_TRUE(HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected));
        EXPECT_NEAR(Contact::DequantizeForceRaw(result.Budget.TotalForceRaw), 80.0 * 9.81, 0.1);
        EXPECT_GT(result.JPassive.Z, 0.0);
        EXPECT_DOUBLE_EQ(result.JPassive.X, 0.0);
        EXPECT_DOUBLE_EQ(result.JPassive.Y, 0.0);
    }

    TEST(Robustness, F4DownwardContactContributesNothingVersusNoContact)
    {
        // 朝下法线被剔除后，角色在重力下的运动必须与「完全没有接触」逐位相同——
        // 这才是「不被注入向下速度」的可判定形式（自由落体本身是介质做功，不算注入）。
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 2.0;
        spec.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const State::CanonicalState initial{State::MakeCanonicalState(spec)};

        Contact::CollisionSnapshot downward{};
        Contact::CollisionSnapshot downward_previous{};
        PushNormalContact(downward,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          0U,
                          static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        PushNormalContact(downward_previous,
                          0,
                          0,
                          static_cast<std::int16_t>(-32767),
                          0U,
                          static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        const Contact::CollisionSnapshot empty{};
        const Contact::CollisionSnapshot empty_previous{};

        auto run = [&](const Contact::CollisionSnapshot& InCurrent, const Contact::CollisionSnapshot& InPrevious)
        {
            State::CanonicalState state{initial};
            Numeric::WorkingState working{};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                StepAttack(state,
                           working,
                           InCurrent,
                           InPrevious,
                           nullptr,
                           0U,
                           Impulse::ImpulseVector{},
                           MakeAcceptanceGravity(),
                           0.0,
                           step);
            }
            return Consistency::HashState(state, 0U);
        };

        const std::uint64_t with_downward{run(downward, downward_previous)};
        const std::uint64_t without_contact{run(empty, empty_previous)};
        std::printf("ROBUST f4_downward_vs_none downward=0x%016llX none=0x%016llX\n",
                    static_cast<unsigned long long>(with_downward),
                    static_cast<unsigned long long>(without_contact));
        EXPECT_EQ(with_downward, without_contact);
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
            {Contact::QuantizeNormalAxis(0.7071067811865476),
             0,
             Contact::QuantizeNormalAxis(0.7071067811865476),
             "45deg"},
            {Contact::QuantizeNormalAxis(0.5), 0, Contact::QuantizeNormalAxis(0.8660254037844386), "30deg"},
        };
        for (const TNormalCase& test_case : cases)
        {
            Contact::CollisionSnapshot current{};
            Contact::CollisionSnapshot previous{};
            for (std::uint32_t index = 0U; index < 4U; ++index)
            {
                PushNormalContact(current,
                                  test_case.NormalX,
                                  test_case.NormalY,
                                  test_case.NormalZ,
                                  index,
                                  static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
                PushNormalContact(previous,
                                  test_case.NormalX,
                                  test_case.NormalY,
                                  test_case.NormalZ,
                                  index,
                                  static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
            }
            const Contact::ContactSolveResult result{Contact::SolveContacts(MakeSolveInput(current, previous))};
            std::printf("ROBUST f4_forward case=%s participants=%u total_force=%.6f normal_rejected=%d\n",
                        test_case.Name,
                        result.Budget.ParticipantCount,
                        Contact::DequantizeForceRaw(result.Budget.TotalForceRaw),
                        HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected) ? 1 : 0);
            EXPECT_EQ(result.Budget.ParticipantCount, 4U);
            EXPECT_FALSE(HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected));
            // LoadShare：Σ N_k 严格等于 m·g（余数按 ContactKey 升序补给前 r 个点）。
            EXPECT_NEAR(Contact::DequantizeForceRaw(result.Budget.TotalForceRaw), 80.0 * 9.81, 0.1);
        }
    }

    TEST(Robustness, F4HorizontalWallNormalIsRejected)
    {
        Contact::CollisionSnapshot current{};
        Contact::CollisionSnapshot previous{};
        PushNormalContact(current, 32767, 0, 0, 0U, static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        PushNormalContact(previous, 32767, 0, 0, 0U, static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable));
        const Contact::ContactSolveResult result{Contact::SolveContacts(MakeSolveInput(current, previous))};
        std::printf("ROBUST f4_wall participants=%u normal_rejected=%d\n",
                    result.Budget.ParticipantCount,
                    HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected) ? 1 : 0);
        EXPECT_EQ(result.Budget.ParticipantCount, 0U);
        EXPECT_TRUE(HasBudgetFlag(result.Budget.Flags, Contact::EBudgetFlag::NormalRejected));
        EXPECT_DOUBLE_EQ(result.JPassive.Z, 0.0);
    }
}  // namespace Cbl::Kernel::Tests
