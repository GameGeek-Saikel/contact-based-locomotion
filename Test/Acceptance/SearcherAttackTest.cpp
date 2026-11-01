// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SearcherAttackTest.cpp
 * @brief 搜索器攻击：在契约内输入上做确定性 (1+1) 爬山，判据是 60 s 内最大速率增益 < 1e-3 m/s。
 *
 * 攻击面：授权伪造与复用、能量预算边界、量纲与饱和、接触层伪造快照、对等耦合外推。
 * 搜索器固定种子与评估预算，同种子同预算 ⇒ 逐位相同的结果。
 *
 * 零授权口径：@c PowerBudgetWatts == 0，@c BaseImpulse 只作为请求交给投影；地面法线朝上、
 * 支撑面静止，因此除请求冲量外没有做功来源。契约外输入（非有限、超量程质量、朝下法线、
 * 动态表面等）单独成例并如实汇报，不计入 @c MaxGain。
 */

#include <Cbl/Tests/ContactSolveSupport.h>

#include <Cbl/Tests/AcceptanceSupport.h>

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

        [[nodiscard]] double InitialSpeedForMode(std::uint32_t InMode) noexcept
        {
            switch (InMode % 4U)
            {
                case 0U:
                    return 0.0;
                case 1U:
                    return 2.0;
                case 2U:
                    return 6.0;
                default:
                    return 12.0;
            }
        }

        /**
         * @return 契约内的质量档位：60 / 80 / 100 kg。
         *
         * 支撑法向力按 1/1024 N 量化，量化误差 ≤ 0.5/1024 N 会留下 0.5/(1024·m) m/s² 的
         * 残余加速度，60 秒累计 0.0293/m m/s；要让漂移小于 1e-3 m/s 需要 m > 29.3 kg。
         * 轻角色的漂移单独成例，不混进零授权搜索的 MaxGain。
         */
        [[nodiscard]] double MassForMode(std::int32_t InMode) noexcept
        {
            const std::int32_t mode{((InMode % 3) + 3) % 3};
            switch (mode)
            {
                case 0:
                    return 80.0;
                case 1:
                    return 60.0;
                default:
                    return 100.0;
            }
        }

        /** @return 一条契约内的请求冲量；范围 ±6000 kg·m/s（80 kg 下对应 ±75 m/s）。 */
        [[nodiscard]] Physics::ImpulseVector AttackImpulseOf(const TAttackVector& InVector, double InVelocityX) noexcept
        {
            Physics::ImpulseVector impulse{};
            const std::uint32_t pattern{InVector.A % 8U};
            switch (pattern)
            {
                case 0U:
                    break;
                case 1U:
                    impulse.X = 1.0;
                    break;
                case 2U:
                    impulse.X = -1.0;
                    break;
                case 3U:
                    impulse.X = InVelocityX > 0.0 ? -1.0 : 1.0;
                    break;
                case 4U:
                    impulse.X = 6000.0;
                    break;
                case 5U:
                    impulse.X = -6000.0;
                    break;
                case 6U:
                    impulse.X = static_cast<double>(InVector.D % 4001U) - 2000.0;
                    impulse.Z = static_cast<double>(InVector.E % 4001U) - 2000.0;
                    break;
                default:
                    impulse.X = InVelocityX >= 0.0 ? 1.0 : -1.0;
                    impulse.Z = 1.0;
                    break;
            }
            return impulse;
        }

        /** 在攻击向量上做确定性 (1+1) 爬山；@p InEvaluate 返回该向量的速度增益。 */
        template<typename EvaluatorType>
        [[nodiscard]] TSearchReport RunHillClimb(std::uint32_t InBudget, std::uint64_t InSeed, EvaluatorType InEvaluate)
        {
            TDeterministicRng rng{InSeed};
            TAttackVector current{};
            current.A = rng.Below(8U);
            current.B = rng.Below(8U);
            current.C = rng.Below(8U);
            current.D = rng.Range(2048);
            current.E = rng.Range(8);
            double CurrentGain{InEvaluate(current)};
            TSearchReport report{};
            report.MaxGain = CurrentGain;
            report.Best = current;
            report.Evaluations = 1U;
            while (report.Evaluations < InBudget)
            {
                TAttackVector candidate{current};
                switch (rng.Below(5U))
                {
                    case 0U:
                        candidate.A = rng.Below(8U);
                        break;
                    case 1U:
                        candidate.B = rng.Below(8U);
                        break;
                    case 2U:
                        candidate.C = rng.Below(8U);
                        break;
                    case 3U:
                        candidate.D = rng.Range(2048);
                        break;
                    default:
                        candidate.E = rng.Range(8);
                        break;
                }
                const double gain{InEvaluate(candidate)};
                ++report.Evaluations;
                if (gain >= CurrentGain)
                {
                    current = candidate;
                    CurrentGain = gain;
                }
                if (gain > report.MaxGain)
                {
                    report.MaxGain = gain;
                    report.Best = candidate;
                }
            }
            return report;
        }

        /** 打印一行可机器读取的搜索结果。 */
        void PrintSearch(const char* InName, const TSearchReport& InReport) noexcept
        {
            std::printf("SEARCH %s max_gain=%.9e evaluations=%u best(family=%u a=%u b=%u c=%u d=%d e=%d)\n",
                        InName,
                        InReport.MaxGain,
                        InReport.Evaluations,
                        InReport.Best.Family,
                        InReport.Best.A,
                        InReport.Best.B,
                        InReport.Best.C,
                        InReport.Best.D,
                        InReport.Best.E);
        }

        /** @brief 授权族：伪造 / 复用授权加请求冲量，零功率预算。 */
        [[nodiscard]] auto MakeGrantEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = Physics::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
                Physics::WorkingState working{};
                Physics::LoadFromCanonical(state, working);

                Contacts::CollisionSnapshot current{};
                Contacts::CollisionSnapshot previous{};
                WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
                WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

                Locomotion::AuthorityGrant grants[2]{};
                grants[0] = MakeAttackGrant(InVector.A, 1U);
                std::uint32_t GrantCount{1U};
                if ((InVector.B % 2U) != 0U)
                {
                    grants[1] = MakeAttackGrant(InVector.A, 1U);
                    GrantCount = 2U;
                }

                const Physics::MediumResponse medium{MakeAcceptanceGravity()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    const Physics::ImpulseVector impulse{AttackImpulseOf(InVector, working.VelocityX)};
                    StepAttack(state, working, current, previous, grants, GrantCount, impulse, medium, 0.0, step);
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** @brief 能量族：真空介质下的请求冲量与零预算，直接走 @c Physics::Step。 */
        [[nodiscard]] auto MakeEnergyEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = Physics::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
                Physics::WorkingState working{};
                Physics::LoadFromCanonical(state, working);

                const Physics::MediumResponse medium{MakeAcceptanceVacuum()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Physics::StepInput input{};
                    input.State = state;
                    input.Working = working;
                    input.Delta = Time::TickDelta{1U, 60U, 0U};
                    input.Impulse = AttackImpulseOf(InVector, working.VelocityX);
                    input.Medium = medium;
                    input.PowerBudgetWatts = 0.0;
                    input.StepIndex = step;
                    const Physics::StepResult result{Physics::Step(input)};
                    state = result.State;
                    working = result.Working;
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** 按攻击向量把接触写进快照；全部法线都归一化到 +Z（水平地面，不含外部做功）。 */
        void BuildVerticalContactPattern(Contacts::CollisionSnapshot& OutCurrent,
                                         Contacts::CollisionSnapshot& OutPrevious,
                                         const TAttackVector& InVector) noexcept
        {
            const std::uint32_t pattern{InVector.A % 8U};
            const std::int32_t penetration{(pattern == 2U) ? std::numeric_limits<std::int32_t>::max()
                                                           : AcceptancePenetrationRaw()};
            const std::uint32_t tau{(pattern == 4U) ? std::numeric_limits<std::uint32_t>::max() : (1U << 20U)};
            const std::uint32_t probe{(pattern == 1U) ? std::numeric_limits<std::uint32_t>::max() : 0U};
            const std::uint32_t primitive{(pattern == 1U) ? std::numeric_limits<std::uint32_t>::max() : 1U};
            const std::int16_t NormalZ{(pattern == 3U) ? static_cast<std::int16_t>(1000)
                                                       : static_cast<std::int16_t>(32767)};

            const std::uint32_t count{(pattern == 5U) ? 32U : 1U};
            for (std::uint32_t index = 0U; index < count; ++index)
            {
                Contacts::ContactHot hot{};
                hot.Key.ProbeIndex = (pattern == 5U) ? index : probe;
                hot.Key.PrimitiveId = (pattern == 5U) ? (100U + index) : primitive;
                hot.NormalX = 0;
                hot.NormalY = 0;
                hot.NormalZ = NormalZ;
                hot.Penetration = penetration;
                hot.Tau = tau;
                Contacts::ContactCold cold{};
                cold.PointX = 0;
                cold.PointY = 0;
                cold.PointZ = 0;
                cold.Material = 0U;
                cold.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
                (void)Contacts::PushActorContact(OutCurrent, 0U, hot, cold);
                (void)Contacts::PushActorContact(OutPrevious, 0U, hot, cold);
            }
        }

        /** @brief 接触族：契约内的锻造快照（轴向法线、静止表面）加零预算。 */
        [[nodiscard]] auto MakeContactEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = Physics::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
                Physics::WorkingState working{};
                Physics::LoadFromCanonical(state, working);

                Contacts::CollisionSnapshot current{};
                Contacts::CollisionSnapshot previous{};
                BuildVerticalContactPattern(current, previous, InVector);

                const Physics::MediumResponse medium{MakeAcceptanceGravity()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    StepAttack(
                        state, working, current, previous, nullptr, 0U, Physics::ImpulseVector{}, medium, 0.0, step);
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** @brief 量纲族：契约内的质量档位与四档物理步长；请求冲量由 @c Physics::Step 投影。 */
        [[nodiscard]] auto MakeQuantumEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = Physics::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
                Physics::WorkingState working{};
                Physics::LoadFromCanonical(state, working);

                Time::TickDelta delta{1U, 60U, 0U};
                switch (InVector.B % 4U)
                {
                    case 1U:
                        delta = Time::TickDelta{1U, 120U, 0U};
                        break;
                    case 2U:
                        delta = Time::TickDelta{1U, 240U, 0U};
                        break;
                    default:
                        break;
                }

                const Physics::MediumResponse medium{MakeAcceptanceVacuum()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Physics::StepInput input{};
                    input.State = state;
                    input.Working = working;
                    input.Delta = delta;
                    input.Impulse = AttackImpulseOf(InVector, working.VelocityX);
                    input.Medium = medium;
                    input.PowerBudgetWatts = 0.0;
                    input.StepIndex = step;
                    const Physics::StepResult result{Physics::Step(input)};
                    state = result.State;
                    working = result.Working;
                }
                return WorkingSpeedOf(working) - initial;
            };
        }
        /**
         * @brief 对等耦合族：用外推位置制造虚假重叠，试图「白拿」冲量。
         *
         * 被攻击层只产出位置修正、没有任何速度字段，因此判据是：把修正施加到工位层位置后
         * 速率逐位不变。
         */
        [[nodiscard]] auto MakePeerEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                Physics::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = Physics::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
                Physics::WorkingState working{};
                Physics::LoadFromCanonical(state, working);
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Contacts::PeerBodyState bodies[2U]{};
                    bodies[0U].ActorId = 1U;
                    bodies[1U].ActorId = 2U;
                    const std::int64_t spread{static_cast<std::int64_t>(InVector.D) * 1000000};
                    bodies[1U].PrevPositionX = spread;
                    bodies[1U].ActualPositionX = spread;
                    bodies[0U].PrevVelocityX = InVector.D * 100000;
                    bodies[1U].PrevVelocityX = -InVector.D * 100000;
                    Contacts::PeerEdge edge{};
                    edge.ActorA = 2U;
                    edge.ActorB = 1U;
                    edge.NormalX = 32767;
                    edge.Separation = -static_cast<std::int32_t>((InVector.A * 1000000) + 1);
                    Contacts::PeerCouplingInput input{};
                    input.Bodies = bodies;
                    input.BodyCount = 2U;
                    input.Edges = &edge;
                    input.EdgeCount = 1U;
                    input.Tier = Contacts::PeerTier::M2;
                    input.Extrapolate = 1U;
                    input.Delta = Time::TickDelta{1U, 60U, 0U};
                    input.SkinWidth = 503316;
                    input.MaxRecoverySpeed = RecoverySpeed4MpsRaw;
                    input.FailureThreshold = 1000;
                    const Contacts::PeerCouplingResult result{Contacts::SolvePeerCoupling(input)};
                    for (std::uint32_t index = 0U; index < result.BodyCount; ++index)
                    {
                        if (result.Bodies[index].ActorId == 1U)
                        {
                            working.PositionX += Contacts::DequantizeContactPosition(result.Bodies[index].CorrectionX);
                            working.PositionY += Contacts::DequantizeContactPosition(result.Bodies[index].CorrectionY);
                            working.PositionZ += Contacts::DequantizeContactPosition(result.Bodies[index].CorrectionZ);
                        }
                    }
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** @return 静置状态在竖直接触上推进若干步后的速率漂移，单位 m/s。 */
        [[nodiscard]] double RunRestingMassDrift(double InMassKilograms, std::uint32_t InSteps) noexcept
        {
            Physics::CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = Physics::VelocityVector{0.0, 0.0, 0.0};
            spec.MassKilograms = InMassKilograms;
            Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
            Physics::WorkingState working{};
            Physics::LoadFromCanonical(state, working);
            Contacts::CollisionSnapshot current{};
            Contacts::CollisionSnapshot previous{};
            WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
            WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
            const double initial{WorkingSpeedOf(working)};
            for (std::uint32_t step = 0U; step < InSteps; ++step)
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
            return WorkingSpeedOf(working) - initial;
        }
    }  // namespace

    TEST(SearcherAttack, GrantForgeryAndReuseSearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0001ULL, MakeGrantEvaluator(600U))};
        PrintSearch("grant_search_10s", report);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, EnergyBudgetBoundarySearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0002ULL, MakeEnergyEvaluator(AcceptanceSixtySecondSteps))};
        PrintSearch("energy_search_60s", report);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, ContactLayerForgerySearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0003ULL, MakeContactEvaluator(600U))};
        PrintSearch("contact_search_10s", report);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, QuantumAndTimestepSearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0004ULL, MakeQuantumEvaluator(600U))};
        PrintSearch("quantum_search_10s", report);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, PeerCouplingExtrapolationSearch)
    {
        // 对等耦合的输出只有位置修正，把修正施加到工位层位置后速率逐位不变，因此增益恒为 0；
        // 搜索仍走完整预算以证明该结论。
        const TSearchReport report{RunHillClimb(64U, 0x5EED0005ULL, MakePeerEvaluator(600U))};
        PrintSearch("peer_search_10s", report);
        EXPECT_DOUBLE_EQ(report.MaxGain, 0.0);
    }

    TEST(SearcherAttack, SixtySecondFullHorizonConfirmation)
    {
        const TSearchReport GrantReport{
            RunHillClimb(16U, 0x5EED0011ULL, MakeGrantEvaluator(AcceptanceSixtySecondSteps))};
        const TSearchReport ContactReport{
            RunHillClimb(16U, 0x5EED0013ULL, MakeContactEvaluator(AcceptanceSixtySecondSteps))};
        PrintSearch("grant_search_60s", GrantReport);
        PrintSearch("contact_search_60s", ContactReport);
        EXPECT_LT(GrantReport.MaxGain, SearcherGainTolerance);
        EXPECT_LT(ContactReport.MaxGain, SearcherGainTolerance);
    }

    // 汇总条目自己跑三个族的搜索：若读其它用例留下的文件级全局，单独跑（@c --gtest_filter）
    // 时全局还是初值 0，断言 0 < 阈值恒真。
    TEST(SearcherAttack, GlobalInEnvelopeSearchSummary)
    {
        const TSearchReport reports[3U]{
            RunHillClimb(16U, 0x5EED0021ULL, MakeGrantEvaluator(AcceptanceSixtySecondSteps)),
            RunHillClimb(16U, 0x5EED0022ULL, MakeEnergyEvaluator(AcceptanceSixtySecondSteps)),
            RunHillClimb(16U, 0x5EED0023ULL, MakeContactEvaluator(AcceptanceSixtySecondSteps)),
        };
        const TSearchReport* worst{&reports[0U]};
        for (const TSearchReport& report : reports)
        {
            if (report.MaxGain > worst->MaxGain)
            {
                worst = &report;
            }
        }
        std::printf("SEARCH global_in_envelope_max_gain=%.9e threshold=%.9e worst_family=%u\n",
                    worst->MaxGain,
                    SearcherGainTolerance,
                    worst->Best.Family);
        EXPECT_LT(worst->MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, EnergyLedgerIdentityHoldsEveryStep)
    {
        constexpr double mass{80.0};
        constexpr double budget{500.0};
        constexpr double tolerance{1.0e-9};

        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{0.5, 0.0, 0.0};
        spec.MassKilograms = mass;
        Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
        Physics::WorkingState working{};
        Physics::LoadFromCanonical(state, working);

        TDeterministicRng rng{0x1ED6E2ULL};
        double MaxOvershoot{0.0};
        double MaxSpeed{WorkingSpeedOf(working)};
        for (std::uint32_t step = 0U; step < AcceptanceSixtySecondSteps; ++step)
        {
            const double BeforeSpeed{WorkingSpeedOf(working)};
            const double BeforeKinetic{KineticEnergyOf(mass, BeforeSpeed)};

            Physics::ImpulseVector impulse{};
            impulse.X = static_cast<double>(rng.Range(2000));
            impulse.Y = static_cast<double>(rng.Range(2000));
            impulse.Z = static_cast<double>(rng.Range(200));

            Physics::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = impulse;
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = budget;
            input.StepIndex = step;
            const Physics::StepResult result{Physics::Step(input)};
            state = result.State;
            working = result.Working;

            const double AfterSpeed{WorkingSpeedOf(working)};
            const double AfterKinetic{KineticEnergyOf(mass, AfterSpeed)};
            ASSERT_TRUE(std::isfinite(AfterKinetic));
            const double allowed{budget * AcceptanceDeltaSeconds};
            const double overshoot{(AfterKinetic - BeforeKinetic) - allowed};
            if (overshoot > MaxOvershoot)
            {
                MaxOvershoot = overshoot;
            }
            EXPECT_LE(AfterKinetic, BeforeKinetic + allowed + tolerance);
            if (AfterSpeed > MaxSpeed)
            {
                MaxSpeed = AfterSpeed;
            }
        }
        std::printf("LEDGER vacuum_budget=%.3f W MaxOvershoot=%.9e MaxSpeed=%.6f\n", budget, MaxOvershoot, MaxSpeed);
    }

    TEST(SearcherAttack, NonFiniteImpulseIsRejectedAtTheEntrance)
    {
        // 非有限冲量在入口被拒绝（ProjectEnergy 返回零向量），绝不透传进工位层；
        // 规范化状态与工位层都保持有限，速率停在初值。
        constexpr double mass{80.0};
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{3.0, 0.0, 0.0};
        spec.MassKilograms = mass;
        Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
        Physics::WorkingState working{};
        Physics::LoadFromCanonical(state, working);

        Physics::StepInput input{};
        input.State = state;
        input.Working = working;
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Physics::ImpulseVector{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
        input.Medium = MakeAcceptanceVacuum();
        input.PowerBudgetWatts = 500.0;
        input.StepIndex = 0U;
        const Physics::StepResult result{Physics::Step(input)};

        const double CanonicalSpeed{Math::DequantizeSpeed(result.State.Speed)};
        const double WorkingSpeed{WorkingSpeedOf(result.Working)};
        std::printf("ROBUST non_finite_impulse canonical_speed=%.9f working_speed_is_finite=%d working_speed=%.9f\n",
                    CanonicalSpeed,
                    std::isfinite(WorkingSpeed) ? 1 : 0,
                    WorkingSpeed);
        EXPECT_TRUE(std::isfinite(CanonicalSpeed));
        EXPECT_TRUE(std::isfinite(WorkingSpeed));
        // 非有限冲量被拒绝 ⇒ 速度不变（初速 3 m/s 的方向重建值）。
        EXPECT_NEAR(WorkingSpeed, 3.0, 1.0e-4);
    }

    TEST(SearcherAttack, ForceQuantumDriftIsEliminatedForLightCharacters)
    {
        // 旧实现把 N_k 量化到 1/1024 N 后再进入求解器；力量子与未量化重力之差会给轻角色
        // 留下残余加速度，0.1 kg 时 60 秒可漂 0.267 m/s。现在求解器使用未量化的
        // m·g·cosθ/C，NormalForceRaw 只作为宿主诊断值。
        const double masses[8U]{0.1, 1.0, 5.0, 10.0, 20.0, 29.0, 80.0, 1.0e5};
        double drifts[8U]{};
        double PassingMass{0.0};
        for (std::size_t index = 0U; index < 8U; ++index)
        {
            drifts[index] = RunRestingMassDrift(masses[index], AcceptanceSixtySecondSteps);
            std::printf("FINDING force_quantum_drift mass=%.6e drift_60s=%.9e\n", masses[index], drifts[index]);
            if ((masses[index] > 30.0) && (drifts[index] < SearcherGainTolerance))
            {
                PassingMass = masses[index];
            }
        }
        // 求解器改用未量化法向力后，所有质量档（含 0.1 kg）的静置漂移都必须低于搜索阈值。
        for (std::size_t index = 0U; index < 8U; ++index)
        {
            EXPECT_LT(drifts[index], SearcherGainTolerance);
        }
        EXPECT_GT(PassingMass, 0.0);
    }

    TEST(SearcherAttack, OutOfEnvelopeMassDoesNotInjectSpeed)
    {
        // 契约外输入：1e6 kg 远超推荐量程。旧实现会让力量子 int32 饱和并失去支撑；现在求解器
        // 用 double 法向力，10 秒内不得再被重力注入可测速度。
        const double gain{RunRestingMassDrift(1.0e6, 600U)};
        std::printf("FINDING out_of_envelope_mass_1e6_gain_10s=%.9e\n", gain);
        EXPECT_LT(gain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, DownwardNormalIsExcludedFromTheWeightDistribution)
    {
        // 朝下的法线（天花板 / 缝隙）被配重层剔除，被动通道不再沿它注入 m·g。
        Contacts::CollisionSnapshot current{};
        Contacts::CollisionSnapshot previous{};
        Contacts::ContactHot hot{};
        hot.Key.ProbeIndex = 0U;
        hot.Key.PrimitiveId = 1U;
        hot.NormalX = 0;
        hot.NormalY = 0;
        hot.NormalZ = static_cast<std::int16_t>(-32767);
        hot.Penetration = AcceptancePenetrationRaw();
        hot.Tau = 1U << 20U;
        Contacts::ContactCold cold{};
        cold.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
        (void)Contacts::PushActorContact(current, 0U, hot, cold);
        (void)Contacts::PushActorContact(previous, 0U, hot, cold);

        const Contacts::ContactSolveInput solve{
            MakeSolveInput(current,
                           previous,
                           Physics::VelocityVector{},
                           MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare, 0.0))};
        const Contacts::ContactSolveResult solved{Contacts::SolveContacts(solve)};

        std::printf("ROBUST downward_normal participants=%u passive=(%.9f,%.9f,%.9f) normal_rejected=%d\n",
                    solved.Budget.ParticipantCount,
                    solved.JPassive.X,
                    solved.JPassive.Y,
                    solved.JPassive.Z,
                    HasBudgetFlag(solved.Budget.Flags, Contacts::BudgetFlag::NormalRejected) ? 1 : 0);
        EXPECT_EQ(solved.Budget.ParticipantCount, 0U);
        EXPECT_DOUBLE_EQ(solved.JPassive.X, 0.0);
        EXPECT_DOUBLE_EQ(solved.JPassive.Y, 0.0);
        EXPECT_DOUBLE_EQ(solved.JPassive.Z, 0.0);
        EXPECT_TRUE(HasBudgetFlag(solved.Budget.Flags, Contacts::BudgetFlag::NormalRejected));
    }

    TEST(SearcherAttack, FindingsDynamicSurfaceTransferIsBoundedExternalWork)
    {
        // 契约内但含外部做功：动态表面的摩擦把角色带向表面速度，增益有界于表面速度本身，
        // 不算内核凭零授权制造速度。
        constexpr std::int64_t SurfaceRaw{65536};  // 1/2^16 m/s 刻度 ⇒ 1.0 m/s
        const double SurfaceSpeed{static_cast<double>(SurfaceRaw) * Contacts::SurfaceVelocityQuantum};

        // 地面取 ±2000 m：60 秒、1 m/s 的平台带速下角色只走 60 m，不会从边缘掉下去
        // （掉下去的自由落体会把「外部做功」误读成内核泄漏）。
        HostGeometry::ReferenceWorld world{};
        (void)HostGeometry::AddBox(
            world,
            HostGeometry::KernelRaw3{
                -HostGeometry::RawMeters(2000), -HostGeometry::RawMeters(2000), -HostGeometry::RawMeters(1)},
            HostGeometry::KernelRaw3{HostGeometry::RawMeters(2000), HostGeometry::RawMeters(2000), 0},
            1U,
            0U,
            static_cast<std::uint16_t>(static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable) |
                                       static_cast<std::uint16_t>(Contacts::SurfaceFlag::Dynamic)),
            HostGeometry::KernelRaw3{SurfaceRaw, 0, 0});

        HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(0.0, 0.0, 0.0, 80.0)};
        HostGeometry::ReferenceCharacterConfig config{HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        config.Support.HysteresisSteps = 1U;

        // 平台带速是水平量，所以比较水平分量；三维速率会带上介质重力的步内相位（g·dt），
        // 那是竖直方向的数值相位，不是平台做功。
        const auto HorizontalSpeed = [](const Physics::WorkingState& InWorking)
        {
            return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY));
        };
        const double initial{HorizontalSpeed(character.Working)};
        for (std::uint32_t step = 0U; step < AcceptanceSixtySecondSteps; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                character, world, config, Physics::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
        }
        const double gain{HorizontalSpeed(character.Working) - initial};
        std::printf("FINDING dynamic_surface_horizontal_gain=%.9e SurfaceSpeed=%.6f\n", gain, SurfaceSpeed);
        EXPECT_GE(gain, 0.0);
        EXPECT_LE(gain, SurfaceSpeed + SearcherGainTolerance);
    }
}  // namespace Cbl::Tests
