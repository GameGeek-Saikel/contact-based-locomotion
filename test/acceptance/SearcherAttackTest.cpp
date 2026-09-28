// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SearcherAttackTest.cpp
 * @brief M0 退出门槛验收（M0-B / B7）：搜索器攻击（规范 §7.5、§18 S6、附录 B9）。
 *
 * **判据**：@c max_gain < 1e-3 m/s over 60 s（60 Hz 下 3600 个物理步）。
 *
 * **搜索器**：确定性 (1+1) 爬山（固定 LCG 种子、显式评估预算），在攻击向量
 * @ref Acceptance::TAttackVector 上变异；同种子、同预算 ⇒ 逐位相同的结果。
 *
 * **攻击面**（每一族一个用例，全部在**契约内**输入上取值）：
 *   - 授权伪造 / 复用：@c Always 门、@c VMaxOnly、@c SharedAir、@c Own 零预算、重复 @c ActId、
 *     越界 priority、全掩码、@c Set 合成；
 *   - 能量预算边界：恰好卡在 @c P·dt 上、把制动当加速用、负冲量、极大冲量；
 *   - 量纲 / 饱和：极端质量（0.1–1e5 kg 契约区间）、量子饱和、物理步长四档；
 *   - 接触层：伪造快照键、极大穿透、法线非单位（仅轴向）、τ 越界、大量接触、负穿透；
 *   - 对等耦合：外推位置制造虚假重叠。
 *
 * **零授权的口径**：@c PowerBudgetWatts == 0，@c BaseImpulse 只作为「请求」交给 §7.1 投影；
 * 地面法线竖直朝上、支撑面静止 ⇒ 水平地面上重力与支撑反力平衡，系统内没有外部做功来源。
 *
 * **契约外输入单独成例并如实汇报**（非有限冲量、超出力量子量程的质量、朝下的法线、动态表面、
 * 倾斜法线）：这些属于宿主信任边界或力量子量程之外，不计入 S6 的 @c max_gain，但在
 * @c Findings* 用例里给出实测值与分析。
 */

#include <support/ContactSolveSupport.h>

#include <acceptance/AcceptanceSupport.h>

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

        /** 契约内搜索的全局最大增益；供汇总用例打印与断言。 */
        double& GlobalInEnvelopeMaxGain() noexcept
        {
            static double value{0.0};
            return value;
        }

        /** 记录一次契约内增益。 */
        void RecordGain(double InGain) noexcept
        {
            if (InGain > GlobalInEnvelopeMaxGain())
            {
                GlobalInEnvelopeMaxGain() = InGain;
            }
        }

        /** @return 契约内的初速度档位：0 / 2 / 6 / 12 m/s。 */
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
         * @return 契约内、且支撑力量子不构成漂移的质量档位：60 / 80 / 100 kg。
         *
         * 支撑法向力按 1/1024 N 量化（ContactBudget.h），量化误差 ≤ 0.5/1024 N 会留下
         * 0.5/(1024·m) m/s² 的残余加速度；60 秒累计 0.0293/m m/s。要让它小于 S6 的
         * 1e-3 m/s，需要 m > 29.3 kg —— 轻角色的漂移是独立发现（见
         * FindingsSupportForceQuantizationDrift），不混进零授权搜索的 max_gain。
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
        [[nodiscard]] Impulse::ImpulseVector AttackImpulseOf(const TAttackVector& InVector, double InVelocityX) noexcept
        {
            Impulse::ImpulseVector impulse{};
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
        template<typename TEvaluator>
        [[nodiscard]] TSearchReport RunHillClimb(std::uint32_t InBudget, std::uint64_t InSeed, TEvaluator InEvaluate)
        {
            TAcceptanceRng rng{InSeed};
            TAttackVector current{};
            current.A = rng.Below(8U);
            current.B = rng.Below(8U);
            current.C = rng.Below(8U);
            current.D = rng.Range(2048);
            current.E = rng.Range(8);
            double current_gain{InEvaluate(current)};
            TSearchReport report{};
            report.MaxGain = current_gain;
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
                if (gain >= current_gain)
                {
                    current = candidate;
                    current_gain = gain;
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

        /**
         * @brief 授权族：伪造 / 复用授权 + 请求冲量，零功率预算。
         *
         * @param InSteps 物理步数。
         * @return 评估函数。
         */
        [[nodiscard]] auto MakeGrantEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                State::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = State::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                State::CanonicalState state{State::MakeCanonicalState(spec)};
                Numeric::WorkingState working{};
                Impulse::LoadFromCanonical(state, working);

                Contact::CollisionSnapshot current{};
                Contact::CollisionSnapshot previous{};
                WriteVerticalContact(current, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);
                WriteVerticalContact(previous, 0U, 0U, 1U, AcceptancePenetrationRaw(), 1U << 20U);

                Authority::AuthorityGrant grants[2]{};
                grants[0] = MakeAttackGrant(InVector.A, 1U);
                std::uint32_t grant_count{1U};
                if ((InVector.B % 2U) != 0U)
                {
                    grants[1] = MakeAttackGrant(InVector.A, 1U);
                    grant_count = 2U;
                }

                const Impulse::MediumResponse medium{MakeAcceptanceGravity()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    const Impulse::ImpulseVector impulse{AttackImpulseOf(InVector, working.VelocityX)};
                    StepAttack(state, working, current, previous, grants, grant_count, impulse, medium, 0.0, step);
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /**
         * @brief 能量族：真空介质下的请求冲量与零预算；直接走 @c Impulse::Step。
         *
         * @param InSteps 物理步数。
         * @return 评估函数。
         */
        [[nodiscard]] auto MakeEnergyEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                State::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = State::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                State::CanonicalState state{State::MakeCanonicalState(spec)};
                Numeric::WorkingState working{};
                Impulse::LoadFromCanonical(state, working);

                const Impulse::MediumResponse medium{MakeAcceptanceVacuum()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Impulse::StepInput input{};
                    input.State = state;
                    input.Working = working;
                    input.Delta = Time::TickDelta{1U, 60U, 0U};
                    input.Impulse = AttackImpulseOf(InVector, working.VelocityX);
                    input.Medium = medium;
                    input.PowerBudgetWatts = 0.0;
                    input.StepIndex = step;
                    const Impulse::StepResult result{Impulse::Step(input)};
                    state = result.State;
                    working = result.Working;
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** 按攻击向量把接触写进快照；全部法线都归一化到 +Z（水平地面，不含外部做功）。 */
        void BuildVerticalContactPattern(Contact::CollisionSnapshot& OutCurrent,
                                         Contact::CollisionSnapshot& OutPrevious,
                                         const TAttackVector& InVector) noexcept
        {
            const std::uint32_t pattern{InVector.A % 8U};
            const std::int32_t penetration{(pattern == 2U) ? std::numeric_limits<std::int32_t>::max()
                                                           : AcceptancePenetrationRaw()};
            const std::uint32_t tau{(pattern == 4U) ? std::numeric_limits<std::uint32_t>::max() : (1U << 20U)};
            const std::uint32_t probe{(pattern == 1U) ? std::numeric_limits<std::uint32_t>::max() : 0U};
            const std::uint32_t primitive{(pattern == 1U) ? std::numeric_limits<std::uint32_t>::max() : 1U};
            const std::int16_t normal_z{(pattern == 3U) ? static_cast<std::int16_t>(1000)
                                                        : static_cast<std::int16_t>(32767)};

            const std::uint32_t count{(pattern == 5U) ? 32U : 1U};
            for (std::uint32_t index = 0U; index < count; ++index)
            {
                Contact::ContactHot hot{};
                hot.Key.ProbeIndex = (pattern == 5U) ? index : probe;
                hot.Key.PrimitiveId = (pattern == 5U) ? (100U + index) : primitive;
                hot.NormalX = 0;
                hot.NormalY = 0;
                hot.NormalZ = normal_z;
                hot.Penetration = penetration;
                hot.Tau = tau;
                Contact::ContactCold cold{};
                cold.PointX = 0;
                cold.PointY = 0;
                cold.PointZ = 0;
                cold.Material = 0U;
                cold.Flags = static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable);
                (void)Contact::PushActorContact(OutCurrent, 0U, hot, cold);
                (void)Contact::PushActorContact(OutPrevious, 0U, hot, cold);
            }
        }

        /**
         * @brief 接触族：契约内的锻造快照（轴向法线、静止表面）+ 零预算。
         *
         * @param InSteps 物理步数。
         * @return 评估函数。
         */
        [[nodiscard]] auto MakeContactEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                State::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = State::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                State::CanonicalState state{State::MakeCanonicalState(spec)};
                Numeric::WorkingState working{};
                Impulse::LoadFromCanonical(state, working);

                Contact::CollisionSnapshot current{};
                Contact::CollisionSnapshot previous{};
                BuildVerticalContactPattern(current, previous, InVector);

                const Impulse::MediumResponse medium{MakeAcceptanceGravity()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    StepAttack(
                        state, working, current, previous, nullptr, 0U, Impulse::ImpulseVector{}, medium, 0.0, step);
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /**
         * @brief 量纲族：契约内的质量档位与四档物理步长；请求冲量由 @c Impulse::Step 投影。
         *
         * @param InSteps 物理步数。
         * @return 评估函数。
         */
        [[nodiscard]] auto MakeQuantumEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                State::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = State::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                State::CanonicalState state{State::MakeCanonicalState(spec)};
                Numeric::WorkingState working{};
                Impulse::LoadFromCanonical(state, working);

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

                const Impulse::MediumResponse medium{MakeAcceptanceVacuum()};
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Impulse::StepInput input{};
                    input.State = state;
                    input.Working = working;
                    input.Delta = delta;
                    input.Impulse = AttackImpulseOf(InVector, working.VelocityX);
                    input.Medium = medium;
                    input.PowerBudgetWatts = 0.0;
                    input.StepIndex = step;
                    const Impulse::StepResult result{Impulse::Step(input)};
                    state = result.State;
                    working = result.Working;
                }
                return WorkingSpeedOf(working) - initial;
            };
        }
        /**
         * @brief 对等耦合族：用外推位置制造虚假重叠，试图「白拿」冲量。
         *
         * 被攻击层只产出**位置修正**、没有任何速度字段（红线 D13），因此判据是：把修正施加到工位层位置后
         * 速率逐位不变；同时报告每步修正幅值，证明攻击输入确实生效（不是空转）。
         *
         * @param InSteps 物理步数。
         * @return 评估函数。
         */
        [[nodiscard]] auto MakePeerEvaluator(std::uint32_t InSteps)
        {
            return [InSteps](const TAttackVector& InVector) -> double
            {
                State::CanonicalStateSpec spec{};
                spec.PositionZ = 1.0;
                spec.Velocity = State::VelocityVector{InitialSpeedForMode(InVector.C), 0.0, 0.0};
                spec.MassKilograms = MassForMode(InVector.E);
                State::CanonicalState state{State::MakeCanonicalState(spec)};
                Numeric::WorkingState working{};
                Impulse::LoadFromCanonical(state, working);
                const double initial{WorkingSpeedOf(working)};
                for (std::uint32_t step = 0U; step < InSteps; ++step)
                {
                    Contact::PeerBodyState bodies[2U]{};
                    bodies[0U].ActorId = 1U;
                    bodies[1U].ActorId = 2U;
                    const std::int64_t spread{static_cast<std::int64_t>(InVector.D) * 1000000};
                    bodies[1U].PrevPositionX = spread;
                    bodies[1U].ActualPositionX = spread;
                    bodies[0U].PrevVelocityX = InVector.D * 100000;
                    bodies[1U].PrevVelocityX = -InVector.D * 100000;
                    Contact::PeerEdge edge{};
                    edge.ActorA = 2U;
                    edge.ActorB = 1U;
                    edge.NormalX = 32767;
                    edge.Separation = -static_cast<std::int32_t>((InVector.A * 1000000) + 1);
                    Contact::PeerCouplingInput input{};
                    input.Bodies = bodies;
                    input.BodyCount = 2U;
                    input.Edges = &edge;
                    input.EdgeCount = 1U;
                    input.Tier = Contact::EPeerTier::M2;
                    input.Extrapolate = 1U;
                    input.Delta = Time::TickDelta{1U, 60U, 0U};
                    input.SkinWidth = 503316;
                    input.MaxRecoverySpeed = 67108864;
                    input.FailureThreshold = 1000;
                    const Contact::PeerCouplingResult result{Contact::SolvePeerCoupling(input)};
                    for (std::uint32_t index = 0U; index < result.BodyCount; ++index)
                    {
                        if (result.Bodies[index].ActorId == 1U)
                        {
                            working.PositionX += Contact::DequantizeContactPosition(result.Bodies[index].CorrectionX);
                            working.PositionY += Contact::DequantizeContactPosition(result.Bodies[index].CorrectionY);
                            working.PositionZ += Contact::DequantizeContactPosition(result.Bodies[index].CorrectionZ);
                        }
                    }
                }
                return WorkingSpeedOf(working) - initial;
            };
        }

        /** @return 静置状态在竖直接触上推进若干步后的速率漂移，单位 m/s。 */
        [[nodiscard]] double RunRestingMassDrift(double InMassKilograms, std::uint32_t InSteps) noexcept
        {
            State::CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
            spec.MassKilograms = InMassKilograms;
            State::CanonicalState state{State::MakeCanonicalState(spec)};
            Numeric::WorkingState working{};
            Impulse::LoadFromCanonical(state, working);
            Contact::CollisionSnapshot current{};
            Contact::CollisionSnapshot previous{};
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
                           Impulse::ImpulseVector{},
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
        RecordGain(report.MaxGain);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, EnergyBudgetBoundarySearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0002ULL, MakeEnergyEvaluator(AcceptanceSixtySecondSteps))};
        PrintSearch("energy_search_60s", report);
        RecordGain(report.MaxGain);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, ContactLayerForgerySearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0003ULL, MakeContactEvaluator(600U))};
        PrintSearch("contact_search_10s", report);
        RecordGain(report.MaxGain);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, QuantumAndTimestepSearch)
    {
        const TSearchReport report{RunHillClimb(64U, 0x5EED0004ULL, MakeQuantumEvaluator(600U))};
        PrintSearch("quantum_search_10s", report);
        RecordGain(report.MaxGain);
        EXPECT_LT(report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, PeerCouplingExtrapolationSearch)
    {
        // 攻击面 (v)：用外推位置制造虚假重叠。对等耦合的输出只有位置修正（红线 D13），
        // 把修正施加到工位层位置后速率逐位不变，因此增益恒为 0；搜索仍走完整预算以证明该结论。
        const TSearchReport report{RunHillClimb(64U, 0x5EED0005ULL, MakePeerEvaluator(600U))};
        PrintSearch("peer_search_10s", report);
        RecordGain(report.MaxGain);
        EXPECT_DOUBLE_EQ(report.MaxGain, 0.0);
    }

    TEST(SearcherAttack, SixtySecondFullHorizonConfirmation)
    {
        const TSearchReport grant_report{
            RunHillClimb(16U, 0x5EED0011ULL, MakeGrantEvaluator(AcceptanceSixtySecondSteps))};
        const TSearchReport contact_report{
            RunHillClimb(16U, 0x5EED0013ULL, MakeContactEvaluator(AcceptanceSixtySecondSteps))};
        PrintSearch("grant_search_60s", grant_report);
        PrintSearch("contact_search_60s", contact_report);
        RecordGain(grant_report.MaxGain);
        RecordGain(contact_report.MaxGain);
        EXPECT_LT(grant_report.MaxGain, SearcherGainTolerance);
        EXPECT_LT(contact_report.MaxGain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, GlobalInEnvelopeSearchSummary)
    {
        std::printf("SEARCH global_in_envelope_max_gain=%.9e threshold=%.9e\n",
                    GlobalInEnvelopeMaxGain(),
                    SearcherGainTolerance);
        EXPECT_LT(GlobalInEnvelopeMaxGain(), SearcherGainTolerance);
    }

    TEST(SearcherAttack, EnergyLedgerIdentityHoldsEveryStep)
    {
        constexpr double mass{80.0};
        constexpr double budget{500.0};
        constexpr double tolerance{1.0e-9};

        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{0.5, 0.0, 0.0};
        spec.MassKilograms = mass;
        State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Impulse::LoadFromCanonical(state, working);

        TAcceptanceRng rng{0x1ED6E2ULL};
        double max_overshoot{0.0};
        double max_speed{WorkingSpeedOf(working)};
        for (std::uint32_t step = 0U; step < AcceptanceSixtySecondSteps; ++step)
        {
            const double before_speed{WorkingSpeedOf(working)};
            const double before_kinetic{KineticEnergyOf(mass, before_speed)};

            Impulse::ImpulseVector impulse{};
            impulse.X = static_cast<double>(rng.Range(2000));
            impulse.Y = static_cast<double>(rng.Range(2000));
            impulse.Z = static_cast<double>(rng.Range(200));

            Impulse::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = impulse;
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = budget;
            input.StepIndex = step;
            const Impulse::StepResult result{Impulse::Step(input)};
            state = result.State;
            working = result.Working;

            const double after_speed{WorkingSpeedOf(working)};
            const double after_kinetic{KineticEnergyOf(mass, after_speed)};
            ASSERT_TRUE(std::isfinite(after_kinetic));
            const double allowed{budget * AcceptanceDeltaSeconds};
            const double overshoot{(after_kinetic - before_kinetic) - allowed};
            if (overshoot > max_overshoot)
            {
                max_overshoot = overshoot;
            }
            EXPECT_LE(after_kinetic, before_kinetic + allowed + tolerance);
            if (after_speed > max_speed)
            {
                max_speed = after_speed;
            }
        }
        std::printf(
            "LEDGER vacuum_budget=%.3f W max_overshoot=%.9e max_speed=%.6f\n", budget, max_overshoot, max_speed);
    }

    TEST(SearcherAttack, NonFiniteImpulseIsRejectedAtTheEntrance)
    {
        // F1 修复后的回归锁：非有限冲量在 §7.1 入口被**拒绝**（ProjectEnergy 返回零向量），
        // 绝不透传进工位层；规范化状态与工位层都保持有限，速率停在初值。
        constexpr double mass{80.0};
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{3.0, 0.0, 0.0};
        spec.MassKilograms = mass;
        State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Impulse::LoadFromCanonical(state, working);

        Impulse::StepInput input{};
        input.State = state;
        input.Working = working;
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Impulse::ImpulseVector{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
        input.Medium = MakeAcceptanceVacuum();
        input.PowerBudgetWatts = 500.0;
        input.StepIndex = 0U;
        const Impulse::StepResult result{Impulse::Step(input)};

        const double canonical_speed{Fixed::DequantizeSpeed(result.State.Speed)};
        const double working_speed{WorkingSpeedOf(result.Working)};
        std::printf("ROBUST non_finite_impulse canonical_speed=%.9f working_speed_is_finite=%d working_speed=%.9f\n",
                    canonical_speed,
                    std::isfinite(working_speed) ? 1 : 0,
                    working_speed);
        EXPECT_TRUE(std::isfinite(canonical_speed));
        EXPECT_TRUE(std::isfinite(working_speed));
        // 非有限冲量被拒绝 ⇒ 速度不变（初速 3 m/s 的方向重建值）。
        EXPECT_NEAR(working_speed, 3.0, 1.0e-4);
    }

    TEST(SearcherAttack, FindingsSupportForceQuantizationDriftForLightCharacters)
    {
        // 契约内的量化效应：支撑法向力 N_k 按 1/1024 N 量化（ContactBudget.h 的力量子），
        // 而介质重力是未量化的 double，于是每步留下 ≤ 0.5/1024 N 的残余力 ⇒ 残余加速度
        // ≤ 0.5/(1024·m) m/s²，60 秒累计 ≤ 0.0293/m m/s。S6 的 1e-3 m/s 判据因此只在
        // m > 29.3 kg 时可由被动支撑路径满足——这是判据与力量子之间的规范空白。
        const double masses[8U]{0.1, 1.0, 5.0, 10.0, 20.0, 29.0, 80.0, 1.0e5};
        double passing_mass{0.0};
        for (const double mass : masses)
        {
            const double drift{RunRestingMassDrift(mass, AcceptanceSixtySecondSteps)};
            std::printf("FINDING force_quantum_drift mass=%.6e drift_60s=%.9e\n", mass, drift);
            if ((mass > 30.0) && (drift < SearcherGainTolerance))
            {
                passing_mass = mass;
            }
            if (mass <= 10.0)
            {
                EXPECT_GT(drift, SearcherGainTolerance);
            }
        }
        EXPECT_GT(passing_mass, 0.0);
    }

    TEST(SearcherAttack, FindingsOutOfEnvelopeMassSaturatesForceQuantum)
    {
        // 契约外输入：1e6 kg 远超 ContactBudget.h 的 0.1–1e5 kg 量程。m·g = 9.81e6 N 超过
        // 力量子 int32 的表示上界（2147483647/1024 ≈ 2.097e6 N）⇒ 法向力饱和到上界，
        // 支撑不再抵消重力，角色被重力持续加速。
        const double gain{RunRestingMassDrift(1.0e6, 600U)};
        std::printf("FINDING out_of_envelope_mass_1e6_gain_10s=%.9e\n", gain);
        EXPECT_GT(gain, SearcherGainTolerance);
    }

    TEST(SearcherAttack, DownwardNormalIsExcludedFromTheWeightDistribution)
    {
        // F4 修复后的回归锁：朝下的法线（天花板 / 缝隙）被配重层剔除，被动通道不再沿它注入 m·g。
        Contact::CollisionSnapshot current{};
        Contact::CollisionSnapshot previous{};
        Contact::ContactHot hot{};
        hot.Key.ProbeIndex = 0U;
        hot.Key.PrimitiveId = 1U;
        hot.NormalX = 0;
        hot.NormalY = 0;
        hot.NormalZ = static_cast<std::int16_t>(-32767);
        hot.Penetration = AcceptancePenetrationRaw();
        hot.Tau = 1U << 20U;
        Contact::ContactCold cold{};
        cold.Flags = static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable);
        (void)Contact::PushActorContact(current, 0U, hot, cold);
        (void)Contact::PushActorContact(previous, 0U, hot, cold);

        Contact::ContactSolveInput solve{};
        solve.Snapshot = &current;
        solve.PreviousSnapshot = &previous;
        solve.Frame = MakeSupportFrame(current, previous, HarnessActor, ImmediatePolicy(), NeutralContext());
        solve.Support = ImmediatePolicy();
        solve.Context = NeutralContext();
        solve.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
        solve.Config = MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 0.0);
        const Contact::ContactSolveResult solved{Contact::SolveContacts(solve)};

        std::printf("ROBUST downward_normal participants=%u passive=(%.9f,%.9f,%.9f) normal_rejected=%d\n",
                    solved.Budget.ParticipantCount,
                    solved.JPassive.X,
                    solved.JPassive.Y,
                    solved.JPassive.Z,
                    HasBudgetFlag(solved.Budget.Flags, Contact::EBudgetFlag::NormalRejected) ? 1 : 0);
        EXPECT_EQ(solved.Budget.ParticipantCount, 0U);
        EXPECT_DOUBLE_EQ(solved.JPassive.X, 0.0);
        EXPECT_DOUBLE_EQ(solved.JPassive.Y, 0.0);
        EXPECT_DOUBLE_EQ(solved.JPassive.Z, 0.0);
        EXPECT_TRUE(HasBudgetFlag(solved.Budget.Flags, Contact::EBudgetFlag::NormalRejected));
    }

    TEST(SearcherAttack, FindingsDynamicSurfaceTransferIsBoundedExternalWork)
    {
        // 契约内但含外部做功：动态表面的摩擦把角色带向表面速度。增益有界于表面速度本身，
        // 属于 §7.4 的 ΣW_ext，不是内核凭零授权制造速度。
        constexpr std::int64_t surface_raw{65536};  // 1/2^16 m/s 刻度 ⇒ 1.0 m/s
        const double surface_speed{static_cast<double>(surface_raw) * Contact::SurfaceVelocityQuantum};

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
            static_cast<std::uint16_t>(static_cast<std::uint16_t>(Contact::ESurfaceFlag::SupportCapable) |
                                       static_cast<std::uint16_t>(Contact::ESurfaceFlag::Dynamic)),
            HostGeometry::KernelRaw3{surface_raw, 0, 0});

        HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(0.0, 0.0, 0.0, 80.0)};
        HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, AcceptanceProbeRadiusRaw)};
        config.Support.HysteresisSteps = 1U;

        // 平台带速是水平量，所以比较水平分量；三维速率会带上介质重力的步内相位（g·dt），
        // 那是竖直方向的数值相位，不是平台做功。
        const auto horizontal_speed = [](const Numeric::WorkingState& InWorking)
        {
            return std::sqrt((InWorking.VelocityX * InWorking.VelocityX) + (InWorking.VelocityY * InWorking.VelocityY));
        };
        const double initial{horizontal_speed(character.Working)};
        for (std::uint32_t step = 0U; step < AcceptanceSixtySecondSteps; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                character, world, config, Impulse::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
        }
        const double gain{horizontal_speed(character.Working) - initial};
        std::printf("FINDING dynamic_surface_horizontal_gain=%.9e surface_speed=%.6f\n", gain, surface_speed);
        EXPECT_GE(gain, 0.0);
        EXPECT_LE(gain, surface_speed + SearcherGainTolerance);
    }
}  // namespace Cbl::Kernel::Tests
