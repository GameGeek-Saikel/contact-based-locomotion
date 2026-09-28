// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SpecAcceptanceTest.cpp
 * @brief M0 退出门槛验收（M0-B / B7）：规范 §18 的其余条目（S1 / S3 / S4 / S5 / S7）与
 *        §5.2 的一致性条目 D1–D5。
 *
 * 逐条给出：条目编号 → 方法 → 实测 → 阈值 → 结论。确属 M1 / M2 / M3 的条目（S4 / S7、
 * S3 的动画侧、S6 的宿主侧）**明确标注不在 M0 范围**并写出理由，不伪造测量。
 */

#include <acceptance/AcceptanceSupport.h>

#include <cbl/authority/AuthorityGrant.h>
#include <cbl/consistency/HashBytes.h>
#include <cbl/consistency/StateHash.h>
#include <cbl/contact/ImpulseSolve.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/time/StepSchedule.h>
#include <cbl/time/TickConfig.h>

#include <support/TestSimulation.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        using namespace Acceptance;

        /** §13.6 脚滑健康度：代码累计位移 / 动画距离曲线累计推进。 */
        [[nodiscard]] double SlipHealthRatio(double InCodeSpeed, double InAnimationSpeed) noexcept
        {
            return InCodeSpeed / InAnimationSpeed;
        }

        /** @return 是否按 §13.6 / §18 S3 的 ±5% 阈值报警。 */
        [[nodiscard]] bool SlipHealthAlarms(double InRatio) noexcept
        {
            return std::fabs(InRatio - 1.0) > 0.05;
        }

        /** @return 能量账本判据：@c KE_after ≤ KE_before + 授权输入的功 + 容差。 */
        [[nodiscard]] bool LedgerAdmits(double InBeforeKinetic,
                                        double InAfterKinetic,
                                        double InAuthorizedWork,
                                        double InTolerance) noexcept
        {
            return InAfterKinetic <= (InBeforeKinetic + InAuthorizedWork + InTolerance);
        }

        /** S1 用的「六足」预算：静定模型、每点全重。 */
        [[nodiscard]] Contact::ContactSolveConfig MakeHexapodConfig(double InMassKilograms) noexcept
        {
            Contact::ContactSolveConfig config{};
            config.Budget.Model = Contact::EBudgetModel::StaticallyDeterminate;
            config.Budget.MassKilograms = InMassKilograms;
            config.Budget.Gravity = 9.81;
            config.DeltaSeconds = AcceptanceDeltaSeconds;
            config.PowerBudgetWatts = 0.0;
            return config;
        }
    }  // namespace

    // ===== §18 S1：三种角色共用同一套数据格式（代码审查 + 可执行代理）=====

    TEST(SpecAcceptance, S1ThreeCharacterTypesShareOneDataFormat)
    {
        // 规范 §18 S1 的验证方式是「代码审查：移动求解层无 if (characterType == ...)」。
        // 可执行代理：用**同一组内核类型与同一个函数**（SolveContacts）跑两个数据完全不同的角色——
        // 人形（LoadShare、1 个接触点）与六足（StaticallyDeterminate、6 个接触点）——
        // 二者只差数据，不差代码路径。
        auto solve = [](const Contact::ContactSolveConfig& InConfig, std::uint32_t InContactCount)
        {
            Contact::CollisionSnapshot snapshot{};
            for (std::uint32_t index = 0U; index < InContactCount; ++index)
            {
                WriteVerticalContact(snapshot, 0U, index, 100U + index, AcceptancePenetrationRaw(), 1U << 20U);
            }
            Contact::ContactSolveInput input{};
            input.Snapshot = &snapshot;
            input.ActorIndex = 0U;
            input.Support = ImmediatePolicy();
            input.Context = NeutralContext();
            input.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
            input.Config = InConfig;
            input.Frame = Contact::SupportFrame{};
            input.Frame.Grounded = 1U;
            input.Frame.Traction.ContactCount = InContactCount;
            return Contact::SolveContacts(input);
        };

        const Contact::ContactSolveResult humanoid{
            solve(MakeSolveConfig(80.0, Contact::EBudgetModel::LoadShare, 0.0), 1U)};
        const Contact::ContactSolveResult hexapod{solve(MakeHexapodConfig(80.0), 6U)};

        const double humanoid_normal{Contact::DequantizeForceRaw(humanoid.Budget.TotalForceRaw)};
        const double hexapod_normal{Contact::DequantizeForceRaw(hexapod.Budget.TotalForceRaw)};
        std::printf("S1 humanoid_total_force=%.6f hexapod_total_force=%.6f (m*g=%.6f)\n",
                    humanoid_normal,
                    hexapod_normal,
                    80.0 * 9.81);
        EXPECT_NEAR(humanoid_normal, 80.0 * 9.81, 0.1);
        EXPECT_NEAR(hexapod_normal, 6.0 * 80.0 * 9.81, 1.0);
        EXPECT_TRUE(std::isfinite(humanoid.JInt.Z));
        EXPECT_TRUE(std::isfinite(hexapod.JInt.Z));
    }

    // ===== §18 S3：距离比指标进 CI，25% 不匹配时报警 =====

    TEST(SpecAcceptance, S3SlipHealthRatioAlarmsAtFivePercent)
    {
        struct TRatioCase
        {
            double CodeSpeed;
            double AnimationSpeed;
            double ExpectedRatio;
            bool ExpectedAlarm;
        };
        constexpr TRatioCase cases[4U]{
            {6.0, 6.0, 1.000, false},
            {6.0, 5.5, 1.091, true},
            {5.0, 4.0, 1.250, true},
            {6.0, 3.0, 2.000, true},
        };
        for (const TRatioCase& test_case : cases)
        {
            const double ratio{SlipHealthRatio(test_case.CodeSpeed, test_case.AnimationSpeed)};
            const bool alarm{SlipHealthAlarms(ratio)};
            std::printf("S3 code=%.3f animation=%.3f ratio=%.6f alarm=%d\n",
                        test_case.CodeSpeed,
                        test_case.AnimationSpeed,
                        ratio,
                        alarm ? 1 : 0);
            EXPECT_NEAR(ratio, test_case.ExpectedRatio, 1.0e-3);
            EXPECT_EQ(alarm, test_case.ExpectedAlarm);
        }
    }

    TEST(SpecAcceptance, S3RatioFromKernelDisplacement)
    {
        // 代码侧位移由内核实测：无摩擦水平地面上 1 秒的累计位移 / 时间 = 代码速度。
        const HostGeometry::ReferenceWorld world{MakeFrictionGround(0U)};
        HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(6.0, 0.0, 0.0, 80.0)};
        HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, AcceptanceProbeRadiusRaw)};
        config.Support.HysteresisSteps = 1U;
        const double start_x{Fixed::DequantizePosition(character.State.PositionX)};
        for (std::uint32_t step = 0U; step < 60U; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                character, world, config, Impulse::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
        }
        const double code_speed{Fixed::DequantizePosition(character.State.PositionX) - start_x};
        const double matched_ratio{SlipHealthRatio(code_speed, 6.0)};
        const double injected_ratio{SlipHealthRatio(code_speed, 4.8)};
        std::printf("S3 kernel_code_speed_1s=%.6f ratio_vs_6=%.4f ratio_vs_4.8=%.4f\n",
                    code_speed,
                    matched_ratio,
                    injected_ratio);
        EXPECT_NEAR(matched_ratio, 1.0, 0.02);
        EXPECT_FALSE(SlipHealthAlarms(matched_ratio));
        EXPECT_TRUE(SlipHealthAlarms(injected_ratio));
    }

    // ===== §18 S4：六足推腿转向为涌现（属 M3，不在 M0 范围）=====

    TEST(SpecAcceptance, S4PushLegTurningIsOutOfM0Scope)
    {
        // 规范 §18 S4 的验证方式是「代码审查：无独立转向函数；改变推力分布即改变角速度」。
        // 内核目前没有「接触力旋量 → 角速度积分」的通道：Impulse::Step 只写速率，不写 YawRate。
        // 因此推腿转向在 M0 无法涌现——该行为属 §17 的 M3 非人形切片，明确不在 M0 范围。
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{0.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        spec.YawRate = 2.0;
        State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Impulse::LoadFromCanonical(state, working);

        const std::int32_t yaw_before{cnl::to_rep<Numeric::YawRateScalar>{}(state.YawRate)};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            Impulse::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Impulse::ImpulseVector{100.0, 50.0, 0.0};
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = 0.0;
            input.StepIndex = step;
            const Impulse::StepResult result{Impulse::Step(input)};
            state = result.State;
            working = result.Working;
        }
        const std::int32_t yaw_after{cnl::to_rep<Numeric::YawRateScalar>{}(state.YawRate)};
        std::printf("S4 yaw_rate_before=%d yaw_rate_after=%d in_m0_scope=0\n", yaw_before, yaw_after);
        EXPECT_EQ(yaw_before, yaw_after);
    }

    // ===== §18 S5：能量账本拦截模拟速度挂 =====

    TEST(SpecAcceptance, S5LedgerDetectsInjectedSpeedGain)
    {
        constexpr double mass{80.0};
        constexpr double budget_watts{500.0};
        constexpr double tolerance{1.0e-9};
        const double allowed_work{budget_watts * AcceptanceDeltaSeconds};

        // 路径一：授权预算内的小幅加速 —— 账本必须放行。
        // 取恰好用尽预算的冲量：ΔE(J) = J·v + J²/(2m) = P·dt
        // ⇒ J = −m·v + sqrt(m²v² + 2m·P·dt)。
        const double before_speed{1.0};
        const double authorized_impulse{(-mass * before_speed) + std::sqrt((mass * mass * before_speed * before_speed) +
                                                                           (2.0 * mass * allowed_work))};
        const double after_speed_authorized{before_speed + (authorized_impulse / mass)};
        const double authorized_delta{authorized_impulse * before_speed +
                                      ((authorized_impulse * authorized_impulse) / (2.0 * mass))};
        const bool authorized_admitted{LedgerAdmits(KineticEnergyOf(mass, before_speed),
                                                    KineticEnergyOf(mass, after_speed_authorized),
                                                    allowed_work,
                                                    tolerance)};
        std::printf("S5 authorized_delta_e=%.9e allowed=%.9e admitted=%d\n",
                    authorized_delta,
                    allowed_work,
                    authorized_admitted ? 1 : 0);
        EXPECT_TRUE(authorized_admitted);

        // 路径二：模拟速度挂 —— 直接把速率抬高一档而不经过任何授权通道；账本必须发现。
        const double hacked_speed{before_speed + 0.5};
        const bool hacked_admitted{LedgerAdmits(
            KineticEnergyOf(mass, before_speed), KineticEnergyOf(mass, hacked_speed), allowed_work, tolerance)};
        std::printf("S5 hacked_delta_e=%.9e allowed=%.9e detected=%d\n",
                    KineticEnergyOf(mass, hacked_speed) - KineticEnergyOf(mass, before_speed),
                    allowed_work,
                    hacked_admitted ? 0 : 1);
        EXPECT_FALSE(hacked_admitted);
    }

    // ===== §18 S7：位移层增量 ≤ +50%（属 M1 宿主接入，不在 M0 范围）=====

    TEST(SpecAcceptance, S7PerformanceBudgetIsOutOfM0Scope)
    {
        // 规范 §18 S7 要求「复现 §14.2 的测量」：位移层增量 ≤ +50%，且 ≤ 每角色总成本 +10%。
        // §14.2 的基线是宿主物理（PhysX / Chaos / UE）的每次移动耗时，M0 无宿主，无法测量该比值。
        // 可测的只是内核自身单步成本，且机器噪声大（现有 bench 就是「可容忍失败的 smoke」）。
        // 结论：S7 不在 M0 范围，属 §17 的 M1；工具是 bench/（CBLKernelBenchContact）。
        std::printf("S7 in_m0_scope=0 reason=requires_host_baseline_from_14.2\n");
        SUCCEED();
    }

    // ===== §5.2 D1：Step 无全局状态读写（纯函数）=====

    TEST(SpecAcceptance, D1StepIsPureFunction)
    {
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{3.0, 1.0, 0.5};
        spec.MassKilograms = 80.0;
        const State::CanonicalState initial{State::MakeCanonicalState(spec)};
        const Numeric::WorkingState working{};

        auto step_once = [&](const State::CanonicalState& InState)
        {
            Impulse::StepInput input{};
            input.State = InState;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Impulse::ImpulseVector{10.0, 0.0, 0.0};
            input.Medium = MakeAcceptanceVacuum();
            input.PowerBudgetWatts = 500.0;
            input.StepIndex = 7U;
            return Impulse::Step(input);
        };

        const std::uint64_t first{Consistency::HashState(step_once(initial).State, 0U)};
        // 插入一次不同输入的调用，再回到同一输入：若 Step 读写全局状态，第二次结果会不同。
        (void)step_once(State::MakeCanonicalState(State::CanonicalStateSpec{}));
        const std::uint64_t second{Consistency::HashState(step_once(initial).State, 0U)};
        std::printf("D1 first_hash=0x%016llX second_hash=0x%016llX\n",
                    static_cast<unsigned long long>(first),
                    static_cast<unsigned long long>(second));
        EXPECT_EQ(first, second);
    }

    // ===== §5.2 D2：同一输入序列重复 N 次产出相同状态序列 =====

    TEST(SpecAcceptance, D2RepeatedRunsProduceIdenticalSequence)
    {
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{2.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const State::CanonicalState initial{State::MakeCanonicalState(spec)};

        auto run = [&]()
        {
            std::uint64_t hash{0U};
            State::CanonicalState state{initial};
            Numeric::WorkingState working{};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                Impulse::StepInput input{};
                input.State = state;
                input.Working = working;
                input.Delta = Time::TickDelta{1U, 60U, 0U};
                input.Impulse = Impulse::ImpulseVector{static_cast<double>(step % 20U), 0.0, 0.0};
                input.Medium = MakeAcceptanceGravity();
                input.PowerBudgetWatts = 400.0;
                input.StepIndex = step;
                const Impulse::StepResult result{Impulse::Step(input)};
                state = result.State;
                working = result.Working;
                hash = Consistency::HashState(state, hash);
            }
            return hash;
        };

        const std::uint64_t reference{run()};
        bool identical{true};
        for (std::uint32_t repeat = 0U; repeat < 99U; ++repeat)
        {
            identical = identical && (run() == reference);
        }
        std::printf("D2 reference=0x%016llX repetitions=100 identical=%d\n",
                    static_cast<unsigned long long>(reference),
                    identical ? 1 : 0);
        EXPECT_TRUE(identical);
    }

    // ===== §5.2 D3：渲染帧率 / 调用分组不影响位移 =====

    TEST(SpecAcceptance, D3CallGroupingDoesNotChangeDisplacement)
    {
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = State::VelocityVector{3.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const State::CanonicalState initial{State::MakeCanonicalState(spec)};

        double reference_position{0.0};
        const std::uint32_t rates[4U]{20U, 60U, 64U, 128U};
        for (const std::uint32_t rate : rates)
        {
            TStepper stepper{initial, Time::MakeTickConfig(rate)};
            for (std::uint32_t tick = 0U; tick < rate; ++tick)
            {
                stepper.AdvanceTick(Impulse::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
            }
            const double position{Fixed::DequantizePosition(stepper.GetState().PositionZ)};
            if (reference_position == 0.0)
            {
                reference_position = position;
            }
            std::printf("D3 tps=%u position_z=%.9f\n", rate, position);
            EXPECT_DOUBLE_EQ(position, reference_position);
        }
    }

    // ===== §5.2 D4：仲裁结果与 system 注册顺序无关 =====

    TEST(SpecAcceptance, D4ArbitrationIsIndependentOfInputOrder)
    {
        Authority::AuthorityGrant candidates[4U]{};
        candidates[0] = MakeAttackGrant(1U, 10U);
        candidates[1] = MakeAttackGrant(4U, 20U);
        candidates[1].Priority = Authority::PriorityHigh;
        candidates[2] = MakeAttackGrant(0U, 30U);
        candidates[2].Priority = Authority::PriorityLow;
        candidates[3] = MakeAttackGrant(1U, 40U);
        candidates[3].LinearOwner = Authority::EOwnerKind::Player;

        auto arbitrate = [&](const std::uint32_t (&order)[4U])
        {
            Authority::AuthorityGrant input[4U]{};
            for (std::uint32_t index = 0U; index < 4U; ++index)
            {
                input[index] = candidates[order[index]];
            }
            Authority::AuthorityGrant output[4U]{};
            Authority::ArbitrationReport report{};
            (void)Authority::Arbitrate(input, 4U, output, 4U, report);
            std::uint64_t hash{0U};
            for (std::uint32_t index = 0U; index < report.AcceptedCount; ++index)
            {
                std::uint8_t bytes[Authority::GrantSerializedSize]{};
                Authority::SerializeGrant(output[index], bytes);
                hash = Consistency::HashBytes(bytes, sizeof(bytes), hash);
            }
            return std::pair<std::uint64_t, std::uint64_t>{hash, static_cast<std::uint64_t>(report.AcceptedCount)};
        };

        const std::uint32_t orders[4U][4U]{{0U, 1U, 2U, 3U}, {3U, 2U, 1U, 0U}, {2U, 0U, 3U, 1U}, {1U, 3U, 0U, 2U}};
        const std::pair<std::uint64_t, std::uint64_t> reference{arbitrate(orders[0U])};
        for (std::uint32_t index = 1U; index < 4U; ++index)
        {
            const std::pair<std::uint64_t, std::uint64_t> result{arbitrate(orders[index])};
            std::printf("D4 order=%u hash=0x%016llX accepted=%llu\n",
                        index,
                        static_cast<unsigned long long>(result.first),
                        static_cast<unsigned long long>(result.second));
            EXPECT_EQ(result.first, reference.first);
            EXPECT_EQ(result.second, reference.second);
        }
    }

    // ===== §5.2 D5：core/ 可在无引擎环境编译并跑完全部内核测试 =====

    TEST(SpecAcceptance, D5KernelRunsWithoutEngine)
    {
        // D5 是一條構建事實：本套件自身就是「只链接 CBL::Kernel + 无引擎参考适配器」的二进制，
        // 能编译并跑到这里即为证据；静态证据是 KernelConstraints 的依赖白名单
        // （CBLKernelSettings / CBL::Cnl / CBL::XxHash 以外一律拒绝）。这里再跑一条最小内核闭环。
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 5.0;
        spec.Velocity = State::VelocityVector{1.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Impulse::StepInput input{};
        input.State = state;
        input.Working = working;
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Impulse::ImpulseVector{};
        input.Medium = MakeAcceptanceGravity();
        input.PowerBudgetWatts = 0.0;
        input.StepIndex = 0U;
        const Impulse::StepResult result{Impulse::Step(input)};
        std::printf("D5 position_z_after_one_step=%.9f\n", Fixed::DequantizePosition(result.State.PositionZ));
        EXPECT_TRUE(std::isfinite(Fixed::DequantizePosition(result.State.PositionZ)));
    }
}  // namespace Cbl::Kernel::Tests
