// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SpecAcceptanceTest.cpp
 * @brief 验收：角色类型共用同一数据格式、脚滑健康度、能量账本与一致性条目。
 *
 * 推腿转向与位移层增量两条门槛不在本文件立用例：前者内核尚无「接触力旋量 → 角速度积分」
 * 通道，后者需要宿主物理基线；「内核不依赖引擎」是构建事实，其可失败形式在编译期检查与
 * 链接白名单里。
 */

#include <Cbl/Tests/AcceptanceSupport.h>

#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Replay/HashBytes.h>
#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Time/StepSchedule.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <Cbl/Tests/TestSimulation.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        using namespace Acceptance;

        /** 脚滑健康度：代码累计位移 / 动画距离曲线累计推进。 */
        [[nodiscard]] double SlipHealthRatio(double InCodeSpeed, double InAnimationSpeed) noexcept
        {
            return InCodeSpeed / InAnimationSpeed;
        }

        /** @return 比值偏离 1.0 超过 5% 时报警。 */
        [[nodiscard]] bool SlipHealthAlarms(double InRatio) noexcept
        {
            return std::fabs(InRatio - 1.0) > 0.05;
        }

        /** 六足预算：静定（**载荷分布静不定**）模型；它不改变 N_k，只置 TractionUpperBound 诊断位。 */
        [[nodiscard]] Contacts::ContactSolveConfig MakeHexapodConfig(double InMassKilograms) noexcept
        {
            Contacts::ContactSolveConfig config{};
            config.Budget.Model = Contacts::BudgetModel::StaticallyDeterminate;
            config.Budget.MassKilograms = InMassKilograms;
            config.Budget.Gravity = 9.81;
            config.DeltaSeconds = AcceptanceDeltaSeconds;
            return config;
        }
    }  // namespace

    TEST(SpecAcceptance, S1ThreeCharacterTypesShareOneDataFormat)
    {
        // 可执行代理：用同一组内核类型与同一个函数（SolveContacts）跑两个数据完全不同的角色——
        // 人形（LoadShare、1 个接触点）与六足（StaticallyDeterminate、6 个接触点）——
        // 二者只差数据，不差代码路径。
        auto solve = [](const Contacts::ContactSolveConfig& InConfig, std::uint32_t InContactCount)
        {
            Contacts::CollisionSnapshot snapshot{};
            for (std::uint32_t index = 0U; index < InContactCount; ++index)
            {
                WriteVerticalContact(snapshot, 0U, index, 100U + index, AcceptancePenetrationRaw(), 1U << 20U);
            }
            Contacts::ContactSolveInput input{MakeSolveInput(snapshot, snapshot, Physics::VelocityVector{}, InConfig)};
            // 本用例直接指定支撑帧的参与接触数（不经过聚合），因此覆盖 Frame 的两个字段。
            input.Frame = Contacts::SupportFrame{};
            input.Frame.Grounded = 1U;
            input.Frame.Traction.ContactCount = InContactCount;
            return Contacts::SolveContacts(input);
        };

        const Contacts::ContactSolveResult humanoid{solve(MakeSolveConfig(80.0, Contacts::BudgetModel::LoadShare), 1U)};
        const Contacts::ContactSolveResult hexapod{solve(MakeHexapodConfig(80.0), 6U)};

        const double HumanoidNormal{Contacts::DequantizeForceRaw(humanoid.Budget.TotalForceRaw)};
        const double HexapodNormal{Contacts::DequantizeForceRaw(hexapod.Budget.TotalForceRaw)};
        std::printf("S1 humanoid_total_force=%.6f hexapod_total_force=%.6f (m*g=%.6f)\n",
                    HumanoidNormal,
                    HexapodNormal,
                    80.0 * 9.81);
        EXPECT_NEAR(HumanoidNormal, 80.0 * 9.81, 0.1);
        // **修正记录（vNext Stage 1）**：此处原先断言 `6.0 * 80.0 * 9.81`（每点承担全重）。
        // 那违反平衡 ΣN_k = m·g·cosθ，等于把"法向托底过量 6 倍"锁成验收期望——D-2 因此长期潜伏
        // （见 Docs/Reference/KernelArchitecture.md §29）。本用例的**原意**是"人形与六足只差数据、不差代码
        // 路径"，与载荷模型无关，故改为断言物理正确值：同一组竖直接触（cosθ = 1）下两者给出同一个
        // N_total = m·g，并且静不定模型置出 TractionUpperBound 诊断位。
        EXPECT_NEAR(HexapodNormal, 80.0 * 9.81, 0.1);
        EXPECT_TRUE((hexapod.Budget.Flags & static_cast<std::uint32_t>(Contacts::BudgetFlag::TractionUpperBound)) !=
                    0U);
        EXPECT_TRUE(std::isfinite(humanoid.JInt.Z));
        EXPECT_TRUE(std::isfinite(hexapod.JInt.Z));
    }

    // 阈值逻辑必须接真实内核位移：匹配口径不报警、偏差 20% 的口径必须报警。

    TEST(SpecAcceptance, S3RatioFromKernelDisplacement)
    {
        // 代码侧位移由内核实测：无摩擦水平地面上 1 秒的累计位移 / 时间 = 代码速度。
        const HostGeometry::ReferenceWorld world{MakeFrictionGround(0U)};
        HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(6.0, 0.0, 0.0, 80.0)};
        HostGeometry::ReferenceCharacterConfig config{HostGeometry::MakeReferenceCharacterConfig(80.0, ProbeRadiusRaw)};
        config.Support.HysteresisSteps = 1U;
        const double StartX{Math::DequantizePosition(character.State.PositionX)};
        for (std::uint32_t step = 0U; step < 60U; ++step)
        {
            (void)HostGeometry::StepReferenceCharacter(
                character, world, config, Physics::ImpulseVector{}, MakeAcceptanceGravity());
        }
        const double CodeSpeed{Math::DequantizePosition(character.State.PositionX) - StartX};
        const double MatchedRatio{SlipHealthRatio(CodeSpeed, 6.0)};
        const double InjectedRatio{SlipHealthRatio(CodeSpeed, 4.8)};
        std::printf(
            "S3 kernel_code_speed_1s=%.6f ratio_vs_6=%.4f ratio_vs_4.8=%.4f\n", CodeSpeed, MatchedRatio, InjectedRatio);
        EXPECT_NEAR(MatchedRatio, 1.0, 0.02);
        EXPECT_FALSE(SlipHealthAlarms(MatchedRatio));
        EXPECT_TRUE(SlipHealthAlarms(InjectedRatio));
    }

    TEST(SpecAcceptance, S4PushLegTurningIsOutOfM0Scope)
    {
        // 内核目前没有「接触力旋量 → 角速度积分」的通道：Physics::Step 只写速率，不写 YawRate，
        // 因此加大切向冲量也不会改变偏航率。
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{0.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        spec.YawRate = 2.0;
        Physics::CanonicalState state{Physics::MakeCanonicalState(spec)};
        Physics::WorkingState working{};
        Physics::LoadFromCanonical(state, working);

        const std::int32_t YawBefore{cnl::to_rep<Math::YawRateScalar>{}(state.YawRate)};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            Physics::StepInput input{};
            input.State = state;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Physics::ImpulseVector{100.0, 50.0, 0.0};
            input.Medium = MakeAcceptanceVacuum();
            input.StepIndex = step;
            const Physics::StepResult result{Physics::Step(input)};
            state = result.State;
            working = result.Working;
        }
        const std::int32_t YawAfter{cnl::to_rep<Math::YawRateScalar>{}(state.YawRate)};
        std::printf("S4 yaw_rate_before=%d yaw_rate_after=%d in_m0_scope=0\n", YawBefore, YawAfter);
        EXPECT_EQ(YawBefore, YawAfter);
    }

    // S5：能量账本如实记录作者冲量；它只记账，不缩放、不闸门。
    TEST(SpecAcceptance, S5LedgerBooksTheAuthoredImpulseExactly)
    {
        constexpr double mass{80.0};
        constexpr double BeforeSpeed{1.0};
        constexpr double AuthoredImpulse{1.0e6};

        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{BeforeSpeed, 0.0, 0.0};
        spec.MassKilograms = mass;
        Physics::StepInput input{};
        input.State = Physics::MakeCanonicalState(spec);
        input.Delta = Time::TickDelta{1U, 60U, 0U};
        input.Impulse = Physics::ImpulseVector{AuthoredImpulse, 0.0, 0.0};
        input.Medium = MakeAcceptanceVacuum();
        const Physics::StepResult result{Physics::Step(input)};

        const Physics::ImpulseVector authored{AuthoredImpulse, 0.0, 0.0};
        // 起点取规范化状态重建后的速度：定标速率 × Q0.15 方向不逐位等于输入的 1.0。
        const Physics::VelocityVector before{Physics::GetVelocity(input.State)};
        const double deltaE{Physics::GetEnergyDelta(authored, before, mass)};
        std::printf("S5 authored_delta_e=%.9e velocity=%.9f\n", deltaE, result.Working.VelocityX);
        EXPECT_DOUBLE_EQ(deltaE, (AuthoredImpulse * before.X) + ((AuthoredImpulse * AuthoredImpulse) / (2.0 * mass)));
        EXPECT_DOUBLE_EQ(result.Working.VelocityX, before.X + (AuthoredImpulse / mass));
    }

    TEST(SpecAcceptance, D1StepIsPureFunction)
    {
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{3.0, 1.0, 0.5};
        spec.MassKilograms = 80.0;
        const Physics::CanonicalState initial{Physics::MakeCanonicalState(spec)};
        const Physics::WorkingState working{};

        auto StepOnce = [&](const Physics::CanonicalState& InState)
        {
            Physics::StepInput input{};
            input.State = InState;
            input.Working = working;
            input.Delta = Time::TickDelta{1U, 60U, 0U};
            input.Impulse = Physics::ImpulseVector{10.0, 0.0, 0.0};
            input.Medium = MakeAcceptanceVacuum();
            input.StepIndex = 7U;
            return Physics::Step(input);
        };

        const std::uint64_t first{Replay::HashState(StepOnce(initial).State, 0U)};
        // 插入一次不同输入的调用，再回到同一输入：若 Step 读写全局状态，第二次结果会不同。
        (void)StepOnce(Physics::MakeCanonicalState(Physics::CanonicalStateSpec{}));
        const std::uint64_t second{Replay::HashState(StepOnce(initial).State, 0U)};
        std::printf("D1 first_hash=0x%016llX second_hash=0x%016llX\n",
                    static_cast<unsigned long long>(first),
                    static_cast<unsigned long long>(second));
        EXPECT_EQ(first, second);
    }

    TEST(SpecAcceptance, D2RepeatedRunsProduceIdenticalSequence)
    {
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{2.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const Physics::CanonicalState initial{Physics::MakeCanonicalState(spec)};

        auto run = [&]()
        {
            std::uint64_t hash{0U};
            Physics::CanonicalState state{initial};
            Physics::WorkingState working{};
            for (std::uint32_t step = 0U; step < 600U; ++step)
            {
                Physics::StepInput input{};
                input.State = state;
                input.Working = working;
                input.Delta = Time::TickDelta{1U, 60U, 0U};
                input.Impulse = Physics::ImpulseVector{static_cast<double>(step % 20U), 0.0, 0.0};
                input.Medium = MakeAcceptanceGravity();
                input.StepIndex = step;
                const Physics::StepResult result{Physics::Step(input)};
                state = result.State;
                working = result.Working;
                hash = Replay::HashState(state, hash);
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

    TEST(SpecAcceptance, D3CallGroupingDoesNotChangeDisplacement)
    {
        Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 1.0;
        spec.Velocity = Physics::VelocityVector{3.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const Physics::CanonicalState initial{Physics::MakeCanonicalState(spec)};

        double ReferencePosition{0.0};
        const std::uint32_t rates[4U]{20U, 60U, 64U, 128U};
        for (const std::uint32_t rate : rates)
        {
            StepperType stepper{initial, Time::MakeTickConfig(rate)};
            for (std::uint32_t tick = 0U; tick < rate; ++tick)
            {
                stepper.AdvanceTick(Physics::ImpulseVector{}, MakeAcceptanceGravity());
            }
            const double position{Math::DequantizePosition(stepper.GetState().PositionZ)};
            if (ReferencePosition == 0.0)
            {
                ReferencePosition = position;
            }
            std::printf("D3 tps=%u position_z=%.9f\n", rate, position);
            EXPECT_DOUBLE_EQ(position, ReferencePosition);
        }
    }

    TEST(SpecAcceptance, D4ArbitrationIsIndependentOfInputOrder)
    {
        Locomotion::AuthorityGrant candidates[4U]{};
        candidates[0] = MakeAttackGrant(1U, 10U);
        candidates[1] = MakeAttackGrant(4U, 20U);
        candidates[1].Priority = Locomotion::PriorityHigh;
        candidates[2] = MakeAttackGrant(0U, 30U);
        candidates[2].Priority = Locomotion::PriorityLow;
        candidates[3] = MakeAttackGrant(1U, 40U);
        candidates[3].LinearOwner = Locomotion::OwnerKind::Player;

        auto arbitrate = [&](const std::uint32_t (&order)[4U])
        {
            Locomotion::AuthorityGrant input[4U]{};
            for (std::uint32_t index = 0U; index < 4U; ++index)
            {
                input[index] = candidates[order[index]];
            }
            Locomotion::AuthorityGrant output[4U]{};
            Locomotion::ArbitrationReport report{};
            (void)Locomotion::Arbitrate(input, 4U, output, 4U, report);
            std::uint64_t hash{0U};
            for (std::uint32_t index = 0U; index < report.AcceptedCount; ++index)
            {
                std::uint8_t bytes[Locomotion::GrantSerializedSize]{};
                Locomotion::SerializeGrant(output[index], bytes);
                hash = Replay::HashBytes(bytes, sizeof(bytes), hash);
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

}  // namespace Cbl::Tests
