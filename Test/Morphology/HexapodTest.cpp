// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HexapodTest.cpp
 * @brief **M3 六足垂直切片**（规范 §13.3 形态中立性）：6 通道走与人形两足**完全相同**的代码路径。
 *
 * 切片要证明的就是"**不需要新的内核代码路径**"这一条：同样的
 * 接触 → 预算 → 支撑帧 → 求解 → 协同层 四段，把通道数从 2 / 4 换成 6 即可；
 * 步态（三角步态）是**数据**，不是新分支。
 */

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Coupling/Coupling.h>

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/GeometryGenerators.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::AggregateSupport;
    using Contacts::BudgetModel;
    using Contacts::BuildContactBudget;
    using Contacts::ContactBudget;
    using Contacts::ContactBudgetInput;
    using Contacts::ContactSolveConfig;
    using Contacts::ContactSolveResult;
    using Contacts::DequantizeForceRaw;
    using Contacts::GetActorContacts;
    using Contacts::SolveContacts;
    using Contacts::SupportFrame;
    using Coupling::AnimGaitState;
    using Coupling::CouplingLatch;
    using Coupling::CouplingTick;
    using Coupling::FootPhase;

    namespace
    {
        /** 甲虫量级：12 kg 的六足。 */
        constexpr double HexapodMass{12.0};

        constexpr double HexapodGravity{9.81};

        constexpr std::uint32_t HexapodLegs{6U};

        /** @return 6 条水平支撑接触（法线 +Z、SupportCapable），当作六足站姿。 */
        [[nodiscard]] ContactList HexapodStance() noexcept
        {
            return MakeFlatPlane(0.0, 0.0, 1.0, HexapodLegs, 2097152);
        }
    }  // namespace

    // ① 预算：6 个接触点全部参与，Σ N_k = m·g。
    TEST(Hexapod, BudgetDistributesOverSixChannels)
    {
        ContactList list{HexapodStance()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        ContactBudgetInput input{};
        input.Current = GetActorContacts(snapshot, HarnessActor);
        input.Policy = ImmediatePolicy();
        input.Context = NeutralContext();
        input.Config = MakeBudgetConfig(HexapodMass, BudgetModel::LoadShare);

        ContactBudget budget{};
        ASSERT_TRUE(BuildContactBudget(input, budget));
        EXPECT_EQ(budget.PointCount, HexapodLegs);
        EXPECT_EQ(budget.ParticipantCount, HexapodLegs);
        EXPECT_NEAR(DequantizeForceRaw(budget.TotalForceRaw), HexapodMass * HexapodGravity, 1.0e-2);
    }

    // ② 支撑帧：6 条接触全部进入聚合（去抖帧数 / 迟滞 / 45° 边界都不因形态数量而变）。
    TEST(Hexapod, SupportFrameAggregatesSixContacts)
    {
        ContactList list{HexapodStance()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        SupportFrame frame{};
        ASSERT_TRUE(AggregateSupport(GetActorContacts(snapshot, HarnessActor),
                                     Contacts::ActorContacts{nullptr, nullptr, 0U},
                                     ImmediatePolicy(),
                                     frame,
                                     NeutralContext()));
        EXPECT_EQ(frame.ContactCount, HexapodLegs);
        EXPECT_EQ(frame.Grounded, 1U);
    }

    // ③ 求解：6 通道被动支撑恰好托住重力（Σ J_n = m·g·dt），且平地无切向寄生冲量。
    TEST(Hexapod, PassiveSupportBalancesGravityWithSixChannels)
    {
        ContactList list{HexapodStance()};
        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);

        const ContactSolveConfig config{MakeSolveConfig(HexapodMass, BudgetModel::LoadShare, 1.0e6)};
        const ContactSolveResult solved{SolveContacts(
            MakeSolveInput(snapshot, snapshot, Physics::VelocityVector{}, config, nullptr, 0U, HarnessActor))};

        ASSERT_EQ(solved.Budget.ParticipantCount, HexapodLegs);
        EXPECT_NEAR(solved.JPassive.Z, HexapodMass * HexapodGravity / 60.0, 5.0e-2);
        EXPECT_NEAR(solved.JPassive.X, 0.0, 1.0e-9);
        EXPECT_NEAR(solved.JPassive.Y, 0.0, 1.0e-9);
    }

    // ④ 协同层：6 通道三角步态（0/2/4 支撑 ↔ 1/3/5 支撑）走 1 帧闩锁——形态数量不改变门数。
    TEST(Hexapod, CouplingCarriesSixChannelTriangleGait)
    {
        CouplingLatch latch{};
        for (std::uint32_t tick{0U}; tick < 4U; ++tick)
        {
            AnimGaitState produced{};
            produced.ChannelCount = HexapodLegs;
            for (std::uint32_t leg{0U}; leg < HexapodLegs; ++leg)
            {
                const bool support{((leg + tick) % 2U) == 0U};
                produced.Phases[leg] = support ? FootPhase::Support : FootPhase::Swing;
                produced.ContactChannels[leg] = support ? 1U : 0U;
            }

            const AnimGaitState& served{CouplingTick(produced, latch)};
            if (tick == 0U)
            {
                EXPECT_EQ(served.ChannelCount, 0U);  // 首 tick 没有"上一帧"
                continue;
            }
            ASSERT_EQ(served.ChannelCount, HexapodLegs);
            for (std::uint32_t leg{0U}; leg < HexapodLegs; ++leg)
            {
                const bool support{((leg + tick - 1U) % 2U) == 0U};
                EXPECT_EQ(served.Phases[leg], support ? FootPhase::Support : FootPhase::Swing);
            }
        }
    }
}  // namespace Cbl::Tests
