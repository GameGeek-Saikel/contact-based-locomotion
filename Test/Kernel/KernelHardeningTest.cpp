// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelHardeningTest.cpp
 * @brief 边界与防御性路径测试：越界索引、除零、早退不变量、越界枚举与填充字段。
 *
 * 断言的是确定性行为而非实现细节，重写实现不应使这些用例失效。
 */

#include <Cbl/Core/Contacts/Slide.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Math/FixedMath.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Replay/StateHash.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        /** @return 一个头字段已初始化、可立即写入的默认容量快照。 */
        [[nodiscard]] Contacts::CollisionSnapshot MakeEmptySnapshot() noexcept
        {
            Contacts::CollisionSnapshot snapshot{};
            Contacts::ResetSnapshot(snapshot);
            return snapshot;
        }

        /** @return 一个 80 kg、静止、位于 (x, y, z) 的规范化状态。 */
        [[nodiscard]] Physics::CanonicalState MakeStateAt(double InX, double InY, double InZ) noexcept
        {
            return Physics::MakeCanonicalState(
                Physics::CanonicalStateSpec{InX, InY, InZ, Physics::VelocityVector{}, 80.0, 0.0});
        }
    }  // namespace

    /* ===== 定点：整数平方根在上界处除零 ===== */

    TEST(KernelHardening, IntegerSquareRootHandlesTheTopOfTheRange)
    {
        // 上界处初值 (x + 1) / 2 会回绕成 0，把 guess 置 0，下一轮的除法即除零。
        EXPECT_EQ(Math::IntegerSqrt(std::numeric_limits<std::uint64_t>::max()), 4294967295ULL);
        EXPECT_EQ(Math::IntegerSqrt(1ULL << 63U), 3037000499ULL);
        EXPECT_EQ(Math::IntegerSqrt(std::numeric_limits<std::uint64_t>::max() - 1U), 4294967295ULL);
    }

    /* ===== 接触快照：回绕的段区间 ===== */

    TEST(KernelHardening, SnapshotRejectsWrappedContactRanges)
    {
        Contacts::CollisionSnapshot snapshot{MakeEmptySnapshot()};
        snapshot.ActorCount = 1U;
        // 起点极大 + 段长刚好补满：加法形式在 uint32 上回绕成 0，必须按减法判定边界。
        snapshot.ActorIndex[0].FirstContact = 0xFFFFFFF8U;
        snapshot.ActorIndex[0].ContactCount = 8U;

        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::SnapshotError::InvalidContactRange);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 0U);
    }

    TEST(KernelHardening, SnapshotNeverWritesThroughAWrappedSegmentIndex)
    {
        Contacts::CollisionSnapshot snapshot{MakeEmptySnapshot()};
        snapshot.ActorCount = 1U;
        snapshot.ActorIndex[0].FirstContact = 0xFFFFFFF8U;
        snapshot.ActorIndex[0].ContactCount = 8U;

        // 索引不可信时必须按空段重新分配，否则写入会落到池外约 40 亿项处。
        const Contacts::ContactPushResult pushed{
            Contacts::PushActorContact(snapshot, 0U, Contacts::ContactHot{}, Contacts::ContactCold{})};

        EXPECT_EQ(pushed, Contacts::ContactPushResult::Added);
        EXPECT_EQ(snapshot.ContactCount, 1U);
        EXPECT_LT(snapshot.ActorIndex[0].FirstContact, Contacts::DefaultMaxContacts);
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::SnapshotError::None);
    }

    /* ===== 积分器：步长分母为 0 ===== */

    TEST(KernelHardening, ZeroDeltaDenominatorLeavesTheStateUntouched)
    {
        Physics::StepInput input{};
        input.State = MakeStateAt(1.0, 2.0, 3.0);
        input.Medium = Physics::MediumResponse{};
        // 分母为 0：直接做 1/0 得到 inf，经量化饱和后坐标会跳到极值。
        input.Delta = Time::TickDelta{1U, 0U, 0U};

        const Physics::StepResult result{Physics::Step(input)};
        EXPECT_EQ(result.State.PositionX, input.State.PositionX);
        EXPECT_EQ(result.State.PositionY, input.State.PositionY);
        EXPECT_EQ(result.State.PositionZ, input.State.PositionZ);
        const Physics::VelocityVector velocity{Physics::GetVelocity(result.State)};
        EXPECT_TRUE(std::isfinite(velocity.X));
        EXPECT_TRUE(std::isfinite(velocity.Y));
        EXPECT_TRUE(std::isfinite(velocity.Z));

        // 非零瞬时/持续冲量在零步长下也必须失败关闭；否则会出现“只改速度不改位置”的隐藏加力。
        Physics::StepInput pumped{input};
        pumped.Impulse = Physics::ImpulseVector{100.0, -20.0, 5.0};
        pumped.SustainedImpulse = Physics::ImpulseVector{10.0, 20.0, -30.0};
        pumped.PowerBudgetWatts = 1.0e9;
        const Physics::StepResult stepResult{Physics::Step(pumped)};
        EXPECT_EQ(std::memcmp(&stepResult.State, &pumped.State, sizeof(pumped.State)), 0);
        EXPECT_EQ(std::memcmp(&stepResult.Working, &pumped.Working, sizeof(pumped.Working)), 0);

        const Physics::StepResult authorized{Physics::StepAuthorized(pumped)};
        EXPECT_EQ(std::memcmp(&authorized.State, &pumped.State, sizeof(pumped.State)), 0);
        EXPECT_EQ(std::memcmp(&authorized.Working, &pumped.Working, sizeof(pumped.Working)), 0);
    }

    /* ===== 接触求解：早退也必须维持 JInt = JActive + JPassive ===== */

    TEST(KernelHardening, SolveContactsKeepsTheChannelIdentityWhenThereAreNoContacts)
    {
        Locomotion::AuthorityGrant grant{};
        grant.ActId = 1U;
        grant.Gate = Locomotion::GateKind::Always;
        grant.LinearOwner = Locomotion::OwnerKind::ActId;

        Contacts::ContactSolveInput input{};
        input.Snapshot = nullptr;
        input.Grants = &grant;
        input.GrantCount = 1U;
        input.BaseImpulse = Physics::ImpulseVector{10.0, -4.0, 2.0};
        input.Config.Budget.MassKilograms = 80.0;
        input.Config.DeltaSeconds = 1.0 / 60.0;
        input.Config.PowerBudgetWatts = 1.0e9;

        const Contacts::ContactSolveResult result{Contacts::SolveContacts(input)};

        // 先确认这条路径上主动通道确实非零，否则下面的恒等式是空断言。
        EXPECT_DOUBLE_EQ(result.JActive.X, 10.0);
        EXPECT_EQ(result.JInt.X, result.JActive.X + result.JPassive.X);
        EXPECT_EQ(result.JInt.Y, result.JActive.Y + result.JPassive.Y);
        EXPECT_EQ(result.JInt.Z, result.JActive.Z + result.JPassive.Z);
        EXPECT_EQ(result.Wrench.J.X, result.Wrench.JActive.X + result.Wrench.JPassive.X);
        EXPECT_EQ(result.Ledger.TotalImpulse.X, result.Ledger.ActiveImpulse.X + result.Ledger.PassiveImpulse.X);
        EXPECT_TRUE(Contacts::HasContactSolveFlag(result.Ledger.Flags, Contacts::ContactSolveFlag::NoContacts));
    }

    /* ===== 传送：越界的终点结论 ===== */

    TEST(KernelHardening, TeleportRejectsAnUnknownEndpointVerdict)
    {
        const Physics::CanonicalState state{MakeStateAt(1.0, 2.0, 3.0)};

        Contacts::TeleportEvent event{};
        event.From = Contacts::RawVector3{};
        event.To = Contacts::RawVector3{};
        // 3 超出 TeleportEndpoint 的取值域；若走 Clear 分支会被当作「终点无阻挡」直接置位。
        event.Endpoint = 3U;

        const Contacts::TeleportResult result{Contacts::ResolveTeleport(state, event)};

        EXPECT_TRUE(Contacts::HasTeleportFlag(result.Flags, Contacts::TeleportFlag::Rejected));
        EXPECT_EQ(result.Applied, 0U);
        EXPECT_EQ(result.State.PositionX, state.PositionX);
        EXPECT_EQ(result.State.PositionY, state.PositionY);
        EXPECT_EQ(result.State.PositionZ, state.PositionZ);
    }

    /* ===== 外部写状态后的工位层残差 ===== */

    TEST(KernelHardening, ResetWorkingStateDropsOldResiduals)
    {
        Physics::CanonicalStateSpec spec{};
        spec.Velocity = Physics::VelocityVector{6.0, 0.0, 0.0};
        spec.MassKilograms = 80.0;
        const Physics::CanonicalState moving{Physics::MakeCanonicalState(spec)};

        Physics::WorkingState working{};
        working.PositionResidualX = 1.0e-3;
        working.VelocityResidualX = 0.5;
        Physics::ResetWorkingState(moving, working);
        EXPECT_DOUBLE_EQ(working.PositionResidualX, 0.0);
        EXPECT_DOUBLE_EQ(working.PositionResidualY, 0.0);
        EXPECT_DOUBLE_EQ(working.PositionResidualZ, 0.0);
        EXPECT_DOUBLE_EQ(working.VelocityResidualX, 0.0);
        EXPECT_DOUBLE_EQ(working.VelocityResidualY, 0.0);
        EXPECT_DOUBLE_EQ(working.VelocityResidualZ, 0.0);
        const Physics::VelocityVector velocity{Physics::GetVelocity(moving)};
        EXPECT_DOUBLE_EQ(working.VelocityX, velocity.X);
        EXPECT_DOUBLE_EQ(working.VelocityY, velocity.Y);
        EXPECT_DOUBLE_EQ(working.VelocityZ, velocity.Z);
    }

    /* ===== 状态哈希：填充不参与，状态参与 ===== */

    TEST(KernelHardening, StateHashIgnoresPaddingButNotState)
    {
        const Physics::CanonicalState base{MakeStateAt(1.0, 2.0, 3.0)};

        Physics::CanonicalState padded{base};
        padded.Reserved = 12345;
        // 保留字段只吸收对齐空洞，不是状态：宿主留下的填充垃圾不能改变哈希。
        EXPECT_EQ(Replay::HashState(base, 0U), Replay::HashState(padded, 0U));

        Physics::CanonicalState tagged{base};
        tagged.Flags = 1U;
        // Flags 是规范化状态的一部分，必须参与哈希，否则两个不同的状态会得到同一个哈希。
        EXPECT_NE(Replay::HashState(base, 0U), Replay::HashState(tagged, 0U));
    }
}  // namespace Cbl::Tests
