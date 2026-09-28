// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file KernelHardeningTest.cpp
 * @brief 审计修复的回归锁：越界索引、除零、早退不变量、越界枚举与填充字段。
 *
 * 每条用例对应一处「修复前会静默给出错误结果、且不会让任何既有用例失败」的缺陷。
 * 断言的都是修复后的**确定性行为**，不是实现细节，因此重写实现不会让它们失效。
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
        // 修复前：初值 (x + 1) / 2 在 x 取 uint64 上界时回绕成 0，
        // 循环第一轮把 guess 置 0，下一轮的除法即除零（未定义行为）。
        EXPECT_EQ(Math::IntegerSqrt(std::numeric_limits<std::uint64_t>::max()), 4294967295ULL);
        EXPECT_EQ(Math::IntegerSqrt(1ULL << 63U), 3037000499ULL);
        EXPECT_EQ(Math::IntegerSqrt(std::numeric_limits<std::uint64_t>::max() - 1U), 4294967295ULL);
    }

    /* ===== 接触快照：回绕的段区间 ===== */

    TEST(KernelHardening, SnapshotRejectsWrappedContactRanges)
    {
        Contacts::CollisionSnapshot snapshot{MakeEmptySnapshot()};
        snapshot.ActorCount = 1U;
        // 起点极大 + 段长刚好补满：加法形式在 uint32 上回绕成 0，旧校验因此放行。
        snapshot.ActorIndex[0].FirstContact = 0xFFFFFFF8U;
        snapshot.ActorIndex[0].ContactCount = 8U;

        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::ESnapshotError::InvalidContactRange);
        EXPECT_EQ(Contacts::GetActorContacts(snapshot, 0U).Count, 0U);
    }

    TEST(KernelHardening, SnapshotNeverWritesThroughAWrappedSegmentIndex)
    {
        Contacts::CollisionSnapshot snapshot{MakeEmptySnapshot()};
        snapshot.ActorCount = 1U;
        snapshot.ActorIndex[0].FirstContact = 0xFFFFFFF8U;
        snapshot.ActorIndex[0].ContactCount = 8U;

        // 修复前这条写入会落到池外约 40 亿项处。修复后索引不可信，按空段重新分配。
        const Contacts::EContactPushResult pushed{
            Contacts::PushActorContact(snapshot, 0U, Contacts::ContactHot{}, Contacts::ContactCold{})};

        EXPECT_EQ(pushed, Contacts::EContactPushResult::Added);
        EXPECT_EQ(snapshot.ContactCount, 1U);
        EXPECT_LT(snapshot.ActorIndex[0].FirstContact, Contacts::DefaultMaxContacts);
        EXPECT_EQ(Contacts::ValidateSnapshot(snapshot), Contacts::ESnapshotError::None);
    }

    /* ===== 积分器：步长分母为 0 ===== */

    TEST(KernelHardening, ZeroDeltaDenominatorLeavesTheStateUntouched)
    {
        Physics::StepInput input{};
        input.State = MakeStateAt(1.0, 2.0, 3.0);
        input.Medium = Physics::MediumResponse{};
        // 分母为 0：修复前这里是 1/0 = inf，经量化饱和后坐标跳到极值。
        input.Delta = Time::TickDelta{1U, 0U, 0U};

        const Physics::StepResult result{Physics::Step(input)};
        EXPECT_EQ(result.State.PositionX, input.State.PositionX);
        EXPECT_EQ(result.State.PositionY, input.State.PositionY);
        EXPECT_EQ(result.State.PositionZ, input.State.PositionZ);
        const Physics::VelocityVector velocity{Physics::GetVelocity(result.State)};
        EXPECT_TRUE(std::isfinite(velocity.X));
        EXPECT_TRUE(std::isfinite(velocity.Y));
        EXPECT_TRUE(std::isfinite(velocity.Z));
    }

    /* ===== 接触求解：早退也必须维持 JInt = JActive + JPassive ===== */

    TEST(KernelHardening, SolveContactsKeepsTheChannelIdentityWhenThereAreNoContacts)
    {
        Locomotion::AuthorityGrant grant{};
        grant.ActId = 1U;
        grant.GateKind = Locomotion::EGateKind::Always;
        grant.LinearOwner = Locomotion::EOwnerKind::ActId;

        Contacts::ContactSolveInput input{};
        input.Snapshot = nullptr;
        input.Grants = &grant;
        input.GrantCount = 1U;
        input.BaseImpulse = Physics::ImpulseVector{10.0, -4.0, 2.0};
        input.Config.Budget.MassKilograms = 80.0;
        input.Config.DeltaSeconds = 1.0 / 60.0;
        input.Config.PowerBudgetWatts = 1.0e9;

        const Contacts::ContactSolveResult result{Contacts::SolveContacts(input)};

        // 先确认这条路径上主动通道确实是**非零**的，否则下面的恒等式是空断言。
        EXPECT_DOUBLE_EQ(result.JActive.X, 10.0);
        EXPECT_EQ(result.JInt.X, result.JActive.X + result.JPassive.X);
        EXPECT_EQ(result.JInt.Y, result.JActive.Y + result.JPassive.Y);
        EXPECT_EQ(result.JInt.Z, result.JActive.Z + result.JPassive.Z);
        EXPECT_EQ(result.Wrench.J.X, result.Wrench.JActive.X + result.Wrench.JPassive.X);
        EXPECT_EQ(result.Ledger.TotalImpulse.X, result.Ledger.ActiveImpulse.X + result.Ledger.PassiveImpulse.X);
        EXPECT_TRUE(Contacts::HasContactSolveFlag(result.Ledger.Flags, Contacts::EContactSolveFlag::NoContacts));
    }

    /* ===== 传送：越界的终点结论 ===== */

    TEST(KernelHardening, TeleportRejectsAnUnknownEndpointVerdict)
    {
        const Physics::CanonicalState state{MakeStateAt(1.0, 2.0, 3.0)};

        Contacts::TeleportEvent event{};
        event.From = Contacts::RawVector3{};
        event.To = Contacts::RawVector3{};
        // 3 超出 ETeleportEndpoint 的取值域。修复前它落进 Clear 分支，被当作「终点无阻挡」直接置位。
        event.Endpoint = 3U;

        const Contacts::TeleportResult result{Contacts::ResolveTeleport(state, event)};

        EXPECT_TRUE(Contacts::HasTeleportFlag(result.Flags, Contacts::ETeleportFlag::Rejected));
        EXPECT_EQ(result.Applied, 0U);
        EXPECT_EQ(result.State.PositionX, state.PositionX);
        EXPECT_EQ(result.State.PositionY, state.PositionY);
        EXPECT_EQ(result.State.PositionZ, state.PositionZ);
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
