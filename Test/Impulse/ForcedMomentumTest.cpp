// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ForcedMomentumTest.cpp
 * @brief 强制位移通道的验收测试：一次性取用、线性衰减、独立账本与非有限拒绝。
 *
 * 判据来自规范 §6.1（@c J_forced 的账本归属）与 §7.1（功率预算只约束主动发力）。
 */

#include <Cbl/Core/Locomotion/ForcedMomentum.h>

#include <Cbl/Tests/KernelAliases.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

namespace Cbl::Tests
{
    using Locomotion::ApplyForcedMomentum;
    using Locomotion::ForcedFlag;
    using Locomotion::ForcedLedger;
    using Locomotion::ForcedMomentum;
    using Locomotion::HasForcedFlag;
    using Physics::CanonicalState;
    using Physics::CanonicalStateSpec;
    using Physics::ImpulseVector;
    using Physics::MakeCanonicalState;

    namespace
    {
        constexpr double StandardMass{80.0};
        constexpr double StandardDelta{1.0 / 60.0};

        [[nodiscard]] CanonicalState MakeState(double InVelocityX) noexcept
        {
            CanonicalStateSpec spec{};
            spec.PositionZ = 1.0;
            spec.Velocity = Physics::VelocityVector{InVelocityX, 0.0, 0.0};
            spec.MassKilograms = StandardMass;
            return MakeCanonicalState(spec);
        }

        [[nodiscard]] ForcedMomentum MakePending(double InX, double InDecay) noexcept
        {
            ForcedMomentum pending{};
            pending.Impulse = ImpulseVector{InX, 0.0, 0.0};
            pending.DecayPerSecond = InDecay;
            return pending;
        }
    }  // namespace

    TEST(ForcedMomentum, EmptyPendingProducesNoImpulse)
    {
        ForcedMomentum pending{};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_TRUE(HasForcedFlag(ledger.Flags, ForcedFlag::Empty));
        EXPECT_DOUBLE_EQ(ledger.AppliedImpulse.X, 0.0);
        EXPECT_EQ(ledger.EventCount, 0U);
    }

    TEST(ForcedMomentum, SingleStepImpulseIsConsumedOnce)
    {
        ForcedMomentum pending{MakePending(160.0, 0.0)};
        const CanonicalState state{MakeState(0.0)};

        const ForcedLedger first{ApplyForcedMomentum(pending, state, StandardMass, StandardDelta)};
        EXPECT_DOUBLE_EQ(first.AppliedImpulse.X, 160.0);
        EXPECT_DOUBLE_EQ(first.PendingImpulse.X, 0.0);
        EXPECT_EQ(first.EventCount, 1U);
        EXPECT_DOUBLE_EQ(pending.Impulse.X, 0.0);

        const ForcedLedger second{ApplyForcedMomentum(pending, state, StandardMass, StandardDelta)};
        EXPECT_TRUE(HasForcedFlag(second.Flags, ForcedFlag::Empty));
        EXPECT_DOUBLE_EQ(second.AppliedImpulse.X, 0.0);
    }

    TEST(ForcedMomentum, ExternalWorkUsesCurrentVelocity)
    {
        ForcedMomentum pending{MakePending(160.0, 0.0)};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(3.0), StandardMass, StandardDelta)};

        // J·v 的 v 是 Q0.15 方向重建后的速率：3 × 32767/32768，因此精确值是 479.9853515625。
        EXPECT_NEAR(ledger.ExternalWorkJoules, 160.0 * (3.0 * 32767.0 / 32768.0), 1.0e-9);
    }

    TEST(ForcedMomentum, LinearDecayKeepsAResidual)
    {
        // 每秒衰减 50%：dt = 1/60 时因子为 1 − 50/60 = 1/6。
        ForcedMomentum pending{MakePending(600.0, 50.0)};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_DOUBLE_EQ(ledger.AppliedImpulse.X, 600.0);
        EXPECT_TRUE(HasForcedFlag(ledger.Flags, ForcedFlag::Decaying));
        EXPECT_NEAR(pending.Impulse.X, 100.0, 1.0e-9);
        EXPECT_NEAR(ledger.PendingImpulse.X, 100.0, 1.0e-9);
    }

    TEST(ForcedMomentum, DecayCanReachZeroWithinOneStep)
    {
        // 衰减率 × dt ≥ 1：一步衰减到零。
        ForcedMomentum pending{MakePending(600.0, 120.0)};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_DOUBLE_EQ(pending.Impulse.X, 0.0);
        EXPECT_FALSE(HasForcedFlag(ledger.Flags, ForcedFlag::Decaying));
        EXPECT_DOUBLE_EQ(ledger.PendingImpulse.X, 0.0);
    }

    TEST(ForcedMomentum, NonFiniteImpulseIsRejectedAndCleared)
    {
        const double nan{std::nan("")};
        ForcedMomentum pending{MakePending(nan, 0.0)};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_TRUE(HasForcedFlag(ledger.Flags, ForcedFlag::NonFiniteRejected));
        EXPECT_DOUBLE_EQ(pending.Impulse.X, 0.0);
        EXPECT_DOUBLE_EQ(ledger.AppliedImpulse.X, 0.0);
    }

    TEST(ForcedMomentum, NegativeDecayIsRejected)
    {
        ForcedMomentum pending{MakePending(160.0, -1.0)};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_TRUE(HasForcedFlag(ledger.Flags, ForcedFlag::NonFiniteRejected));
        EXPECT_DOUBLE_EQ(ledger.AppliedImpulse.X, 0.0);
    }

    TEST(ForcedMomentum, NonFiniteDecayIsRejectedAndCleared)
    {
        ForcedMomentum pending{MakePending(160.0, std::numeric_limits<double>::quiet_NaN())};
        const ForcedLedger ledger{ApplyForcedMomentum(pending, MakeState(0.0), StandardMass, StandardDelta)};

        EXPECT_TRUE(HasForcedFlag(ledger.Flags, ForcedFlag::NonFiniteRejected));
        EXPECT_DOUBLE_EQ(pending.Impulse.X, 0.0);
        EXPECT_DOUBLE_EQ(ledger.AppliedImpulse.X, 0.0);
    }

    TEST(ForcedMomentum, NonPositiveMassOrDeltaProducesNoImpulse)
    {
        ForcedMomentum pending{MakePending(160.0, 0.0)};
        const ForcedLedger noMass{ApplyForcedMomentum(pending, MakeState(0.0), 0.0, StandardDelta)};
        EXPECT_TRUE(HasForcedFlag(noMass.Flags, ForcedFlag::Empty));
        EXPECT_DOUBLE_EQ(noMass.AppliedImpulse.X, 0.0);

        ForcedMomentum second{MakePending(160.0, 0.0)};
        const ForcedLedger noDelta{ApplyForcedMomentum(second, MakeState(0.0), StandardMass, 0.0)};
        EXPECT_TRUE(HasForcedFlag(noDelta.Flags, ForcedFlag::Empty));
        EXPECT_DOUBLE_EQ(noDelta.AppliedImpulse.X, 0.0);
    }
}  // namespace Cbl::Tests
