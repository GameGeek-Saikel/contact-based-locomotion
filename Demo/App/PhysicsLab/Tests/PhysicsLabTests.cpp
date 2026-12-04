// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PhysicsLabTests.cpp
 * @brief 纯物理 Lab 的确定性、方向和支撑测试；不依赖 SDL/GL/Anim。
 */

#include <PhysicsLab/Core/PhysicsLab.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <gtest/gtest.h>

#include <cmath>

namespace
{
    namespace Lab = Cbl::Demo::PhysicsLab;
    namespace HostGeometry = Cbl::Host::Geometry;

    [[nodiscard]] Lab::PhysicsLabConfig MakeConfig(Lab::PhysicsWorldKind InWorld) noexcept
    {
        Lab::PhysicsLabConfig config{};
        config.World = InWorld;
        return config;
    }

    void StepTicks(Lab::PhysicsLabSession& InOutSession,
                   Lab::PhysicsScenario InScenario,
                   std::uint32_t InTicks) noexcept
    {
        for (std::uint32_t tick{0U}; tick < InTicks; ++tick)
        {
            InOutSession.Step(Lab::SampleScenario(InScenario, tick));
        }
    }
}  // namespace

TEST(PhysicsLab, FlatWalkIsFiniteAndGrounded)
{
    Lab::PhysicsLabSession session{};
    ASSERT_TRUE(session.Initialize(MakeConfig(Lab::PhysicsWorldKind::Flat)));
    StepTicks(session, Lab::PhysicsScenario::WalkForward, 180U);
    const Lab::PhysicsLabReport& report{session.Report()};
    EXPECT_TRUE(report.Finite);
    EXPECT_TRUE(report.Grounded);
    EXPECT_GT(report.PositionX, 0.5);
    EXPECT_GT(report.SpeedMps, 0.1);
    EXPECT_GT(report.StateHash, 0U);
}

TEST(PhysicsLab, ResetAndReplayAreBitIdentical)
{
    Lab::PhysicsLabSession first{};
    Lab::PhysicsLabSession second{};
    ASSERT_TRUE(first.Initialize(MakeConfig(Lab::PhysicsWorldKind::Flat)));
    ASSERT_TRUE(second.Initialize(MakeConfig(Lab::PhysicsWorldKind::Flat)));

    StepTicks(first, Lab::PhysicsScenario::StrafeRight, 120U);
    StepTicks(second, Lab::PhysicsScenario::StrafeRight, 120U);
    EXPECT_EQ(first.CurrentHash(), second.CurrentHash());
    EXPECT_DOUBLE_EQ(first.Report().PositionX, second.Report().PositionX);
    EXPECT_DOUBLE_EQ(first.Report().PositionY, second.Report().PositionY);

    first.Reset();
    second.Reset();
    EXPECT_EQ(first.CurrentHash(), second.CurrentHash());
}

TEST(PhysicsLab, SlopeMeshIsQueryable)
{
    Lab::PhysicsLabSession session{};
    ASSERT_TRUE(session.Initialize(MakeConfig(Lab::PhysicsWorldKind::Slope)));
    HostGeometry::RefContactBuffer contacts{};
    HostGeometry::OverlapSphere(session.World(),
                                HostGeometry::KernelRaw3{HostGeometry::RawMeters(4), 0, HostGeometry::RawLength(4, 5)},
                                HostGeometry::RawLength(1, 10),
                                contacts);
    if (contacts.Count == 0U)
    {
        ADD_FAILURE() << "slope mesh query returned no contacts";
    }
    else if (contacts.Contacts[0].NormalZ <= 0)
    {
        ADD_FAILURE() << "slope mesh normal faces down: " << contacts.Contacts[0].NormalZ;
    }
}

TEST(PhysicsLab, StrafeMovesLateralAndStairsSupport)
{
    Lab::PhysicsLabSession lateral{};
    ASSERT_TRUE(lateral.Initialize(MakeConfig(Lab::PhysicsWorldKind::Flat)));
    StepTicks(lateral, Lab::PhysicsScenario::StrafeRight, 120U);
    EXPECT_TRUE(lateral.Report().Finite);
    // L 帧：右移是 +Y。
    EXPECT_GT(lateral.Report().PositionY, 0.3);

    Lab::PhysicsLabSession stairs{};
    ASSERT_TRUE(stairs.Initialize(MakeConfig(Lab::PhysicsWorldKind::Stairs)));
    StepTicks(stairs, Lab::PhysicsScenario::Stairs, 240U);
    EXPECT_TRUE(stairs.Report().Finite);
    EXPECT_GT(stairs.Report().PositionZ, 0.92);
}
