// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file EquilibriumSolverTest.cpp
 * @brief 静力接触均衡的验收：异质法线、力矩平衡、C>=4、摩擦锥与不可行域。
 */

#include <Cbl/Core/Contacts/Equilibrium.h>
#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Types.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include <Cbl/Tests/ContactSolveSupport.h>
#include <Cbl/Tests/GeometryGenerators.h>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    using Contacts::BudgetPoint;
    using Contacts::ContactEquilibriumInput;
    using Contacts::ContactEquilibriumResult;
    using Contacts::ContactSolveConfig;
    using Contacts::ContactSolveFlag;
    using Contacts::ContactSolveResult;
    using Contacts::EquilibriumFlag;
    using Contacts::HasContactSolveFlag;
    using Contacts::HasEquilibriumFlag;
    using Contacts::MaxBudgetPoints;
    using Contacts::SolveContactEquilibrium;
    using Contacts::SolveContacts;

    namespace
    {
        constexpr double Mass{80.0};
        constexpr double Gravity{9.81};
        constexpr std::int64_t PositionScale{1LL << 24};

        [[nodiscard]] BudgetPoint MakePoint(double InX,
                                            double InY,
                                            double InZ,
                                            double InNx,
                                            double InNy,
                                            double InNz,
                                            std::uint16_t InFrictionRaw = 32767U) noexcept
        {
            BudgetPoint point{};
            point.PointX = static_cast<std::int64_t>(std::llround(InX * static_cast<double>(PositionScale)));
            point.PointY = static_cast<std::int64_t>(std::llround(InY * static_cast<double>(PositionScale)));
            point.PointZ = static_cast<std::int64_t>(std::llround(InZ * static_cast<double>(PositionScale)));
            point.NormalX = Contacts::QuantizeNormalAxis(InNx);
            point.NormalY = Contacts::QuantizeNormalAxis(InNy);
            point.NormalZ = Contacts::QuantizeNormalAxis(InNz);
            point.FrictionRaw = InFrictionRaw;
            point.GateOpen = 1U;
            point.GeometryValid = 1U;
            return point;
        }

        [[nodiscard]] ContactEquilibriumInput MakeInput(const BudgetPoint* InPoints, std::uint32_t InCount) noexcept
        {
            ContactEquilibriumInput input{};
            input.Points = InPoints;
            input.PointCount = InCount;
            input.MassKilograms = Mass;
            input.Gravity = Gravity;
            input.UpZ = 1.0;
            return input;
        }

        void ExpectEquilibrium(const ContactEquilibriumResult& InResult, double InTolerance = 1.0e-5)
        {
            EXPECT_LE(InResult.ForceResidual, InTolerance);
            EXPECT_LE(InResult.TorqueResidual, InTolerance);
            EXPECT_LE(InResult.ConeResidual, 1.0e-9);
            EXPECT_NEAR(InResult.TotalForceZ, Mass * Gravity, 1.0e-5);
            EXPECT_NEAR(InResult.TotalForceX, 0.0, InTolerance);
            EXPECT_NEAR(InResult.TotalForceY, 0.0, InTolerance);
            EXPECT_NEAR(InResult.TotalTorqueX, 0.0, InTolerance);
            EXPECT_NEAR(InResult.TotalTorqueY, 0.0, InTolerance);
            EXPECT_NEAR(InResult.TotalTorqueZ, 0.0, InTolerance);
        }
    }  // namespace

    TEST(ContactEquilibrium, FlatFourContactsBalanceWeightAndTorque)
    {
        const BudgetPoint points[4U]{
            MakePoint(-1.0, -1.0, 0.0, 0.0, 0.0, 1.0),
            MakePoint(1.0, -1.0, 0.0, 0.0, 0.0, 1.0),
            MakePoint(1.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            MakePoint(-1.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        };
        const ContactEquilibriumResult result{SolveContactEquilibrium(MakeInput(points, 4U))};
        std::printf("EQ flat force=(%.9f,%.9f,%.9f) torque=(%.9f,%.9f,%.9f) residual=(%.3e,%.3e) iters=%u\n",
                    result.TotalForceX,
                    result.TotalForceY,
                    result.TotalForceZ,
                    result.TotalTorqueX,
                    result.TotalTorqueY,
                    result.TotalTorqueZ,
                    result.ForceResidual,
                    result.TorqueResidual,
                    result.Iterations);
        ExpectEquilibrium(result);
        EXPECT_FALSE(HasEquilibriumFlag(result.Flags, EquilibriumFlag::NotConverged));
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            EXPECT_GT(result.NormalForce[index], 0.0);
        }
    }

    TEST(ContactEquilibrium, HeterogeneousNormalsSatisfyForceAndTorqueBalance)
    {
        const BudgetPoint points[2U]{
            MakePoint(-1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            MakePoint(1.0, 0.0, 0.0, 0.7071067811865476, 0.0, 0.7071067811865476),
        };
        const ContactEquilibriumResult result{SolveContactEquilibrium(MakeInput(points, 2U))};
        std::printf("EQ hetero force=(%.9f,%.9f,%.9f) torque=(%.9f,%.9f,%.9f) residual=(%.3e,%.3e)\n",
                    result.TotalForceX,
                    result.TotalForceY,
                    result.TotalForceZ,
                    result.TotalTorqueX,
                    result.TotalTorqueY,
                    result.TotalTorqueZ,
                    result.ForceResidual,
                    result.TorqueResidual);
        ExpectEquilibrium(result);
        EXPECT_GT(result.NormalForce[0], 0.0);
        EXPECT_GT(result.NormalForce[1], 0.0);
    }

    TEST(ContactEquilibrium, SingleSlopeBalancesWithFrictionCone)
    {
        const double theta{30.0 * 3.14159265358979323846 / 180.0};
        const BudgetPoint points[1U]{MakePoint(0.0, 0.0, 0.0, std::sin(theta), 0.0, std::cos(theta))};
        const ContactEquilibriumResult result{SolveContactEquilibrium(MakeInput(points, 1U))};
        std::printf("EQ slope force=(%.9f,%.9f,%.9f) torque=(%.9f,%.9f,%.9f) residual=(%.3e,%.3e) cone=%.3e\n",
                    result.TotalForceX,
                    result.TotalForceY,
                    result.TotalForceZ,
                    result.TotalTorqueX,
                    result.TotalTorqueY,
                    result.TotalTorqueZ,
                    result.ForceResidual,
                    result.TorqueResidual,
                    result.ConeResidual);
        ExpectEquilibrium(result);
        EXPECT_GT(result.NormalForce[0], 0.0);
        EXPECT_GT(std::fabs(result.FrictionForceZ[0]), 0.0);
    }

    TEST(ContactEquilibrium, EightContactsWithOffsetComRemainBalanced)
    {
        BudgetPoint points[8U]{};
        for (std::uint32_t index = 0U; index < 8U; ++index)
        {
            const double x{0.5 * static_cast<double>(index % 4U) - 0.75};
            const double y{0.5 * static_cast<double>(index / 4U) - 0.25};
            points[index] = MakePoint(x, y, 0.0, 0.0, 0.0, 1.0);
        }
        ContactEquilibriumInput input{MakeInput(points, 8U)};
        input.ComX = 0.2;
        input.ComY = -0.1;
        const ContactEquilibriumResult result{SolveContactEquilibrium(input)};
        std::printf("EQ eight residual=(%.3e,%.3e) cone=%.3e iters=%u\n",
                    result.ForceResidual,
                    result.TorqueResidual,
                    result.ConeResidual,
                    result.Iterations);
        ExpectEquilibrium(result, 5.0e-4);
        std::uint32_t positive{0U};
        for (std::uint32_t index = 0U; index < 8U; ++index)
        {
            if (result.NormalForce[index] > 0.0)
            {
                ++positive;
            }
        }
        EXPECT_GT(positive, 3U);
    }

    TEST(ContactEquilibrium, SolveContactsUsesEquilibriumModelEndToEnd)
    {
        ContactList list{};
        list.Count = 2U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1000U);
        list.Cold[0] = MakeGeneratorCold(-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);
        list.Hot[1] = MakeGeneratorHot(0.7071067811865476, 0.0, 0.7071067811865476, 2097152, 1U, 1001U);
        list.Cold[1] = MakeGeneratorCold(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);

        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);
        const ContactSolveConfig config{MakeSolveConfig(Mass, Contacts::BudgetModel::Equilibrium, 1.0e6)};
        const ContactSolveResult solved{
            SolveContacts(MakeSolveInput(snapshot, snapshot, Physics::VelocityVector{}, config))};

        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::EquilibriumActive));
        EXPECT_FALSE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::EquilibriumFallback));
        EXPECT_NEAR(solved.JPassive.Z, Mass * Gravity / static_cast<double>(HarnessStepsPerSecond), 1.0e-4);
        EXPECT_NEAR(solved.Wrench.T.X, 0.0, 5.0e-4);
        EXPECT_NEAR(solved.Wrench.T.Y, 0.0, 5.0e-4);
        EXPECT_NEAR(solved.Wrench.T.Z, 0.0, 5.0e-4);
        EXPECT_EQ(solved.JInt.X, solved.JActive.X + solved.JPassive.X);
        EXPECT_EQ(solved.JInt.Y, solved.JActive.Y + solved.JPassive.Y);
        EXPECT_EQ(solved.JInt.Z, solved.JActive.Z + solved.JPassive.Z);
    }

    // QP 的目标与速度无关：入射速度必须由本层补一份法向吸收，否则落地时只剩 m·g·dt 的托底，
    // 结构上永远吸收不了入射动量（v_z = −5 m/s 时旧实现 Jz 只有 13.08，统一法则是 413.08）。
    TEST(ContactEquilibrium, SolveContactsAbsorbsIncidenceVelocity)
    {
        ContactList list{};
        list.Count = 1U;
        list.Hot[0] = MakeGeneratorHot(0.0, 0.0, 1.0, 2097152, 0U, 1000U);
        // 单点必须落在质心正下方：静力 QP 要求力矩为零，偏置的单点无解（会走 EquilibriumFallback）。
        list.Cold[0] = MakeGeneratorCold(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0U, FlagSupportCapable);

        CollisionSnapshot snapshot{};
        WriteSnapshotSegment(snapshot, HarnessActor, list);
        const ContactSolveConfig config{MakeSolveConfig(Mass, Contacts::BudgetModel::Equilibrium, 1.0e6)};
        Physics::VelocityVector velocity{};
        velocity.Z = -5.0;
        const ContactSolveResult solved{SolveContacts(MakeSolveInput(snapshot, snapshot, velocity, config))};

        EXPECT_TRUE(HasContactSolveFlag(solved.Ledger.Flags, ContactSolveFlag::EquilibriumActive))
            << "flags=0x" << std::hex << solved.Ledger.Flags;
        const double staticShare{Mass * Gravity / static_cast<double>(HarnessStepsPerSecond)};
        EXPECT_NEAR(solved.JPassive.Z, staticShare + (Mass * 5.0), 1.0e-3);
    }

    TEST(ContactEquilibrium, InactivePointKeepsSourceIndexAlignment)
    {
        BudgetPoint points[2U]{
            MakePoint(-1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            MakePoint(0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
        };
        points[0].GateOpen = 0U;
        const ContactEquilibriumResult result{SolveContactEquilibrium(MakeInput(points, 2U))};
        EXPECT_DOUBLE_EQ(result.NormalForce[0], 0.0);
        EXPECT_GT(result.NormalForce[1], 0.0);
        EXPECT_NEAR(result.TotalForceZ, Mass * Gravity, 1.0e-5);
    }

    TEST(ContactEquilibrium, SteepSlopeBeyondFrictionAngleIsReportedInfeasible)
    {
        const double theta{60.0 * 3.14159265358979323846 / 180.0};
        const BudgetPoint points[1U]{MakePoint(0.0, 0.0, 0.0, std::sin(theta), 0.0, std::cos(theta), 6554U)};
        const ContactEquilibriumResult result{SolveContactEquilibrium(MakeInput(points, 1U))};
        std::printf("EQ infeasible residual=%.6e cone=%.6e flags=0x%X iters=%u\n",
                    result.ForceResidual,
                    result.ConeResidual,
                    result.Flags,
                    result.Iterations);
        EXPECT_TRUE(HasEquilibriumFlag(result.Flags, EquilibriumFlag::NotConverged) ||
                    HasEquilibriumFlag(result.Flags, EquilibriumFlag::Infeasible));
        EXPECT_LE(result.ConeResidual, 1.0e-9);
    }

    TEST(ContactEquilibrium, EmptyAndNonFiniteInputsFailClosed)
    {
        ContactEquilibriumResult empty{SolveContactEquilibrium(ContactEquilibriumInput{})};
        EXPECT_TRUE(HasEquilibriumFlag(empty.Flags, EquilibriumFlag::NoContacts));

        BudgetPoint point{MakePoint(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)};
        ContactEquilibriumInput input{MakeInput(&point, 1U)};
        input.MassKilograms = std::numeric_limits<double>::quiet_NaN();
        const ContactEquilibriumResult result{SolveContactEquilibrium(input)};
        EXPECT_TRUE(HasEquilibriumFlag(result.Flags, EquilibriumFlag::NonFinite));
    }
}  // namespace Cbl::Tests
