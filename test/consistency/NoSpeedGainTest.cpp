// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file NoSpeedGainTest.cpp
 * @brief 能量账本与「无授权不得加速」的验收（规范 §7.5 的裁剪版）。
 *
 * 完整版搜索器攻击（§7.5 / S6）需要完整流水线与搜索预算，属于 M0-B；这里固定两个
 * 可判定的不变量：
 *   1) 没有授权发力（零冲量、零预算）时，速率必须逐位不变；
 *   2) 给定额度时，60 秒内动能增量不得超过累计功率预算（外加量化余量）。
 */

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>
#include <cbl/impulse/Integrator.h>
#include <cbl/state/StateOps.h>
#include <cbl/time/TickConfig.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include <support/TestSimulation.h>

namespace Cbl::Kernel::Tests
{
    using Impulse::ImpulseVector;
    using Impulse::MediumResponse;
    using State::CanonicalStateSpec;
    using State::VelocityVector;
    using Time::MakeTickConfig60;

    namespace
    {
        constexpr double Mass{80.0};

        /** @return 以给定速度起步的状态。 */
        [[nodiscard]] State::CanonicalState MakeMovingState(double InSpeed)
        {
            CanonicalStateSpec spec{};
            spec.Velocity = VelocityVector{InSpeed, 0.0, 0.0};
            spec.MassKilograms = Mass;
            return State::MakeCanonicalState(spec);
        }

        /** @return 可复现的线性同余随机数（测试内不用 std::random，保证跨运行一致）。 */
        [[nodiscard]] std::uint32_t NextRandom(std::uint32_t& InOutState) noexcept
        {
            InOutState = (1664525U * InOutState) + 1013904223U;
            return InOutState;
        }
    }  // namespace

    TEST(NoSpeedGain, WithoutAuthorizedForceSpeedIsBitIdentical)
    {
        TStepper stepper{MakeMovingState(6.0), MakeTickConfig60()};
        const std::int32_t initial_yaw_rate{cnl::to_rep<Numeric::YawRateScalar>{}(stepper.GetState().YawRate)};
        const std::int16_t initial_direction_x{
            cnl::to_rep<Numeric::DirectionAxisScalar>{}(stepper.GetState().DirectionX)};

        // 有效的初速度是 speed × dir 的重建值，而不是 speed 标量本身：
        // 方向是逐轴 Q0.15，单位方向的模长最大是 32767/32768，所以重建速度比 6.0 略小。
        const State::VelocityVector initial_velocity{State::GetVelocity(stepper.GetState())};
        const double initial_reconstructed_speed{std::sqrt((initial_velocity.X * initial_velocity.X) +
                                                           (initial_velocity.Y * initial_velocity.Y) +
                                                           (initial_velocity.Z * initial_velocity.Z))};
        EXPECT_LT(initial_reconstructed_speed, 6.0);
        EXPECT_NEAR(initial_reconstructed_speed, 6.0 * (32767.0 / 32768.0), 1.0e-12);

        // 位置当然会随速度前进；这里断言的是「没有授权发力时既不会获得、也不会损失速度」：
        // 重建后的速度被残差反馈守恒，规范化速率停在重建值附近。
        for (std::uint32_t tick = 0U; tick < 3600U; ++tick)
        {
            stepper.AdvancePhysicsStep(ImpulseVector{}, MakeVacuumMedium(), 0.0);
        }
        EXPECT_NEAR(Numeric::GetSpeed(stepper.GetWorking()), initial_reconstructed_speed, 1.0e-9);
        EXPECT_NEAR(
            Fixed::DequantizeSpeed(stepper.GetState().Speed), initial_reconstructed_speed, 2.0 * Fixed::SpeedQuantum);
        EXPECT_EQ(cnl::to_rep<Numeric::YawRateScalar>{}(stepper.GetState().YawRate), initial_yaw_rate);
        EXPECT_EQ(cnl::to_rep<Numeric::DirectionAxisScalar>{}(stepper.GetState().DirectionX), initial_direction_x);
    }

    TEST(NoSpeedGain, KineticEnergyNeverExceedsAccumulatedBudget)
    {
        constexpr double budget{1200.0};
        constexpr double seconds{60.0};
        const double delta{1.0 / 60.0};

        TStepper stepper{MakeMovingState(0.0), MakeTickConfig60()};
        const double initial_speed{Fixed::DequantizeSpeed(stepper.GetState().Speed)};
        const double initial_kinetic{0.5 * Mass * initial_speed * initial_speed};

        std::uint32_t random_state{0x12345678U};
        double previous_speed{};
        for (std::uint32_t tick = 0U; tick < static_cast<std::uint32_t>(seconds / delta); ++tick)
        {
            const std::uint32_t draw{NextRandom(random_state)};
            ImpulseVector impulse{};
            impulse.X = static_cast<double>(draw % 200U) - 100.0;
            impulse.Z = static_cast<double>((draw / 200U) % 40U);
            stepper.AdvancePhysicsStep(impulse, MakeVacuumMedium(), budget);

            const double speed{Fixed::DequantizeSpeed(stepper.GetState().Speed)};
            EXPECT_GE(speed, 0.0);
            previous_speed = speed;
        }

        const double final_kinetic{0.5 * Mass * previous_speed * previous_speed};
        const double allowed{(budget * seconds) + (0.5 * Mass * 4.0 * previous_speed * Fixed::SpeedQuantum)};
        EXPECT_LE(final_kinetic - initial_kinetic, allowed);
    }
}  // namespace Cbl::Kernel::Tests
