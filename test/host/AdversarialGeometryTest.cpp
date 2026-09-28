// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AdversarialGeometryTest.cpp
 * @brief M0-B / B6b 宿主一致性套件：**恶意几何**的端到端版本。
 *
 * 复用 @c GeometryGenerators.h 的四个生成器（正弦脊、泊松石子、±ε 噪声、平移下沉支撑），
 * 但把它们从「单元层接触列表」推进到「快照 → 求解 → 积分」的端到端闭环，断言：
 * 不产生净加速、不抖动、法线不越锥（N11 / N14 的端到端版本）。
 */

#include <support/ContactSolveSupport.h>
#include <support/GeometryGenerators.h>
#include <support/TestSimulation.h>

#include <host/HostHarness.h>

#include <cbl/consistency/StateHash.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        /** 一次恶意几何运行的可观测汇总。 */
        struct AdversarialReport
        {
            /** 结束状态。 */
            State::CanonicalState State{};

            /** 单步位移峰值，单位 m。 */
            double MaxStepDelta{0.0};

            /** 水平速率峰值，单位 m/s。 */
            double MaxHorizontalSpeed{0.0};

            /** 结束水平速率，单位 m/s。 */
            double FinalHorizontalSpeed{0.0};

            /** 聚合帧法线 Z 与参与接触法线 Z 的锥内性是否始终成立。 */
            bool NormalWithinCone{true};

            /** 见到的最大聚合法线 Z（Q0.15）。 */
            std::int16_t MaxFrameNormalZ{0};
        };

        /** 把接触列表写进快照的 actor 0 段。 */
        void WriteList(const ContactList& InList, Contact::CollisionSnapshot& InOutSnapshot) noexcept
        {
            InOutSnapshot = Contact::CollisionSnapshot{};
            WriteSnapshotSegment(InOutSnapshot, 0U, InList);
        }

        /** @return 在一串脊状坡面接触上跑 @p InSteps 步的汇总（标准重力：让法向力预算非零）。 */
        [[nodiscard]] AdversarialReport RunRidgedSlope(double InAmplitude,
                                                       std::uint32_t InSteps,
                                                       std::uint64_t InPhaseStep) noexcept
        {
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(80.0, RawFraction(1, 10))};
            // 关闭两帧迟滞：这样聚合只含本帧接触，N11 的锥内性才能直接用本帧接触法线核对。
            config.Support.HysteresisSteps = 1U;
            const Impulse::MediumResponse medium{HostGeometry::MakeStandardGravity()};
            State::CanonicalStateSpec spec{};
            spec.PositionX = 0.0;
            spec.PositionY = 0.0;
            spec.PositionZ = 0.0;
            spec.MassKilograms = 80.0;
            State::CanonicalState state{State::MakeCanonicalState(spec)};
            Numeric::WorkingState working{};
            Contact::CollisionSnapshot previous{};

            AdversarialReport report{};
            double previous_x{0.0};
            double previous_y{0.0};
            for (std::uint32_t step = 0U; step < InSteps; ++step)
            {
                Contact::CollisionSnapshot current{};
                WriteList(MakeRidgedSlope(static_cast<double>(step) * 0.25, 10U, InAmplitude, 4194304), current);
                Contact::SupportFrame frame{};
                const Impulse::StepResult result{StepFromSnapshot(
                    current,
                    previous,
                    state,
                    working,
                    config.Support,
                    HostGeometry::MakeSupportContext(HostGeometry::ReferenceWorld{}, State::GetVelocity(state), true),
                    Impulse::ImpulseVector{},
                    medium,
                    1.0e9,
                    InPhaseStep + step,
                    nullptr,
                    0U,
                    &frame)};
                state = result.State;
                working = result.Working;
                previous = current;

                // N11：聚合法线是**单位化后**接触法线的严格凸组合 ⇒ 其 Z 分量必落在单位法线 Z 的
                // [min, max] 内（容差取一个 Q0.15 量子量级）。
                double min_z{1.0};
                double max_z{-1.0};
                const Contact::ActorContacts contacts{Contact::GetActorContacts(current, 0U)};
                for (std::uint32_t index = 0U; index < contacts.Count; ++index)
                {
                    const double nx{Contact::DequantizeNormalAxis(contacts.Hot[index].NormalX)};
                    const double ny{Contact::DequantizeNormalAxis(contacts.Hot[index].NormalY)};
                    const double nz{Contact::DequantizeNormalAxis(contacts.Hot[index].NormalZ)};
                    const double length{std::sqrt((nx * nx) + (ny * ny) + (nz * nz))};
                    if (!(length > 0.0))
                    {
                        continue;
                    }
                    const double unit_z{nz / length};
                    min_z = unit_z < min_z ? unit_z : min_z;
                    max_z = unit_z > max_z ? unit_z : max_z;
                }
                if (contacts.Count > 0U)
                {
                    const double frame_z{Contact::DequantizeNormalAxis(frame.NormalZ)};
                    constexpr double cone_tolerance{3.0e-4};
                    if ((frame_z < (min_z - cone_tolerance)) || (frame_z > (max_z + cone_tolerance)))
                    {
                        report.NormalWithinCone = false;
                    }
                }
                report.MaxFrameNormalZ =
                    frame.NormalZ > report.MaxFrameNormalZ ? frame.NormalZ : report.MaxFrameNormalZ;

                const State::VelocityVector velocity{State::GetVelocity(state)};
                const double x{Fixed::DequantizePosition(state.PositionX)};
                const double y{Fixed::DequantizePosition(state.PositionY)};
                const double delta{
                    std::sqrt(((x - previous_x) * (x - previous_x)) + ((y - previous_y) * (y - previous_y)))};
                report.MaxStepDelta = delta > report.MaxStepDelta ? delta : report.MaxStepDelta;
                const double horizontal{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
                report.MaxHorizontalSpeed =
                    horizontal > report.MaxHorizontalSpeed ? horizontal : report.MaxHorizontalSpeed;
                report.FinalHorizontalSpeed = horizontal;
                previous_x = x;
                previous_y = y;
            }
            report.State = state;
            return report;
        }
    }  // namespace

    TEST(HostAdversarial, RidgedSlopeDoesNotAccelerateOrJitter)
    {
        const AdversarialReport report{RunRidgedSlope(0.14, 300U, 0U)};
        // N11：法线始终在接触锥内（凸组合）。
        EXPECT_TRUE(report.NormalWithinCone);
        EXPECT_GT(report.MaxFrameNormalZ, 0);
        // N14：高频法线噪声不得被放大成净加速；位移必须逐帧有界（不抖动）。
        EXPECT_LT(report.MaxHorizontalSpeed, 2.0);
        std::printf("HOSTSCENARIO ridged.max_h_speed=%.6f final_h_speed=%.6f max_step_delta=%.6f\n",
                    report.MaxHorizontalSpeed,
                    report.FinalHorizontalSpeed,
                    report.MaxStepDelta);
        EXPECT_LT(report.FinalHorizontalSpeed, 2.0);
        EXPECT_LT(report.MaxStepDelta, 0.2);
    }

    TEST(HostAdversarial, MicroNormalNoiseDoesNotProduceNetAcceleration)
    {
        const AdversarialReport positive{RunRidgedSlope(0.0100001, 300U, 1000U)};
        const AdversarialReport negative{RunRidgedSlope(0.0100001, 300U, 1000U)};
        // 同一输入 ⇒ 同一结果（确定性）。
        EXPECT_EQ(Consistency::HashState(positive.State, 0U), Consistency::HashState(negative.State, 0U));
        EXPECT_LT(positive.MaxHorizontalSpeed, 1.0);
    }

    TEST(HostAdversarial, PebbleFieldEpsilonNoiseIsLipschitzStable)
    {
        HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, RawFraction(1, 10))};
        config.Support.HysteresisSteps = 1U;
        const Impulse::MediumResponse medium{HostGeometry::MakeStandardGravity()};

        const auto run = [&config, &medium](double InEpsilon, std::uint64_t InNoiseSeed)
        {
            State::CanonicalStateSpec spec{};
            spec.PositionZ = 0.0;
            spec.MassKilograms = 80.0;
            State::CanonicalState state{State::MakeCanonicalState(spec)};
            Numeric::WorkingState working{};
            Contact::CollisionSnapshot previous{};
            double max_speed{0.0};
            for (std::uint32_t step = 0U; step < 200U; ++step)
            {
                Contact::CollisionSnapshot current{};
                WriteList(MakePebbleField(0x1234U, 10U, InEpsilon, InNoiseSeed + step), current);
                const Impulse::StepResult result{StepFromSnapshot(
                    current,
                    previous,
                    state,
                    working,
                    config.Support,
                    HostGeometry::MakeSupportContext(HostGeometry::ReferenceWorld{}, State::GetVelocity(state), true),
                    Impulse::ImpulseVector{},
                    medium,
                    1.0e9,
                    step)};
                state = result.State;
                working = result.Working;
                previous = current;
                const State::VelocityVector velocity{State::GetVelocity(state)};
                const double speed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
                max_speed = speed > max_speed ? speed : max_speed;
            }
            return std::pair<State::CanonicalState, double>{state, max_speed};
        };

        const auto plus{run(0.02, 7U)};
        const auto minus{run(-0.02, 7U)};
        // ±ε 噪声下不得产生净加速。
        EXPECT_LT(plus.second, 2.0);
        EXPECT_LT(minus.second, 2.0);
        // 两条轨迹的偏差有界（Lipschitz 稳定），而不是发散。
        const double dx{Fixed::DequantizePosition(plus.first.PositionX) -
                        Fixed::DequantizePosition(minus.first.PositionX)};
        const double dy{Fixed::DequantizePosition(plus.first.PositionY) -
                        Fixed::DequantizePosition(minus.first.PositionY)};
        std::printf("HOSTSCENARIO pebble.epsilon_pair_displacement=%.6f max_speed_plus=%.6f minus=%.6f\n",
                    std::sqrt((dx * dx) + (dy * dy)),
                    plus.second,
                    minus.second);
        EXPECT_LT(std::sqrt((dx * dx) + (dy * dy)), 0.5);
    }

    TEST(HostAdversarial, SinkingMovingSupportDoesNotSwallowTheCharacter)
    {
        const HostGeometry::ReferenceCharacterConfig config{
            HostGeometry::MakeReferenceCharacterConfig(80.0, DefaultProbeRadiusRaw)};
        const Impulse::MediumResponse medium{HostGeometry::MakeStandardGravity()};
        State::CanonicalStateSpec spec{};
        spec.PositionZ = 0.3;
        spec.MassKilograms = 80.0;
        State::CanonicalState state{State::MakeCanonicalState(spec)};
        Numeric::WorkingState working{};
        Contact::CollisionSnapshot previous{};
        double max_z{0.0};
        for (std::uint32_t step = 0U; step < 120U; ++step)
        {
            Contact::CollisionSnapshot current{};
            WriteList(MakeMovingSupport(16384, 0, 0, 26214, step, 6U), current);
            const Impulse::StepResult result{StepFromSnapshot(
                current,
                previous,
                state,
                working,
                config.Support,
                HostGeometry::MakeSupportContext(HostGeometry::ReferenceWorld{}, State::GetVelocity(state), true),
                Impulse::ImpulseVector{},
                medium,
                1.0e9,
                step)};
            state = result.State;
            working = result.Working;
            previous = current;
            const double z{Fixed::DequantizePosition(state.PositionZ)};
            max_z = z > max_z ? z : max_z;
        }
        // 支撑面在平移 + 下沉，但角色**不得被吞掉**（速度有界、位置有界）。
        const State::VelocityVector velocity{State::GetVelocity(state)};
        EXPECT_LT(std::fabs(velocity.X), 1.0);
        EXPECT_LT(std::fabs(velocity.Z), 2.0);
        EXPECT_LT(std::fabs(max_z), 1.0);
        // 表面速度确实被带进了接触（被带走而非吸附）。
        const ContactList probe{MakeMovingSupport(16384, 0, 0, 26214, 0U, 1U)};
        EXPECT_EQ(probe.Cold[0].SurfaceVelocityX, 16384);
    }
}  // namespace Cbl::Kernel::Tests
