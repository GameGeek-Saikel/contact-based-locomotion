// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file BunnyHopTest.cpp
 * @brief M0 退出门槛验收（M0-B / B7）：§12.1 连跳三档数值复现与 20 / 60 / 64 / 128 tps 一致性。
 *
 * **输入时刻约定（结果可解释的前提）**：物理以恒定 60 Hz 推进（规范 §16.6），提交 tick 只是
 * 采样边界。脚本输入只在 **tick 边界**被采样；t 时刻请求的跳跃作用于「起始物理步 ≥ t·60 的
 * 第一个 tick 的起始物理步」，即
 * @code
 *   jump_step = start_step(min{ k : floor(k·P/T) ≥ round(t·P) })，start_step(k) = floor(k·P/T)
 * @endcode
 * 另一路对照（@c FixedPhysicalStep）把跳跃钉在**固定物理步**上，验证提交率不改变轨迹。
 *
 * **§12.1 模型**：@c v_out = (v_in − μ_eff·g·t_windup)·(1 − A_landing)，@c μ_eff·g = 6.18 m/s²。
 * 实测把 @c μ_eff·g 交给内核的接触摩擦实现（材质 Q0.15 = round(6.18/9.81·32768)），
 * 所以「实测保留率与模型偏差」检验的是内核摩擦是否真的给出 6.18 m/s² 的减速度，
 * 落地吸收 @c A_landing 由宿主按配方施加（规范 §12.1 的设计量，内核尚无该通道）。
 */

#include <acceptance/AcceptanceSupport.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace Cbl::Kernel::Tests
{
    namespace
    {
        using namespace Acceptance;

        /** §12.1 模型的有效地面摩擦加速度 μ_eff·g，单位 m/s²。 */
        constexpr double BhopFrictionAcceleration{6.18};

        /** 重力，单位 m/s²。 */
        constexpr double BhopGravity{9.81};

        /** 连跳的设计输入速度 v_in，单位 m/s。 */
        constexpr double BhopInputSpeed{6.0};

        /** 跳跃冲量对应的竖直速度，单位 m/s。 */
        constexpr double BhopJumpSpeed{4.0};

        /** 角色质量，单位 kg。 */
        constexpr double BhopMass{80.0};

        /** 一次连跳实验的配置。 */
        struct TBhopTier
        {
            /** 落地吸收率 A_landing。 */
            double Absorption;

            /** 落地后到冲量相位的时长 t_windup，单位 s。 */
            double WindupSeconds;

            /** 档位名。 */
            const char* Name;
        };

        /** 三档配方（规范 §12.1 三档表）。 */
        constexpr TBhopTier BhopTiers[3U]{
            {0.8, 0.100, "no_bhop"},
            {0.3, 0.050, "limited"},
            {0.0, 1.0 / 60.0, "classic"},
        };

        /** 摩擦材质 Q0.15：round(6.18/9.81 · 32768)。 */
        constexpr std::uint16_t BhopFrictionRaw{
            static_cast<std::uint16_t>(((BhopFrictionAcceleration / BhopGravity) * 32768.0) + 0.5)};

        /** 一次连跳实验的观测。 */
        struct TBhopObservation
        {
            /** 初速度（重建后），单位 m/s。 */
            double InputSpeed{0.0};

            /** 前摇结束、吸收之前的速度，单位 m/s。 */
            double SpeedBeforeAbsorption{0.0};

            /** 吸收之后的速度，单位 m/s。 */
            double SpeedAfterAbsorption{0.0};

            /** 实测保留率 = v_out / v_in。 */
            double Retention{0.0};

            /** 模型保留率。 */
            double ModelRetention{0.0};

            /** 保留率偏差，百分点。 */
            double DeviationPoints{0.0};

            /** 内核摩擦实测减速度，m/s²。 */
            double MeasuredDeceleration{0.0};
        };

        /** @return 触发跳跃的物理步；@p InTickSampled 为真时按 tick 边界向上取整。 */
        [[nodiscard]] std::uint32_t JumpStepFor(std::uint32_t InWindupSteps,
                                                std::uint32_t InTicksPerSecond,
                                                bool InTickSampled) noexcept
        {
            if (!InTickSampled)
            {
                return InWindupSteps;
            }
            std::uint32_t tick{0U};
            while (Time::GetPhysicsStepsForTick(60U, InTicksPerSecond, tick) == 0U)
            {
                ++tick;
            }
            std::uint64_t start{0U};
            do
            {
                start = Time::GetTotalPhysicsSteps(60U, InTicksPerSecond, tick);
                if (start >= static_cast<std::uint64_t>(InWindupSteps))
                {
                    return static_cast<std::uint32_t>(start);
                }
                ++tick;
            } while (tick < 100000U);
            return InWindupSteps;
        }

        /** 跑一档连跳：前摇摩擦 → 落地吸收；返回观测。 */
        [[nodiscard]] TBhopObservation RunBhopTier(const TBhopTier& InTier) noexcept
        {
            const HostGeometry::ReferenceWorld world{MakeFrictionGround(BhopFrictionRaw)};
            HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(BhopInputSpeed, 0.0, 0.0, BhopMass)};
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(BhopMass, AcceptanceProbeRadiusRaw)};
            config.Support.HysteresisSteps = 1U;

            const std::uint32_t windup_steps{static_cast<std::uint32_t>(std::llround(InTier.WindupSeconds * 60.0))};
            const double input_speed{StateSpeedOf(character.State)};
            for (std::uint32_t step = 0U; step < windup_steps; ++step)
            {
                (void)HostGeometry::StepReferenceCharacter(
                    character, world, config, Impulse::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
            }

            const State::VelocityVector velocity{State::GetVelocity(character.State)};
            const double before_absorption{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            const double after_absorption{before_absorption * (1.0 - InTier.Absorption)};
            const double model_before{input_speed - (BhopFrictionAcceleration * InTier.WindupSeconds)};
            const double model_after{model_before * (1.0 - InTier.Absorption)};

            TBhopObservation observation{};
            observation.InputSpeed = input_speed;
            observation.SpeedBeforeAbsorption = before_absorption;
            observation.SpeedAfterAbsorption = after_absorption;
            observation.Retention = after_absorption / input_speed;
            observation.ModelRetention = model_after / input_speed;
            observation.DeviationPoints = std::fabs(observation.Retention - observation.ModelRetention) * 100.0;
            observation.MeasuredDeceleration =
                InTier.WindupSeconds > 0.0 ? ((input_speed - before_absorption) / InTier.WindupSeconds) : 0.0;
            return observation;
        }

        /** 一次提交率实验的观测。 */
        struct TCommitObservation
        {
            /** 提交率，tps。 */
            std::uint32_t TicksPerSecond{0U};

            /** 跳跃实际施加的物理步。 */
            std::uint32_t JumpStep{0U};

            /** 起跳时水平速度，单位 m/s。 */
            double LaunchHorizontalSpeed{0.0};

            /** 跳跃高度（峰值 − 起跳），单位 m。 */
            double JumpHeight{0.0};

            /** 飞行时间（离地到回到起跳高度），单位 s。 */
            double FlightSeconds{0.0};
        };

        /**
         * @brief 在给定提交率下跑一次连跳，测量跳跃高度、周期与起跳水平速度。
         *
         * @param InTicksPerSecond 提交率。
         * @param InTier 连跳档位。
         * @param InTickSampled 输入是否只在 tick 边界采样。
         * @return 观测。
         */
        [[nodiscard]] TCommitObservation RunCommitRate(std::uint32_t InTicksPerSecond,
                                                       const TBhopTier& InTier,
                                                       bool InTickSampled) noexcept
        {
            const HostGeometry::ReferenceWorld world{MakeFrictionGround(BhopFrictionRaw)};
            HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(BhopInputSpeed, 0.0, 0.0, BhopMass)};
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(BhopMass, AcceptanceProbeRadiusRaw)};
            config.Support.HysteresisSteps = 1U;
            const Authority::AuthorityGrant grant{MakeAttackGrant(1U, 1U)};
            config.Grants = &grant;
            config.GrantCount = 1U;

            const std::uint32_t windup_steps{static_cast<std::uint32_t>(std::llround(InTier.WindupSeconds * 60.0))};
            const std::uint32_t jump_step{JumpStepFor(windup_steps, InTicksPerSecond, InTickSampled)};

            TCommitObservation observation{};
            observation.TicksPerSecond = InTicksPerSecond;
            observation.JumpStep = jump_step;

            double launch_height{0.0};
            double peak_height{-1.0e30};
            std::uint32_t landed_step{0U};
            bool launched{false};
            std::uint64_t tick{0U};
            std::uint32_t step{0U};
            const std::uint32_t max_steps{400U};
            while (step < max_steps)
            {
                const std::uint32_t steps_this_tick{Time::GetPhysicsStepsForTick(60U, InTicksPerSecond, tick)};
                for (std::uint32_t index = 0U; index < steps_this_tick && step < max_steps; ++index)
                {
                    Impulse::ImpulseVector impulse{};
                    if (step == jump_step)
                    {
                        const State::VelocityVector velocity{State::GetVelocity(character.State)};
                        observation.LaunchHorizontalSpeed =
                            std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y));
                        launch_height = Fixed::DequantizePosition(character.State.PositionZ);
                        launched = true;
                        impulse.Z = BhopMass * BhopJumpSpeed;
                    }
                    (void)HostGeometry::StepReferenceCharacter(
                        character, world, config, impulse, MakeAcceptanceGravity(), 0.0);

                    const double height{Fixed::DequantizePosition(character.State.PositionZ)};
                    if (launched)
                    {
                        if (height > peak_height)
                        {
                            peak_height = height;
                        }
                        if ((step > jump_step) && (landed_step == 0U) && (height <= launch_height))
                        {
                            landed_step = step;
                        }
                    }
                    ++step;
                }
                ++tick;
            }

            observation.JumpHeight = peak_height - launch_height;
            observation.FlightSeconds =
                landed_step > jump_step ? (static_cast<double>(landed_step - jump_step) / 60.0) : 0.0;
            return observation;
        }
    }  // namespace

    TEST(BunnyHop, ThreeTiersMatchSection12Model)
    {
        for (const TBhopTier& tier : BhopTiers)
        {
            const TBhopObservation observation{RunBhopTier(tier)};
            std::printf("BHOP tier=%s v_in=%.6f v_pre=%.6f v_out=%.6f retention=%.4f model_retention=%.4f "
                        "deviation_pp=%.4f measured_decel=%.4f\n",
                        tier.Name,
                        observation.InputSpeed,
                        observation.SpeedBeforeAbsorption,
                        observation.SpeedAfterAbsorption,
                        observation.Retention,
                        observation.ModelRetention,
                        observation.DeviationPoints,
                        observation.MeasuredDeceleration);
            EXPECT_LE(observation.DeviationPoints, 5.0);
            EXPECT_NEAR(observation.MeasuredDeceleration, BhopFrictionAcceleration, 0.05);
        }
    }

    TEST(BunnyHop, SubmissionRateDoesNotChangeJumpHeight)
    {
        const std::uint32_t rates[4U]{20U, 60U, 64U, 128U};
        const TBhopTier& tier{BhopTiers[2U]};
        double min_height{1.0e30};
        double max_height{-1.0e30};
        double min_retention{1.0e30};
        double max_retention{-1.0e30};
        double reference_retention{0.0};
        for (const std::uint32_t rate : rates)
        {
            const TCommitObservation observation{RunCommitRate(rate, tier, true)};
            const double retention{observation.LaunchHorizontalSpeed / BhopInputSpeed};
            std::printf("BHOPRATE tps=%u jump_step=%u launch_horizontal=%.6f jump_height=%.6f flight_s=%.6f "
                        "retention=%.4f\n",
                        rate,
                        observation.JumpStep,
                        observation.LaunchHorizontalSpeed,
                        observation.JumpHeight,
                        observation.FlightSeconds,
                        retention);
            EXPECT_GT(observation.JumpHeight, 0.5);
            if (observation.JumpHeight < min_height)
            {
                min_height = observation.JumpHeight;
            }
            if (observation.JumpHeight > max_height)
            {
                max_height = observation.JumpHeight;
            }
            if (retention < min_retention)
            {
                min_retention = retention;
            }
            if (retention > max_retention)
            {
                max_retention = retention;
            }
            if (rate == 60U)
            {
                reference_retention = retention;
            }
        }
        const double height_spread{(max_height - min_height) / max_height * 100.0};
        const double retention_spread{(max_retention - min_retention) / reference_retention * 100.0};
        std::printf("BHOPRATE summary jump_height_spread_pct=%.6f retention_spread_pct=%.6f\n",
                    height_spread,
                    retention_spread);
        EXPECT_LE(height_spread, 5.0);
        EXPECT_LE(retention_spread, 5.0);
    }

    TEST(BunnyHop, FixedPhysicalStepInputIsBitIdenticalAcrossSubmissionRates)
    {
        // 对照：把跳跃钉在固定物理步上（不经过 tick 边界采样），提交率只划分步数，
        // 四档的起跳水平速度逐位相同。
        const std::uint32_t rates[4U]{20U, 60U, 64U, 128U};
        const TBhopTier& tier{BhopTiers[2U]};
        double first_speed{-1.0};
        double first_height{-1.0};
        for (const std::uint32_t rate : rates)
        {
            const TCommitObservation observation{RunCommitRate(rate, tier, false)};
            if (first_speed < 0.0)
            {
                first_speed = observation.LaunchHorizontalSpeed;
                first_height = observation.JumpHeight;
            }
            std::printf("BHOPFIXED tps=%u jump_step=%u launch_horizontal=%.9f jump_height=%.9f\n",
                        rate,
                        observation.JumpStep,
                        observation.LaunchHorizontalSpeed,
                        observation.JumpHeight);
            EXPECT_DOUBLE_EQ(observation.LaunchHorizontalSpeed, first_speed);
            EXPECT_DOUBLE_EQ(observation.JumpHeight, first_height);
        }
    }
}  // namespace Cbl::Kernel::Tests
