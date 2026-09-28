// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file BunnyHopTest.cpp
 * @brief 连跳三档数值复现与 20 / 60 / 64 / 128 tps 一致性。
 *
 * 输入时刻约定（结果可解释的前提）：物理以恒定 60 Hz 推进，提交 tick 只是采样边界；脚本输入
 * 只在 tick 边界被采样，请求的跳跃落在「起始物理步 ≥ t·60 的第一个 tick 的起始物理步」上：
 * @code
 *   jump_step = start_step(min{ k : floor(k·P/T) ≥ round(t·P) })，start_step(k) = floor(k·P/T)
 * @endcode
 * 对照路径 @c FixedPhysicalStep 把跳跃钉在固定物理步上。
 *
 * 模型：@c v_out = (v_in − μ_eff·g·t_windup)·(1 − A_landing)，@c μ_eff·g = 6.18 m/s²。实测把
 * @c μ_eff·g 交给内核的接触摩擦实现，因此「实测保留率与模型偏差」检验的是内核摩擦是否真的
 * 给出 6.18 m/s² 的减速度；落地吸收 @c A_landing 由宿主按配方施加（内核尚无该通道）。
 */

#include <Cbl/Tests/AcceptanceSupport.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace
    {
        using namespace Acceptance;

        /** 模型的有效地面摩擦加速度 μ_eff·g，单位 m/s²。 */
        constexpr double BhopFrictionAcceleration{6.18};

        constexpr double BhopGravity{9.81};

        constexpr double BhopInputSpeed{6.0};

        constexpr double BhopJumpSpeed{4.0};

        constexpr double BhopMass{80.0};

        /** 一次连跳实验的配置。 */
        struct TBhopTier
        {
            double Absorption;

            double WindupSeconds;

            const char* Name;
        };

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

            double SpeedAfterAbsorption{0.0};

            /** 实测保留率 = v_out / v_in。 */
            double Retention{0.0};

            double ModelRetention{0.0};

            /** 保留率偏差，百分点。 */
            double DeviationPoints{0.0};

            /** 内核摩擦实测减速度，m/s²。 */
            double MeasuredDeceleration{0.0};
        };

        /** 搜索 tick 边界的上界；远超本套件的脚本长度。 */
        constexpr std::uint32_t MaxJumpSearchTicks{100000U};

        /**
         * @brief 触发跳跃的物理步；@p InTickSampled 为真时按 tick 边界向上取整。
         *
         * 返回值用 @c std::optional 而不是「找不到时退回入参」：后者会让「tick 边界始终没找到」
         * 伪装成一个正常的物理步编号，用例照常通过，掩盖掉采样约定没有真正生效这件事。
         */
        [[nodiscard]] std::optional<std::uint32_t> JumpStepFor(std::uint32_t InWindupSteps,
                                                               std::uint32_t InTicksPerSecond,
                                                               bool InTickSampled) noexcept
        {
            if (!InTickSampled)
            {
                return InWindupSteps;
            }
            for (std::uint32_t tick = 0U; tick < MaxJumpSearchTicks; ++tick)
            {
                if (Time::GetPhysicsStepsForTick(60U, InTicksPerSecond, tick) == 0U)
                {
                    continue;
                }
                const std::uint64_t start{Time::GetTotalPhysicsSteps(60U, InTicksPerSecond, tick)};
                if (start >= static_cast<std::uint64_t>(InWindupSteps))
                {
                    return static_cast<std::uint32_t>(start);
                }
            }
            return std::nullopt;
        }

        /** 跑一档连跳：前摇摩擦 → 落地吸收。 */
        [[nodiscard]] TBhopObservation RunBhopTier(const TBhopTier& InTier) noexcept
        {
            const HostGeometry::ReferenceWorld world{MakeFrictionGround(BhopFrictionRaw)};
            HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(BhopInputSpeed, 0.0, 0.0, BhopMass)};
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(BhopMass, ProbeRadiusRaw)};
            config.Support.HysteresisSteps = 1U;

            const std::uint32_t WindupSteps{static_cast<std::uint32_t>(std::llround(InTier.WindupSeconds * 60.0))};
            const double InputSpeed{StateSpeedOf(character.State)};
            for (std::uint32_t step = 0U; step < WindupSteps; ++step)
            {
                (void)HostGeometry::StepReferenceCharacter(
                    character, world, config, Physics::ImpulseVector{}, MakeAcceptanceGravity(), 0.0);
            }

            const Physics::VelocityVector velocity{Physics::GetVelocity(character.State)};
            const double BeforeAbsorption{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            const double AfterAbsorption{BeforeAbsorption * (1.0 - InTier.Absorption)};
            const double ModelBefore{InputSpeed - (BhopFrictionAcceleration * InTier.WindupSeconds)};
            const double ModelAfter{ModelBefore * (1.0 - InTier.Absorption)};

            TBhopObservation observation{};
            observation.InputSpeed = InputSpeed;
            observation.SpeedBeforeAbsorption = BeforeAbsorption;
            observation.SpeedAfterAbsorption = AfterAbsorption;
            observation.Retention = AfterAbsorption / InputSpeed;
            observation.ModelRetention = ModelAfter / InputSpeed;
            observation.DeviationPoints = std::fabs(observation.Retention - observation.ModelRetention) * 100.0;
            observation.MeasuredDeceleration =
                InTier.WindupSeconds > 0.0 ? ((InputSpeed - BeforeAbsorption) / InTier.WindupSeconds) : 0.0;
            return observation;
        }

        struct TCommitObservation
        {
            std::uint32_t TicksPerSecond{0U};

            /** 跳跃实际施加的物理步；@c JumpStepResolved 为假时该值无意义。 */
            std::uint32_t JumpStep{0U};

            /** 是否找到了满足采样约定的 tick 边界；假即搜索上界内没找到，用例必须失败。 */
            bool JumpStepResolved{false};

            /** 起跳时水平速度，单位 m/s。 */
            double LaunchHorizontalSpeed{0.0};

            /** 跳跃高度（峰值 − 起跳），单位 m。 */
            double JumpHeight{0.0};

            /** 飞行时间（离地到回到起跳高度），单位 s。 */
            double FlightSeconds{0.0};
        };

        /** @brief 在给定提交率下跑一次连跳，测量跳跃高度、周期与起跳水平速度。 */
        [[nodiscard]] TCommitObservation RunCommitRate(std::uint32_t InTicksPerSecond,
                                                       const TBhopTier& InTier,
                                                       bool InTickSampled) noexcept
        {
            const HostGeometry::ReferenceWorld world{MakeFrictionGround(BhopFrictionRaw)};
            HostGeometry::ReferenceCharacter character{MakeCharacterWithVelocity(BhopInputSpeed, 0.0, 0.0, BhopMass)};
            HostGeometry::ReferenceCharacterConfig config{
                HostGeometry::MakeReferenceCharacterConfig(BhopMass, ProbeRadiusRaw)};
            config.Support.HysteresisSteps = 1U;
            const Locomotion::AuthorityGrant grant{MakeAttackGrant(1U, 1U)};
            config.Grants = &grant;
            config.GrantCount = 1U;

            const std::uint32_t WindupSteps{static_cast<std::uint32_t>(std::llround(InTier.WindupSeconds * 60.0))};
            const std::optional<std::uint32_t> JumpStep{JumpStepFor(WindupSteps, InTicksPerSecond, InTickSampled)};

            TCommitObservation observation{};
            observation.TicksPerSecond = InTicksPerSecond;
            observation.JumpStepResolved = JumpStep.has_value();
            observation.JumpStep = JumpStep.value_or(0U);

            double LaunchHeight{0.0};
            double PeakHeight{-1.0e30};
            std::uint32_t LandedStep{0U};
            bool launched{false};
            std::uint64_t tick{0U};
            std::uint32_t step{0U};
            const std::uint32_t MaxSteps{400U};
            while (step < MaxSteps)
            {
                const std::uint32_t StepsThisTick{Time::GetPhysicsStepsForTick(60U, InTicksPerSecond, tick)};
                for (std::uint32_t index = 0U; index < StepsThisTick && step < MaxSteps; ++index)
                {
                    Physics::ImpulseVector impulse{};
                    if (step == observation.JumpStep)
                    {
                        const Physics::VelocityVector velocity{Physics::GetVelocity(character.State)};
                        observation.LaunchHorizontalSpeed =
                            std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y));
                        LaunchHeight = Math::DequantizePosition(character.State.PositionZ);
                        launched = true;
                        impulse.Z = BhopMass * BhopJumpSpeed;
                    }
                    (void)HostGeometry::StepReferenceCharacter(
                        character, world, config, impulse, MakeAcceptanceGravity(), 0.0);

                    const double height{Math::DequantizePosition(character.State.PositionZ)};
                    if (launched)
                    {
                        if (height > PeakHeight)
                        {
                            PeakHeight = height;
                        }
                        if ((step > observation.JumpStep) && (LandedStep == 0U) && (height <= LaunchHeight))
                        {
                            LandedStep = step;
                        }
                    }
                    ++step;
                }
                ++tick;
            }

            observation.JumpHeight = PeakHeight - LaunchHeight;
            observation.FlightSeconds = LandedStep > observation.JumpStep
                                            ? (static_cast<double>(LandedStep - observation.JumpStep) / 60.0)
                                            : 0.0;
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
        double MinHeight{1.0e30};
        double MaxHeight{-1.0e30};
        double MinRetention{1.0e30};
        double MaxRetention{-1.0e30};
        double ReferenceRetention{0.0};
        for (const std::uint32_t rate : rates)
        {
            const TCommitObservation observation{RunCommitRate(rate, tier, true)};
            ASSERT_TRUE(observation.JumpStepResolved) << "tps=" << rate;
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
            if (observation.JumpHeight < MinHeight)
            {
                MinHeight = observation.JumpHeight;
            }
            if (observation.JumpHeight > MaxHeight)
            {
                MaxHeight = observation.JumpHeight;
            }
            if (retention < MinRetention)
            {
                MinRetention = retention;
            }
            if (retention > MaxRetention)
            {
                MaxRetention = retention;
            }
            if (rate == 60U)
            {
                ReferenceRetention = retention;
            }
        }
        const double HeightSpread{(MaxHeight - MinHeight) / MaxHeight * 100.0};
        const double RetentionSpread{(MaxRetention - MinRetention) / ReferenceRetention * 100.0};
        std::printf(
            "BHOPRATE summary jump_height_spread_pct=%.6f retention_spread_pct=%.6f\n", HeightSpread, RetentionSpread);
        EXPECT_LE(HeightSpread, 5.0);
        EXPECT_LE(RetentionSpread, 5.0);
    }

    TEST(BunnyHop, FixedPhysicalStepInputIsBitIdenticalAcrossSubmissionRates)
    {
        // 对照：把跳跃钉在固定物理步上（不经过 tick 边界采样），提交率只划分步数，
        // 四档的起跳水平速度逐位相同。
        const std::uint32_t rates[4U]{20U, 60U, 64U, 128U};
        const TBhopTier& tier{BhopTiers[2U]};
        double FirstSpeed{-1.0};
        double FirstHeight{-1.0};
        for (const std::uint32_t rate : rates)
        {
            const TCommitObservation observation{RunCommitRate(rate, tier, false)};
            ASSERT_TRUE(observation.JumpStepResolved) << "tps=" << rate;
            if (FirstSpeed < 0.0)
            {
                FirstSpeed = observation.LaunchHorizontalSpeed;
                FirstHeight = observation.JumpHeight;
            }
            std::printf("BHOPFIXED tps=%u jump_step=%u launch_horizontal=%.9f jump_height=%.9f\n",
                        rate,
                        observation.JumpStep,
                        observation.LaunchHorizontalSpeed,
                        observation.JumpHeight);
            EXPECT_DOUBLE_EQ(observation.LaunchHorizontalSpeed, FirstSpeed);
            EXPECT_DOUBLE_EQ(observation.JumpHeight, FirstHeight);
        }
    }
}  // namespace Cbl::Tests
