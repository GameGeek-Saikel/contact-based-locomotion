// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostBackendTest.cpp
 * @brief Demo 无引擎宿主后端的端到端验收测试。
 *
 * 本套件不需要窗口、GPU 或引擎：它直接用后端的 API 装配一块地面、跑内核闭环，验证
 * 「角色真的被内核驱动」「位置层不穿地」「牵引差异生效」三件事。
 */

#include <Host/Backend/DemoHostCharacter.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace HostGeometry = Cbl::Host::Geometry;

    using Host::Backend::BuildDemoHostWorld;
    using Host::Backend::DemoContactProbe;
    using Host::Backend::DemoGroundRegion;
    using Host::Backend::DemoHostCharacter;
    using Host::Backend::DemoHostCharacterConfig;
    using Host::Backend::DemoStepInput;
    using Host::Backend::DemoStepResult;
    using Host::Backend::GetDemoHostVelocity;
    using Host::Backend::MakeDemoHostCharacterConfig;
    using Host::Backend::StepDemoHostCharacter;
    using HostGeometry::KernelRaw3;
    using HostGeometry::RawLength;
    using HostGeometry::RawMeters;
    using HostGeometry::ReferenceWorld;
    using Physics::CanonicalStateSpec;
    using Physics::MakeCanonicalState;

    namespace
    {
        constexpr double StandardMass{80.0};
        constexpr double RestHeight{0.3};
        constexpr std::int64_t FlatHalfRaw{RawMeters(40)};

        /** @return 1/2^24 m 的原始值换算成米。 */
        [[nodiscard]] double MetersOf(std::int64_t InRaw) noexcept
        {
            return Contacts::DequantizeContactPosition(InRaw);
        }

        /** @return 一块覆盖 [-40, 40]^2、顶面 z = 0 的地面。 */
        [[nodiscard]] DemoGroundRegion MakeFlatRegion() noexcept
        {
            DemoGroundRegion region{};
            region.MinX = -FlatHalfRaw;
            region.MaxX = FlatHalfRaw;
            region.MinY = -FlatHalfRaw;
            region.MaxY = FlatHalfRaw;
            region.Height = 0;
            region.Material = 0U;
            region.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            return region;
        }

        [[nodiscard]] DemoHostCharacter MakeCharacter(double InHeight) noexcept
        {
            DemoHostCharacter character{};
            CanonicalStateSpec spec{};
            spec.PositionZ = InHeight;
            spec.MassKilograms = StandardMass;
            character.State = MakeCanonicalState(spec);
            return character;
        }

        /** @return 只用容体球的探针布局（测试里没有动画姿态）。 */
        [[nodiscard]] DemoHostCharacterConfig MakeContainmentOnlyConfig() noexcept
        {
            DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
            config.ProbeCount = 1U;
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::ContactProbe;
            config.Probes[0].Kind = Contacts::ContactKind::Hip;
            config.Probes[0].RadiusRaw = RawLength(3, 10);
            config.Probes[0].Offset = KernelRaw3{0, 0, 0};
            return config;
        }

        /** @return 一个只跑单探针的步输入。 */
        [[nodiscard]] DemoStepInput MakeStepInput(const HostGeometry::ReferenceWorld& InWorld,
                                                  const Physics::ImpulseVector& InImpulse,
                                                  double InPowerBudget) noexcept
        {
            DemoStepInput input{};
            input.World = InWorld;
            input.ProbeOffsetCount = 0U;
            input.BaseImpulse = InImpulse;
            input.PowerBudgetWatts = InPowerBudget;
            return input;
        }

        /** 一次多步运行的可观测汇总。 */
        struct RunReport
        {
            double FinalX{0.0};
            double MinZ{0.0};
            std::uint32_t GroundedSteps{0U};
            std::uint32_t Steps{0U};
            std::uint32_t Sweeps{0U};
        };

        [[nodiscard]] RunReport RunFlat(const HostGeometry::ReferenceWorld& InWorld,
                                        DemoHostCharacter& InOutCharacter,
                                        const DemoHostCharacterConfig& InConfig,
                                        const Physics::ImpulseVector& InImpulse,
                                        std::uint32_t InSteps) noexcept
        {
            RunReport report{};
            report.Steps = InSteps;
            report.MinZ = Math::DequantizePosition(InOutCharacter.State.PositionZ);

            const DemoStepInput input{MakeStepInput(InWorld, InImpulse, 1.0e9)};
            for (std::uint32_t step = 0U; step < InSteps; ++step)
            {
                (void)StepDemoHostCharacter(InOutCharacter, InConfig, input);
                const double z{Math::DequantizePosition(InOutCharacter.State.PositionZ)};
                if (z < report.MinZ)
                {
                    report.MinZ = z;
                }
                if (InOutCharacter.Frame.Grounded != 0U)
                {
                    ++report.GroundedSteps;
                }
                report.Sweeps += InOutCharacter.LastSweepCount;
            }
            report.FinalX = Math::DequantizePosition(InOutCharacter.State.PositionX);
            return report;
        }
    }  // namespace

    TEST(HostBackend, WorldBuilderMapsGroundRegionsToSupportCapableBoxes)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        std::uint32_t dropped{0U};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U, &dropped)};

        EXPECT_EQ(dropped, 0U);
        EXPECT_EQ(world.BoxCount, 1U);
        EXPECT_EQ(world.Boxes[0].Header.Flags,
                  static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
    }

    TEST(HostBackend, StandingStillDoesNotFallThroughTheGround)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeContainmentOnlyConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        const RunReport report{RunFlat(world, character, config, Physics::ImpulseVector{}, 600U)};

        // 位置层的非穿透由容纳扫掠保证：球心不得低于地面 − 皮肤。
        const double skin{MetersOf(config.Support.SkinWidth)};
        EXPECT_GE(report.MinZ, -skin - 1.0e-6);
        EXPECT_GT(report.GroundedSteps, 0U);
        EXPECT_NEAR(report.FinalX, 0.0, 1.0e-6);
    }

    TEST(HostBackend, AuthorizedImpulseDrivesTheCharacterForward)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeContainmentOnlyConfig()};
        // 牵引记账：把主动加速声明为 2 m/s²，接触预算才会为主动通道留出牵引余量
        // （规范 §9.4 的牵引消耗源第 1 项）。不声明时摩擦会把主动冲量整条抵掉——那是正确行为。
        config.Solve.Budget.RequestedAcceleration = 3.0;
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        // 每步 12 kg·m/s 的水平主动冲量 ≈ 720 N 作用于 1/60 s ≈ 9 m/s²。
        // 注意不能取"很大"的冲量：冲量不随当前速度收窄，速度一旦超过设计值，探针会在步内
        // 掠过地面（重叠查询只看步末），接触消失后被动支撑也没了——那是使用者把力上限调爆了，
        // 不是后端的缺陷（牵引与设计包络由 @c Locomotion::ImpulseProfile 负责）。
        const Physics::ImpulseVector impulse{12.0, 0.0, 0.0};
        const RunReport report{RunFlat(world, character, config, impulse, 600U)};

        // 位移由主动通道驱动：摩擦与牵引预算会限制每步的可用加速度，因此这里锁"确实前进"
        // 与"全程保持支撑"，而不是一个与预算无关的乐观距离。
        EXPECT_GT(report.FinalX, 1.0);
        EXPECT_GT(report.GroundedSteps, 500U);
        EXPECT_GE(report.MinZ, -MetersOf(config.Support.SkinWidth) - 1.0e-6);
        EXPECT_GT(report.Sweeps, 0U);
    }

    TEST(HostBackend, ZeroPowerBudgetCancelsTheActiveChannel)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeContainmentOnlyConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{80.0, 0.0, 0.0}, 0.0)};
        for (std::uint32_t step = 0U; step < 600U; ++step)
        {
            (void)StepDemoHostCharacter(character, config, input);
        }

        // 预算为 0：主动通道被整条撤销，但被动支撑照旧，不应穿地。
        EXPECT_NEAR(Math::DequantizePosition(character.State.PositionX), 0.0, 1.0e-9);
        EXPECT_GE(Math::DequantizePosition(character.State.PositionZ), -MetersOf(config.Support.SkinWidth) - 1.0e-6);
    }

    TEST(HostBackend, ConfigurationIsSelfConsistent)
    {
        const DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};

        EXPECT_EQ(config.Solve.Budget.MassKilograms, StandardMass);
        EXPECT_DOUBLE_EQ(config.Solve.DeltaSeconds, 1.0 / 60.0);
        EXPECT_GT(config.SweepRadiusRaw, 0);
        EXPECT_GT(config.ProbeCount, 0U);
        EXPECT_GT(config.WalkProfile.FMaxNewtons, 0.0);
        EXPECT_GT(config.SprintProfile.FMaxNewtons, config.WalkProfile.FMaxNewtons);
        EXPECT_EQ(config.Pattern.Kind, static_cast<std::uint8_t>(Locomotion::PatternKind::ContactDriven));
    }

    TEST(HostBackend, VelocityAccessorMatchesCanonicalState)
    {
        DemoHostCharacter character{MakeCharacter(RestHeight)};
        CanonicalStateSpec spec{};
        spec.PositionZ = RestHeight;
        spec.Velocity = Physics::VelocityVector{2.0, 0.0, 0.0};
        spec.MassKilograms = StandardMass;
        character.State = MakeCanonicalState(spec);

        const Physics::VelocityVector velocity{GetDemoHostVelocity(character)};
        // 速率是 Q0.15 方向重建的结果，误差按速率量子而非方向量子计算。
        EXPECT_NEAR(velocity.X, 2.0, 1.0e-4);
        EXPECT_DOUBLE_EQ(velocity.Y, 0.0);
        EXPECT_DOUBLE_EQ(velocity.Z, 0.0);
    }
}  // namespace Cbl::Tests
