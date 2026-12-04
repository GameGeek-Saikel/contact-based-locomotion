// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundFollowTest.cpp
 * @brief 身体地面跟随（坡面 / 台阶）的端到端回归。
 *
 * 这一层是**位移**的正确性门禁，不是动画门禁：它锁的是"角色在坡上与台阶上到底走不走得动"。
 *
 * 口径（2026-11 起的模型）：身体竖向 = 实测支撑面，**逐 tick 精确落位**，不低通、不限速。
 *   * 坡面：单 tick 坡升 = v·dt·tanθ，任何速度都直接贴；
 *   * 踏面：一级 0.15–0.30 m，同帧落位；落差超出 ±@c ProbeUp 才算离地；
 *   * 离地后按重力下落，落地那一帧按"一 tick 的下落量"对齐。
 * 身体的竖向因此是地形的一个**精确分段函数**（坡面连续、踏面离散）；连续由动画层的显示根
 * 吸收（见 `Test/Animation/FootGroundingTest.cpp` 与 `--fused-terrain-probe` 的可见高度）。
 *
 * 已经修掉的两个位移层缺陷（下面的用例是它们的回归）：
 *
 *   * 胶囊底部球面决定高度：32° 坡上球面切点比中线高 5.4 cm，"推开 → 重力拉回"形成
 *     6–7 cm、约 8 Hz 的极限环；水平剩余量每 tick 被投影掉 sin²θ，400 tick 只走 2.3 m。
 *     0.18 m 楼梯上球面在踢面棱前 0.275 m 就接触，身体被挤在棱上沿踢面横向滑走。
 *   * 给**身体**加低通（旧 120 ms 跟随）：走路时坡升 1.1 cm/tick 落在直贴带内看不出问题，
 *     冲刺时 32° 坡升 5.7 cm/tick 超出按走路标定的 4 cm 带宽 ⇒ 身体一路沉进坡面 0.25 m，
 *     包含层再把可站立面判成陡坡、抬步判据把下一级踢面量成墙，身体上下抖 0.16 m。
 *
 * 用例用**包含层单胶囊**驱动：不含接触，因此不依赖牵引求解，只测位移层本身。
 *   * @ref Cbl::Tests::WalkReport 的 `Walk` 用恒定水平速度，测"水平输入下地形把法向吃掉多少"；
 *   * `WalkTangent` 用恒定**沿坡速率**，测规范 §9.4 的法向 / 切向分解：法向吸收、切向只被
 *     重力改变、抬升功进账本。
 */

#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace HostGeometry = Cbl::Host::Geometry;

    using Host::Backend::DemoContactProbe;
    using Host::Backend::DemoGroundRegion;
    using Host::Backend::DemoHostCharacter;
    using Host::Backend::DemoHostCharacterConfig;
    using Host::Backend::DemoStepInput;
    using Host::Backend::DemoStepResult;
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
        constexpr double StandardGravity{9.80665};
        constexpr double DeltaSeconds{1.0 / 60.0};
        /** 包含层胶囊：半径 0.30 m、半高 0.55 m ⇒ 下包络 = 状态位置 − 0.85 m（与 Demo stand 同口径）。 */
        constexpr double CapsuleRadiusMeters{0.30};
        constexpr double CapsuleHalfHeightMeters{0.55};
        constexpr double CapsuleBottomOffsetMeters{CapsuleRadiusMeters + CapsuleHalfHeightMeters};
        /** 平地与斜坡共用的地面半边长。 */
        constexpr std::int64_t GroundHalfRaw{RawMeters(20)};
        /** 斜坡起点；走路测试从这个 x 之前起跑，保证先站到地上再上坡。 */
        constexpr double RampStartX{1.0};

        /** @return 1/2^24 m 的原始值换算成米。 */
        [[nodiscard]] double MetersOf(std::int64_t InRaw) noexcept
        {
            return Contacts::DequantizeContactPosition(InRaw);
        }

        /** @return 覆盖 [-h, h]^2、顶面 z = 0 的地面分区。 */
        [[nodiscard]] DemoGroundRegion MakeFlatRegion() noexcept
        {
            DemoGroundRegion region{};
            region.MinX = -GroundHalfRaw;
            region.MaxX = GroundHalfRaw;
            region.MinY = -GroundHalfRaw;
            region.MaxY = GroundHalfRaw;
            region.Height = 0;
            region.Material = 0U;
            region.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            return region;
        }

        /**
         * @brief 地面跟随测试的配置：**一个**包含层胶囊（@c Containment ⇒ 不写接触）。
         *
         * 不含接触通道是刻意的：本套件测的是位移层，用恒定水平速度驱动，牵引求解不参与。
         */
        [[nodiscard]] DemoHostCharacterConfig MakeConfig(bool InGroundFollow) noexcept
        {
            DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
            config.ProbeCount = 1U;
            config.Probes[0] = DemoContactProbe{};
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::Containment;
            config.Probes[0].Kind = Contacts::ContactKind::Hip;
            config.Probes[0].Shape = Contacts::ShapeKind::Capsule;
            config.Probes[0].RadiusRaw = RawLength(3, 10);
            config.Probes[0].CapsuleHalfHeightRaw = RawLength(55, 100);
            config.Probes[0].BoneNode = -1;
            config.Probes[0].Offset = KernelRaw3{0, 0, 0};
            // 内核抬步与地面吸附必须同高：0.30 m 覆盖课程地形的一级台阶（0.18–0.20 m）并留余量。
            config.Support.MaxStepHeight = static_cast<std::uint32_t>(RawLength(3, 10));
            config.Ground.Enabled = InGroundFollow;
            return config;
        }

        /** @return 站在世界地面上的角色（包含组下包络在 z = 0）。 */
        [[nodiscard]] DemoHostCharacter MakeCharacter(double InFootPlaneZ, double InX = 0.0) noexcept
        {
            DemoHostCharacter character{};
            CanonicalStateSpec spec{};
            spec.PositionX = InX;
            spec.PositionY = 0.0;
            spec.PositionZ = InFootPlaneZ + CapsuleBottomOffsetMeters;
            spec.MassKilograms = StandardMass;
            character.State = MakeCanonicalState(spec);
            return character;
        }

        /** 追加一段斜面：顶面法线朝上、沿 +X 上升。 */
        void AddRamp(ReferenceWorld& InOutWorld, double InStartX, double InEndX, double InAngleDegrees) noexcept
        {
            const double radians{InAngleDegrees * 3.14159265358979323846 / 180.0};
            const std::int64_t y0{-RawMeters(3)};
            const std::int64_t y1{RawMeters(3)};
            const std::int64_t x0{RawLength(static_cast<std::int64_t>(std::llround(InStartX * 1000.0)), 1000)};
            const std::int64_t x1{RawLength(static_cast<std::int64_t>(std::llround(InEndX * 1000.0)), 1000)};
            const std::int64_t top{RawLength(
                static_cast<std::int64_t>(std::llround((InEndX - InStartX) * std::tan(radians) * 1000.0)), 1000)};
            const std::uint32_t mesh{AddMesh(InOutWorld,
                                             InOutWorld.BoxCount + 1U,
                                             static_cast<std::uint16_t>(0),
                                             static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
            ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
            const KernelRaw3 a{x0, y0, 0};
            const KernelRaw3 b{x1, y0, top};
            const KernelRaw3 c{x1, y1, top};
            const KernelRaw3 d{x0, y1, 0};
            // 顶点序决定法线：三角形 (a,b,c) 与 (a,c,d) 的叉积都指向 (-sinθ, 0, cosθ)。
            EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, b, c));
            EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, c, d));
        }

        /**
         * @brief 追加一段**任意坡度**的斜面：从 `(InStartX, InStartZ)` 到 `(InEndX, InEndZ)`，沿 ±Z 展开。
         *
         * 与 @ref AddRamp 的区别是端点高度由调用方给出，因此可以拼出下坡与屋脊；三角形绕序按高度差的
         * 符号选择，保证法线始终朝上（绕序反了面就变成"从下面顶"）。
         */
        void AddSlopeSegment(
            ReferenceWorld& InOutWorld, double InStartX, double InStartZ, double InEndX, double InEndZ) noexcept
        {
            const auto ToRawX = [](double InMeters) noexcept
            { return RawLength(static_cast<std::int64_t>(std::llround(InMeters * 1000.0)), 1000); };
            const std::int64_t y0{-RawMeters(3)};
            const std::int64_t y1{RawMeters(3)};
            const KernelRaw3 a{ToRawX(InStartX), y0, ToRawX(InStartZ)};
            const KernelRaw3 b{ToRawX(InEndX), y0, ToRawX(InEndZ)};
            const KernelRaw3 c{ToRawX(InEndX), y1, ToRawX(InEndZ)};
            const KernelRaw3 d{ToRawX(InStartX), y1, ToRawX(InStartZ)};
            const std::uint32_t mesh{AddMesh(InOutWorld,
                                             InOutWorld.BoxCount + 1U,
                                             static_cast<std::uint16_t>(0),
                                             static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
            ASSERT_LT(mesh, HostGeometry::MaxGeometryMeshes);
            if (InEndZ >= InStartZ)
            {
                EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, b, c));
                EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, c, d));
            }
            else
            {
                EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, c, b));
                EXPECT_TRUE(AddMeshTriangle(InOutWorld, mesh, a, d, c));
            }
        }

        /** @brief 一次脚本化直行的逐 tick 采样。 */
        struct WalkReport
        {
            std::array<double, 4096> Height{};
            std::array<double, 4096> X{};
            std::array<std::uint8_t, 4096> Grounded{};
            std::uint32_t Count{0U};
            std::uint32_t GroundedTicks{0U};
            double PeakHeight{std::numeric_limits<double>::lowest()};
            double MaxRisePerTick{0.0};
            double MaxDropPerTick{0.0};
            /** 沿 +X 的单 tick 位移里，低于 0.5 × 期望值的 tick 数（"卡住"）。 */
            std::uint32_t StalledTicks{0U};
            /** 本段最大的支撑冲量（kg·m/s）与它吸收的法向速度（m/s）。 */
            float MaxSupportImpulse{0.0F};
            float MaxAbsorbedNormalMps{0.0F};
            /** 有支撑冲量的 tick 数（法向速度被吸收的那些帧）。 */
            std::uint32_t SupportImpulseTicks{0U};
            /** 地面跟随把身体抬升所做的势能功之和（J）与单步最大值。 */
            double LiftWorkJoules{0.0};
            double MaxLiftWorkJoules{0.0};
            /** 切向驱动时，单步切向速度的**增益**最大值与重力造成的损失均值（m/s）。 */
            double MaxTangentialGainMps{0.0};
            double MeanTangentialLossMps{0.0};
        };

        /**
         * @brief 以恒定水平速度沿 +X 走 @p InTicks 个物理步，记录高度 / 位置 / 接地。
         *
         * 只写水平速度（竖直分量保留），因此地面跟随的竖直速度清零仍然生效。
         */
        [[nodiscard]] WalkReport Walk(const ReferenceWorld& InWorld,
                                      DemoHostCharacter& InOutCharacter,
                                      const DemoHostCharacterConfig& InConfig,
                                      double InSpeedMps,
                                      std::uint32_t InTicks) noexcept
        {
            WalkReport report{};
            DemoStepInput input{};
            input.World = InWorld;
            input.ProbeOffsetCount = 0U;
            const double expectedStep{InSpeedMps * DeltaSeconds};
            double previousX{Math::DequantizePosition(InOutCharacter.State.PositionX)};
            double previousHeight{0.0};
            for (std::uint32_t tick{0U}; (tick < InTicks) && (tick < report.Height.size()); ++tick)
            {
                const Physics::VelocityVector current{Physics::GetVelocity(InOutCharacter.State)};
                InOutCharacter.State =
                    Physics::SetVelocity(InOutCharacter.State, Physics::VelocityVector{InSpeedMps, 0.0, current.Z});
                InOutCharacter.Working.VelocityResidualX = 0.0;
                InOutCharacter.Working.VelocityResidualY = 0.0;
                const DemoStepResult result{StepDemoHostCharacter(InOutCharacter, InConfig, input)};
                const double x{Math::DequantizePosition(InOutCharacter.State.PositionX)};
                const double height{Math::DequantizePosition(InOutCharacter.State.PositionZ) -
                                    CapsuleBottomOffsetMeters};
                report.Height[report.Count] = height;
                report.X[report.Count] = x;
                report.Grounded[report.Count] = result.Ground.Grounded;
                if (result.Ground.SupportImpulseNewtonSeconds > 0.0F)
                {
                    ++report.SupportImpulseTicks;
                }
                report.MaxSupportImpulse =
                    std::max(report.MaxSupportImpulse, result.Ground.SupportImpulseNewtonSeconds);
                report.MaxAbsorbedNormalMps = std::max(report.MaxAbsorbedNormalMps, result.Ground.AbsorbedNormalMps);
                report.LiftWorkJoules += static_cast<double>(result.Ground.SupportLiftWorkJoules);
                report.MaxLiftWorkJoules =
                    std::max(report.MaxLiftWorkJoules, static_cast<double>(result.Ground.SupportLiftWorkJoules));
                report.PeakHeight = std::max(report.PeakHeight, height);
                if (result.Ground.Grounded != 0U)
                {
                    ++report.GroundedTicks;
                }
                if (report.Count > 0U)
                {
                    report.MaxRisePerTick = std::max(report.MaxRisePerTick, height - previousHeight);
                    report.MaxDropPerTick = std::max(report.MaxDropPerTick, previousHeight - height);
                    if ((x - previousX) < (0.5 * expectedStep))
                    {
                        ++report.StalledTicks;
                    }
                }
                previousHeight = height;
                previousX = x;
                ++report.Count;
            }
            return report;
        }

        /**
         * @brief 以恒定**沿坡速率**驱动：每 tick 把速度写成切平面方向 `t = (n_z, 0, -n_x)`。
         *
         * 与 @ref Walk 的区别是速度不再水平：法向投影因此是**无损**的（v·n = 0），
         * 唯一改变切向速度的是重力沿坡分量 `g·sinθ·dt`。用来区分"法向约束"与
         * "切向被偷偷归一化"这两种行为。
         */
        [[nodiscard]] WalkReport WalkTangent(const ReferenceWorld& InWorld,
                                             DemoHostCharacter& InOutCharacter,
                                             const DemoHostCharacterConfig& InConfig,
                                             double InSpeedMps,
                                             double InNormalX,
                                             double InNormalZ,
                                             std::uint32_t InTicks) noexcept
        {
            WalkReport report{};
            DemoStepInput input{};
            input.World = InWorld;
            input.ProbeOffsetCount = 0U;
            const double tangentX{InNormalZ};
            const double tangentZ{-InNormalX};
            const double expectedStep{InSpeedMps * tangentX * DeltaSeconds};
            double previousX{Math::DequantizePosition(InOutCharacter.State.PositionX)};
            double previousHeight{0.0};
            double totalLoss{0.0};
            for (std::uint32_t tick{0U}; (tick < InTicks) && (tick < report.Height.size()); ++tick)
            {
                InOutCharacter.State = Physics::SetVelocity(
                    InOutCharacter.State, Physics::VelocityVector{InSpeedMps * tangentX, 0.0, InSpeedMps * tangentZ});
                InOutCharacter.Working.VelocityResidualX = 0.0;
                InOutCharacter.Working.VelocityResidualY = 0.0;
                const DemoStepResult result{StepDemoHostCharacter(InOutCharacter, InConfig, input)};
                const Physics::VelocityVector after{Physics::GetVelocity(InOutCharacter.State)};
                const double tangentSpeedAfter{(after.X * tangentX) + (after.Z * tangentZ)};
                const double loss{InSpeedMps - tangentSpeedAfter};
                report.MaxTangentialGainMps = std::max(report.MaxTangentialGainMps, -loss);
                totalLoss += loss;
                const double x{Math::DequantizePosition(InOutCharacter.State.PositionX)};
                const double height{Math::DequantizePosition(InOutCharacter.State.PositionZ) -
                                    CapsuleBottomOffsetMeters};
                report.Height[report.Count] = height;
                report.X[report.Count] = x;
                report.Grounded[report.Count] = result.Ground.Grounded;
                if (result.Ground.SupportImpulseNewtonSeconds > 0.0F)
                {
                    ++report.SupportImpulseTicks;
                }
                report.MaxSupportImpulse =
                    std::max(report.MaxSupportImpulse, result.Ground.SupportImpulseNewtonSeconds);
                report.MaxAbsorbedNormalMps = std::max(report.MaxAbsorbedNormalMps, result.Ground.AbsorbedNormalMps);
                report.LiftWorkJoules += static_cast<double>(result.Ground.SupportLiftWorkJoules);
                report.MaxLiftWorkJoules =
                    std::max(report.MaxLiftWorkJoules, static_cast<double>(result.Ground.SupportLiftWorkJoules));
                report.PeakHeight = std::max(report.PeakHeight, height);
                if (result.Ground.Grounded != 0U)
                {
                    ++report.GroundedTicks;
                }
                if (report.Count > 0U)
                {
                    report.MaxRisePerTick = std::max(report.MaxRisePerTick, height - previousHeight);
                    report.MaxDropPerTick = std::max(report.MaxDropPerTick, previousHeight - height);
                    if ((x - previousX) < (0.5 * expectedStep))
                    {
                        ++report.StalledTicks;
                    }
                }
                previousHeight = height;
                previousX = x;
                ++report.Count;
            }
            report.MeanTangentialLossMps = (report.Count > 0U) ? (totalLoss / static_cast<double>(report.Count)) : 0.0;
            return report;
        }
    }  // namespace

    // 平地上地面跟随不改变任何竖直行为：包络就停在 0，水平位移与关闭时逐 tick 一致。
    // 这条锁住"新层不能顺手改掉已经验收过的平地手感"。
    TEST(HostBackend, GroundFollowKeepsFlatGroundUntouched)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};

        DemoHostCharacter withFollow{MakeCharacter(0.0)};
        DemoHostCharacter without{MakeCharacter(0.0)};
        const DemoHostCharacterConfig followConfig{MakeConfig(true)};
        const DemoHostCharacterConfig plainConfig{MakeConfig(false)};
        const WalkReport followWalk{Walk(world, withFollow, followConfig, 1.0, 180U)};
        const WalkReport plainWalk{Walk(world, without, plainConfig, 1.0, 180U)};

        ASSERT_EQ(followWalk.Count, plainWalk.Count);
        EXPECT_EQ(followWalk.StalledTicks, 0U);
        for (std::uint32_t tick{0U}; tick < followWalk.Count; ++tick)
        {
            // 平地：下包络逐位停在 0（位置量子 1/4096 m，容许一个量子的差）。
            EXPECT_NEAR(followWalk.Height[tick], 0.0, 1.0e-3) << "tick " << tick;
            EXPECT_NEAR(followWalk.X[tick], plainWalk.X[tick], 1.0e-3) << "tick " << tick;
        }
    }

    // 坡面：身体高度跟着坡度走（不是被胶囊球面抬起），水平位移不再被法线投影吃掉。
    // 修复前 32° 坡 400 tick 只走 2.3 m 且高度在 ±3 cm 之间来回跳。
    TEST(HostBackend, GroundFollowTracksSlopeHeightWithoutHopping)
    {
        constexpr double AngleDegrees{32.0};
        constexpr double Rise{};
        (void)Rise;
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, RampStartX, 5.0, AngleDegrees);

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        constexpr double SpeedMps{1.0};
        constexpr std::uint32_t Ticks{240U};
        const WalkReport report{Walk(world, character, config, SpeedMps, Ticks)};

        const double slope{std::tan(AngleDegrees * 3.14159265358979323846 / 180.0)};
        const double idealRisePerTick{SpeedMps * DeltaSeconds * slope};

        // 1) 走完全程：水平位移 ≈ 速度 × 时间（坡面不再吃掉 sin²θ 的水平分量）。
        const double expectedDistance{SpeedMps * DeltaSeconds * static_cast<double>(Ticks)};
        EXPECT_NEAR(report.X[report.Count - 1U], expectedDistance, 0.02 * expectedDistance);
        EXPECT_EQ(report.StalledTicks, 0U);

        // 2) 高度贴合坡面：脚底平面 = (x − 起点) × tanθ（平地段为 0）。
        double maxHeightError{0.0};
        double maxRise{0.0};
        for (std::uint32_t tick{0U}; tick < report.Count; ++tick)
        {
            const double surface{(report.X[tick] > RampStartX) ? ((report.X[tick] - RampStartX) * slope) : 0.0};
            maxHeightError = std::max(maxHeightError, std::fabs(report.Height[tick] - surface));
            maxRise = std::max(maxRise, report.Height[tick] - ((tick > 0U) ? report.Height[tick - 1U] : 0.0));
        }
        EXPECT_LE(maxHeightError, 0.010) << "坡面高度误差";

        // 3) 不跳：单 tick 抬升不许超过理想坡升的 50%（修复前是 6–7 cm 的极限环，理想值 1.1 cm）。
        EXPECT_LE(maxRise, 1.5 * idealRisePerTick) << "坡面单 tick 抬升";

        // 4) 全程站在地上（吸附每 tick 成立）。
        EXPECT_EQ(report.GroundedTicks, report.Count);
    }

    // 台阶：0.18 m 一级、0.35 m 踏面。修复前角色被踢面棱挤住（300 tick 原地不动）。
    TEST(HostBackend, GroundFollowClimbsSteps)
    {
        constexpr double RiseMeters{0.18};
        constexpr double TreadMeters{0.35};
        constexpr std::int32_t StepCount{4};
        constexpr std::int64_t StartX{RawMeters(1)};

        const DemoGroundRegion region{MakeFlatRegion()};
        std::vector<Host::Backend::DemoWorldBox> steps{};
        for (std::int32_t step{0}; step < StepCount; ++step)
        {
            Host::Backend::DemoWorldBox box{};
            box.Min =
                KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step) * 35, 100), -RawMeters(3), -RawMeters(1)};
            box.Max = KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step + 1) * 35, 100),
                                 RawMeters(3),
                                 RawLength(static_cast<std::int64_t>(step + 1) * 18, 100)};
            box.Material = 0U;
            box.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            steps.push_back(box);
        }
        // 顶端接一块平台：没有它，角色走完最后一级就落回地面，"落脚高度"断言会拿 0 去比 0.72。
        {
            Host::Backend::DemoWorldBox landing{};
            landing.Min = KernelRaw3{
                StartX + RawLength(static_cast<std::int64_t>(StepCount) * 35, 100), -RawMeters(3), -RawMeters(1)};
            landing.Max =
                KernelRaw3{RawMeters(8), RawMeters(3), RawLength(static_cast<std::int64_t>(StepCount) * 18, 100)};
            landing.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            steps.push_back(landing);
        }
        const ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U, steps.data(), steps.size())};

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, 1.0, 300U)};

        // 必须越过第一级：修复前卡在 x ≈ 起点 − 0.275 m 处。
        const double finalX{report.X[report.Count - 1U]};
        EXPECT_GT(finalX, RampStartX + (TreadMeters * 2.0));
        // 允许个别 tick 停在踢面棱上（一级台阶的接触几何有一帧的过渡），但不能"整体卡住"。
        EXPECT_LE(report.StalledTicks, 2U);

        // 每处落脚都在对应踏面上，且单 tick 抬升不超过一级台阶 + 1 cm。
        // 期望值按"身体中心 + 探针半径"取：地面探针是半径 2 cm 的球，踢面棱在一级台阶内会被提前命中，
        // 抬升因此比中心越过踢面早约一个探针半径。
        const auto ExpectedLevelHeight = [](double InX) noexcept
        {
            const double local{(InX - RampStartX) / TreadMeters};
            const double level{std::floor(local) + 1.0};
            return (level < 1.0) ? 0.0 : (std::min(level, static_cast<double>(StepCount)) * RiseMeters);
        };
        // 身体高度是地形的**精确分段函数**：落在哪一级踏面上就停在哪一级，中间没有过渡高度。
        // 探针是半径 2 cm 的球，踢面棱会被提前命中，因此比"中心越过踢面"早约一个探针半径升起来；
        // 这个提前量是吸附的正常行为（脚也按同一个面落位），误差窗口取 5 cm。
        std::uint32_t offLevelTicks{0U};
        double maxLevelError{0.0};
        for (std::uint32_t tick{0U}; tick < report.Count; ++tick)
        {
            // 探针是半径 2 cm 的球，身体会比中心越过踢面早约一个半径升起；因此允许它取
            // "中心所在的那一级"或"前缘那一级"（只差一个探针半径的水平偏移）。
            const double current{ExpectedLevelHeight(report.X[tick])};
            const double ahead{ExpectedLevelHeight(report.X[tick] + 0.03)};
            const double error{
                std::min(std::fabs(report.Height[tick] - current), std::fabs(report.Height[tick] - ahead))};
            maxLevelError = std::max(maxLevelError, error);
            if (error > 0.05)
            {
                ++offLevelTicks;
            }
        }
        EXPECT_LE(offLevelTicks, report.Count / 50U) << "台阶落脚高度";
        EXPECT_LE(maxLevelError, 0.05) << "身体高度必须等于脚下那一级踏面";
        // 身体竖向**允许**一级一跳（一级 0.18 m/0.0167 s = 10.8 m/s）：连续性由动画层的显示根
        // 吸收（--fused-terrain-probe 的 maxVis），位移层在这里只保证"不超过一级"。
        EXPECT_LE(report.MaxRisePerTick, RiseMeters + 0.01) << "单 tick 抬升";
        // 顶端必须真的站上最后一级平台。
        EXPECT_NEAR(report.Height[report.Count - 1U], static_cast<double>(StepCount) * RiseMeters, 0.01);
        EXPECT_GT(report.GroundedTicks, report.Count / 2U);
        // 上台阶的势能功必须进账本：W = m·g·ΣΔh（4 级 × 0.18 m）。
        const double expectedLiftWork{StandardMass * StandardGravity * static_cast<double>(StepCount) * RiseMeters};
        EXPECT_NEAR(report.LiftWorkJoules, expectedLiftWork, 0.05 * expectedLiftWork) << "上台阶抬升功";
    }

    // 从坡面**下方**接近可站立坡面：顶面法线朝上，但脚底在坡面下方时它是实体内部，不是
    // "可以踩上去的地面"。旧实现放行后角色会钻进坡体、卡在实体里持续滑步/穿模
    // （录屏 anim-lab-recording-20261116-194758 的坡侧段）。
    TEST(HostBackend, GroundFollowBlocksRampFromBelow)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, 1.0, 5.0, 32.0);

        // 从坡面下方起步（x=2 的坡高 ≈0.62 m，远高于台阶窗口）；水平走 +X 不应穿过坡面。
        DemoHostCharacter character{MakeCharacter(0.0, 2.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, 1.0, 240U)};

        EXPECT_LT(report.X[report.Count - 1U], 3.0) << "不得从下方穿过可站立坡面";
        EXPECT_LT(report.Height[report.Count - 1U], 0.05) << "被挡住时仍站在地面，不该被坡面抬起";
    }

    // 陡坡（> 可站立角）仍然把角色挡在坡脚：可站立面判据不能把 50° 坡也放过。
    TEST(HostBackend, GroundFollowBlocksUnwalkableSlope)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, RampStartX, 4.0, 50.0);

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, 1.0, 240U)};

        // 停在坡脚附近（胶囊半径 0.30 m 以内），高度不起坡。
        EXPECT_LT(report.X[report.Count - 1U], RampStartX + 0.35);
        EXPECT_LT(report.Height[report.Count - 1U], 0.02);
    }

    // 台沿：1.2 m 落差必须**真的落下去**（重力 + 逐 tick 位移），不是一次瞬移；落地后继续站在地上。
    // 吸附只负责"一 tick 的下落量"以内的对齐，深过它的落差交给重力——否则走出台沿等于瞬移。
    TEST(HostBackend, GroundFollowFallsOffALedgeUnderGravity)
    {
        constexpr std::int64_t PlatformTopRaw{RawLength(6, 5)};  // 1.2 m
        const DemoGroundRegion region{MakeFlatRegion()};
        std::vector<Host::Backend::DemoWorldBox> boxes{};
        Host::Backend::DemoWorldBox platform{};
        platform.Min = KernelRaw3{RawMeters(1), -RawMeters(3), -RawMeters(1)};
        platform.Max = KernelRaw3{RawMeters(3), RawMeters(3), PlatformTopRaw};
        platform.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
        boxes.push_back(platform);
        const ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U, boxes.data(), boxes.size())};

        // 站在台面上（x = 2.0），沿 +X 走出远边（x = 3.0）。
        DemoHostCharacter character{MakeCharacter(MetersOf(PlatformTopRaw), 2.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, 1.0, 240U)};

        // 走出去之前必须**站在台面上**：吸附把身体放在 1.2 m，而不是掉到地面。
        std::uint32_t platformTicks{0U};
        for (std::uint32_t tick{0U}; tick < report.Count; ++tick)
        {
            if (report.X[tick] < 2.9)
            {
                EXPECT_NEAR(report.Height[tick], MetersOf(PlatformTopRaw), 0.02) << "tick " << tick;
                ++platformTicks;
            }
        }
        EXPECT_GT(platformTicks, 50U);

        // 下落是多 tick 的自由落体：1.2 m 从静止落下要 0.50 s（30 tick），单 tick 位移受重力积分限制。
        // 落地那一帧是对齐到面（位移 = 本 tick 下落量 + 剩余距离），因此上界取"末速 × dt + 吸附容差"。
        EXPECT_LE(report.MaxDropPerTick, 0.11) << "单 tick 下落";
        EXPECT_GE(report.MaxDropPerTick, 0.05) << "不能是瞬移下落（应当多 tick 落下）";
        // 最终落回地面并保持接地。
        EXPECT_NEAR(report.Height[report.Count - 1U], 0.0, 0.01);
        EXPECT_EQ(report.Grounded[report.Count - 1U], 1U);
    }

    // 冲刺上坡：32°、5.5 m/s 时单 tick 坡升 5.7 cm，**必须**逐 tick 精确跟随。
    // 旧实现给身体加 120 ms 低通（直贴带 ±4 cm 按走路标定），冲刺时每 tick 都走进低通分支：
    // 身体一路沉进坡面 0.25 m，包含层把可站立面判成陡坡、抬步判据把下一级踢面量成墙，
    // 高度上下抖 0.16 m，水平位移也被包含层吃掉。
    TEST(HostBackend, GroundFollowTracksSlopeAtSprintSpeed)
    {
        constexpr double AngleDegrees{32.0};
        constexpr double SpeedMps{5.5};
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, RampStartX, 12.0, AngleDegrees);

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, SpeedMps, 90U)};

        const double slope{std::tan(AngleDegrees * 3.14159265358979323846 / 180.0)};
        double maxHeightError{0.0};
        double maxRise{0.0};
        double maxDrop{0.0};
        for (std::uint32_t tick{0U}; tick < report.Count; ++tick)
        {
            const double surface{(report.X[tick] > RampStartX) ? ((report.X[tick] - RampStartX) * slope) : 0.0};
            maxHeightError = std::max(maxHeightError, std::fabs(report.Height[tick] - surface));
            if (tick > 0U)
            {
                maxRise = std::max(maxRise, report.Height[tick] - report.Height[tick - 1U]);
                maxDrop = std::max(maxDrop, report.Height[tick - 1U] - report.Height[tick]);
            }
        }
        // 身高必须始终落在坡面上（旧实现下沉到 -0.25 m 后才被包含层弹回）。
        EXPECT_LE(maxHeightError, 0.01) << "冲刺坡面高度误差";
        // 每 tick 抬升 = 理想坡升；上下抖动会把这个数顶到坡升的数倍。
        const double idealRise{SpeedMps * DeltaSeconds * slope};
        EXPECT_LE(maxRise, 1.15 * idealRise) << "冲刺坡面单 tick 抬升";
        EXPECT_LE(maxDrop, 0.005) << "上坡不该出现下落";
        // 全程站在地上、水平位移不被法线投影吃掉。
        EXPECT_EQ(report.GroundedTicks, report.Count);
        EXPECT_EQ(report.StalledTicks, 0U);
    }

    // 冲刺下坡：与上坡同一条坡的下降段。身体必须贴着坡面下降（不悬空、不追不上地面）。
    TEST(HostBackend, GroundFollowTracksDownhillAtSprintSpeed)
    {
        constexpr double AngleDegrees{32.0};
        constexpr double SpeedMps{5.5};
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        // 从 (RampStartX, 0) 升到 (RampStartX + 4, 4·tanθ)，再从那里降回来。
        AddSlopeSegment(world, RampStartX, 0.0, RampStartX + 4.0, 4.0 * std::tan(AngleDegrees * 0.0174532925));
        AddSlopeSegment(world, RampStartX + 4.0, 4.0 * std::tan(AngleDegrees * 0.0174532925), RampStartX + 8.0, 0.0);

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, SpeedMps, 120U)};

        const double slope{std::tan(AngleDegrees * 3.14159265358979323846 / 180.0)};
        const double peak{4.0 * slope};
        double maxHeightError{0.0};
        double maxDrop{0.0};
        for (std::uint32_t tick{0U}; tick < report.Count; ++tick)
        {
            const double local{report.X[tick] - RampStartX};
            double surface{0.0};
            if ((local > 0.0) && (local <= 4.0))
            {
                surface = local * slope;
            }
            else if ((local > 4.0) && (local <= 8.0))
            {
                surface = peak - ((local - 4.0) * slope);
            }
            maxHeightError = std::max(maxHeightError, std::fabs(report.Height[tick] - surface));
            if (tick > 0U)
            {
                maxDrop = std::max(maxDrop, report.Height[tick - 1U] - report.Height[tick]);
            }
        }
        EXPECT_LE(maxHeightError, 0.01) << "冲刺下坡高度误差";
        // 每 tick 下降 = 理想坡降（5.7 cm）；悬空会让它变成"先不动、再掉一大段"。
        const double idealDrop{SpeedMps * DeltaSeconds * slope};
        EXPECT_LE(maxDrop, 1.15 * idealDrop) << "冲刺下坡单 tick 下落";
        EXPECT_EQ(report.GroundedTicks, report.Count);
    }

    /**
     * @brief 支撑冲量：上坡 / 下坡 / 平地都沿支撑面法线吸收，切向动量保留。
     *
     * 规范 §9.4.1 的接触法则是 `J_n = N_k·dt + m·max(0, −v_n)`，沿**支撑面法线**作用。旧口径清零的
     * 是**竖直**分量：沿坡向的动量被一起削掉（下坡 32° 实测行程只有 5.17 m），落地入射动量也被
     * 静默删除。本用例走屋脊（上坡 4 m + 下坡 4 m），锁下坡的 `J_n` 与切向动量；
     * 上坡的法向 / 切向分解另见 `SupportImpulseSeparatesNormalAndTangentOnUphill`。
     */
    TEST(HostBackend, SupportImpulseKeepsDownhillMomentum)
    {
        constexpr double AngleDegrees{32.0};
        constexpr double SpeedMps{1.07};
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        const double rise{4.0 * std::tan(AngleDegrees * 0.0174532925)};
        AddSlopeSegment(world, RampStartX, 0.0, RampStartX + 4.0, rise);
        AddSlopeSegment(world, RampStartX + 4.0, rise, RampStartX + 8.0, 0.0);

        DemoHostCharacter impulsive{MakeCharacter(0.0)};
        DemoHostCharacter snapping{MakeCharacter(0.0)};
        DemoHostCharacterConfig impulseConfig{MakeConfig(true)};
        DemoHostCharacterConfig snapConfig{MakeConfig(true)};
        impulseConfig.Ground.ProjectSupportNormal = true;
        snapConfig.Ground.ProjectSupportNormal = false;
        const WalkReport withImpulse{Walk(world, impulsive, impulseConfig, SpeedMps, 420U)};
        const WalkReport withSnap{Walk(world, snapping, snapConfig, SpeedMps, 420U)};

        // 屋脊之后的下坡段把法向速度吸收成冲量（不是静默删掉竖直速度）。
        EXPECT_GT(withImpulse.MaxSupportImpulse, 0.0F) << "下坡必须有支撑冲量";
        EXPECT_GT(withImpulse.MaxAbsorbedNormalMps, 0.0F) << "支撑冲量必须吸收法向速度";
        EXPECT_GT(withImpulse.SupportImpulseTicks, 0U);
        // 本套件用**恒速**水平驱动（不含驱动/摩擦求解），因此这里只锁"竖直动量"这一半：下坡不再
        // 逐 tick 删掉竖直速度，身体真的按重力下降。切向动量保留带来的行程收益在整机门禁里
        // （`--fused-terrain-probe`：32° 下坡 5.17 → 5.96 m）。
        EXPECT_GE(withImpulse.MaxDropPerTick, withSnap.MaxDropPerTick) << "下坡不该被竖直清速拖住";
        const double impulseX{withImpulse.X[withImpulse.Count - 1U]};
        const double snapX{withSnap.X[withSnap.Count - 1U]};
        EXPECT_NEAR(impulseX, snapX, 0.05) << "高度约束不变，水平进度不该被冲量口径改变";
        // 高度仍然贴着地形：冲量口径不放松"身体贴地"这条。
        const double slope{std::tan(AngleDegrees * 3.14159265358979323846 / 180.0)};
        double maxHeightError{0.0};
        for (std::uint32_t tick{0U}; tick < withImpulse.Count; ++tick)
        {
            const double local{withImpulse.X[tick] - RampStartX};
            double surface{0.0};
            if ((local > 0.0) && (local <= 4.0))
            {
                surface = local * slope;
            }
            else if ((local > 4.0) && (local <= 8.0))
            {
                surface = rise - ((local - 4.0) * slope);
            }
            maxHeightError = std::max(maxHeightError, std::fabs(withImpulse.Height[tick] - surface));
        }
        EXPECT_LE(maxHeightError, 0.02) << "冲量口径下的坡面高度误差";
    }

    /**
     * @brief 上坡的法向 / 切向分解：法向吸收，切向只被重力改变，不被约束归一化。
     *
     * 规范 §9.4.1：沿支撑面法线吸收 `m·max(0, −v_n)`，切向速度原样保留。旧实现上坡仍走
     * `v_z = 0`（水平进度 = 平地速度），并曾用 maintain-speed 把切向速率归一化回入射值——
     * 那等于支撑面凭空做切向功。本用例用**沿坡速率**驱动，锁三件事：
     *
     * 1. 水平进度 = 沿坡速率 × cosθ（不是平地速率）；
     * 2. 单步切向损失 = g·sinθ·dt（只有重力），没有任何归一化增益；
     * 3. 抬升功 = m·g·Δh（地面跟随的运动学抬升必须进账本）。
     */
    TEST(HostBackend, SupportImpulseSeparatesNormalAndTangentOnUphill)
    {
        constexpr double AngleDegrees{32.0};
        constexpr double SpeedMps{1.07};
        constexpr double StartX{2.0};
        constexpr std::uint32_t Ticks{240U};
        const double radians{AngleDegrees * 3.14159265358979323846 / 180.0};
        const double slope{std::tan(radians)};
        const double cosine{std::cos(radians)};
        const double sine{std::sin(radians)};

        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, RampStartX, 12.0, AngleDegrees);

        DemoHostCharacter character{MakeCharacter((StartX - RampStartX) * slope, StartX)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{WalkTangent(world, character, config, SpeedMps, -sine, cosine, Ticks)};

        const double distance{report.X[report.Count - 1U] - StartX};
        const double expectedHorizontal{SpeedMps * cosine * DeltaSeconds * static_cast<double>(Ticks)};
        EXPECT_NEAR(distance, expectedHorizontal, 0.03 * expectedHorizontal) << "水平进度 = 沿坡速率 × cosθ";

        // 重力沿坡损失 g·sinθ·dt；法向投影不应引入任何切向增益。
        const double expectedLoss{StandardGravity * sine * DeltaSeconds};
        EXPECT_NEAR(report.MeanTangentialLossMps, expectedLoss, 0.015) << "切向只被重力改变";
        EXPECT_LE(report.MaxTangentialGainMps, 0.002) << "法向投影不得归一化切向速度";

        // 法向冲量 = 重力法向分量；地面跟随逐 tick 吸收它。
        EXPECT_GT(report.MaxSupportImpulse, 0.0F);
        EXPECT_NEAR(report.MaxAbsorbedNormalMps, StandardGravity * cosine * DeltaSeconds, 0.01);

        // 抬升功进账本：W = m·g·Δh。
        const double expectedWork{StandardMass * StandardGravity * (distance * slope)};
        EXPECT_NEAR(report.LiftWorkJoules, expectedWork, 0.05 * expectedWork) << "抬升功 = m·g·Δh";
        EXPECT_EQ(report.GroundedTicks, report.Count);
        EXPECT_EQ(report.StalledTicks, 0U);
    }

    // 冲刺上楼梯：一级 0.18 m、踏面 0.35 m，5.5 m/s 时每级只有 4 个 tick。
    // 身体允许一级一跳，但**每一级都必须踩准**、不许在踢面棱上被挡住或掉在两级之间。
    TEST(HostBackend, GroundFollowClimbsStepsAtSprintSpeed)
    {
        constexpr double RiseMeters{0.18};
        constexpr double TreadMeters{0.35};
        constexpr std::int32_t StepCount{6};
        constexpr std::int64_t StartX{RawMeters(1)};

        const DemoGroundRegion region{MakeFlatRegion()};
        std::vector<Host::Backend::DemoWorldBox> steps{};
        for (std::int32_t step{0}; step < StepCount; ++step)
        {
            Host::Backend::DemoWorldBox box{};
            box.Min =
                KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step) * 35, 100), -RawMeters(3), -RawMeters(1)};
            box.Max = KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step + 1) * 35, 100),
                                 RawMeters(3),
                                 RawLength(static_cast<std::int64_t>(step + 1) * 18, 100)};
            box.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            steps.push_back(box);
        }
        // 顶端接一块平台：没有它，走过最后一级就落回地面，"爬到顶"的断言会拿 0 去比 1.08。
        {
            Host::Backend::DemoWorldBox landing{};
            landing.Min = KernelRaw3{
                StartX + RawLength(static_cast<std::int64_t>(StepCount) * 35, 100), -RawMeters(3), -RawMeters(1)};
            landing.Max =
                KernelRaw3{RawMeters(8), RawMeters(3), RawLength(static_cast<std::int64_t>(StepCount) * 18, 100)};
            landing.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            steps.push_back(landing);
        }
        const ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U, steps.data(), steps.size())};

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        // 50 tick × 5.5 m/s = 4.6 m：从 x = 0 跑到楼梯顶的平台上（楼梯占 x = 1.0–3.1）。
        const WalkReport report{Walk(world, character, config, 5.5, 50U)};

        // 必须爬完整段（6 级 = 1.08 m）并站上顶层平台：被踢面棱挡住或卡在两级之间都会让这两条失败。
        EXPECT_NEAR(report.Height[report.Count - 1U], static_cast<double>(StepCount) * RiseMeters, 0.03);
        EXPECT_GT(report.X[report.Count - 1U], (RampStartX + (TreadMeters * StepCount) + 0.3));
        // 单 tick 抬升不超过一级（身体是离散的），也不该比一级多抬。
        EXPECT_LE(report.MaxRisePerTick, RiseMeters + 0.02);
        // 冲刺上台阶时允许极短的离地（探针在棱上的一两帧），但不能"飞上去"。
        EXPECT_GT(report.GroundedTicks, (report.Count * 9U) / 10U);
    }

    // 冲刺下楼梯：每级只有 4 个 tick，必须**逐级**落下去；一次掉两级 = 播放器看到的一帧两级。
    TEST(HostBackend, GroundFollowDescendsStepsAtSprintSpeed)
    {
        constexpr double RiseMeters{0.18};
        constexpr std::int32_t StepCount{6};
        constexpr std::int64_t StartX{RawMeters(1)};

        const DemoGroundRegion region{MakeFlatRegion()};
        std::vector<Host::Backend::DemoWorldBox> steps{};
        // 下行楼梯：最左一级最高（1.08 m），向右逐级降；最后一级 0.18 m，再往前是地面。
        for (std::int32_t step{0}; step < StepCount; ++step)
        {
            Host::Backend::DemoWorldBox box{};
            box.Min =
                KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step) * 35, 100), -RawMeters(3), -RawMeters(1)};
            box.Max = KernelRaw3{StartX + RawLength(static_cast<std::int64_t>(step + 1) * 35, 100),
                                 RawMeters(3),
                                 RawLength(static_cast<std::int64_t>(StepCount - step) * 18, 100)};
            box.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
            steps.push_back(box);
        }
        const ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U, steps.data(), steps.size())};

        // 站在最高一级的踏面上起跑。
        const double topHeight{static_cast<double>(StepCount) * RiseMeters};
        DemoHostCharacter character{MakeCharacter(topHeight, 1.10)};
        const DemoHostCharacterConfig config{MakeConfig(true)};
        const WalkReport report{Walk(world, character, config, 5.5, 120U)};

        // 单 tick 下落不超过一级：这是"逐级落下去"的结构性判据（自由落体一级也才 0.18 m）。
        EXPECT_LE(report.MaxDropPerTick, RiseMeters + 0.02) << "冲刺下楼必须逐级落";
        // 走到地面并保持接地。
        EXPECT_NEAR(report.Height[report.Count - 1U], 0.0, 0.02);
        EXPECT_GT(report.GroundedTicks, (report.Count * 9U) / 10U);
        // 下台阶只释放势能；允许毫米级的踏面棱修正（实测 1.6 J ≈ 2 mm），但不许有整级抬升功。
        EXPECT_LT(report.LiftWorkJoules, 5.0) << "下台阶不应有整级抬升功";
    }

    // 关闭开关 ⇒ 旧行为：胶囊底部球面决定高度，坡上身体被抬到切点高度（高于坡面 4–5 cm）且水平吃紧。
    // 这条锁住 A/B 开关本身，避免"关掉还是一样的行为"这种静默失效。
    TEST(HostBackend, GroundFollowDisabledKeepsCapsuleSphereHeight)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        ReferenceWorld world{Host::Backend::BuildDemoHostWorld(&region, 1U)};
        AddRamp(world, RampStartX, 5.0, 32.0);

        DemoHostCharacter character{MakeCharacter(0.0)};
        const DemoHostCharacterConfig config{MakeConfig(false)};
        const WalkReport report{Walk(world, character, config, 1.0, 240U)};

        const double slope{std::tan(32.0 * 3.14159265358979323846 / 180.0)};
        const double finalX{report.X[report.Count - 1U]};
        const double surface{(finalX > RampStartX) ? ((finalX - RampStartX) * slope) : 0.0};
        // 旧口径：身体停在球面切点高度（比坡面高 r·(1/cosθ − 1) ≈ 5.4 cm），而不是坡面上。
        EXPECT_GT(report.Height[report.Count - 1U], surface + 0.02);
        // 旧口径的球面接触还会产生 2 cm 以上、远高于理想坡升（1.1 cm）的单 tick 抬升。
        EXPECT_GT(report.MaxRisePerTick, 0.015);
    }

}  // namespace Cbl::Tests
