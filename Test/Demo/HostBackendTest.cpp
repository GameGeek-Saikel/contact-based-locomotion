// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HostBackendTest.cpp
 * @brief Demo 无引擎宿主后端的端到端验收测试。
 *
 * 本套件不需要窗口、GPU 或引擎：它直接用后端的 API 装配一块地面、跑内核闭环，验证
 * 「角色真的被内核驱动」「位置层不穿地」「牵引差异生效」三件事。
 */

#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>
#include <Demo/Reference/Host/Backend/HostInput.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>

#include <Cbl/Tests/KernelAliases.h>

namespace Cbl::Tests
{
    namespace HostGeometry = Cbl::Host::Geometry;

    using Host::Backend::BuildDemoHostWorld;
    using Host::Backend::BuildDemoStandProbes;
    using Host::Backend::BuildDemoSubBodySupportTable;
    using Host::Backend::DefaultSupportProbeRangeRaw;
    using Host::Backend::DemoContactProbe;
    using Host::Backend::DemoFootSubBody;
    using Host::Backend::DemoGroundRegion;
    using Host::Backend::DemoHostCharacter;
    using Host::Backend::DemoHostCharacterConfig;
    using Host::Backend::DemoStandAssembly;
    using Host::Backend::DemoStandAssemblyInput;
    using Host::Backend::DemoStepInput;
    using Host::Backend::DemoStepResult;
    using Host::Backend::DemoSubBodySupport;
    using Host::Backend::DemoSubBodySupportInput;
    using Host::Backend::DemoSubBodySupportTable;
    using Host::Backend::DemoWorldBox;
    using Host::Backend::GetDemoHostVelocity;
    using Host::Backend::HostMoveInput;
    using Host::Backend::HostMoveKeys;
    using Host::Backend::MakeDemoHostCharacterConfig;
    using Host::Backend::MakeStateRelativeProbeOffset;
    using Host::Backend::MaxDemoProbes;
    using Host::Backend::MoveAxisDeadZone;
    using Host::Backend::ResolveIntentFromAxes;
    using Host::Backend::ResolveMoveAxes;
    using Host::Backend::StepDemoHostCharacter;
    using Host::Backend::SupportDebounceFrames;
    using Host::Backend::SupportDebounceHysteresisRaw;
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

        /** @return 一块覆盖 [-h, h]^2、顶面 z = 0 的地面；默认 h = 40 m。 */
        [[nodiscard]] DemoGroundRegion MakeFlatRegion(std::int64_t InHalfRaw = FlatHalfRaw) noexcept
        {
            DemoGroundRegion region{};
            region.MinX = -InHalfRaw;
            region.MaxX = InHalfRaw;
            region.MinY = -InHalfRaw;
            region.MaxY = InHalfRaw;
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

        /**
         * @return 只用一个 **@c Both 子体**的探针布局（测试里没有动画姿态）。
         *
         * @c Both 是"一个子体、两种查询"（规范 §9.2 role）：这颗球既写接触（产生支撑），又是包含层
         * 形状组的唯一凸体。它取代了以前"接触探针 + 独立容纳形状数组"的两份平行几何。
         */
        [[nodiscard]] DemoHostCharacterConfig MakeSingleBothProbeConfig() noexcept
        {
            DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
            config.ProbeCount = 1U;
            config.Probes[0] = DemoContactProbe{};
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::Both;
            config.Probes[0].Kind = Contacts::ContactKind::Hip;
            config.Probes[0].Shape = Contacts::ShapeKind::Sphere;
            config.Probes[0].RadiusRaw = RawLength(3, 10);
            config.Probes[0].Offset = KernelRaw3{0, 0, 0};
            config.Probes[0].BoneNode = -1;
            return config;
        }

        /**
         * @return 一个**合成**的 3 包含体 stand 配置（躯干胶囊 + 每只脚一个根固定合并盒），
         *         4 个跟骨骼的接触探针。
         *
         * **它不是 Demo 的 stand**：Demo 默认档见 @ref MakeDemoStandConfig（**1** 个包含体）。本函数
         * 保留旧几何，只为 §9.7 的逐子体量（@c stepMax / @c stepDown / @c proxyBottom* /
         * @c VerticalHalfRaw）提供一组**多形状、可手算**的输入；这些用例关心的是量的定义式，不是实机
         * 装配。把"测试锁的 stand"与"实机装配的 stand"分开，正是本轮解耦的一部分
         * （见 [Docs/Reference/KernelArchitecture.md](../../Docs/Reference/KernelArchitecture.md) §6.2）。
         */
        [[nodiscard]] DemoHostCharacterConfig MakeSyntheticStandConfig() noexcept
        {
            DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
            config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));  // 5 mm
            config.ProbeCount = 7U;

            const std::int64_t halfX{RawLength(5, 100)};          // 0.05 m
            const std::int64_t halfY{RawLength(6, 100)};          // 0.06 m
            const std::int64_t toeHalfZ{RawLength(6, 100)};       // 0.06 m
            const std::int64_t heelHalfZ{RawLength(11, 100)};     // 0.11 m
            const std::int64_t toeCenterZ{-RawLength(72, 100)};   // 盒底 −0.78 m
            const std::int64_t heelCenterZ{-RawLength(69, 100)};  // 盒底 −0.80 m（= 胶囊底）
            const std::int64_t footCenterX{RawLength(9, 100)};    // ±0.09 m

            // 0 = 躯干胶囊：根固定（@c BoneNode < 0），包含层里负责墙 / 柱阻挡的那一个凸体。
            config.Probes[0] = DemoContactProbe{};
            config.Probes[0].ProbeIndex = 0U;
            config.Probes[0].Role = Contacts::ProbeRole::Containment;
            config.Probes[0].Kind = Contacts::ContactKind::Hip;
            config.Probes[0].Shape = Contacts::ShapeKind::Capsule;
            config.Probes[0].BoneNode = -1;
            config.Probes[0].Offset = KernelRaw3{0, 0, 0};
            config.Probes[0].RadiusRaw = RawLength(3, 10);            // 0.3 m
            config.Probes[0].CapsuleHalfHeightRaw = RawLength(1, 2);  // 0.5 m

            // 1..4 = 接触探针：每只脚趾 / 跟一个盒，**绑骨骼**（测试没有骨架，用假骨下标；静态 @c Offset
            // 是绑定姿势下该盒的状态相对位置，充当"缺少每帧姿态"时的回落值）。
            const std::int32_t footBones[4]{54, 55, 59, 60};
            for (std::uint32_t index = 0U; index < 4U; ++index)
            {
                const bool toe{(index % 2U) == 0U};
                DemoContactProbe& probe{config.Probes[index + 1U]};
                probe = DemoContactProbe{};
                probe.ProbeIndex = index + 1U;
                probe.Role = Contacts::ProbeRole::ContactProbe;
                probe.Kind = toe ? Contacts::ContactKind::FootToe : Contacts::ContactKind::FootHeel;
                probe.Shape = Contacts::ShapeKind::Box;
                probe.BoneNode = footBones[index];
                probe.Offset = KernelRaw3{(index < 2U) ? footCenterX : -footCenterX, 0, toe ? toeCenterZ : heelCenterZ};
                probe.HalfExtents = KernelRaw3{halfX, toe ? RawLength(3, 100) : halfY, toe ? toeHalfZ : heelHalfZ};
                probe.SkinWidthRaw = static_cast<std::int32_t>(RawLength(1, 200));
            }

            // 5..6 = 每只脚的**根固定**合并盒：该脚趾盒 ∪ 跟盒的模型空间 AABB，盒底与胶囊底对齐。
            for (std::uint32_t foot = 0U; foot < 2U; ++foot)
            {
                DemoContactProbe& box{config.Probes[5U + foot]};
                box = DemoContactProbe{};
                box.ProbeIndex = 5U + foot;
                box.Role = Contacts::ProbeRole::Containment;
                box.Kind = Contacts::ContactKind::FootToe;
                box.Shape = Contacts::ShapeKind::Box;
                box.BoneNode = -1;
                box.Offset = KernelRaw3{(foot == 0U) ? footCenterX : -footCenterX, 0, heelCenterZ};
                box.HalfExtents = KernelRaw3{halfX, halfY, heelHalfZ};
                box.SkinWidthRaw = static_cast<std::int32_t>(RawLength(1, 200));
            }
            return config;
        }

        /**
         * @return Demo @c stand 的**装配输入**（几何取实机拟合 / 打印值）；@ref MakeDemoStandConfig
         *         与 R8 的形状集对照用例共用同一份输入。
         */
        [[nodiscard]] DemoStandAssemblyInput MakeDemoStandInput() noexcept
        {
            constexpr double CapsuleRadius{0.4};
            constexpr double CapsuleHalfHeight{0.515};

            // Demo @c stand 的实机拟合值（模型系、单位 m；见 Demo 的「脚盒:」打印）。
            const std::int32_t boneNodes[4]{54, 55, 59, 60};
            const Contacts::ContactKind kinds[4]{Contacts::ContactKind::FootToe,
                                                 Contacts::ContactKind::FootHeel,
                                                 Contacts::ContactKind::FootToe,
                                                 Contacts::ContactKind::FootHeel};
            const double centerX[4]{0.0995, 0.0988, -0.0995, -0.0988};
            const double centerZ[4]{0.1606, 0.0129, 0.1606, 0.0129};
            const double bottomY[4]{0.00046, 0.00157, 0.00046, 0.00157};
            const double halfX[4]{0.0558, 0.0562, 0.0558, 0.0562};
            const double halfY[4]{0.0243, 0.0553, 0.0243, 0.0553};
            const double halfZ[4]{0.0449, 0.1106, 0.0449, 0.1106};

            // 与 Demo 的 @c RawFromMeters 同一口径（先取整到 mm），否则 R7 的静止高度会差几个量子。
            const auto toRaw = [](double InMeters) noexcept -> std::int64_t
            { return RawLength(static_cast<std::int64_t>(std::llround(InMeters * 1000.0)), 1000); };

            DemoStandAssemblyInput input{};
            input.CapsuleRadiusMeters = CapsuleRadius;
            input.CapsuleHalfHeightMeters = CapsuleHalfHeight;
            input.ModelOriginOffsetMeters = -0.915;
            input.FootCount = 4U;
            for (std::uint32_t index{0U}; index < 4U; ++index)
            {
                DemoFootSubBody& foot{input.Feet[index]};
                foot.BoneNode = boneNodes[index];
                foot.Kind = kinds[index];
                foot.HalfExtents = KernelRaw3{toRaw(halfX[index]), toRaw(halfY[index]), toRaw(halfZ[index])};
                // 绑定姿势下骨骼局部空间 == 模型空间：没有骨架时两者取同一个值。
                const double centerY{bottomY[index] + halfY[index]};
                foot.LocalCenter = KernelRaw3{toRaw(centerX[index]), toRaw(centerY), toRaw(centerZ[index])};
                foot.ModelCenter = foot.LocalCenter;
                foot.LocalRotationW = 32767;  // 单位四元数（轴对齐盒）
            }
            return input;
        }

        /**
         * @return **Demo 实机 stand 形状组**的等价配置：调用与 @c Demo 同一个装配函数
         *         @ref Host::Backend::BuildDemoStandProbes，几何常量取实机拟合 / 打印值。
         *
         * 实机档位（@c CBLDemo.exe --frames 5 --hidden 的「脚盒:」/「两层 skin:」打印）：
         * **包含体 = 1**（根固定躯干胶囊，半径 0.4 m、半高 0.515 m、模型原点偏移 −0.915 m）
         * + **接触探针 = 4**（跟骨骼的趾 / 跟盒）；接触层 skin 8 mm、包含层 skin **6 mm**。
         *
         * 测试没有骨架：跟骨骼子体拿不到每帧姿态，后端按约定回落到静态 @c Offset。这里在装配之后用
         * **绑定姿势的模型空间盒心**把它填上——等价于把"宿主每帧给出的姿态"冻结在绑定姿势，因此
         * 扫掠 / 查询口径与实机一致（R7 的静止高度就建立在这条等价上）。
         */
        [[nodiscard]] DemoHostCharacterConfig MakeDemoStandConfig() noexcept
        {
            const DemoStandAssemblyInput input{MakeDemoStandInput()};
            DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
            // @ref BuildDemoStandProbes 已经把每个足部盒的**静态回退偏移**（绑定姿势、状态相对）写好，
            // 无骨架的测试因此可以直接用它去查询——这就是 R7 能复现实机静止高度的原因。
            (void)BuildDemoStandProbes(input, config);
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
            double MaxZ{0.0};
            std::uint32_t GroundedSteps{0U};
            std::uint32_t GroundedTransitions{0U};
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
            report.MaxZ = report.MinZ;
            std::uint8_t previousGrounded{InOutCharacter.Frame.Grounded};

            DemoStepInput input{MakeStepInput(InWorld, InImpulse, 1.0e9)};
            // 本套件没有动画：包含层子体的**静态偏移就是状态相对偏移**，扫掠直接回落到探针配置里的
            // @c DemoContactProbe::Offset。跟骨骼的子体（@c BoneNode >= 0）在这里拿不到骨骼矩阵，
            // 按约定会被跳过——见 @ref DemoStepInput::ProbeOffsets 的 @warning。
            for (std::uint32_t step = 0U; step < InSteps; ++step)
            {
                (void)StepDemoHostCharacter(InOutCharacter, InConfig, input);
                const double z{Math::DequantizePosition(InOutCharacter.State.PositionZ)};
                if (z < report.MinZ)
                {
                    report.MinZ = z;
                }
                if (z > report.MaxZ)
                {
                    report.MaxZ = z;
                }
                if (InOutCharacter.Frame.Grounded != 0U)
                {
                    ++report.GroundedSteps;
                }
                if (InOutCharacter.Frame.Grounded != previousGrounded)
                {
                    ++report.GroundedTransitions;
                }
                previousGrounded = InOutCharacter.Frame.Grounded;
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
        EXPECT_EQ(world.Boxes[0].Header.Flags, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));
    }

    // 场景盒体（台阶 / 坡 / 障碍）必须和地面进**同一个**参考世界：内核站在盒体顶面上，而不是穿过它
    // 落到地面。Demo 的物理查询世界正是靠这条重载把 @c SceneCollision 的台阶装进去的
    // （见 Docs/Reference/KernelArchitecture.md §20）——本用例锁住"盒体真的参与碰撞"与"图元编号连续"。
    TEST(HostBackend, WorldBuilderPlacesSceneBoxesAlongsideGround)
    {
        constexpr std::int64_t PlatformTopRaw{RawLength(1, 2)};  // 0.5 m 高台
        const DemoGroundRegion region{MakeFlatRegion()};
        DemoWorldBox platform{};
        platform.Min = KernelRaw3{-RawMeters(2), -RawMeters(2), 0};
        platform.Max = KernelRaw3{RawMeters(2), RawMeters(2), PlatformTopRaw};
        platform.Material = 0U;
        platform.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);

        std::uint32_t dropped{0U};
        const ReferenceWorld world{BuildDemoHostWorld(&region, 1U, &platform, 1U, &dropped)};

        EXPECT_EQ(dropped, 0U);
        EXPECT_EQ(world.BoxCount, 2U);
        // 图元编号在同一次装配里连续分配：地面 1、盒体 2；两套编号会让 ContactKey::PrimitiveId 跨帧歧义。
        EXPECT_EQ(world.Boxes[0].Header.PrimitiveId, 1U);
        EXPECT_EQ(world.Boxes[1].Header.PrimitiveId, 2U);
        EXPECT_EQ(world.Boxes[1].Header.Flags, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable));

        // 行为锁：单球探针（半径 0.3 m、偏移 0）从高台上方落下，静止时球心 = 台面 + 半径（0.8 m），
        // 而不是落到地面（0.3 m）。差值 0.5 m 远超一个位置量子，无法被量化误差伪装。
        // 先落稳再观察：初始下落不属于"静止"，不该混进高度范围（与 StandingStaysAtAConstantHeight 同口径）。
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(MetersOf(PlatformTopRaw) + RestHeight + 0.05)};
        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        // 静止高度落在「台面 + 半径」±skin 带内（与 StandingPenetrationStaysWithinTheSkin 同口径：
        // 查询 +skin、扫掠 −skin、Slide 命中处再 +skin，三者相抵后的容差上限就是 skin）。台面与地面
        // 相差 0.5 m，远大于 0.03 m 的 skin 带，因此这条同时排除了"穿过盒体落到地面"。
        const double skin{MetersOf(config.Support.SkinWidth)};
        const double expected{MetersOf(PlatformTopRaw) + RestHeight};
        EXPECT_GE(settled.MinZ - expected, -skin - 1.0e-6);
        EXPECT_LE(settled.MinZ - expected, skin + 1.0e-6);
        EXPECT_NEAR(settled.MaxZ - settled.MinZ, 0.0, 1.0 / 4096.0);
        EXPECT_GT(settled.GroundedSteps, 290U);
    }

    TEST(HostBackend, StandingStillDoesNotFallThroughTheGround)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        const RunReport report{RunFlat(world, character, config, Physics::ImpulseVector{}, 600U)};

        // 位置层的非穿透由容纳扫掠保证：球心不得低于地面 − 皮肤。
        const double skin{MetersOf(config.Support.SkinWidth)};
        EXPECT_GE(report.MinZ, -skin - 1.0e-6);
        EXPECT_GT(report.GroundedSteps, 0U);
        EXPECT_NEAR(report.FinalX, 0.0, 1.0e-6);
    }

    // 静止站姿必须是个**不动点**，不是极限环。
    //
    // 被动支撑是**力**（N = m·g），曾经被 @c StepAuthorized 当**瞬时冲量**积分，而重力是持续加速度：
    // 梯形位置积分每步因此多算 (J/m)·dt − ½·g·dt² = ½·g·dt²（1/60 s 下 1.36 mm/步 ≈ 8.2 cm/s）。
    // 角色会一路浮到脱离接触、再掉回来——高度以约 10 个物理步为周期抖 1 cm，Grounded 周期翻转，
    // 肉眼看就是"站着上下抖"。本用例锁两件事：静止高度不漂（含不浮），以及静止期间 Grounded 不翻转。
    TEST(HostBackend, StandingStaysAtAConstantHeight)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        // 先落稳，再观察 300 步：初始下落不属于"静止"，不该混进高度范围。
        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        // 高度范围在一个位置量子（1/4096 m）内，等价于"完全不动"。
        EXPECT_NEAR(settled.MaxZ - settled.MinZ, 0.0, 1.0 / 4096.0);
        EXPECT_EQ(settled.GroundedTransitions, 0U);
        EXPECT_GT(settled.GroundedSteps, 290U);
    }

    // **R7**（Testing.md §5 的重构判据）：Demo 实机 @c stand 配置下，平地 Idle 的**静止高度**必须等于
    // 实机铁律 **0.9150 m**，且站姿是一个**不动点**。
    //
    // 它保护的是 vNext Stage 5（包含体 3 → 1 + 包含层 skin 钉为 6 mm）的行为：此前只有手工实测，
    // 没有自动化守卫。可测性的前提正是把探针装配抽进 @ref Host::Backend::BuildDemoStandProbes
    // （见 [Docs/Reference/KernelArchitecture.md](../../Docs/Reference/KernelArchitecture.md) §6.2）。
    TEST(HostBackend, DemoStandFlatRestHeightMatchesTheIronLaw)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeDemoStandConfig()};

        // 从铁律高度上方 0.30 m 落下；先落稳，再观察 300 步（初始下落不属于"静止"）。
        DemoHostCharacter character{MakeCharacter(0.915 + 0.30)};
        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        // 静止高度 == 胶囊「半高 + 半径」= 0.515 + 0.4 = 0.915 m（滑移把物理底精确放到表面上）。
        EXPECT_NEAR(settled.MinZ, 0.915, 1.0 / 4096.0);
        // 站姿是不动点：300 步的高度极差在一个位置量子以内。
        EXPECT_NEAR(settled.MaxZ - settled.MinZ, 0.0, 1.0 / 4096.0);
        EXPECT_GT(settled.GroundedSteps, 290U);
    }

    // **R8**（Testing.md §5 的重构判据）：包含层 skin 是**离散化常量**，与包含层形状集无关。
    //
    // 规范 §9.3 的语义决定：它是离散化参数，**不是**形状派生量。Stage 5 把包含体从 3 减到 1 时，若
    // skin 仍按"包含组内接触形状的 10%"派生，脚盒（最小半长 0.024 m）给 2.4 mm、而胶囊（半径 0.3 m）
    // 会给 30 mm；静止互穿带随 skin 变宽，Idle 高度实测从 0.9150 掉到 0.8943 m。本用例就是那条回归的锁。
    TEST(HostBackend, ContainmentSkinIsADiscretisationConstantIndependentOfTheShapeSet)
    {
        using Host::Backend::EffectiveProbeSkinRaw;
        using Host::Backend::MinimumFootSkinRaw;

        const DemoHostCharacterConfig oneShape{MakeDemoStandConfig()};  // 1 个包含体（实机档）
        // 同一份装配函数、同一个 skin 常量，但包含形状集变成 3（Stage 5 之前的回退档）。
        DemoStandAssemblyInput threeInput{MakeDemoStandInput()};
        threeInput.ContainmentFootBoxes = true;
        DemoHostCharacterConfig threeShapes{MakeDemoHostCharacterConfig(StandardMass)};
        const DemoStandAssembly threeAssembly{BuildDemoStandProbes(threeInput, threeShapes)};
        ASSERT_EQ(threeAssembly.ContainmentShapeCount, 3U);
        const auto sixMillimetres{static_cast<std::int32_t>(RawLength(6, 1000))};

        // 两种形状集给出**同一个**包含层 skin（6 mm），且都等于 Slide 的单值 skin。
        EXPECT_EQ(oneShape.Support.SkinWidth, sixMillimetres);
        EXPECT_EQ(threeShapes.Support.SkinWidth, oneShape.Support.SkinWidth);
        for (std::uint32_t index{0U}; index < oneShape.ProbeCount; ++index)
        {
            if (Host::Backend::IsDemoContainmentProbe(oneShape.Probes[index]))
            {
                EXPECT_EQ(EffectiveProbeSkinRaw(oneShape.Probes[index], oneShape.Support), oneShape.Support.SkinWidth);
            }
        }

        // 接触层是另一件事：脚**球**逐子体取 max(球半径 10%, 8 mm)，与包含层**不同值**。
        std::uint32_t sphereProbes{0U};
        for (std::uint32_t index{0U}; index < oneShape.ProbeCount; ++index)
        {
            const DemoContactProbe& probe{oneShape.Probes[index]};
            if (probe.Shape != Contacts::ShapeKind::Sphere)
            {
                continue;
            }
            ++sphereProbes;
            // 球皮肤的 10% 可能高于 8 mm 下界（脚跟球半径 = 足长 0.11 m ⇒ 11 mm），下界因此是**下界**。
            EXPECT_GE(probe.SkinWidthRaw, static_cast<std::int32_t>(MinimumFootSkinRaw));
            EXPECT_NE(probe.SkinWidthRaw, oneShape.Support.SkinWidth);
        }
        EXPECT_EQ(sphereProbes, 4U);
    }

    // 静止互穿必须被 skin 界住——这是 ImplementationNotes §3「三者相抵」的**不变量**。
    //
    // 查询 = 物理 + skin、扫掠 = 物理 − skin、Slide 命中处再 +skin ⇒ 物理形状停在表面，**容差上限就是
    // skin**。skin 一旦取成躯干口径（0.30 m 的 10% = 30 mm），这条不变量就允许 3 cm 的陷地——实测脚底
    // 曾因此陷进去 19 mm。用**胶囊**容纳形状（单球形状的静止高度等于半径，物理底天然在表面之上，
    // 锁不住这条不变量）。这也顺带锁住"形状组能表达胶囊"：胶囊 = 两端球的并集。
    TEST(HostBackend, StandingPenetrationStaysWithinTheSkin)
    {
        constexpr std::int64_t CapsuleHalfLength{RawLength(1, 2)};  // 0.5 m
        constexpr std::int64_t CapsuleRadiusRaw{RawLength(3, 10)};  // 0.3 m
        const double physicalDrop{MetersOf(CapsuleHalfLength) + MetersOf(CapsuleRadiusRaw)};

        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        config.ProbeCount = 2U;
        // 子体 0 = 包含层胶囊（规范 §9.3 形状组）：不跟动画（@c BoneNode < 0），偏移就是状态相对偏移。
        config.Probes[0].Role = Contacts::ProbeRole::Containment;
        config.Probes[0].Shape = Contacts::ShapeKind::Capsule;
        config.Probes[0].BoneNode = -1;
        config.Probes[0].Offset = KernelRaw3{0, 0, 0};
        config.Probes[0].RadiusRaw = CapsuleRadiusRaw;
        config.Probes[0].CapsuleHalfHeightRaw = CapsuleHalfLength;
        // 子体 1 = 接触探针，其下包络必须与包含层胶囊**重合**（半径 = 半高 + 半径），否则角色会站在
        // 包含层上、接触层全程不工作（本用例锁的是"滑移把物理形状放到表面上"这条不变量的精度，
        // 不是几何一致性）。
        config.Probes[1] = DemoContactProbe{};
        config.Probes[1].ProbeIndex = 1U;
        config.Probes[1].Role = Contacts::ProbeRole::ContactProbe;
        config.Probes[1].Kind = Contacts::ContactKind::FootToe;
        config.Probes[1].Shape = Contacts::ShapeKind::Sphere;
        config.Probes[1].BoneNode = -1;
        config.Probes[1].RadiusRaw = CapsuleRadiusRaw + CapsuleHalfLength;
        // 皮肤取小值 + 从更高的地方落下：**只有落地滞后 v·dt 大于 skin 带时，滑移才来得及介入**
        // 并把物理形状放到表面上；否则接触层会在 skin 带内把它停住（"浮在皮肤上"），静止高度就带
        // 一个 skin 量级的偏置。这两条正是"两个触发点相差 skin"这条缝的直接体现，显式写出来。
        config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));  // 5 mm
        const double skin{MetersOf(config.Support.SkinWidth)};
        DemoHostCharacter character{MakeCharacter(physicalDrop + 0.30)};

        // 先落稳再观察：初始下落不属于"静止"。
        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        // ① 高度不漂（一个位置量子以内）。
        EXPECT_NEAR(settled.MaxZ - settled.MinZ, 0.0, 1.0 / 4096.0);
        // ② **滑移把物理形状精确放到表面上**：静止高度 == 半高 + 半径，物理底 ≈ 0。
        //    这条才是"−skin / +skin 相抵"的精度锁：相抵差一个 skin，静止高度就会偏 30 mm 而不是 0.2 mm。
        EXPECT_NEAR(settled.MinZ - physicalDrop, 0.0, 1.0 / 4096.0);
        EXPECT_GE(settled.MinZ - physicalDrop, -skin - 1.0e-6);
        EXPECT_LE(settled.MinZ - physicalDrop, skin + 1.0e-6);
    }

    // 包含层子体的偏移**真的进入扫掠**：子体下移 0.2 m，静止高度就跟着上移 0.2 m。
    //
    // 这条锁的是规范 §9.3「按状态选定的形状组」的机制本体——脚底子体能跟着姿势走，靠的就是
    // 每帧把子体偏移从骨骼矩阵解出来（@ref DemoStepInput::ProbeOffsets）。
    TEST(HostBackend, ContainmentProbeOffsetMovesTheRestHeight)
    {
        constexpr std::int64_t CapsuleHalfLength{RawLength(1, 2)};  // 0.5 m
        constexpr std::int64_t CapsuleRadiusRaw{RawLength(3, 10)};  // 0.3 m
        constexpr std::int64_t ShapeShiftRaw{RawLength(1, 5)};      // 0.2 m
        const double physicalDrop{MetersOf(CapsuleHalfLength) + MetersOf(CapsuleRadiusRaw)};
        const double shift{MetersOf(ShapeShiftRaw)};

        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        config.ProbeCount = 2U;
        config.Probes[0].Role = Contacts::ProbeRole::Containment;
        config.Probes[0].Shape = Contacts::ShapeKind::Capsule;
        config.Probes[0].BoneNode = -1;
        // 子体**下移** 0.2 m ⇒ 位置层更早触地 ⇒ 静止高度上移 0.2 m（下移取负）。
        config.Probes[0].Offset = KernelRaw3{0, 0, -ShapeShiftRaw};
        config.Probes[0].RadiusRaw = CapsuleRadiusRaw;
        config.Probes[0].CapsuleHalfHeightRaw = CapsuleHalfLength;
        config.Probes[1] = DemoContactProbe{};
        config.Probes[1].ProbeIndex = 1U;
        config.Probes[1].Role = Contacts::ProbeRole::ContactProbe;
        config.Probes[1].Kind = Contacts::ContactKind::FootToe;
        config.Probes[1].Shape = Contacts::ShapeKind::Sphere;
        config.Probes[1].BoneNode = -1;
        config.Probes[1].RadiusRaw = CapsuleRadiusRaw + CapsuleHalfLength + ShapeShiftRaw;
        config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));
        DemoHostCharacter character{MakeCharacter(physicalDrop + shift + 0.30)};

        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        EXPECT_NEAR(settled.MinZ, physicalDrop + shift, 1.0 / 4096.0);
    }

    // 盒形状的包含层也必须把物理形状**精确**放到表面上（与上面胶囊用例同一不变量，规范 §9.3）：
    // 盒的竖直半长 0.25 m，静止高度应当 == 0.25 m（盒底在 z = 0），误差在一个位置量子内。
    // 这条锁的是「盒的扫掠走精确 SAT」+「扫掠半长 = 物理半长 − skin」+「Slide 命中 +skin」三者相抵。
    TEST(HostBackend, BoxContainmentLandsThePhysicalShapeOnTheSurface)
    {
        constexpr std::int64_t HalfRaw{RawLength(1, 4)};  // 0.25 m
        const double physicalDrop{MetersOf(HalfRaw)};

        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        config.ProbeCount = 2U;
        config.Probes[0].Role = Contacts::ProbeRole::Containment;
        config.Probes[0].Shape = Contacts::ShapeKind::Box;
        config.Probes[0].BoneNode = -1;
        config.Probes[0].Offset = KernelRaw3{0, 0, 0};
        config.Probes[0].HalfExtents = KernelRaw3{HalfRaw, HalfRaw, HalfRaw};
        // 接触探针的下包络与盒底重合：本用例锁的是滑移的落位精度，不是几何一致性。
        config.Probes[1] = DemoContactProbe{};
        config.Probes[1].ProbeIndex = 1U;
        config.Probes[1].Role = Contacts::ProbeRole::ContactProbe;
        config.Probes[1].Kind = Contacts::ContactKind::FootToe;
        config.Probes[1].Shape = Contacts::ShapeKind::Sphere;
        config.Probes[1].BoneNode = -1;
        config.Probes[1].RadiusRaw = HalfRaw;
        config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));  // 5 mm
        DemoHostCharacter character{MakeCharacter(physicalDrop + 0.30)};

        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);
        const RunReport settled{RunFlat(world, character, config, Physics::ImpulseVector{}, 300U)};

        EXPECT_NEAR(settled.MaxZ - settled.MinZ, 0.0, 1.0 / 4096.0);
        EXPECT_NEAR(settled.MinZ - physicalDrop, 0.0, 1.0 / 4096.0);
    }

    TEST(HostBackend, AuthorizedImpulseDrivesTheCharacterForward)
    {
        // 场地放大到 ±1000 m：被动切向容量扣掉主动消耗（SolvePassivePoint 的实现缺陷修复）之后，
        // 恒定外部冲量不再被摩擦吃掉，会**无界加速**（外部恒力、无阻力），10 s 走出几百米。
        // 放大场地让"确实前进 + 全程保持支撑 + 不穿地 + 有扫掠"这四条断言逐字不变地成立。
        const DemoGroundRegion region{MakeFlatRegion(RawMeters(1000))};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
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
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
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

    // 强制位移（击飞）通道按规范 §12.2 独立记账：既不要求授权，也不受功率预算约束。
    // 旧实现把它并进接触主动冲量，于是"没按移动键"（无授权）时被整条丢弃、有授权时被预算缩放。
    // 零主动/零接触时，水平速度必须严格保留；否则演示层的任何"无冲量滑行"都会自行衰减。
    TEST(HostBackend, ZeroImpulseInAirPreservesHorizontalVelocity)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
        config.ProbeCount = 0U;
        CanonicalStateSpec spec{};
        spec.PositionZ = 10.0;
        spec.Velocity.X = 1.0;
        spec.MassKilograms = StandardMass;
        DemoHostCharacter character{};
        character.State = MakeCanonicalState(spec);
        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 1.0e9)};
        for (std::uint32_t step = 0U; step < 10U; ++step)
        {
            (void)StepDemoHostCharacter(character, config, input);
        }
        const Physics::VelocityVector velocity{Physics::GetVelocity(character.State)};
        // 位置/速度是定点量；10 步后只允许量化误差，不允许出现物理衰减。
        EXPECT_NEAR(velocity.X, 1.0, 1.0e-3);
        EXPECT_NEAR(velocity.Y, 0.0, 1.0e-3);
    }

    TEST(HostBackend, ForcedImpulseIgnoresAuthorizationAndPowerBudget)
    {
        const DemoGroundRegion region{MakeFlatRegion(RawMeters(1000))};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        // 不按移动键、功率预算为 0：主动通道被撤销，强制通道必须照常生效。
        character.PendingForced.Impulse = Physics::ImpulseVector{400.0, 0.0, 0.0};
        character.PendingForced.DecayPerSecond = 0.0;
        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 0.0)};
        (void)StepDemoHostCharacter(character, config, input);

        // J/m = 400 / 80 = 5 m/s，一步拿到全量。
        const Physics::VelocityVector velocity{Physics::GetVelocity(character.State)};
        EXPECT_NEAR(velocity.X, 5.0, 1.0e-2);
    }

    TEST(HostBackend, StateRelativeProbeOffsetLandsOnTheModelPoint)
    {
        // 模型 / glTF 是 Y 上、模型原点在脚底；内核是 Z 上、状态位置在胶囊中心。
        // 以 1.83 m 的参考角色为例，模型原点比状态位置低 0.915 m。
        constexpr double ModelOriginOffset{-0.915};
        const HostGeometry::KernelRaw3 offset{MakeStateRelativeProbeOffset(0.089, 0.015, 0.113, ModelOriginOffset)};

        // 轴映射：内核(X, Y, Z) = (模型 X, 模型 Z, 模型 Y + 原点偏移)。
        EXPECT_NEAR(MetersOf(offset.X), 0.089, 1.0e-6);
        EXPECT_NEAR(MetersOf(offset.Y), 0.113, 1.0e-6);
        EXPECT_NEAR(MetersOf(offset.Z), 0.015 - 0.915, 1.0e-6);

        // 状态位置 + 偏移 = 模型点：脚趾球心回到离地 0.015 m，而不是抬高半个身高。
        EXPECT_NEAR(0.915 + MetersOf(offset.Z), 0.015, 1.0e-6);
    }

    // A-2 口径（规范 §14.1）：几何扫掠次数 = 包含层子体数 × 内核 Slide 命令数——**每个子体、每条 Slide
    // 命令各算一次**。内核只发命令、不碰形状（规范 §9.1 的分层），因此这个倍数只能由宿主记账；
    // 形状组有 3 个子体时，一条命令就要扫 3 次，旧口径（只数命令）会少记 3 倍。
    TEST(HostBackend, GeometrySweepCountIsPerShapePerSlideCommand)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};

        // 三个 @c Both 子体：球 + 胶囊 + 盒，全部锚在状态位置（BoneNode < 0）。
        // 这条锁的是「子体数 × 命令数」的**一般机制**（@c Role 与子体数无关）；Demo 的 stand 现在是
        // 3 个包含体，见 @c StandShapeGroupSweepsThreeShapesPerSlideCommand。
        // @c Both 同时喂接触层与包含层，是规范 §9.2 允许的一种 role；Demo 的脚盒现在正是 @c Both。
        config.ProbeCount = 3U;
        config.Probes[0] = DemoContactProbe{};
        config.Probes[0].ProbeIndex = 0U;
        config.Probes[0].Role = Contacts::ProbeRole::Both;
        config.Probes[0].Kind = Contacts::ContactKind::Hip;
        config.Probes[0].Shape = Contacts::ShapeKind::Sphere;
        config.Probes[0].BoneNode = -1;
        config.Probes[0].RadiusRaw = RawLength(3, 10);
        config.Probes[1] = config.Probes[0];
        config.Probes[1].ProbeIndex = 1U;
        config.Probes[1].Kind = Contacts::ContactKind::FootToe;
        config.Probes[1].Shape = Contacts::ShapeKind::Capsule;
        config.Probes[1].RadiusRaw = RawLength(1, 10);
        config.Probes[1].CapsuleHalfHeightRaw = RawLength(2, 5);
        config.Probes[2] = config.Probes[0];
        config.Probes[2].ProbeIndex = 2U;
        config.Probes[2].Kind = Contacts::ContactKind::FootHeel;
        config.Probes[2].Shape = Contacts::ShapeKind::Box;
        config.Probes[2].HalfExtents = KernelRaw3{RawLength(3, 20), RawLength(3, 20), RawLength(3, 20)};
        config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));  // 5 mm

        DemoHostCharacter character{MakeCharacter(1.2)};
        DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 1.0e9)};

        std::uint32_t commandSweeps{0U};
        std::uint32_t geometrySweeps{0U};
        for (std::uint32_t step = 0U; step < 120U; ++step)
        {
            (void)StepDemoHostCharacter(character, config, input);
            EXPECT_EQ(character.LastShapeSweepCount, 3U * character.LastSweepCount);
            commandSweeps += character.LastSweepCount;
            geometrySweeps += character.LastShapeSweepCount;
        }
        EXPECT_GT(commandSweeps, 0U);
        EXPECT_EQ(geometrySweeps, 3U * commandSweeps);
    }

    // Demo 的 stand 形状组是 **1 个包含体**（规范 §9.3：包含层只装躯干体积，脚是接触层的只读查询）：
    // 每条 Slide 命令只对 1 个子体扫一次，因此 ShapeSweepCount == SweepCount。这条锁的正是
    // 「包含组 = 1 个凸体」，同时锁住**接触探针不参与包含层**——两层几何是分开的（接触必须跟骨骼，
    // 包含必须根固定；依据 §19 的判别实验与 vNext Stage 5，见 Docs/Reference/KernelArchitecture.md 第 31、40 条）。
    TEST(HostBackend, StandShapeGroupSweepsOneShapePerSlideCommand)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeDemoStandConfig()};

        // 包含组 = 根固定躯干胶囊（唯一一个）。
        ASSERT_EQ(config.ProbeCount, 5U);
        EXPECT_EQ(config.Probes[0].Role, Contacts::ProbeRole::Containment);
        EXPECT_EQ(config.Probes[0].Shape, Contacts::ShapeKind::Capsule);
        EXPECT_EQ(config.Probes[0].BoneNode, -1);  // 包含根固定
        // 接触探针 1..4 不参与包含层，且都跟骨骼。
        for (std::uint32_t index = 1U; index < 5U; ++index)
        {
            EXPECT_EQ(config.Probes[index].Role, Contacts::ProbeRole::ContactProbe);
            EXPECT_FALSE(Host::Backend::IsDemoContainmentProbe(config.Probes[index]));
            EXPECT_GE(config.Probes[index].BoneNode, 0);
        }

        DemoHostCharacter character{MakeCharacter(1.2)};
        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 1.0e9)};

        std::uint32_t commandSweeps{0U};
        std::uint32_t geometrySweeps{0U};
        for (std::uint32_t step = 0U; step < 120U; ++step)
        {
            (void)StepDemoHostCharacter(character, config, input);
            EXPECT_EQ(character.LastShapeSweepCount, character.LastSweepCount);
            commandSweeps += character.LastSweepCount;
            geometrySweeps += character.LastShapeSweepCount;
        }
        EXPECT_GT(commandSweeps, 0U);
        EXPECT_EQ(geometrySweeps, commandSweeps);
    }

    // 两层几何必须**分开**：接触探针绑骨骼（@c BoneNode >= 0），包含体根固定（@c BoneNode = -1）。这条锁住
    // 当前默认档的架构本身——§19 的判别实验表明包含脚盒跟骨骼时会出现弹跳（成因被扫掠缺陷污染，§26.1），
    // 根固定仍是有效的止血，也是 §9.3 的默认档位。
    TEST(HostBackend, StandSplitUsesAttachedContactProbesAndRootFixedContainment)
    {
        const DemoHostCharacterConfig config{MakeDemoStandConfig()};

        std::uint32_t contactProbes{0U};
        std::uint32_t containmentShapes{0U};
        for (std::uint32_t index = 0U; index < config.ProbeCount; ++index)
        {
            const Host::Backend::DemoContactProbe& probe{config.Probes[index]};
            if (probe.Role == Contacts::ProbeRole::ContactProbe)
            {
                ++contactProbes;
                EXPECT_GE(probe.BoneNode, 0);  // 接触必须跟骨骼
                // 接触层按规范 §9.1 的分层表用**球查询**（不再是跟骨骼的盒，ContractGaps 第 37 条）。
                EXPECT_EQ(probe.Shape, Contacts::ShapeKind::Sphere);
            }
            else
            {
                ++containmentShapes;
                EXPECT_EQ(probe.Role, Contacts::ProbeRole::Containment);
                EXPECT_EQ(probe.BoneNode, -1);  // 包含必须根固定
            }
        }
        EXPECT_EQ(contactProbes, 4U);
        EXPECT_EQ(containmentShapes, 1U);
        EXPECT_EQ(contactProbes + containmentShapes, config.ProbeCount);
    }

    // 接触层必须是**每只脚两个盒**（趾盒 FootToe + 跟盒 FootHeel），不是把整只脚并成一个盒：
    // 趾关节转动时两个盒各自产生接触，接触层才看得见趾关节的蹬伸（规范 §9.1「多接触判定、逐点发力」）。
    TEST(HostBackend, ContactLayerQueriesTwoBoxesPerFoot)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};

        DemoHostCharacterConfig config{MakeDemoHostCharacterConfig(StandardMass)};
        config.ProbeCount = 4U;
        config.Support.SkinWidth = static_cast<std::int32_t>(RawLength(1, 200));  // 5 mm

        // 接触探针（0、1）：一只脚的趾盒在前（+X）、跟盒在后（−X），盒底同时压进地面。**绑骨骼**
        // （测试没有骨架，静态 @c Offset 充当"缺少每帧姿态"时的回落值）。角色状态在 0.3 m，盒心取
        // −0.32 m（盒半高 0.05 m）⇒ 盒底在 −0.02 m，与地面重叠。
        for (std::uint32_t index = 0U; index < 2U; ++index)
        {
            DemoContactProbe& probe{config.Probes[index]};
            probe = DemoContactProbe{};
            probe.ProbeIndex = index;
            probe.Role = Contacts::ProbeRole::ContactProbe;
            probe.BoneNode = (index == 0U) ? 54 : 55;
            probe.Kind = (index == 0U) ? Contacts::ContactKind::FootToe : Contacts::ContactKind::FootHeel;
            probe.Shape = Contacts::ShapeKind::Box;
            probe.Offset = KernelRaw3{(index == 0U) ? RawLength(6, 100) : -RawLength(4, 100), 0, -RawLength(32, 100)};
            probe.HalfExtents = KernelRaw3{RawLength(5, 100), RawLength(5, 100), RawLength(5, 100)};
            probe.SkinWidthRaw = static_cast<std::int32_t>(RawLength(1, 200));
        }

        // 包含体（2、3）：**根固定**的合并盒，只喂包含层、不写接触——本用例要证明接触条数确实来自
        // 两个接触探针，而不是被包含形状凑出来。
        for (std::uint32_t index = 0U; index < 2U; ++index)
        {
            DemoContactProbe& shape{config.Probes[2U + index]};
            shape = DemoContactProbe{};
            shape.ProbeIndex = 2U + index;
            shape.Role = Contacts::ProbeRole::Containment;
            shape.Kind = Contacts::ContactKind::FootToe;
            shape.Shape = Contacts::ShapeKind::Box;
            shape.BoneNode = -1;
            shape.Offset = KernelRaw3{(index == 0U) ? RawLength(6, 100) : -RawLength(4, 100), 0, -RawLength(32, 100)};
            shape.HalfExtents = KernelRaw3{RawLength(5, 100), RawLength(5, 100), RawLength(5, 100)};
            shape.SkinWidthRaw = static_cast<std::int32_t>(RawLength(1, 200));
        }

        DemoHostCharacter character{MakeCharacter(RestHeight)};
        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 1.0e9)};
        (void)StepDemoHostCharacter(character, config, input);

        // 两个盒各自写一条接触：不同的 ProbeIndex ⇒ 不同的 ContactKey，不会被去重成 1 条
        // （"整只脚一个盒"的旧形态在这里只会得到 1 条）。
        const Contacts::ActorContacts segment{Contacts::GetActorContacts(character.Snapshot, 0U)};
        ASSERT_EQ(segment.Count, 2U);
        bool sawToe{false};
        bool sawHeel{false};
        for (std::uint32_t index = 0U; index < segment.Count; ++index)
        {
            const std::uint32_t probeIndex{segment.Hot[index].Key.ProbeIndex};
            sawToe = sawToe || (probeIndex == 0U);
            sawHeel = sawHeel || (probeIndex == 1U);
        }
        EXPECT_TRUE(sawToe);
        EXPECT_TRUE(sawHeel);
        EXPECT_EQ(character.LastContactCount, 2U);
    }

    TEST(HostBackend, ConfigurationIsSelfConsistent)
    {
        // 用 **Demo 实机 stand 形状组**（1 个根固定躯干胶囊 + 4 个跟骨骼接触探针），而不是退化布局。
        const DemoHostCharacterConfig config{MakeDemoStandConfig()};

        EXPECT_EQ(config.Solve.Budget.MassKilograms, StandardMass);
        EXPECT_DOUBLE_EQ(config.Solve.DeltaSeconds, 1.0 / 60.0);
        // 包含层必须是**非空子体组**，且每个子体的有效尺寸都大于皮肤（否则扫掠形状退化成空、静默失效）。
        // 包含组 = 规范 §9.3 的 stand = **1 个凸体**（根固定躯干胶囊）；脚是接触层的只读查询，不进包含层。
        std::uint32_t containmentCount{0U};
        for (std::uint32_t index = 0U; index < config.ProbeCount; ++index)
        {
            const Host::Backend::DemoContactProbe& probe{config.Probes[index]};
            if (!Host::Backend::IsDemoContainmentProbe(probe))
            {
                continue;
            }
            ++containmentCount;
            if (probe.Shape == Contacts::ShapeKind::Box)
            {
                EXPECT_GT(probe.HalfExtents.X, config.Support.SkinWidth);
                EXPECT_GT(probe.HalfExtents.Y, config.Support.SkinWidth);
                EXPECT_GT(probe.HalfExtents.Z, config.Support.SkinWidth);
                continue;
            }
            EXPECT_GT(probe.RadiusRaw, config.Support.SkinWidth);
        }
        EXPECT_EQ(containmentCount, 1U);
        EXPECT_LE(containmentCount, static_cast<std::uint32_t>(Host::Backend::MaxDemoProbes));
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
    // ===== 设备输入 → 意图（规范 §11.5 的实现清单）=====

    // ① 反向键自然抵消：前−后、右−左都是减法，不需要额外的互斥分支。
    TEST(HostInput, OppositeKeysCancelEachOther)
    {
        HostMoveKeys keys{};
        keys.Forward = true;
        keys.Backward = true;
        keys.Left = true;
        keys.Right = true;
        const Host::Backend::HostMoveAxes cancelled{ResolveMoveAxes(keys)};
        EXPECT_DOUBLE_EQ(cancelled.ForwardAxis, 0.0);
        EXPECT_DOUBLE_EQ(cancelled.RightAxis, 0.0);

        keys.Backward = false;
        keys.Left = false;
        keys.Right = false;
        const Host::Backend::HostMoveAxes forward{ResolveMoveAxes(keys)};
        EXPECT_DOUBLE_EQ(forward.ForwardAxis, 1.0);
        EXPECT_DOUBLE_EQ(forward.RightAxis, 0.0);
    }

    // ② 对角归一：W+D 的轴模长是 √2，必须缩到 1（对角不加速，规范 §11.5 ②）。
    TEST(HostInput, DiagonalAxesAreNormalizedToUnitLength)
    {
        HostMoveInput input{};
        input.ForwardAxis = 1.0;
        input.RightAxis = 1.0;
        input.ForwardX = 1.0;
        input.ForwardY = 0.0;
        input.RightX = 0.0;
        input.RightY = 1.0;

        const Locomotion::MotionIntent intent{ResolveIntentFromAxes(input)};
        const double inverseRootTwo{1.0 / std::sqrt(2.0)};
        EXPECT_NEAR(intent.DesiredDirX, inverseRootTwo, 1.0e-12);
        EXPECT_NEAR(intent.DesiredDirY, inverseRootTwo, 1.0e-12);
        EXPECT_NEAR(std::sqrt((intent.DesiredDirX * intent.DesiredDirX) + (intent.DesiredDirY * intent.DesiredDirY)),
                    1.0,
                    1.0e-12);
        EXPECT_DOUBLE_EQ(intent.DesiredDirZ, 0.0);
    }

    // ③ 径向死区（规范 §11.5 ①）：严格小于阈值的模长置零；恰好等于阈值保留（与内核 InputMerge 同口径）。
    TEST(HostInput, RadialDeadZoneZeroesSmallMagnitudes)
    {
        HostMoveInput input{};
        input.ForwardX = 1.0;
        input.ForwardY = 0.0;
        input.RightX = 0.0;
        input.RightY = 1.0;
        input.ForwardAxis = MoveAxisDeadZone - 0.01;

        const Locomotion::MotionIntent below{ResolveIntentFromAxes(input)};
        EXPECT_DOUBLE_EQ(below.DesiredDirX, 0.0);
        EXPECT_DOUBLE_EQ(below.DesiredDirY, 0.0);

        input.ForwardAxis = MoveAxisDeadZone;
        const Locomotion::MotionIntent at{ResolveIntentFromAxes(input)};
        EXPECT_NEAR(at.DesiredDirX, MoveAxisDeadZone, 1.0e-12);
        EXPECT_DOUBLE_EQ(at.DesiredDirY, 0.0);
    }

    // ④ 相机基底转 90°：方向随之旋转。内核系（Z 上）里右向 = 前向的 +90° 旋转，见 MakeKernelCameraBasis。
    TEST(HostInput, CameraBasisRotationRotatesTheDirection)
    {
        const auto directionOf = [](double InForwardX, double InForwardY, double InRightX, double InRightY)
        {
            HostMoveInput input{};
            input.ForwardAxis = 1.0;
            input.ForwardX = InForwardX;
            input.ForwardY = InForwardY;
            input.RightX = InRightX;
            input.RightY = InRightY;
            return ResolveIntentFromAxes(input);
        };

        const Locomotion::MotionIntent base{directionOf(1.0, 0.0, 0.0, 1.0)};
        EXPECT_NEAR(base.DesiredDirX, 1.0, 1.0e-12);
        EXPECT_NEAR(base.DesiredDirY, 0.0, 1.0e-12);

        // 基底整体绕内核 +Z 逆时针转 90°：前向 (1,0)→(0,1)，右向 (0,1)→(−1,0)。
        const Locomotion::MotionIntent turned{directionOf(0.0, 1.0, -1.0, 0.0)};
        EXPECT_NEAR(turned.DesiredDirX, 0.0, 1.0e-12);
        EXPECT_NEAR(turned.DesiredDirY, 1.0, 1.0e-12);
    }

    // ⑤ 目标速率的唯一真值源是档位的 @c VTargetMps；转向速率恒 0（v0 不接转向，规范 §6.3 / §6.5）。
    TEST(HostInput, TargetSpeedComesFromTheProfileAndTurnRateStaysZero)
    {
        Locomotion::ImpulseProfile profile{};
        profile.VTargetMps = 3.2;

        HostMoveInput input{};
        input.ForwardAxis = 1.0;
        input.ForwardX = 1.0;
        input.ForwardY = 0.0;
        input.RightX = 0.0;
        input.RightY = 1.0;
        input.Profile = &profile;

        const Locomotion::MotionIntent intent{ResolveIntentFromAxes(input)};
        EXPECT_DOUBLE_EQ(intent.DesiredSpeedMps, profile.VTargetMps);
        EXPECT_DOUBLE_EQ(intent.TurnRateRadPerSec, 0.0);
        EXPECT_FALSE(Locomotion::HasIntentButton(intent.Buttons, Locomotion::IntentButton::Sprint));

        // 冲刺档同时抬高目标速率并点亮 Sprint 位。
        profile.VTargetMps = 6.0;
        input.Sprint = true;
        const Locomotion::MotionIntent sprint{ResolveIntentFromAxes(input)};
        EXPECT_DOUBLE_EQ(sprint.DesiredSpeedMps, 6.0);
        EXPECT_TRUE(Locomotion::HasIntentButton(sprint.Buttons, Locomotion::IntentButton::Sprint));
        EXPECT_DOUBLE_EQ(sprint.TurnRateRadPerSec, 0.0);
    }

    // 零输入：方向为零向量（"无方向意图"），转向速率仍逐位为 0。
    TEST(HostInput, ZeroAxesProduceNoDirectionIntent)
    {
        HostMoveInput input{};
        input.ForwardX = 1.0;
        input.ForwardY = 0.0;
        input.RightX = 0.0;
        input.RightY = 1.0;

        const Locomotion::MotionIntent intent{ResolveIntentFromAxes(input)};
        EXPECT_DOUBLE_EQ(intent.DesiredDirX, 0.0);
        EXPECT_DOUBLE_EQ(intent.DesiredDirY, 0.0);
        EXPECT_DOUBLE_EQ(intent.DesiredDirZ, 0.0);
        EXPECT_DOUBLE_EQ(intent.TurnRateRadPerSec, 0.0);
    }

    // 朝向锁（内核 v0）：@c CanonicalState **没有** Orientation 字段——只有速度方向 @c Direction* 与
    // 角速度 @c YawRate（Demo 侧也没有写朝向的路径，渲染矩阵是纯平移）。零输入下，与"朝向"同层的
    // 冻结量（角速度 + 速度方向）必须逐位不变。一旦有人写 yaw / Orientation，这里立刻红。
    TEST(HostBackend, StandingKeepsAngularAndDirectionalStateBitIdentical)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const HostGeometry::ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);

        const std::int32_t yawRate{cnl::to_rep<Math::YawRateScalar>{}(character.State.YawRate)};
        const std::int16_t directionX{cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionX)};
        const std::int16_t directionY{cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionY)};
        const std::int16_t directionZ{cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionZ)};

        const DemoStepInput input{MakeStepInput(world, Physics::ImpulseVector{}, 1.0e9)};
        for (std::uint32_t step = 0U; step < 300U; ++step)
        {
            (void)StepDemoHostCharacter(character, config, input);
        }

        EXPECT_EQ(cnl::to_rep<Math::YawRateScalar>{}(character.State.YawRate), yawRate);
        EXPECT_EQ(cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionX), directionX);
        EXPECT_EQ(cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionY), directionY);
        EXPECT_EQ(cnl::to_rep<Math::DirectionAxisScalar>{}(character.State.DirectionZ), directionZ);
    }

    // ===== 0b：逐子体支撑信息 =====
    //
    // 这一组用例不需要窗口 / GPU / 引擎：它们给"一个世界 + 一张探针表"，断言宿主产出的逐子体支撑表
    // （规范 §9.7 的逐脚地面判定）。表长与顺序**跟着探针表走**，与左右腿无关：多足 / 其它
    // @c contactKind 只是表更长（规范 §9.2 "每个发力点一个检测体"）。
    namespace
    {
        /** @return 顶面 z = @p InTopRaw、材质 0 的一整块地面。 */
        [[nodiscard]] ReferenceWorld MakeGroundWorld(std::int64_t InTopRaw) noexcept
        {
            DemoGroundRegion region{MakeFlatRegion()};
            region.Height = InTopRaw;
            return BuildDemoHostWorld(&region, 1U);
        }

        /** @return 一个根固定的盒探针（测试没有骨架，@c BoneNode < 0 用静态 @c Offset 定位）。 */
        [[nodiscard]] DemoContactProbe MakeBoxProbe(std::uint32_t InProbeIndex,
                                                    Contacts::ContactKind InKind,
                                                    std::int64_t InCenterX,
                                                    std::int64_t InHalfRaw) noexcept
        {
            DemoContactProbe probe{};
            probe.ProbeIndex = InProbeIndex;
            probe.Role = Contacts::ProbeRole::ContactProbe;
            probe.Kind = InKind;
            probe.Shape = Contacts::ShapeKind::Box;
            probe.BoneNode = -1;
            probe.Offset = KernelRaw3{InCenterX, 0, 0};
            probe.HalfExtents = KernelRaw3{InHalfRaw, InHalfRaw, InHalfRaw};
            return probe;
        }
    }  // namespace

    // 逐子体支撑高度必须落在**台阶顶面**上，且身份 / 顺序逐条取探针表：
    //   * ProbeIndex 故意不按数组序 ⇒ 证明身份由 @c ProbeIndex 回填，而不是按下标猜；
    //   * 台阶上两个子体 = 0.36 m（台阶顶面）、材质 Structure(4)；平地两个 = 0 m、材质 Asphalt(0)。
    // 0a 已把台阶与地面装进**同一个**世界；这里锁的是"宿主向下查询读的就是那个世界"。
    TEST(HostBackend, SubBodySupportTableReportsStepSurfacePerProbe)
    {
        constexpr std::int64_t StepTopRaw{RawLength(36, 100)};     // 0.36 m
        constexpr std::int64_t HalfRaw{RawLength(5, 100)};         // 0.05 m
        constexpr std::int64_t StateOriginZRaw{RawLength(5, 10)};  // 0.5 m

        const DemoGroundRegion region{MakeFlatRegion()};
        DemoWorldBox step{};
        step.Min = KernelRaw3{RawMeters(1), -RawMeters(1), 0};
        step.Max = KernelRaw3{RawMeters(2), RawMeters(1), StepTopRaw};
        step.Material = 4U;  // Structure
        step.Flags = static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable);
        const ReferenceWorld world{BuildDemoHostWorld(&region, 1U, &step, 1U)};

        DemoContactProbe probes[4]{
            MakeBoxProbe(7U, Contacts::ContactKind::FootToe, RawLength(15, 10), HalfRaw),
            MakeBoxProbe(3U, Contacts::ContactKind::FootHeel, RawLength(15, 10), HalfRaw),
            MakeBoxProbe(5U, Contacts::ContactKind::FootToe, -RawLength(15, 10), HalfRaw),
            MakeBoxProbe(1U, Contacts::ContactKind::FootHeel, -RawLength(15, 10), HalfRaw),
        };

        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = probes;
        input.ProbeCount = 4U;
        input.StateOrigin = KernelRaw3{0, 0, StateOriginZRaw};
        input.RangeRaw = DefaultSupportProbeRangeRaw;

        DemoSubBodySupportTable table{};
        const std::uint32_t count{BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, table)};

        ASSERT_EQ(count, 4U);
        ASSERT_EQ(table.Count, 4U);
        EXPECT_EQ(table.RangeRaw, DefaultSupportProbeRangeRaw);

        for (std::uint32_t index{0U}; index < 4U; ++index)
        {
            EXPECT_EQ(table.Entries[index].SubBodyIndex, index);
            EXPECT_EQ(table.Entries[index].ProbeIndex, probes[index].ProbeIndex);
            EXPECT_EQ(table.Entries[index].Kind, probes[index].Kind);
            EXPECT_EQ(table.Entries[index].BoneNode, -1);
            EXPECT_EQ(table.Entries[index].Origin.Z, StateOriginZRaw);
            EXPECT_GT(table.Entries[index].NormalZ, static_cast<std::int16_t>(0));
        }

        EXPECT_EQ(table.Entries[0].HasSupport, 1U);
        EXPECT_EQ(table.Entries[1].HasSupport, 1U);
        EXPECT_EQ(table.Entries[2].HasSupport, 1U);
        EXPECT_EQ(table.Entries[3].HasSupport, 1U);
        EXPECT_EQ(table.Entries[0].SupportZRaw, StepTopRaw);
        EXPECT_EQ(table.Entries[1].SupportZRaw, StepTopRaw);
        EXPECT_EQ(table.Entries[2].SupportZRaw, 0);
        EXPECT_EQ(table.Entries[3].SupportZRaw, 0);
        EXPECT_EQ(table.Entries[0].Material, 4U);
        EXPECT_EQ(table.Entries[2].Material, 0U);
        EXPECT_EQ(table.Entries[0].ClearanceRaw, StateOriginZRaw - StepTopRaw);
        EXPECT_EQ(table.Entries[2].ClearanceRaw, StateOriginZRaw);
    }

    // 支撑表的长度与内容**跟着探针表变化**：8 个子体 ⇒ 8 条；缩短到 3 个 ⇒ 3 条。
    // 这是"没有左右硬编码"的结构性证据——表按 @c ProbeIndex / @c contactKind 泛化，而不是按腿分支。
    TEST(HostBackend, SubBodySupportTableFollowsProbeTableLength)
    {
        constexpr std::uint32_t Capacity{static_cast<std::uint32_t>(MaxDemoProbes)};
        constexpr std::int64_t StateOriginZRaw{RawLength(5, 10)};

        const ReferenceWorld world{MakeGroundWorld(0)};
        const Contacts::ContactKind kinds[Capacity]{
            Contacts::ContactKind::FootToe,
            Contacts::ContactKind::FootHeel,
            Contacts::ContactKind::Hand,
            Contacts::ContactKind::Knee,
            Contacts::ContactKind::Hip,
            Contacts::ContactKind::Tail,
            Contacts::ContactKind::Anchor,
            Contacts::ContactKind::Water,
        };
        DemoContactProbe probes[MaxDemoProbes]{};
        for (std::uint32_t index{0U}; index < Capacity; ++index)
        {
            // ProbeIndex 倒序：顺序必须等于**探针表顺序**，identity 由 ProbeIndex 回填。
            probes[index] = MakeBoxProbe(
                Capacity - index, kinds[index], RawMeters(static_cast<std::int64_t>(index)), RawLength(2, 100));
        }

        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = probes;
        input.ProbeCount = Capacity;
        input.StateOrigin = KernelRaw3{0, 0, StateOriginZRaw};
        input.RangeRaw = DefaultSupportProbeRangeRaw;

        DemoSubBodySupportTable table{};
        EXPECT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, table), Capacity);
        ASSERT_EQ(table.Count, Capacity);
        for (std::uint32_t index{0U}; index < Capacity; ++index)
        {
            EXPECT_EQ(table.Entries[index].SubBodyIndex, index);
            EXPECT_EQ(table.Entries[index].ProbeIndex, probes[index].ProbeIndex);
            EXPECT_EQ(table.Entries[index].Kind, kinds[index]);
            EXPECT_EQ(table.Entries[index].HasSupport, 1U);
            EXPECT_EQ(table.Entries[index].SupportZRaw, 0);
        }

        input.ProbeCount = 3U;
        DemoSubBodySupportTable shortened{};
        EXPECT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, shortened), 3U);
        ASSERT_EQ(shortened.Count, 3U);
        EXPECT_EQ(shortened.Entries[2].ProbeIndex, probes[2].ProbeIndex);
        EXPECT_EQ(shortened.Entries[2].Kind, kinds[2]);
    }

    // 去抖 = 规范 §9.7:676 的 @c debounce(nFrames = 2, hysteresis = 2 cm)，状态落在宿主：
    //   * 连续两帧命中才确认；
    //   * 未命中即清零，重新需要连续两帧；
    //   * 已确认后，面在 2 cm 带内变化不打断；跳出带则重新连续确认。
    TEST(HostBackend, SubBodySupportDebouncesWithTwoFramesAndTwoCentimetreHysteresis)
    {
        constexpr std::int64_t StateOriginZRaw{RawLength(5, 10)};  // 0.5 m
        DemoContactProbe probes[1]{
            MakeBoxProbe(0U, Contacts::ContactKind::FootToe, 0, RawLength(5, 100)),
        };

        const auto query = [&probes](const ReferenceWorld& InWorld, const DemoSubBodySupportTable& InPrevious) noexcept
        {
            DemoSubBodySupportInput input{};
            input.World = &InWorld;
            input.Probes = probes;
            input.ProbeCount = 1U;
            input.StateOrigin = KernelRaw3{0, 0, StateOriginZRaw};
            input.RangeRaw = DefaultSupportProbeRangeRaw;
            DemoSubBodySupportTable table{};
            (void)BuildDemoSubBodySupportTable(input, InPrevious, table);
            return table;
        };

        const ReferenceWorld flat{MakeGroundWorld(0)};

        const DemoSubBodySupportTable first{query(flat, DemoSubBodySupportTable{})};
        EXPECT_EQ(first.Entries[0].HasSupport, 1U);
        EXPECT_EQ(first.Entries[0].SupportZRaw, 0);
        EXPECT_EQ(first.Entries[0].HitStreak, 1U);
        EXPECT_EQ(first.Entries[0].Confirmed, 0U);

        const DemoSubBodySupportTable second{query(flat, first)};
        EXPECT_EQ(second.Entries[0].HitStreak, SupportDebounceFrames);
        EXPECT_EQ(second.Entries[0].Confirmed, 1U);

        const DemoSubBodySupportTable third{query(flat, second)};
        EXPECT_EQ(third.Entries[0].HitStreak, SupportDebounceFrames);
        EXPECT_EQ(third.Entries[0].Confirmed, 1U);

        // 地面下沉 5 m ⇒ 超出 0.8 m 量程 ⇒ 未命中，去抖清零。
        const DemoSubBodySupportTable missed{query(MakeGroundWorld(-RawMeters(5)), third)};
        EXPECT_EQ(missed.Entries[0].HasSupport, 0U);
        EXPECT_EQ(missed.Entries[0].HitStreak, 0U);
        EXPECT_EQ(missed.Entries[0].Confirmed, 0U);

        const DemoSubBodySupportTable again{query(flat, missed)};
        EXPECT_EQ(again.Entries[0].HitStreak, 1U);
        EXPECT_EQ(again.Entries[0].Confirmed, 0U);
        const DemoSubBodySupportTable reconfirmed{query(flat, again)};
        EXPECT_EQ(reconfirmed.Entries[0].Confirmed, 1U);

        // 迟滞：+1 cm（≤ 2 cm）视为同一张面，确认不打断；再跳到 +5 cm（相对上一面 4 cm > 2 cm）才重新确认。
        EXPECT_GT(SupportDebounceHysteresisRaw, 0);
        const DemoSubBodySupportTable inBand{query(MakeGroundWorld(RawLength(1, 100)), reconfirmed)};
        EXPECT_EQ(inBand.Entries[0].SupportZRaw, RawLength(1, 100));
        EXPECT_EQ(inBand.Entries[0].Confirmed, 1U);
        EXPECT_LE(inBand.Entries[0].SupportZRaw - reconfirmed.Entries[0].SupportZRaw, SupportDebounceHysteresisRaw);

        const DemoSubBodySupportTable outOfBand{query(MakeGroundWorld(RawLength(5, 100)), inBand)};
        EXPECT_EQ(outOfBand.Entries[0].SupportZRaw, RawLength(5, 100));
        EXPECT_GT(outOfBand.Entries[0].SupportZRaw - inBand.Entries[0].SupportZRaw, SupportDebounceHysteresisRaw);
        EXPECT_EQ(outOfBand.Entries[0].HitStreak, 1U);
        EXPECT_EQ(outOfBand.Entries[0].Confirmed, 0U);
    }

    // 内核合并：@ref StepDemoHostCharacter 每步重建支撑表，并把同一帧的内核接触点（同一个世界、
    // 同一个 ProbeIndex）合并进来。静止站姿下"宿主向下查询"与"内核接触点"必须给出**同一个**高度。
    TEST(HostBackend, SubBodySupportMergesKernelContactHeight)
    {
        const DemoGroundRegion region{MakeFlatRegion()};
        const ReferenceWorld world{BuildDemoHostWorld(&region, 1U)};
        const DemoHostCharacterConfig config{MakeSingleBothProbeConfig()};
        DemoHostCharacter character{MakeCharacter(RestHeight)};

        (void)RunFlat(world, character, config, Physics::ImpulseVector{}, 300U);

        ASSERT_EQ(character.SubBodySupport.Count, 1U);
        const DemoSubBodySupport& entry{character.SubBodySupport.Entries[0]};
        EXPECT_EQ(entry.ProbeIndex, 0U);
        EXPECT_EQ(entry.SubBodyIndex, 0U);
        EXPECT_EQ(entry.Role, Contacts::ProbeRole::Both);
        EXPECT_EQ(entry.Kind, Contacts::ContactKind::Hip);
        EXPECT_EQ(entry.HasSupport, 1U);
        EXPECT_EQ(entry.SupportZRaw, 0);
        EXPECT_EQ(entry.Confirmed, 1U);
        EXPECT_EQ(entry.KernelContacted, 1U);
        EXPECT_EQ(entry.KernelSupportZRaw, entry.SupportZRaw);
        EXPECT_EQ(entry.KernelMaterial, entry.Material);
    }

    // ===== 0c：规范 §9.7 的七个量 + proxyFollowRate =====
    //
    // 这一组同样不需要窗口 / GPU / 引擎：它锁住 §9.7 各量的**定义式**与边界，
    // 以及 C3（两层 skin 口径）与 8 mm 脚部 skin 下界。

    // stepMax / stepDown / proxyBottomZ / proxyBottomOffset：
    //   * stepMax 与内核冻结的 MaxStepHeight 同值；
    //   * stepDown + proxyBottomOffset == 查询量程（§9.7:673 的定义式）；
    //   * proxyBottomZ = 包含组在该子体水平位置的下包络（stand 组里胶囊底与脚盒底重合）。
    TEST(HostBackend, SubBodySupportComputesStepMaxStepDownAndProxyBottom)
    {
        constexpr std::int64_t StateOriginZRaw{RawLength(81, 100)};  // 0.81 m
        const DemoHostCharacterConfig config{MakeSyntheticStandConfig()};
        const ReferenceWorld world{MakeGroundWorld(0)};

        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = config.Probes;
        input.ProbeCount = config.ProbeCount;
        input.StateOrigin = KernelRaw3{0, 0, StateOriginZRaw};
        input.RangeRaw = DefaultSupportProbeRangeRaw;
        input.Policy = &config.Support;

        DemoSubBodySupportTable table{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, table), config.ProbeCount);
        ASSERT_EQ(table.Count, config.ProbeCount);

        // stand 组里躯干胶囊底 = 每脚合并盒底 = 状态位置 − 0.8 m（胶囊半高 0.5 + 半径 0.3）。
        const std::int64_t expectedBottomZ{StateOriginZRaw - RawLength(8, 10)};
        EXPECT_EQ(table.ProxyBottomMinZRaw, expectedBottomZ);
        // 首帧没有上一帧基准：限速器直接取目标，本步变化为 0。
        EXPECT_EQ(table.ProxyFollowValid, 1U);
        EXPECT_EQ(table.ProxyFollowZRaw, expectedBottomZ);
        EXPECT_EQ(table.ProxyFollowDeltaRaw, 0);

        for (std::uint32_t index{0U}; index < table.Count; ++index)
        {
            const DemoSubBodySupport& entry{table.Entries[index]};
            EXPECT_EQ(entry.StepMaxRaw, config.Support.MaxStepHeight);
            EXPECT_EQ(entry.ProxyBottomZRaw, expectedBottomZ);
            // §9.7:673 的定义式：扫掠长度 = stepDown + proxyBottomOffset。
            EXPECT_EQ(entry.StepDownRaw + entry.ProxyBottomOffsetRaw, input.RangeRaw);
            EXPECT_EQ(entry.HasSupport, 1U);
            EXPECT_EQ(entry.SlopeOK, 1U);  // 平地法线 +Z ⇒ cos = 1 ≥ cos45°
        }

        // 具体几何：趾盒心 0.72 m、跟盒 0.69 m（含胶囊底 0.80 m 的 0.08 / 0.11 差）。
        EXPECT_EQ(table.Entries[1].ProxyBottomOffsetRaw, RawLength(8, 10) - RawLength(72, 100));
        EXPECT_EQ(table.Entries[1].StepDownRaw, RawLength(72, 100));
        EXPECT_EQ(table.Entries[2].ProxyBottomOffsetRaw, RawLength(11, 100));
        EXPECT_EQ(table.Entries[2].StepDownRaw, RawLength(69, 100));
    }

    // 0d/1 第 2 条的 IK 目标折算量：@c VerticalHalfRaw 是 OBB 在**内核竖直轴**上的 AABB 投影半长
    // （与 @c SampleContainmentEnvelope 的下包络同一口径），盒底 = @c Origin.Z − 本值。
    // 它把一个"盒底落到支撑面"的目标折算成对子体参考点的竖直修正，逐子体 IK 只读这一个量。
    TEST(HostBackend, SubBodySupportComputesBoxVerticalHalf)
    {
        const DemoHostCharacterConfig config{MakeSyntheticStandConfig()};
        const ReferenceWorld world{MakeGroundWorld(0)};
        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = config.Probes;
        input.ProbeCount = config.ProbeCount;
        input.StateOrigin = KernelRaw3{0, 0, RawLength(81, 100)};
        input.RangeRaw = DefaultSupportProbeRangeRaw;
        input.Policy = &config.Support;

        DemoSubBodySupportTable table{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, table), config.ProbeCount);

        // 轴对齐盒（@c LocalRotation* 全零 ⇒ 单位阵）⇒ 竖直半长 = 盒局部 Z 半长；
        // 胶囊 = 半高 + 半径；球 = 半径（三者都是"参考点到下包络"的距离）。
        EXPECT_EQ(table.Entries[0].VerticalHalfRaw, config.Probes[0].CapsuleHalfHeightRaw + config.Probes[0].RadiusRaw);
        EXPECT_EQ(table.Entries[1].VerticalHalfRaw, config.Probes[1].HalfExtents.Z);
        EXPECT_EQ(table.Entries[2].VerticalHalfRaw, config.Probes[2].HalfExtents.Z);
        for (std::uint32_t index{0U}; index < table.Count; ++index)
        {
            const DemoSubBodySupport& entry{table.Entries[index]};
            const DemoContactProbe& probe{config.Probes[index]};
            if (entry.Shape == Contacts::ShapeKind::Box)
            {
                EXPECT_GT(entry.VerticalHalfRaw, 0);
            }
            else if (entry.Shape == Contacts::ShapeKind::Capsule)
            {
                EXPECT_EQ(entry.VerticalHalfRaw, probe.CapsuleHalfHeightRaw + probe.RadiusRaw);
            }
            else
            {
                EXPECT_EQ(entry.VerticalHalfRaw, probe.RadiusRaw);
            }
        }
    }

    // 旋转盒的竖直半长：绕内核 X 轴转 45° 时，竖直投影 = (h_y + h_z)/√2（OBB 的 AABB 半长）。
    // 这条锁住"IK 目标随盒朝向变化"，避免把竖直半长当成常数半长。
    TEST(HostBackend, SubBodySupportBoxVerticalHalfFollowsOrientation)
    {
        const ReferenceWorld world{MakeGroundWorld(0)};
        constexpr std::int64_t HalfX{RawLength(3, 100)};
        constexpr std::int64_t HalfY{RawLength(6, 100)};
        constexpr std::int64_t HalfZ{RawLength(9, 100)};

        DemoContactProbe probe{};
        probe.ProbeIndex = 0U;
        probe.Role = Contacts::ProbeRole::ContactProbe;
        probe.Kind = Contacts::ContactKind::FootToe;
        probe.Shape = Contacts::ShapeKind::Box;
        probe.BoneNode = -1;
        probe.Offset = KernelRaw3{0, 0, 0};
        probe.HalfExtents = KernelRaw3{HalfX, HalfY, HalfZ};
        const double angle{0.25 * 3.14159265358979323846};  // 45°
        probe.LocalRotationX = Contacts::QuantizeNormalAxis(std::sin(angle * 0.5));
        probe.LocalRotationY = 0;
        probe.LocalRotationZ = 0;
        probe.LocalRotationW = Contacts::QuantizeNormalAxis(std::cos(angle * 0.5));

        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = &probe;
        input.ProbeCount = 1U;
        input.StateOrigin = KernelRaw3{0, 0, RawLength(2, 1)};
        input.RangeRaw = DefaultSupportProbeRangeRaw;
        const Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        input.Policy = &policy;

        DemoSubBodySupportTable table{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, table), 1U);
        const double expected{(MetersOf(HalfY) + MetersOf(HalfZ)) * std::sqrt(0.5)};
        EXPECT_NEAR(MetersOf(table.Entries[0].VerticalHalfRaw), expected, 1.0e-4);
        // 45° 投影必须**大于**任一单轴半长、小于两者之和（(h_y + h_z)/√2 ≈ 1.06·h_z）。
        EXPECT_GT(table.Entries[0].VerticalHalfRaw, HalfZ);
        EXPECT_LT(table.Entries[0].VerticalHalfRaw, HalfY + HalfZ);
    }

    // slopeOK 的 45° 边界：恰好 45° 必须**可爬**（法线余弦 = MaxSlopeCosRaw = 23170，边界包含），
    // 63.43° 必须**不可爬**（14654 < 23170）。两条都用宿主向下扫掠的真实法线。
    TEST(HostBackend, SubBodySupportSlopeOKMatchesTheFortyFiveDegreeBoundary)
    {
        const Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        EXPECT_EQ(policy.MaxSlopeCosRaw, 23170);

        DemoContactProbe probe{};
        probe.ProbeIndex = 0U;
        probe.Role = Contacts::ProbeRole::ContactProbe;
        probe.Kind = Contacts::ContactKind::FootToe;
        probe.Shape = Contacts::ShapeKind::Sphere;
        probe.BoneNode = -1;
        probe.RadiusRaw = RawLength(1, 10);  // 0.1 m

        DemoSubBodySupportInput input{};
        input.Probes = &probe;
        input.ProbeCount = 1U;
        input.RangeRaw = RawLength(2, 1);
        input.Policy = &policy;

        // 一段平面斜坡 z = (rise/run)·x，覆盖 x ∈ [0, run] m、y ∈ [0, 4] m：
        // 顶点序让法线指向 +z 一侧（与 Test/Fixtures 的 AddRamp 同一构造，这里内联以免引入
        // HostHarness.h 的 RawMeters 与本套件的 HostGeometry::RawMeters 二义）。
        const auto buildRamp =
            [](HostGeometry::ReferenceWorld& InOutWorld, std::int64_t InRunRaw, std::int64_t InRiseRaw) -> bool
        {
            const std::uint32_t mesh{HostGeometry::AddMesh(
                InOutWorld, 1U, 0U, static_cast<std::uint16_t>(Contacts::SurfaceFlag::SupportCapable))};
            if (mesh >= HostGeometry::MaxGeometryMeshes)
            {
                return false;
            }
            const std::int64_t y1{RawLength(4, 1)};
            const bool first{HostGeometry::AddMeshTriangle(InOutWorld,
                                                           mesh,
                                                           KernelRaw3{0, 0, 0},
                                                           KernelRaw3{InRunRaw, 0, InRiseRaw},
                                                           KernelRaw3{InRunRaw, y1, InRiseRaw})};
            const bool second{HostGeometry::AddMeshTriangle(
                InOutWorld, mesh, KernelRaw3{0, 0, 0}, KernelRaw3{InRunRaw, y1, InRiseRaw}, KernelRaw3{0, y1, 0})};
            return first && second;
        };

        // ① 恰好 45°：run = rise ⇒ 平面 z = x，法线 ∝ (−1, 0, 1)。
        HostGeometry::ReferenceWorld shallow{};
        ASSERT_TRUE(buildRamp(shallow, RawLength(4, 1), RawLength(4, 1)));
        input.World = &shallow;
        input.StateOrigin = KernelRaw3{RawLength(2, 1), RawLength(2, 1), RawLength(3, 1)};
        DemoSubBodySupportTable accepted{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, accepted), 1U);
        EXPECT_EQ(accepted.Entries[0].HasSupport, 1U);
        EXPECT_EQ(accepted.Entries[0].NormalZ, policy.MaxSlopeCosRaw);
        EXPECT_EQ(accepted.Entries[0].SlopeOK, 1U);
        std::printf("SLOPEOK fortyfive.normal_z_raw=%d max_slope_cos_raw=%d slope_ok=%u\n",
                    static_cast<int>(accepted.Entries[0].NormalZ),
                    static_cast<int>(policy.MaxSlopeCosRaw),
                    static_cast<unsigned int>(accepted.Entries[0].SlopeOK));

        // ② 63.43°：run 4 / rise 8 ⇒ 平面 z = 2x，法线 ∝ (−8, 0, 4)，余弦 ≈ 0.4472 ⇒ 14654。
        HostGeometry::ReferenceWorld steep{};
        ASSERT_TRUE(buildRamp(steep, RawLength(4, 1), RawLength(8, 1)));
        input.World = &steep;
        input.StateOrigin = KernelRaw3{RawLength(1, 1), RawLength(2, 1), RawLength(3, 1)};
        DemoSubBodySupportTable rejected{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, rejected), 1U);
        EXPECT_EQ(rejected.Entries[0].HasSupport, 1U);  // 有朝上的支撑面……
        EXPECT_LT(rejected.Entries[0].NormalZ, policy.MaxSlopeCosRaw);
        EXPECT_EQ(rejected.Entries[0].SlopeOK, 0U);  // ……但坡度超限，不可爬
        std::printf("SLOPEOK steep.normal_z_raw=%d max_slope_cos_raw=%d slope_ok=%u\n",
                    static_cast<int>(rejected.Entries[0].NormalZ),
                    static_cast<int>(policy.MaxSlopeCosRaw),
                    static_cast<unsigned int>(rejected.Entries[0].SlopeOK));
    }

    // proxyFollowRate：把每步的代理下包络变化钳到 rate·dt（规范 §9.7 的第 8 个量）。
    TEST(HostBackend, ProxyFollowRateLimitsTheVerticalProposal)
    {
        const ReferenceWorld world{MakeGroundWorld(0)};
        DemoContactProbe probe{};
        probe.ProbeIndex = 0U;
        probe.Role = Contacts::ProbeRole::Containment;
        probe.Kind = Contacts::ContactKind::Hip;
        probe.Shape = Contacts::ShapeKind::Sphere;
        probe.BoneNode = -1;
        probe.RadiusRaw = RawLength(3, 10);  // 0.3 m ⇒ 包络底 = 状态位置 − 0.3

        Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        DemoSubBodySupportInput input{};
        input.World = &world;
        input.Probes = &probe;
        input.ProbeCount = 1U;
        input.RangeRaw = DefaultSupportProbeRangeRaw;
        input.Policy = &policy;
        input.ProxyFollowRateRaw = RawLength(1, 2);  // 0.5 m/s
        input.Delta = Time::TickDelta{1U, 60U, 0U};

        input.StateOrigin = KernelRaw3{0, 0, RawLength(1, 1)};
        DemoSubBodySupportTable seeded{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, DemoSubBodySupportTable{}, seeded), 1U);
        EXPECT_EQ(seeded.ProxyFollowValid, 1U);
        EXPECT_EQ(seeded.ProxyFollowZRaw, seeded.ProxyBottomMinZRaw);
        EXPECT_EQ(seeded.ProxyFollowDeltaRaw, 0);

        // 目标一步上跳 0.2 m：限速把它钳到 0.5 m/s × 1/60 s = 8.333 mm。
        input.StateOrigin = KernelRaw3{0, 0, RawLength(1, 1) + RawLength(1, 5)};
        DemoSubBodySupportTable limited{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, seeded, limited), 1U);
        const std::int64_t maxStepRaw{RawLength(1, 2) / 60};
        EXPECT_EQ(limited.ProxyBottomMinZRaw - seeded.ProxyBottomMinZRaw, RawLength(1, 5));
        EXPECT_EQ(limited.ProxyFollowDeltaRaw, maxStepRaw);
        EXPECT_EQ(limited.ProxyFollowZRaw, seeded.ProxyFollowZRaw + maxStepRaw);
        EXPECT_LT(limited.ProxyFollowDeltaRaw, limited.ProxyBottomMinZRaw - seeded.ProxyFollowZRaw);

        // rate ≤ 0 关闭限速：直接取目标。
        input.ProxyFollowRateRaw = 0;
        DemoSubBodySupportTable unlimited{};
        ASSERT_EQ(BuildDemoSubBodySupportTable(input, seeded, unlimited), 1U);
        EXPECT_EQ(unlimited.ProxyFollowZRaw, unlimited.ProxyBottomMinZRaw);
        EXPECT_EQ(unlimited.ProxyFollowDeltaRaw, unlimited.ProxyBottomMinZRaw - seeded.ProxyFollowZRaw);
    }

    // 脚部 skin（0c）：
    //   * **接触层**脚盒的下界 max(最小半长的 10%, 8 mm)——信号连续性；
    //   * 生效 skin = 自身值 > 0 时用它，否则回落策略值；
    //   * **包含组**按自身形状尺度的 10%、整组同值 == Slide 的单值 skin（§3 相抵）；
    //   * 两层**可以不同**——C3 不是通用不变量，而是 `role = Both` 的前置条件（同一个形状不能对
    //     两层报出两个 skin；`EffectiveProbeSkinRaw` 就是那个唯一值）。
    TEST(HostBackend, FootSkinFloorIsEightMillimetresAndEffectiveSkinIsPerSubBody)
    {
        using Host::Backend::EffectiveProbeSkinRaw;
        using Host::Backend::MakeFootSkinWidthRaw;
        using Host::Backend::MinimumFootSkinRaw;

        // ① 10% 低于下界时取 8 mm：0.01 m 最小半长 ⇒ 1 mm < 8 mm。
        EXPECT_EQ(MakeFootSkinWidthRaw(RawLength(1, 100)), MinimumFootSkinRaw);
        EXPECT_EQ(MinimumFootSkinRaw, RawLength(8, 1000));
        EXPECT_EQ(MakeFootSkinWidthRaw(0), MinimumFootSkinRaw);
        // ② 10% 高于下界时按 10%：0.2 m ⇒ 20 mm。
        EXPECT_EQ(MakeFootSkinWidthRaw(RawLength(2, 10)), RawLength(2, 100));

        Contacts::SupportPolicy policy{Contacts::MakeDefaultSupportPolicy()};
        policy.SkinWidth = static_cast<std::int32_t>(RawLength(5, 1000));  // 5 mm
        DemoContactProbe probe{};
        EXPECT_EQ(EffectiveProbeSkinRaw(probe, policy), policy.SkinWidth);
        probe.SkinWidthRaw = static_cast<std::int32_t>(RawLength(8, 1000));
        EXPECT_EQ(EffectiveProbeSkinRaw(probe, policy), probe.SkinWidthRaw);

        // ③ 包含组整组同值，且 == Slide 的单值 skin（否则三偏移相抵不成立）。
        const DemoHostCharacterConfig config{MakeSyntheticStandConfig()};
        std::int32_t containmentSkin{0};
        for (std::uint32_t index{0U}; index < config.ProbeCount; ++index)
        {
            const DemoContactProbe& entry{config.Probes[index]};
            if (!Host::Backend::IsDemoContainmentProbe(entry))
            {
                continue;
            }
            const std::int32_t skin{EffectiveProbeSkinRaw(entry, config.Support)};
            containmentSkin = (containmentSkin == 0) ? skin : containmentSkin;
            EXPECT_EQ(skin, config.Support.SkinWidth);  // 与 Slide 的单值 skin 一致
            EXPECT_EQ(skin, containmentSkin);           // 整组同一个值
        }
        EXPECT_GT(containmentSkin, 0);

        // ④ 两层可以不同：Demo 实机口径是接触 8 mm、包含 6 mm（各自生效）。
        DemoContactProbe contact{};
        contact.SkinWidthRaw = static_cast<std::int32_t>(RawLength(8, 1000));
        DemoContactProbe containment{};
        containment.SkinWidthRaw = static_cast<std::int32_t>(RawLength(6, 1000));
        EXPECT_EQ(EffectiveProbeSkinRaw(contact, config.Support), contact.SkinWidthRaw);
        EXPECT_EQ(EffectiveProbeSkinRaw(containment, config.Support), containment.SkinWidthRaw);
        EXPECT_NE(EffectiveProbeSkinRaw(contact, config.Support), EffectiveProbeSkinRaw(containment, config.Support));

        // ⑤ C3 是 `role = Both` 的前置条件：同一个形状两层读到的是同一个值。
        DemoContactProbe both{};
        both.Role = Contacts::ProbeRole::Both;
        both.SkinWidthRaw = static_cast<std::int32_t>(RawLength(7, 1000));
        EXPECT_EQ(EffectiveProbeSkinRaw(both, config.Support), both.SkinWidthRaw);
    }

}  // namespace Cbl::Tests
