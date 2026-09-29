// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoRunner.cpp
 * @brief 测试场景的装配、主循环与收尾。
 */

#include <Core/DemoRunner.h>

#include <Animation/AnimationPlayer.h>
#include <Asset/GltfLoader.h>
#include <Core/FrameInput.h>
#include <Core/Screenshot.h>
#include <Core/Window.h>
#include <Debug/CharacterDebugView.h>
#include <Debug/DebugDraw.h>
#include <Debug/DebugOverlay.h>
#include <Host/Backend/DemoHostCharacter.h>
#include <Host/Backend/HostInput.h>
#include <Render/SceneRenderer.h>
#include <Render/SkinnedModel.h>
#include <Scene/Camera.h>
#include <Scene/TestScene.h>

#include <glad/glad.h>
#include <SDL3/SDL.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

// 资产目录由构建系统注入，保证不依赖进程工作目录。
#ifndef CBL_DEMO_ASSET_DIR
#define CBL_DEMO_ASSET_DIR "assets"
#endif

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Asset = Cbl::Demo::Asset;
    namespace Render = Cbl::Demo::Render;
    namespace Scene = Cbl::Demo::Scene;
    namespace Debug = Cbl::Demo::Debug;
    namespace Animation = Cbl::Demo::Animation;

    using CommandLine = Cbl::Demo::Core::CommandLine;
    using InputContext = Cbl::Demo::Core::InputContext;
    using Window = Cbl::Demo::Core::Window;
    using WindowConfig = Cbl::Demo::Core::WindowConfig;
    using OverlayState = Cbl::Demo::Debug::OverlayState;
    using SceneRenderer = Cbl::Demo::Render::SceneRenderer;
    using Camera = Cbl::Demo::Scene::Camera;
    namespace Core = Cbl::Demo::Core;

    namespace HostBackend = Cbl::Host::Backend;
    namespace HostGeometry = Cbl::Host::Geometry;
    namespace Kernel = Cbl::Kernel;

    // 角色默认质量，单位 kg；与 §8 的换算式同口径。
    constexpr double CharacterMassKilograms{80.0};

    // 足端探针的**初值**半径，单位 m；站立测量成功后会被真实的脚高替换。
    constexpr double FootProbeRadiusMeters{0.06};

    // 跟随相机相对角色的注视点抬高量，单位 m。
    constexpr float FollowEyeHeightMeters{0.95F};

    // 调试可视化一次最多画多少个接触点。
    constexpr size_t MaxDebugContacts{32U};

    // 相对资产目录。
    constexpr const char* DefaultModelRelativePath = "/UniversalAnimationLibrary/UAL1_Standard.glb";

    // 单帧最大步长，避免窗口拖动后动画跳变。
    constexpr float MaxFrameDeltaSeconds = 0.1F;

    constexpr float DegreesToRadians{0.017453292F};

    struct DemoContext
    {
        std::optional<Window> WindowHandle;
        Scene::TestScene Scene;
        Render::SceneRenderer SceneRenderer;
        Render::SkinnedModel CharacterModel;
        Debug::DebugDraw DebugDrawer;
        Debug::CharacterDebugView DebugView;
        Debug::DebugOverlay Overlay;
        Scene::Camera Camera;
        InputContext Input;

        Asset::GltfAsset Asset;
        Animation::AnimationPlayer Player;
        std::vector<Math::Mat4> JointMatrices;
        bool AssetLoaded{false};

        int32_t RenderedFrames{0};
        int32_t DrawableWidth{0};
        int32_t DrawableHeight{0};
        float SmoothedFrameMilliseconds{0.0F};
        uint64_t PreviousCounter{0};
        uint64_t CounterFrequency{1};

        // ===== 内核宿主（M1）：角色由内核驱动，探针 → 快照 → 接触 → 扫掠闭环 =====
        HostGeometry::ReferenceWorld HostWorld;
        HostBackend::DemoHostCharacter HostCharacter;
        HostBackend::DemoHostCharacterConfig HostConfig;
        HostBackend::DemoStepInput HostStep;
        std::uint32_t HostGroundCount{0U};
        double AccumulatedSeconds{0.0};
        bool HostActive{false};

        // 探针绑定的骨骼节点（资产缺失时为 −1）。
        int32_t LeftToeNode{-1};
        int32_t RightToeNode{-1};
        int32_t LeftHeelNode{-1};
        int32_t RightHeelNode{-1};
        int32_t HeadNode{-1};
        int32_t PelvisNode{-1};
        int32_t ChestNode{-1};

        /** 站立时的脚底高度与"已测量"标志；脚球半径由它推出。 */
        double StandingSoleY{0.0};

        bool StandingMeasured{false};

        // 供 HUD 显示。
        const char* GlVersion{"?"};
        const char* RendererName{"?"};
    };

    /** @return 第一个存在的节点名；都没有时返回 −1。 */
    [[nodiscard]] int32_t FindFirstNode(const Asset::GltfAsset& InAsset,
                                        const char* InFirst,
                                        const char* InSecond) noexcept
    {
        const int32_t first{InAsset.FindNode(InFirst)};
        if (first >= 0)
        {
            return first;
        }
        return (InSecond != nullptr) ? InAsset.FindNode(InSecond) : -1;
    }

    /**
     * 内核系（Z 上）的定标位置换算成 Demo 世界（Y 上）的米。
     *
     * 约定：**规范化状态位置 = 模型原点**（脚底），因此模型矩阵就是这一点的平移。
     * 探针偏移都是"相对模型原点"的量，两者相加才是探针的世界位置。
     */
    [[nodiscard]] Math::Vec3 KernelToDemoPosition(const Kernel::Physics::CanonicalState& InState,
                                                  double InHeightOffsetMeters) noexcept
    {
        return Math::Vec3{
            static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionX)),
            static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionZ) + InHeightOffsetMeters),
            static_cast<float>(Kernel::Math::DequantizePosition(InState.PositionY))};
    }

    /** 世界装配：地面分区进参考世界，材质摩擦表按场景材质给出。 */
    void BuildHostWorld(DemoContext& InOutContext)
    {
        const Scene::SceneCollision& collision{InOutContext.Scene.GetCollision()};

        std::vector<HostBackend::DemoGroundRegion> regions;
        collision.ForEachGroundRegion(
            [&regions](float InMinX,
                       float InMaxX,
                       float InMinZ,
                       float InMaxZ,
                       float InHeight,
                       Scene::SurfaceMaterial InMaterial)
            {
                HostBackend::DemoGroundRegion region{};
                region.MinX = HostGeometry::RawMeters(static_cast<std::int64_t>(InMinX));
                region.MaxX = HostGeometry::RawMeters(static_cast<std::int64_t>(InMaxX));
                region.MinY = HostGeometry::RawMeters(static_cast<std::int64_t>(InMinZ));
                region.MaxY = HostGeometry::RawMeters(static_cast<std::int64_t>(InMaxZ));
                region.Height = HostGeometry::RawMeters(static_cast<std::int64_t>(InHeight));
                region.Material = static_cast<std::uint16_t>(InMaterial);
                region.Flags = static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable);
                regions.push_back(region);
            });

        std::uint32_t dropped{0U};
        InOutContext.HostWorld = HostBackend::BuildDemoHostWorld(regions.data(), regions.size(), &dropped);
        InOutContext.HostGroundCount = static_cast<std::uint32_t>(regions.size());

        // 材质摩擦表：索引 = 材质编号（SurfaceMaterial 的序号）。
        for (int32_t material = 0; material < 6; ++material)
        {
            const float friction{Scene::SceneCollision::FrictionOf(static_cast<Scene::SurfaceMaterial>(material))};
            (void)HostGeometry::SetMaterialFriction(InOutContext.HostWorld,
                                                    static_cast<std::uint32_t>(material),
                                                    static_cast<std::uint16_t>(Kernel::Math::QuantizeToRawBits(
                                                        static_cast<double>(friction), 32768.0, 0, 32767)));
        }

        // 探针布局：躯干球 + 头部球（都是接触生产者）+ 双足。
        InOutContext.HostConfig = HostBackend::MakeDemoHostCharacterConfig(CharacterMassKilograms);

        // ===== 每个发力点一个检测体（规范 §9.2 的 SubBody）=====
        // 探针绑定到实际骨骼，偏移每帧由骨骼的场景空间位置推出；不再用一个大球代表整个角色。
        InOutContext.LeftToeNode = FindFirstNode(InOutContext.Asset, "ball_l", "foot_l");
        InOutContext.RightToeNode = FindFirstNode(InOutContext.Asset, "ball_r", "foot_r");
        InOutContext.LeftHeelNode = FindFirstNode(InOutContext.Asset, "foot_l", "calf_l");
        InOutContext.RightHeelNode = FindFirstNode(InOutContext.Asset, "foot_r", "calf_r");
        InOutContext.HeadNode = InOutContext.Asset.FindNode("Head");
        InOutContext.PelvisNode = FindFirstNode(InOutContext.Asset, "pelvis", "root");
        InOutContext.ChestNode = FindFirstNode(InOutContext.Asset, "spine_03", "spine_01");

        std::uint32_t probeCount{0U};
        const auto addFootProbe =
            [&InOutContext, &probeCount](int32_t InNode, Kernel::Contacts::ContactKind InKind, double InRadiusMeters)
        {
            if ((InNode < 0) || (probeCount >= HostBackend::MaxDemoProbes))
            {
                return;
            }
            HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[probeCount]};
            probe.ProbeIndex = probeCount;
            probe.Role = Kernel::Contacts::ProbeRole::ContactProbe;
            probe.Kind = InKind;
            probe.RadiusRaw = HostGeometry::RawLength(static_cast<std::int64_t>(InRadiusMeters * 1000.0), 1000);
            probe.BoneNode = InNode;
            ++probeCount;
        };

        // 脚：趾球 + 脚跟各一个球，半径由绑定姿势的脚高推出（见 UpdateHostCharacter 的测量）。
        addFootProbe(InOutContext.LeftToeNode, Kernel::Contacts::ContactKind::FootToe, FootProbeRadiusMeters);
        addFootProbe(InOutContext.LeftHeelNode, Kernel::Contacts::ContactKind::FootHeel, FootProbeRadiusMeters * 0.8);
        addFootProbe(InOutContext.RightToeNode, Kernel::Contacts::ContactKind::FootToe, FootProbeRadiusMeters);
        addFootProbe(InOutContext.RightHeelNode, Kernel::Contacts::ContactKind::FootHeel, FootProbeRadiusMeters * 0.8);

        // 头：贴着头骨的球，防止头部穿墙。
        if ((InOutContext.HeadNode >= 0) && (probeCount < HostBackend::MaxDemoProbes))
        {
            HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[probeCount]};
            probe.ProbeIndex = probeCount;
            probe.Role = Kernel::Contacts::ProbeRole::ContactProbe;
            probe.Kind = Kernel::Contacts::ContactKind::Wall;
            probe.RadiusRaw = HostGeometry::RawLength(120, 1000);
            probe.BoneNode = InOutContext.HeadNode;
            ++probeCount;
        }
        InOutContext.HostConfig.ProbeCount = probeCount;

        // 包含层：躯干胶囊（骨盆 → 胸腔），由 UpdateHostCharacter 每帧按骨骼更新。
        InOutContext.HostConfig.SweepRadiusRaw = HostGeometry::RawLength(200, 1000);

        // 初始状态：模型原点（脚底所在的水平面）略高于地面，第一帧由重力落到静止高度。
        Kernel::Physics::CanonicalStateSpec spec{};
        spec.PositionZ = 0.05;
        spec.MassKilograms = CharacterMassKilograms;
        InOutContext.HostCharacter.State = Kernel::Physics::MakeCanonicalState(spec);

        InOutContext.HostStep.World = InOutContext.HostWorld;
        InOutContext.HostActive = true;

        std::printf("内核宿主: 地面分区 %u、图元已装入 %u（丢弃 %u）、探针 %u；足骨 趾左=%d 趾右=%d 跟左=%d "
                    "跟右=%d 头=%d 骨盆=%d 胸=%d\n",
                    InOutContext.HostGroundCount,
                    InOutContext.HostWorld.BoxCount,
                    dropped,
                    InOutContext.HostConfig.ProbeCount,
                    InOutContext.LeftToeNode,
                    InOutContext.RightToeNode,
                    InOutContext.LeftHeelNode,
                    InOutContext.RightHeelNode,
                    InOutContext.HeadNode,
                    InOutContext.PelvisNode,
                    InOutContext.ChestNode);
    }

    /** @return 角色的世界模型矩阵（内核状态 → Demo 系平移）；渲染与调试可视化必须共用它。 */
    [[nodiscard]] Math::Mat4 MakeCharacterModelTransform(const DemoContext& InContext) noexcept
    {
        if (!InContext.HostActive)
        {
            return Math::Mat4{1.0F};
        }
        return glm::translate(Math::Mat4{1.0F}, KernelToDemoPosition(InContext.HostCharacter.State, 0.0));
    }

    /** 把内核配置里的探针转成调试层认识的碰撞代理描述。 */
    [[nodiscard]] std::uint32_t CollectCollisionSpheres(const DemoContext& InContext,
                                                        Debug::CollisionSphere* OutSpheres,
                                                        std::uint32_t InCapacity) noexcept
    {
        std::uint32_t count{0U};
        for (std::uint32_t index = 0U; (index < InContext.HostConfig.ProbeCount) && (count < InCapacity); ++index)
        {
            const HostBackend::DemoContactProbe& probe{InContext.HostConfig.Probes[index]};
            Debug::CollisionSphere& sphere{OutSpheres[count]};
            sphere.OffsetX = probe.Offset.X;
            sphere.OffsetY = probe.Offset.Y;
            sphere.OffsetZ = probe.Offset.Z;
            sphere.RadiusRaw = probe.RadiusRaw;
            sphere.SkinWidthRaw = InContext.HostConfig.Support.SkinWidth;
            sphere.Kind = static_cast<std::uint8_t>(probe.Kind);
            sphere.ProbeIndex = probe.ProbeIndex;
            ++count;
        }
        return count;
    }

    /** 从内核快照的冷区取接触点，换算成 Demo 系世界坐标。 */
    [[nodiscard]] std::uint32_t CollectContactPoints(const DemoContext& InContext,
                                                     Math::Vec3* OutPoints,
                                                     std::uint32_t InCapacity) noexcept
    {
        const Kernel::Contacts::ActorContacts segment{
            Kernel::Contacts::GetActorContacts(InContext.HostCharacter.Snapshot, 0U)};
        if ((segment.Cold == nullptr) || (segment.Hot == nullptr))
        {
            return 0U;
        }

        std::uint32_t count{0U};
        for (std::uint32_t index = 0U; (index < segment.Count) && (count < InCapacity); ++index)
        {
            const Kernel::Contacts::ContactCold& cold{segment.Cold[index]};
            OutPoints[count] = Math::Vec3{static_cast<float>(Kernel::Contacts::DequantizeContactPosition(cold.PointX)),
                                          static_cast<float>(Kernel::Contacts::DequantizeContactPosition(cold.PointZ)),
                                          static_cast<float>(Kernel::Contacts::DequantizeContactPosition(cold.PointY))};
            ++count;
        }
        return count;
    }

    /** 跟随：轨道相机每帧对齐角色（Demo 系）。 */
    void SyncFollowCamera(DemoContext& InOutContext) noexcept
    {
        if (!InOutContext.HostActive || (InOutContext.Camera.GetMode() != Scene::CameraMode::Orbit) ||
            !InOutContext.Input.FollowCharacter)
        {
            return;
        }

        InOutContext.Camera.SetTarget(KernelToDemoPosition(InOutContext.HostCharacter.State, FollowEyeHeightMeters));
    }

    /** 推进内核：固定物理率累加 + 意图/授权 + 一步闭环 + 速度驱动动画。 */
    void UpdateHostCharacter(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
    {
        if (!InOutContext.HostActive || !InOutContext.AssetLoaded)
        {
            return;
        }

        // 无人值守验收：合成输入替掉设备输入，其余链路（意图 → 授权 → 探针 → 扫掠）完全一致。
        if (InOutContext.RenderedFrames < InOptions.AutoWalkFrames)
        {
            InOutContext.Input.MoveForward = true;
            InOutContext.Input.Sprint = false;
        }

        const double deltaSeconds{static_cast<double>(InDeltaSeconds)};
        InOutContext.AccumulatedSeconds += (deltaSeconds > InOutContext.HostConfig.MaxFrameDeltaSeconds)
                                               ? InOutContext.HostConfig.MaxFrameDeltaSeconds
                                               : deltaSeconds;

        const double fixedDelta{Kernel::Time::GetDeltaSeconds(InOutContext.HostConfig.Delta)};
        if (!(fixedDelta > 0.0))
        {
            return;
        }

        // 探针偏移每帧由**骨骼在当前姿势下的场景空间位置**推出（探针 = 骨骼上的检测体），
        // 坐标系换算：Demo 是 (x, y, z)_Yup，内核是 (x, z, y)_Zup，偏移相对模型原点 = 状态位置。
        const std::vector<Math::Mat4>& nodeGlobals{InOutContext.Player.GetNodeGlobals()};

        // 站立时的"脚底到模型原点"高度：只测一次（绑定姿势），它决定模型原点落在哪。
        if (!InOutContext.StandingMeasured)
        {
            double soleY{0.0};
            bool hasSole{false};
            for (const Math::Mat4& node : nodeGlobals)
            {
                const double y{static_cast<double>(node[3][1])};
                if (!hasSole || (y < soleY))
                {
                    soleY = y;
                    hasSole = true;
                }
            }
            const int32_t toeNode{InOutContext.LeftToeNode};
            if (hasSole && (toeNode >= 0) && (toeNode < static_cast<int32_t>(nodeGlobals.size())))
            {
                const double toeY{static_cast<double>(nodeGlobals[static_cast<size_t>(toeNode)][3][1])};
                // 脚球半径 = 趾骨到脚底的高度：球心在趾骨上时球面正好落在脚底。
                const double footRadius{std::max(0.03, toeY - soleY)};
                InOutContext.StandingSoleY = soleY;
                for (std::uint32_t index = 0U; index < InOutContext.HostConfig.ProbeCount; ++index)
                {
                    HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
                    const bool foot{(probe.Kind == Kernel::Contacts::ContactKind::FootToe) ||
                                    (probe.Kind == Kernel::Contacts::ContactKind::FootHeel)};
                    if (foot)
                    {
                        const double scale{(probe.Kind == Kernel::Contacts::ContactKind::FootHeel) ? 0.8 : 1.0};
                        probe.RadiusRaw = HostGeometry::RawLength(
                            static_cast<std::int64_t>(std::lround(footRadius * scale * 1000.0)), 1000);
                    }
                }
                InOutContext.StandingMeasured = true;
                std::printf("探针几何: 脚底 y=%.3f m、趾高 %.3f m（脚球半径 %.3f m）、探针 %u 个\n",
                            soleY,
                            toeY - soleY,
                            footRadius,
                            InOutContext.HostConfig.ProbeCount);
            }
        }

        std::uint32_t probeOffsetCount{0U};
        for (std::uint32_t index = 0U; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if ((probe.BoneNode < 0) || (probe.BoneNode >= static_cast<int32_t>(nodeGlobals.size())))
            {
                continue;
            }

            const Math::Vec3 bone{Math::Vec3{nodeGlobals[static_cast<size_t>(probe.BoneNode)][3]}};

            HostBackend::DemoProbePosition& entry{InOutContext.HostStep.ProbeOffsets[probeOffsetCount]};
            entry.ProbeIndex = probe.ProbeIndex;
            entry.Offset = HostGeometry::KernelRaw3{
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(bone.x * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(bone.z * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(bone.y * 1000.0F)), 1000)};
            ++probeOffsetCount;
        }
        InOutContext.HostStep.ProbeOffsetCount = probeOffsetCount;

        // 包含层：躯干胶囊（骨盆 → 胸腔）随姿势更新；它**不参与支撑**，只负责阻挡与去穿透。
        if ((InOutContext.PelvisNode >= 0) && (InOutContext.ChestNode >= 0) &&
            (InOutContext.PelvisNode < static_cast<int32_t>(nodeGlobals.size())) &&
            (InOutContext.ChestNode < static_cast<int32_t>(nodeGlobals.size())))
        {
            const Math::Vec3 pelvis{Math::Vec3{nodeGlobals[static_cast<size_t>(InOutContext.PelvisNode)][3]}};
            const Math::Vec3 chest{Math::Vec3{nodeGlobals[static_cast<size_t>(InOutContext.ChestNode)][3]}};
            InOutContext.HostConfig.SweepCapsuleA = HostGeometry::KernelRaw3{
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(pelvis.x * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(pelvis.z * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(pelvis.y * 1000.0F)), 1000)};
            InOutContext.HostConfig.SweepCapsuleB = HostGeometry::KernelRaw3{
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(chest.x * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(chest.z * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(chest.y * 1000.0F)), 1000)};
        }

        // 相机水平基底（Demo 是 Y 上，这里换成内核系的 X/Y）。
        const Math::Vec3 forward{InOutContext.Camera.GetForwardDirection()};
        double flatX{static_cast<double>(forward.x)};
        double flatZ{static_cast<double>(forward.z)};
        const double flatLength{std::sqrt((flatX * flatX) + (flatZ * flatZ))};
        if (flatLength > 1.0e-6)
        {
            flatX /= flatLength;
            flatZ /= flatLength;
        }
        else
        {
            flatX = 1.0;
            flatZ = 0.0;
        }

        HostBackend::HostMoveInput moveInput{};
        moveInput.ForwardAxis =
            (InOutContext.Input.MoveForward ? 1.0 : 0.0) - (InOutContext.Input.MoveBackward ? 1.0 : 0.0);
        moveInput.RightAxis = (InOutContext.Input.MoveRight ? 1.0 : 0.0) - (InOutContext.Input.MoveLeft ? 1.0 : 0.0);
        moveInput.ForwardX = flatX;
        moveInput.ForwardY = flatZ;
        moveInput.RightX = flatZ;
        moveInput.RightY = -flatX;
        moveInput.Sprint = InOutContext.Input.Sprint;
        moveInput.Tick = InOutContext.HostCharacter.StepIndex;

        const Kernel::Locomotion::MotionIntent intent{HostBackend::ResolveIntentFromAxes(moveInput)};

        const bool moving{(moveInput.ForwardAxis != 0.0) || (moveInput.RightAxis != 0.0)};

        // 主动冲量：档位给加速度，牵引预算给上限（§8.3、§9.6）。
        const Kernel::Locomotion::ImpulseProfile& walkProfile{InOutContext.HostConfig.WalkProfile};
        const Kernel::Locomotion::ImpulseProfile& sprintProfile{InOutContext.HostConfig.SprintProfile};
        const Kernel::Locomotion::ImpulseProfile& activeProfile{moveInput.Sprint ? sprintProfile : walkProfile};

        // 目标速度：走得比设计速度慢时按缩放曲线，走得比设计速度快时只保留很弱的加速，
        // 松开键则按同一曲线的比例刹车——否则手感像滑冰（比如 [K2] 松开后还要滑十几米）。
        constexpr double FasterThanDesignFactor{0.05};
        constexpr double BrakeFactor{1.0};
        double targetSpeedMps{0.0};
        if (moving)
        {
            targetSpeedMps = intent.DesiredSpeedMps;
        }

        const double powerBudget{InOutContext.HostConfig.AirPowerBudgetWatts};

        std::uint32_t steps{0U};
        while ((InOutContext.AccumulatedSeconds >= fixedDelta) &&
               (steps < InOutContext.HostConfig.MaxPhysicsStepsPerFrame))
        {
            InOutContext.AccumulatedSeconds -= fixedDelta;

            const Kernel::Physics::VelocityVector velocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            const double planarSpeed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            const bool stillGrounded{InOutContext.HostCharacter.Frame.Grounded != 0U};

            double desiredSpeed{targetSpeedMps};
            if (!moving && !stillGrounded)
            {
                // 空中不刹车：空中只保留很弱的转向（规范 §6.4）。
                desiredSpeed = planarSpeed;
            }

            const double speedIntent{(!moving && planarSpeed > targetSpeedMps) ? planarSpeed : desiredSpeed};
            Kernel::Locomotion::ImpulseRelease release{};
            Kernel::Physics::ImpulseVector impulse{};

            if ((!moving && !stillGrounded) || !(planarSpeed > 1.0e-4))
            {
                release = Kernel::Locomotion::EvaluateRelease(
                    activeProfile,
                    1.0,
                    1.0,
                    Kernel::Physics::VelocityVector{intent.DesiredDirX, intent.DesiredDirY, intent.DesiredDirZ},
                    velocity,
                    CharacterMassKilograms,
                    fixedDelta);
                impulse = release.Impulse;
            }
            else
            {
                const bool fasterThanDesign{moving && (planarSpeed > (activeProfile.VTargetMps * 1.05))};
                const bool braking{!moving || fasterThanDesign};
                const bool airSteering{!stillGrounded};

                double factor{1.0};
                if (braking)
                {
                    factor = BrakeFactor;
                }
                else if (airSteering)
                {
                    factor = 0.15;
                }
                else if (fasterThanDesign)
                {
                    factor = FasterThanDesignFactor;
                }

                const double deltaV{((speedIntent - planarSpeed) * factor) / fixedDelta};
                const double maxAcceleration{
                    (activeProfile.FMaxNewtons > 0.0) ? (activeProfile.FMaxNewtons / CharacterMassKilograms) : 0.0};
                const double clamped{(deltaV > maxAcceleration) ? maxAcceleration : deltaV};
                if (clamped != 0.0)
                {
                    const double sign{(clamped > 0.0) ? 1.0 : -1.0};
                    const double inverseSpeed{1.0 / planarSpeed};
                    impulse = Kernel::Physics::ImpulseVector{
                        (velocity.X * inverseSpeed) * clamped * CharacterMassKilograms * fixedDelta * sign,
                        (velocity.Y * inverseSpeed) * clamped * CharacterMassKilograms * fixedDelta * sign,
                        0.0};
                }
            }

            InOutContext.HostStep.ProbeOffsetCount = 0U;
            InOutContext.HostStep.BaseImpulse = impulse;
            InOutContext.HostStep.PowerBudgetWatts = powerBudget;
            (void)HostBackend::StepDemoHostCharacter(
                InOutContext.HostCharacter, InOutContext.HostConfig, InOutContext.HostStep);
            ++steps;
        }

        // 动画：速度驱动播放率，站定时回落到慢速，保证"动起来看得见"。
        const Kernel::Physics::VelocityVector velocity{Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
        const double speed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
        // 走 / 跑：速度决定动画片段与播放率（M1 只做这一层，根运动与脚滑指标属 M2）。
        const char* clipName{(speed > 4.0) ? "Sprint_Loop" : ((speed > 0.05) ? "Jog_Fwd_Loop" : "Walk_Loop")};
        const int32_t clipIndex{InOutContext.Asset.FindAnimation(clipName)};
        if ((clipIndex >= 0) && (clipIndex != InOutContext.Player.GetClipIndex()))
        {
            InOutContext.Player.SetClip(clipIndex);
        }

        const double animationScale{(speed > 0.05) ? speed : 0.5};
        InOutContext.Player.Advance(InDeltaSeconds * InOptions.AnimationSpeed * static_cast<float>(animationScale));

        SyncFollowCamera(InOutContext);
    }

    /** 解析模型路径：命令行优先，否则用构建期注入的资产目录。 */
    [[nodiscard]] std::string ResolveModelPath(const CommandLine& InOptions)
    {
        if (InOptions.ModelPath != nullptr)
        {
            return std::string{InOptions.ModelPath};
        }
        return std::string{CBL_DEMO_ASSET_DIR} + DefaultModelRelativePath;
    }

    /** 加载角色资产并绑定动画求值器。只读文件，不触碰 OpenGL。 */
    bool LoadCharacterAsset(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        const std::string ModelPath{ResolveModelPath(InOptions)};

        if (!Asset::LoadGltf(ModelPath.c_str(), InOutContext.Asset))
        {
            std::fprintf(stderr, "警告: 模型加载失败（%s），本次运行只渲染静态场景。\n", ModelPath.c_str());
            return false;
        }

        InOutContext.Player.Initialize(InOutContext.Asset);
        return true;
    }

    void SelectAnimation(DemoContext& InOutContext, const char* InName)
    {
        if (InName == nullptr)
        {
            return;
        }

        const int32_t ClipIndex{InOutContext.Asset.FindAnimation(InName)};
        if (ClipIndex < 0)
        {
            std::fprintf(stderr, "警告: 找不到动画 \"%s\"，改用绑定姿势。可用 --list-anims 查看。\n", InName);
            return;
        }

        InOutContext.Player.SetClip(ClipIndex);
        std::printf("动画: %s（时长 %.3f s）\n", InName, static_cast<double>(InOutContext.Player.GetDuration()));
    }

    void ListAnimations(const Asset::GltfAsset& InAsset)
    {
        std::printf("模型内 %zu 个动画:\n", InAsset.Animations.size());
        for (const Asset::AnimationClip& Clip : InAsset.Animations)
        {
            std::printf("  %-28s 时长 %.3f s，%zu 通道\n",
                        Clip.Name.c_str(),
                        static_cast<double>(Clip.Duration),
                        Clip.Channels.size());
        }
    }

    [[nodiscard]] WindowConfig MakeWindowConfig(const CommandLine& InOptions)
    {
        WindowConfig Result{};
        Result.Width = InOptions.Width;
        Result.Height = InOptions.Height;
        Result.Hidden = InOptions.Hidden;
        Result.VSync = !InOptions.NoVSync;
        Result.GlMajor = InOptions.GlMajor;
        Result.GlMinor = InOptions.GlMinor;
        return Result;
    }

    void PrintBackendInfo(const DemoContext& InContext, const CommandLine& InOptions)
    {
        std::printf("请求的上下文: %s\n", InOptions.GlMajor > 0 ? "指定版本" : "自动（自 4.6 向下回退）");
        std::printf(
            "实际上下文版本: %d.%d core\n", InContext.WindowHandle->GetGlMajor(), InContext.WindowHandle->GetGlMinor());
        std::printf("OpenGL: %s\n", InContext.GlVersion);
        std::printf("Renderer: %s\n", InContext.RendererName);
        std::printf(
            "操作: 左键/右键拖动 = 旋转（捕获光标）；中键拖动 = 平移；滚轮 = 缩放；F = 切换相机模式；Esc = 退出\n");
    }

    bool CreateWindow(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        InOutContext.WindowHandle.emplace(MakeWindowConfig(InOptions));
        if (!InOutContext.WindowHandle->IsValid())
        {
            std::fprintf(stderr, "窗口、OpenGL 上下文或入口点初始化失败。\n");
            return false;
        }

        const GLubyte* Version{glGetString(GL_VERSION)};
        const GLubyte* Renderer{glGetString(GL_RENDERER)};
        InOutContext.GlVersion = Version != nullptr ? reinterpret_cast<const char*>(Version) : "?";
        InOutContext.RendererName = Renderer != nullptr ? reinterpret_cast<const char*>(Renderer) : "?";

        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
        return true;
    }

    bool CreateRenderers(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        InOutContext.Scene.Build();
        std::printf("场景几何: %zu 顶点 / %zu 三角索引；网格线: %zu 顶点；碰撞体: %zu 个\n",
                    InOutContext.Scene.GetSolidGeometry().Vertices.size(),
                    InOutContext.Scene.GetSolidGeometry().Indices.size(),
                    InOutContext.Scene.GetLineGeometry().Vertices.size(),
                    InOutContext.Scene.GetCollision().GetBoxCount());

        if (!InOutContext.SceneRenderer.Initialize(InOutContext.Scene))
        {
            std::fprintf(stderr, "场景渲染器初始化失败。\n");
            return false;
        }

        if (InOutContext.AssetLoaded)
        {
            (void)InOutContext.CharacterModel.Initialize(InOutContext.Asset);
        }

        if (!InOutContext.DebugDrawer.Initialize())
        {
            std::fprintf(stderr, "调试绘制器初始化失败。\n");
            return false;
        }

        // 调试图元默认不参与深度测试：骨架被角色网格包住，只有画在最上层才可读。
        InOutContext.DebugDrawer.SetDepthTestEnabled(InOptions.DebugDepthTest);

        if (InOutContext.AssetLoaded)
        {
            InOutContext.DebugView.Initialize(InOutContext.Asset);
            InOutContext.DebugView.SetOptions(InOptions.DebugOptions);
        }

        // 内核宿主的场景装配必须在场景几何建好之后、第一次 StepSimulation 之前。
        BuildHostWorld(InOutContext);
        return true;
    }

    bool CreateOverlayAndInput(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        if (!InOutContext.Overlay.Initialize(InOutContext.WindowHandle->GetHandle(), SDL_GL_GetCurrentContext()))
        {
            std::fprintf(stderr, "调试 HUD 初始化失败。\n");
            return false;
        }

        if (InOptions.CameraDistance > 0.0F)
        {
            InOutContext.Camera.SetDistance(InOptions.CameraDistance);
        }
        InOutContext.Camera.SetMode(InOptions.CameraMode);
        std::printf("相机模式: %s\n", InOutContext.Camera.GetModeName());

        InOutContext.Input.Camera = &InOutContext.Camera;
        InOutContext.Input.WindowHandle = InOutContext.WindowHandle->GetHandle();
        InOutContext.Input.Overlay = &InOutContext.Overlay;
        InOutContext.Input.LookSensitivityRadians = InOptions.LookSensitivityDegrees * DegreesToRadians;
        InOutContext.Input.PanSensitivity = InOptions.PanSensitivity;
        InOutContext.Input.InvertY = InOptions.InvertY;
        return true;
    }

    /** @return 支撑质量的中文名（HUD 用）。 */
    [[nodiscard]] const char* SupportQualityName(std::uint8_t InQuality) noexcept
    {
        switch (static_cast<Kernel::Contacts::SupportQuality>(InQuality))
        {
            case Kernel::Contacts::SupportQuality::Stable:
                return "稳定";
            case Kernel::Contacts::SupportQuality::Marginal:
                return "临界";
            case Kernel::Contacts::SupportQuality::Dynamic:
                return "动态";
            case Kernel::Contacts::SupportQuality::Unsupported:
                break;
        }
        return "无支撑";
    }

    void BuildOverlayState(const DemoContext& InContext, const CommandLine& InOptions, Debug::OverlayState& OutState)
    {
        OutState.GlVersion = InContext.GlVersion;
        OutState.RendererName = InContext.RendererName;
        OutState.GlMajor = InContext.WindowHandle->GetGlMajor();
        OutState.GlMinor = InContext.WindowHandle->GetGlMinor();
        OutState.CameraModeName = InContext.Camera.GetModeName();
        OutState.CameraDistance = InContext.Camera.GetDistance();
        OutState.CameraMoveSpeed = InContext.Camera.GetMoveSpeed();
        OutState.AnimationName = InOptions.AnimationName;
        OutState.AnimationTime = InContext.Player.GetTime();
        OutState.AnimationDuration = InContext.Player.GetDuration();
        OutState.FramesPerSecond =
            (InContext.SmoothedFrameMilliseconds > 0.0F) ? (1000.0F / InContext.SmoothedFrameMilliseconds) : 0.0F;
        OutState.FrameMilliseconds = InContext.SmoothedFrameMilliseconds;
        OutState.RenderedFrames = InContext.RenderedFrames;
        OutState.LeftFootContact = InContext.DebugView.GetLeftProbe().HasHit;
        OutState.RightFootContact = InContext.DebugView.GetRightProbe().HasHit;
        OutState.LeftSurface = Scene::ToString(InContext.DebugView.GetLeftProbe().Material);
        OutState.RightSurface = Scene::ToString(InContext.DebugView.GetRightProbe().Material);
        OutState.LeftClearance = InContext.DebugView.GetLeftProbe().Clearance;
        OutState.RightClearance = InContext.DebugView.GetRightProbe().Clearance;

        // 内核（M1）：位置、速率、支撑、接触与两通道冲量。
        OutState.HasKernel = InContext.HostActive;
        if (!InContext.HostActive)
        {
            return;
        }

        const Math::Vec3 position{KernelToDemoPosition(InContext.HostCharacter.State, 0.0)};
        OutState.PositionX = position.x;
        OutState.PositionY = position.y;
        OutState.PositionZ = position.z;

        const Kernel::Physics::VelocityVector velocity{Kernel::Physics::GetVelocity(InContext.HostCharacter.State)};
        OutState.Speed = static_cast<float>(std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y)));
        OutState.Grounded = InContext.HostCharacter.Frame.Grounded != 0U;
        OutState.SupportQuality = SupportQualityName(InContext.HostCharacter.Frame.SupportQuality);
        OutState.ContactCount = static_cast<int32_t>(InContext.HostCharacter.LastContactCount);
        OutState.SweepCount = static_cast<int32_t>(InContext.HostCharacter.LastSweepCount);
        OutState.ActiveImpulse = static_cast<float>(std::sqrt(
            (InContext.HostCharacter.Ledger.ActiveImpulse.X * InContext.HostCharacter.Ledger.ActiveImpulse.X) +
            (InContext.HostCharacter.Ledger.ActiveImpulse.Y * InContext.HostCharacter.Ledger.ActiveImpulse.Y) +
            (InContext.HostCharacter.Ledger.ActiveImpulse.Z * InContext.HostCharacter.Ledger.ActiveImpulse.Z)));
        OutState.PassiveImpulse = static_cast<float>(std::sqrt(
            (InContext.HostCharacter.Ledger.PassiveImpulse.X * InContext.HostCharacter.Ledger.PassiveImpulse.X) +
            (InContext.HostCharacter.Ledger.PassiveImpulse.Y * InContext.HostCharacter.Ledger.PassiveImpulse.Y) +
            (InContext.HostCharacter.Ledger.PassiveImpulse.Z * InContext.HostCharacter.Ledger.PassiveImpulse.Z)));
        OutState.StepIndex = InContext.HostCharacter.StepIndex;

        const Kernel::Contacts::TractionBudget traction{
            Kernel::Contacts::MakeTractionBudget(InContext.HostCharacter.Budget,
                                                 InContext.HostConfig.MassKilograms,
                                                 InContext.HostConfig.Gravity,
                                                 InContext.HostConfig.Pattern.Alpha,
                                                 InContext.HostConfig.PatternFriction)};
        OutState.TractionActual = static_cast<float>(traction.ActualTractionNewtons);
        OutState.TractionEffective =
            static_cast<float>(traction.EffectiveAccelMps2 * InContext.HostConfig.MassKilograms);
    }

    /** 把 HUD 的显示开关回写到调试视图与深度测试。 */
    void ApplyOverlayToggles(DemoContext& InOutContext) noexcept
    {
        const Debug::OverlayToggles& toggles{InOutContext.Overlay.GetToggles()};

        Debug::DebugViewOptions options{InOutContext.DebugView.GetOptions()};
        options.DrawSkeleton = toggles.DrawSkeleton;
        options.DrawJoints = toggles.DrawJoints;
        options.DrawTrails = toggles.DrawTrails;
        options.DrawFootRays = toggles.DrawFootRays;
        options.DrawCollisionSpheres = toggles.DrawCollisionSpheres;
        options.DrawSupport = toggles.DrawSupport;
        options.DrawStateFrame = toggles.DrawStateFrame;
        InOutContext.DebugView.SetOptions(options);

        // 调试图元是否参与深度测试也由 HUD 决定；线框模式只影响场景绘制。
        InOutContext.DebugDrawer.SetDepthTestEnabled(toggles.DebugDepthTest);
    }

    void DrawFrame(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds)
    {
        InOutContext.SceneRenderer.Render(InOutContext.Camera, InOutContext.DrawableWidth, InOutContext.DrawableHeight);

        const Math::Mat4 ViewProjection{
            Render::MakeViewProjection(InOutContext.Camera, InOutContext.DrawableWidth, InOutContext.DrawableHeight)};

        if (InOutContext.CharacterModel.IsReady())
        {
            // 角色由内核驱动：绘制位置取规范化状态（内核 Z 上 → Demo Y 上）。
            InOutContext.CharacterModel.Render(MakeCharacterModelTransform(InOutContext), ViewProjection);
        }

        if (InOutContext.AssetLoaded && InOptions.DebugEnabled)
        {
            Math::Vec3 contacts[MaxDebugContacts]{};
            const std::uint32_t contactCount{
                CollectContactPoints(InOutContext, contacts, static_cast<std::uint32_t>(MaxDebugContacts))};

            Debug::CollisionSphere spheres[HostBackend::MaxDemoProbes]{};
            const std::uint32_t sphereCount{
                CollectCollisionSpheres(InOutContext, spheres, static_cast<std::uint32_t>(HostBackend::MaxDemoProbes))};

            Debug::EmitInput DebugInput{};
            DebugInput.NodeGlobals = &InOutContext.Player.GetNodeGlobals();
            DebugInput.Collision = &InOutContext.Scene.GetCollision();
            DebugInput.DeltaSeconds = InDeltaSeconds;
            // 与渲染同一个模型矩阵：骨骼求值是模型空间，不乘它就会与模型错位。
            DebugInput.ModelTransform = MakeCharacterModelTransform(InOutContext);
            DebugInput.Spheres = spheres;
            DebugInput.SphereCount = sphereCount;
            DebugInput.CharacterPosition = KernelToDemoPosition(InOutContext.HostCharacter.State, 0.0);
            DebugInput.ContactPoints = contacts;
            DebugInput.ContactPointCount = contactCount;
            if ((InOutContext.HostCharacter.Frame.Grounded != 0U) ||
                (InOutContext.HostCharacter.Frame.SupportContactCount > 0U))
            {
                DebugInput.HasSupport = true;
                DebugInput.SupportNormal =
                    Math::Vec3{static_cast<float>(
                                   Kernel::Contacts::DequantizeNormalAxis(InOutContext.HostCharacter.Frame.NormalX)),
                               static_cast<float>(
                                   Kernel::Contacts::DequantizeNormalAxis(InOutContext.HostCharacter.Frame.NormalZ)),
                               static_cast<float>(
                                   Kernel::Contacts::DequantizeNormalAxis(InOutContext.HostCharacter.Frame.NormalY))};
            }

            InOutContext.DebugDrawer.BeginFrame();
            InOutContext.DebugView.Emit(InOutContext.DebugDrawer, DebugInput);
            InOutContext.DebugDrawer.Submit(ViewProjection);
        }
    }

    /** 推进计时并返回本帧步长；同时更新平滑帧时。 */
    [[nodiscard]] float AdvanceTiming(DemoContext& InOutContext) noexcept
    {
        const uint64_t CurrentCounter{SDL_GetPerformanceCounter()};
        const float ElapsedSeconds{
            static_cast<float>(static_cast<double>(CurrentCounter - InOutContext.PreviousCounter) /
                               static_cast<double>(InOutContext.CounterFrequency))};
        InOutContext.PreviousCounter = CurrentCounter;

        InOutContext.SmoothedFrameMilliseconds =
            (InOutContext.SmoothedFrameMilliseconds * 0.9F) + ((ElapsedSeconds * 1000.0F) * 0.1F);

        return (ElapsedSeconds > MaxFrameDeltaSeconds) ? MaxFrameDeltaSeconds : ElapsedSeconds;
    }

    /** 推进内核与动画求值，并上传关节矩阵。 */
    void StepSimulation(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
    {
        if (!InOutContext.AssetLoaded)
        {
            return;
        }

        // 逐帧顺序固定：内核先推进位移与接触，动画再按新速度求值——相机跟随读的是本帧状态。
        UpdateHostCharacter(InOutContext, InOptions, InDeltaSeconds);

        InOutContext.Player.Evaluate(InOutContext.JointMatrices);

        if (InOutContext.CharacterModel.IsReady())
        {
            InOutContext.CharacterModel.SetJointMatrices(InOutContext.JointMatrices);
        }
    }

    /**
     * 把当前后台缓冲写成 PNG。
     *
     * @return 成功或无需截图返回 true。
     */
    [[nodiscard]] bool CaptureIfRequested(DemoContext& InOutContext, const CommandLine& InOptions, bool IsFinalFrame)
    {
        if (!IsFinalFrame || (InOptions.ScreenshotPath == nullptr))
        {
            return true;
        }

        // 必须在 SwapBuffers 之前读回：交换之后后台缓冲的内容不再有定义。
        if (!Core::CaptureScreenshot(InOptions.ScreenshotPath, InOutContext.DrawableWidth, InOutContext.DrawableHeight))
        {
            std::fprintf(stderr, "截图失败。\n");
            return false;
        }

        return true;
    }

    /** 依次处理事件、仿真、绘制与截图；返回是否继续运行。 */
    bool RunFrame(DemoContext& InOutContext, const CommandLine& InOptions, bool QuitRequested)
    {
        SDL_GetWindowSizeInPixels(
            InOutContext.WindowHandle->GetHandle(), &InOutContext.DrawableWidth, &InOutContext.DrawableHeight);

        // HUD 上一帧是否占用鼠标，决定本帧事件要不要交给相机。
        InOutContext.Input.UiCapturesMouse = InOutContext.Overlay.WantsMouseCapture();
        const bool Running{!QuitRequested && Core::PumpEvents(InOutContext.Input, InOutContext.DrawableHeight)};

        const float DeltaSeconds{AdvanceTiming(InOutContext)};
        Core::UpdateFlyMovement(InOutContext.Input, DeltaSeconds);

        glPolygonMode(GL_FRONT_AND_BACK, InOutContext.Overlay.GetToggles().DrawWireframe ? GL_LINE : GL_FILL);

        // HUD 的开关要在本帧仿真之前生效（否则勾选后要等一帧）。
        ApplyOverlayToggles(InOutContext);

        StepSimulation(InOutContext, InOptions, DeltaSeconds);

        // HUD 读的是**本帧**推进后的状态：放在仿真之后、绘制之前。
        Debug::OverlayState OverlayState{};
        BuildOverlayState(InOutContext, InOptions, OverlayState);
        InOutContext.Overlay.BeginFrame(OverlayState);

        DrawFrame(InOutContext, InOptions, DeltaSeconds);
        ++InOutContext.RenderedFrames;

        const bool IsFinalFrame{((InOptions.FrameLimit > 0) && (InOutContext.RenderedFrames >= InOptions.FrameLimit)) ||
                                !Running};

        // HUD 的绘制数据在这里才真正提交到后台缓冲，因此必须早于截图。
        InOutContext.Overlay.EndFrame(InOutContext.DrawableWidth, InOutContext.DrawableHeight);

        if (!CaptureIfRequested(InOutContext, InOptions, IsFinalFrame))
        {
            return false;
        }

        InOutContext.WindowHandle->SwapBuffers();
        return !IsFinalFrame;
    }

    /** 输出退出前统计并校验 OpenGL 错误；返回进程退出码。 */
    int32_t FinishRun(DemoContext& InOutContext)
    {
        InOutContext.Overlay.Shutdown();

        const GLenum Error{glGetError()};
        if (Error != GL_NO_ERROR)
        {
            std::fprintf(stderr, "存在未清除的 OpenGL 错误码: 0x%04X\n", static_cast<unsigned int>(Error));
            return 1;
        }

        std::printf("已渲染 %d 帧，OpenGL 错误检查通过。\n", InOutContext.RenderedFrames);
        return 0;
    }
}  // namespace

namespace Cbl::Demo::Core
{

    void RunMainLoop(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        InOutContext.CounterFrequency = SDL_GetPerformanceFrequency();
        InOutContext.PreviousCounter = SDL_GetPerformanceCounter();
        InOutContext.DrawableWidth = InOptions.Width;
        InOutContext.DrawableHeight = InOptions.Height;

        while (RunFrame(InOutContext, InOptions, false))
        {
        }
    }

    int32_t RunDemo(const CommandLine& InOptions)
    {
        DemoContext Context{};

        // ===== 角色资产（无需 OpenGL，因此可以在建窗之前完成）=====
        Context.AssetLoaded = LoadCharacterAsset(InOptions, Context);

        if (Context.AssetLoaded && InOptions.ListAnimationsRequested)
        {
            ListAnimations(Context.Asset);
            return 0;
        }

        if (Context.AssetLoaded)
        {
            SelectAnimation(Context, InOptions.AnimationName);
        }

        if (!CreateWindow(InOptions, Context))
        {
            return 1;
        }

        PrintBackendInfo(Context, InOptions);

        if (!CreateRenderers(InOptions, Context))
        {
            return 1;
        }

        if (!CreateOverlayAndInput(InOptions, Context))
        {
            return 1;
        }

        RunMainLoop(InOptions, Context);
        return FinishRun(Context);
    }
}  // namespace Cbl::Demo::Core
