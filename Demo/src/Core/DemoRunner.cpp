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

    // ===== 代理约定（步骤 2）=====
    // 角色代理是一根**胶囊**：状态位置 = 胶囊中心 = 角色身高的一半（正中间），
    // 胶囊两端各一个容体球，位置层由下球触地解出静止高度，模型原点（脚底）落在胶囊底端。
    // 这样「状态坐标系在角色正中间」「容体形状贴合角色」两件事同时成立。
    constexpr double CharacterHeightMeters{1.83};

    constexpr double ContainmentRadiusMeters{0.30};

    /** 两容体球中心到胶囊中心的距离，单位 m。 */
    constexpr double ContainmentHalfHeightMeters{(CharacterHeightMeters * 0.5) - ContainmentRadiusMeters};

    /** 模型原点（脚底）相对状态位置的竖直偏移，单位 m。 */
    constexpr double ModelOriginOffsetMeters{-(CharacterHeightMeters * 0.5)};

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

        /** 脚部子碰撞体的最大半径（位置层扫掠用），由网格拟合得出。 */
        double MaxFootRadiusMeters{0.0};

        // 供 HUD 显示。
        const char* GlVersion{"?"};
        const char* RendererName{"?"};
    };

    /**
     * @brief 用**蒙皮网格**拟合一块子碰撞体（球）：把权重落在这根骨骼上的顶点变到骨骼局部空间，
     *        取包围盒，球心 = 盒心，半径 = 竖直半高（保证球面落在脚底）。
     *
     * @param InAsset 资产。
     * @param InBoneNode 骨骼节点下标。
     * @param OutLocalCenter 输出：骨骼局部空间里的球心（未被使用，保留给盒/胶囊扩展）。
     * @param OutRadius 输出：球半径，单位 m。
     * @return 找到足够权重顶点时为 true。
     */
    [[nodiscard]] bool FitFootSphere(const Asset::GltfAsset& InAsset,
                                     int32_t InBoneNode,
                                     Math::Vec3& OutLocalCenter,
                                     float& OutRadius) noexcept
    {
        OutLocalCenter = Math::Vec3{0.0F, 0.0F, 0.0F};
        OutRadius = 0.0F;
        if (InBoneNode < 0)
        {
            return false;
        }

        const auto found = std::find(InAsset.Skin.JointNodes.begin(), InAsset.Skin.JointNodes.end(), InBoneNode);
        if (found == InAsset.Skin.JointNodes.end())
        {
            return false;
        }
        const size_t joint{static_cast<size_t>(std::distance(InAsset.Skin.JointNodes.begin(), found))};

        // 骨骼局部空间 = inverse(逆绑定矩阵)：glTF 的 bind 全局矩阵正是它。
        const Math::Mat4 toLocal{glm::inverse(InAsset.Skin.InverseBindMatrices[joint])};

        Math::Vec3 lower{1.0e9F, 1.0e9F, 1.0e9F};
        Math::Vec3 upper{-1.0e9F, -1.0e9F, -1.0e9F};
        bool any{false};
        for (const Asset::SkinnedVertex& vertex : InAsset.Vertices)
        {
            float weight{0.0F};
            for (int32_t channel = 0; channel < 4; ++channel)
            {
                if (static_cast<int32_t>(vertex.JointIndices[channel]) == static_cast<int32_t>(joint))
                {
                    weight = vertex.JointWeights[channel];
                }
            }
            if (weight < 0.5F)
            {
                continue;
            }

            const Math::Vec4 homogeneous{toLocal * Math::Vec4{vertex.Position, 1.0F}};
            const Math::Vec3 local{homogeneous.x, homogeneous.y, homogeneous.z};
            lower = glm::min(lower, local);
            upper = glm::max(upper, local);
            any = true;
        }
        if (!any)
        {
            return false;
        }

        OutLocalCenter = (lower + upper) * 0.5F;
        // 竖直半高：脚底与球面重合；X/Z 半高只作上限约束，避免把脚拟合得过胖。
        OutRadius = (upper.y - lower.y) * 0.5F;
        return OutRadius > 0.0F;
    }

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

        // 子碰撞体只在脚上（本阶段没有游泳/抓握等发力点）：每只脚趾球 + 跟球，
        // 球心与半径**由蒙皮网格拟合**（见 FitFootSphere），不再有手写常量。
        // 半径：竖直半高 ⇒ 球面正好落在脚底平面上，与位置层的触地解一致。
        const auto addFittedFootProbe =
            [&InOutContext, &addFootProbe](int32_t InBoneNode, Kernel::Contacts::ContactKind InKind)
        {
            Math::Vec3 center{};
            float radius{0.0F};
            if (FitFootSphere(InOutContext.Asset, InBoneNode, center, radius) && (radius > 0.0F))
            {
                addFootProbe(InBoneNode, InKind, static_cast<double>(radius));
                InOutContext.MaxFootRadiusMeters =
                    (radius > InOutContext.MaxFootRadiusMeters) ? radius : InOutContext.MaxFootRadiusMeters;
            }
        };

        addFittedFootProbe(InOutContext.LeftToeNode, Kernel::Contacts::ContactKind::FootToe);
        addFittedFootProbe(InOutContext.LeftHeelNode, Kernel::Contacts::ContactKind::FootHeel);
        addFittedFootProbe(InOutContext.RightToeNode, Kernel::Contacts::ContactKind::FootToe);
        addFittedFootProbe(InOutContext.RightHeelNode, Kernel::Contacts::ContactKind::FootHeel);
        InOutContext.HostConfig.ProbeCount = probeCount;

        // 位置层：不再有额外"容体形状"，扫掠就是逐子碰撞体各做一次（半径取脚部最大者）。
        InOutContext.HostConfig.SweepCapsuleA = HostGeometry::KernelRaw3{};
        InOutContext.HostConfig.SweepCapsuleB = HostGeometry::KernelRaw3{};
        InOutContext.HostConfig.SweepRadiusRaw =
            HostGeometry::RawLength(static_cast<std::int64_t>(InOutContext.MaxFootRadiusMeters * 1000.0), 1000);

        // 初始状态：胶囊下球略高于地面，随后由重力落到静止高度
        // （静止时 状态高度 = 胶囊半高 + 容体半径，此时胶囊底端正好在脚底平面上）。
        Kernel::Physics::CanonicalStateSpec spec{};
        spec.PositionZ = ContainmentHalfHeightMeters + ContainmentRadiusMeters + 0.02;
        spec.MassKilograms = CharacterMassKilograms;
        InOutContext.HostCharacter.State = Kernel::Physics::MakeCanonicalState(spec);

        InOutContext.HostStep.World = InOutContext.HostWorld;
        InOutContext.HostActive = true;

        std::printf("内核宿主: 地面分区 %u、图元已装入 %u（丢弃 %u）、探针 %u；足骨 趾左=%d 趾右=%d 跟左=%d "
                    "跟右=%d 头=%d\n",
                    InOutContext.HostGroundCount,
                    InOutContext.HostWorld.BoxCount,
                    dropped,
                    InOutContext.HostConfig.ProbeCount,
                    InOutContext.LeftToeNode,
                    InOutContext.RightToeNode,
                    InOutContext.LeftHeelNode,
                    InOutContext.RightHeelNode,
                    InOutContext.HeadNode);
    }

    /** @return 角色的世界模型矩阵（内核状态 → Demo 系平移）；渲染与调试可视化必须共用它。 */
    [[nodiscard]] Math::Mat4 MakeCharacterModelTransform(const DemoContext& InContext) noexcept
    {
        if (!InContext.HostActive)
        {
            return Math::Mat4{1.0F};
        }
        // 状态位置是胶囊中心，模型原点在脚底 ⇒ 模型整体下移半个身高。
        return glm::translate(Math::Mat4{1.0F},
                              KernelToDemoPosition(InContext.HostCharacter.State, ModelOriginOffsetMeters));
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

        InOutContext.Camera.SetTarget(
            KernelToDemoPosition(InOutContext.HostCharacter.State, FollowEyeHeightMeters + ModelOriginOffsetMeters));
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

        // 探针偏移（相对容体球心）：水平方向取骨骼的实际投影，竖直方向固定在容体球底部——
        // 接触体必须与"位置层触地的那一层"重合：胶囊下球的球心在状态位置下方半个胶囊高度处，
        // 脚球再往上抬一个脚球半径 ⇒ 球面正好落在模型原点（脚底）平面上。
        const std::int64_t bottomRaw{-HostGeometry::RawLength(
            static_cast<std::int64_t>((ContainmentHalfHeightMeters + ContainmentRadiusMeters) * 1000.0), 1000)};

        std::uint32_t probeOffsetCount{0U};
        for (std::uint32_t index = 0U; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if ((probe.BoneNode < 0) || (probe.BoneNode >= static_cast<int32_t>(nodeGlobals.size())))
            {
                continue;
            }

            const Math::Vec3 bone{Math::Vec3{nodeGlobals[static_cast<size_t>(probe.BoneNode)][3]}};
            const std::int64_t radiusRaw{static_cast<std::int64_t>(probe.RadiusRaw)};

            HostBackend::DemoProbePosition& entry{InOutContext.HostStep.ProbeOffsets[probeOffsetCount]};
            entry.ProbeIndex = probe.ProbeIndex;
            entry.Offset = HostGeometry::KernelRaw3{
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(bone.x * 1000.0F)), 1000),
                HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(bone.z * 1000.0F)), 1000),
                bottomRaw + radiusRaw};
            ++probeOffsetCount;
        }
        InOutContext.HostStep.ProbeOffsetCount = probeOffsetCount;

        // ===== 步骤 1：只受重力 =====
        // 本轮刻意不接入输入、意图、授权与主动冲量：角色只在重力与被动支撑下落到地面并静止。
        // 动画固定为 Idle（不随速度切换片段），因此"位移由内核驱动、姿态由动画驱动"这件事
        // 可以在没有任何操作变量的情况下单独验证。
        std::uint32_t steps{0U};
        while ((InOutContext.AccumulatedSeconds >= fixedDelta) &&
               (steps < InOutContext.HostConfig.MaxPhysicsStepsPerFrame))
        {
            InOutContext.AccumulatedSeconds -= fixedDelta;

            // 落地吸收（规范 §10.6 的 A_landing）：被动支撑是**静力预算**（N = m·g），
            // 它只抵消本步新增的重力冲量，不会吸收落地时已经带下来的速度；那一步必须由
            // 主动通道吃掉，否则角色会带着 -g·dt 的恒定下沉速度，位置层被迫每帧去穿透修正，
            // 表现就是静止时的上下抖动。这里吸收全部向下的法向速度，受 F_max 与功率预算钳制。
            const Kernel::Physics::VelocityVector velocityNow{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            Kernel::Physics::ImpulseVector landing{};
            if ((InOutContext.HostCharacter.Frame.Grounded != 0U) && (velocityNow.Z < 0.0))
            {
                const double maxImpulse{InOutContext.HostConfig.WalkProfile.FMaxNewtons * fixedDelta};
                const double wanted{CharacterMassKilograms * (-velocityNow.Z)};
                landing.Z = (wanted > maxImpulse) ? maxImpulse : wanted;
            }

            InOutContext.HostStep.BaseImpulse = landing;
            InOutContext.HostStep.PowerBudgetWatts =
                (landing.Z > 0.0) ? InOutContext.HostConfig.AirPowerBudgetWatts : 0.0;
            (void)HostBackend::StepDemoHostCharacter(
                InOutContext.HostCharacter, InOutContext.HostConfig, InOutContext.HostStep);
            ++steps;
        }

        InOutContext.Player.Advance(InDeltaSeconds * InOptions.AnimationSpeed);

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
            // 不再有额外的"容体形状"：画面上只画真正的子碰撞体（脚部球），
            // 它们同时就是内核窄相拿去查询的那一行数据。
            DebugInput.CapsuleRadius = 0.0F;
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

        // 逐帧顺序固定：**先求值姿态，再按本帧骨骼位置放探针并推进内核**。
        // 顺序反过来的话，探针会用上一帧（首帧甚至是单位矩阵）的骨骼位置，脚就会与骨架脱节。
        InOutContext.Player.Evaluate(InOutContext.JointMatrices);
        UpdateHostCharacter(InOutContext, InOptions, InDeltaSeconds);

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
