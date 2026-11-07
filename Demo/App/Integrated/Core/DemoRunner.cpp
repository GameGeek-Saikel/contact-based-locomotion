// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoRunner.cpp
 * @brief 测试场景的装配、主循环与收尾。
 */

#include <Integrated/Core/DemoRunner.h>

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Animation/MotionAdapter.h>
#include <Demo/Asset/GltfLoader.h>
#include <Integrated/Core/FrameInput.h>
#include <Demo/Kit/Core/Screenshot.h>
#include <Demo/Kit/Core/Window.h>
#include <Integrated/Debug/CharacterDebugView.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Integrated/Debug/DebugOverlay.h>
#include <Cbl/Host/Backend/DemoHostCharacter.h>
#include <Cbl/Host/Backend/HostInput.h>

#include <Cbl/Core/Coupling/Coupling.h>
#include <Cbl/Core/Coupling/FootSlip.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Render/SkinnedModel.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <glad/glad.h>
#include <SDL3/SDL.h>

#include <algorithm>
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
    namespace Anim = Cbl::Anim;

    using CommandLine = Cbl::Demo::Core::CommandLine;
    using InputContext = Cbl::Demo::Core::InputContext;
    using Window = Cbl::Demo::Core::Window;
    using WindowConfig = Cbl::Demo::Core::WindowConfig;
    using OverlayState = Cbl::Demo::Debug::OverlayState;
    using SceneRenderer = Cbl::Demo::Render::SceneRenderer;
    using Camera = Cbl::Demo::Scene::Camera;
    namespace Core = Cbl::Demo::Core;

    namespace Coupling = Cbl::Kernel::Coupling;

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

    // 包含层胶囊半径。**只影响水平覆盖**：胶囊底端恒为 state − 身高/2（= 模型原点平面），与半径无关，
    // 因为 ContainmentHalfHeightMeters 用 H/2 − R 反算、总高始终等于身高。
    // 0.4 m 是"贴住躯干 + 上臂"的档位；各档实测水平半径（蒙皮包围盒）为
    // Idle 0.41 / Crouch 0.50 / Walk 0.53 / Sprint 0.72 / Jog 0.84 / 绑定 T-pose 0.97 m，
    // 因此 0.4 只罩到躯干与上臂，**手部与摆臂会伸出**（要做"完整罩住手臂"需 0.55 起，见 Roadmap §9.3 形状组）。
    constexpr double ContainmentRadiusMeters{0.4};

    // 角色代理是一根**胶囊**：状态位置 = 胶囊中心 = 角色身高的一半（正中间），
    // 胶囊两端各一个容体球，位置层由下球触地解出静止高度，模型原点（脚底）落在胶囊底端。
    // 这样「状态坐标系在角色正中间」「容体形状贴合角色」两件事同时成立。
    //
    // **第 3 项实测结论（勿改）**：底端必须落在脚底平面。把胶囊**静态**缩短到只罩躯干后，静止高度不再
    // 由包含层下球解出、而是由接触探针球解出 ⇒ 平地铁律 0.9153 直接掉到 **0.5574**；逐帧改尺寸/位置
    // 又会让位置层（把代理当**刚性静止**形状）产生假命中 ⇒ 台阶侧移方向反转 5→10、着地 257→221。
    // 因此「缩短胶囊」在当前包含层契约下**不可行**，保留底端在脚底。

    /** 两容体球中心到胶囊中心的距离，单位 m。 */
    constexpr double ContainmentHalfHeightMeters{(CharacterHeightMeters * 0.5) - ContainmentRadiusMeters};

    /** 模型原点（脚底）相对状态位置的竖直偏移，单位 m。 */
    constexpr double ModelOriginOffsetMeters{-(CharacterHeightMeters * 0.5)};

    // 跟随相机相对角色的注视点抬高量，单位 m。
    constexpr float FollowEyeHeightMeters{0.95F};

    // 默认出生点（Demo 系米）：TestScene 沿 Z 分四带（沥青 z∈[−20,−10] / 湿滑草地 [−10,0] /
    // 沙地 [0,10] / 冰面 [10,20]）。原点 (0,0) 落在湿滑草地与沙地的交界，松键停止只有 μ·g =
    // 5.4 / 3.9 m/s²；把默认出生点放到**沥青带中心**，开箱手感回到正常地面（μ=0.90 ⇒ 8.8 m/s² /
    // 0.35 s）。材质表本身不动（沙地就该滑、冰面就该几乎停不住）。见 ImplementationNotes。
    // x=5 是**沥青带内无遮挡的一条巷**：立柱群在 x ≤ 4.35，坡从 x = 6 起，x=5 两侧都留 ≥0.6 m；
    // 若取 x=0，世界系 W（+Z）会正对 (0, −9) 的立柱。
    constexpr double DefaultSpawnXMeters{5.0};
    constexpr double DefaultSpawnZMeters{-15.0};

    // 调试可视化一次最多画多少个接触点。
    constexpr size_t MaxDebugContacts{32U};

    /** @return 米 → 1/2^24 m 的定标整数（就近取整）。 */
    [[nodiscard]] std::int64_t RawFromMeters(double InMeters) noexcept
    {
        return HostGeometry::RawLength(static_cast<std::int64_t>(std::lround(InMeters * 1000.0)), 1000);
    }

    /** 一个足部子体的骨骼绑定：候选节点名（主 / 备）与接触类别（规范 §9.2 的 @c contactKind）。 */
    struct FootBoneBinding
    {
        const char* Primary;
        const char* Fallback;
        Kernel::Contacts::ContactKind Kind;
    };

    /**
     * 足部子体表：**表长 = 足部子体数**，多足 / 其它 @c contactKind 只是这张表更长。
     *
     * 表里的 @c ball_l / @c foot_l / @c ball_r / @c foot_r 是**资产里的 glTF 骨骼名**（这个骨架就叫这个名字），
     * 不是"左 / 右探针"这种程序概念：支撑表、调试视图与 HUD 全部按子体序号 + @c contactKind 遍历，
     * 不存在"左探头 / 右探头"的分支。
     */
    constexpr FootBoneBinding FootBoneBindings[4]{
        {"ball_l", "foot_l", Kernel::Contacts::ContactKind::FootToe},
        {"foot_l", "calf_l", Kernel::Contacts::ContactKind::FootHeel},
        {"ball_r", "foot_r", Kernel::Contacts::ContactKind::FootToe},
        {"foot_r", "calf_r", Kernel::Contacts::ContactKind::FootHeel},
    };

    // 相对资产目录。
    constexpr const char* DefaultModelRelativePath = "/UniversalAnimationLibrary/UAL1.glb";

    // 单帧最大步长，避免窗口拖动后动画跳变。
    constexpr float MaxFrameDeltaSeconds = 0.1F;

    // ★⑤ 步态切换阈值（**带滞回**）与播放率钳制。
    //
    // 进入步行 = 0.30 m/s、退出步行 = 0.15 m/s（滞回带 0.15 m/s）。依据：
    //   * 0.10 m/s 是旧值，落在 Idle 的数值噪声量级，且单阈值会在阈值附近来回闪；
    //   * v_target = 3.2 m/s ⇒ 进入阈值 9.4%、退出阈值 4.7%，滞回带 4.7%；
    //   * 松键后摩擦减速 μ·g = 0.9·9.81 = 8.8 m/s²，从 0.30 掉到 0.15 只要 ~0.017 s，
    //     因此滞回不会让「停下」显得迟钝，但足以吸收一帧的速度抖动。
    //
    // 播放率 = |v| / 参考速度，钳在 [0.2, 1.5]：低速时不让动画几乎停住、冲刺时不播放过快。
    constexpr double GaitEnterWalkSpeedMps{0.30};
    constexpr double GaitExitWalkSpeedMps{0.15};
    constexpr double MinGaitPlaybackRate{0.2};
    constexpr double MaxGaitPlaybackRate{1.5};

    constexpr float DegreesToRadians{0.017453292F};

    // ===== 0d/1 第 2/3 条：逐子体 IK 与包含代理按法线倾斜（规范 §9.7 的量 6/7）=====
    //
    // tiltMax = π/6（30°）：proxy.up 相对聚合法线的倾斜上限；超过它时根固定代理的水平足迹相对真实
    // 接触面偏转过大，包含扫掠不再可靠（规范 §9.7:696）。
    constexpr double ProxyTiltMaxRadians{0.5235987755982988};
    // tiltRate = π/2 rad/s（90°/s）：proxy.up 向聚合法线收敛的角速率上限（规范 §9.7:697）。
    constexpr double ProxyTiltRateRadPerSec{1.5707963267948966};
    // 逐子体 IK 的膝盖内角限位（不许拉直 / 不许对折）：留 10° 余量避开奇异位形。
    constexpr double IkMaxKneeAngleRadians{2.9670597283903604};   // 170°
    constexpr double IkMinKneeAngleRadians{0.17453292519943295};  // 10°
    // 逐脚 IK 的启用带（**分层档**）：**确认支撑面跨度**超过 §9.7 的 2 cm 迟滞带才启用。
    // 同一张面（跨度 ≤ 2 cm）时整体抬升已经满足全部脚；此时再逐脚修正只会把摆动相拽下来
    // （把脚「焊」在地面上），并与下一帧探针构成自激。见 Docs/ImplementationNotes.md §24。
    constexpr double IkEngageBandMeters{0.02};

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
        Scene::CameraFollowState FollowCamera{};
        InputContext Input;

        Asset::GltfAsset Asset;
        Animation::AnimationPlayer Player;
        std::vector<Math::Mat4> JointMatrices;
        bool AssetLoaded{false};

        // ===== 动画运行时（Stage B）：Motion Matching / 脚锁 / 地面重基 =====
        Animation::MotionAssets MotionAssets{};
        Anim::MotionRuntime MotionRuntime{};
        Anim::MotionQuery LastMotionQuery{};
        Anim::MotionReport LastMotionReport{};
        bool MotionMatchingAvailable{false};
        bool MotionMatchingEnabled{false};
        float CharacterFacingYaw{0.0F};
        std::string MotionMatchingStatus{};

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

        // 从 @c SceneCollision 派生并装入物理查询世界的场景盒体数（台阶 / 坡 / 障碍）。
        std::uint32_t HostSceneBoxCount{0U};

        double AccumulatedSeconds{0.0};
        bool HostActive{false};

        // ===== v0 移动系统：脚本化输入时钟与无人值守实测统计 =====
        // RunSeconds 是**仿真时间**（不是墙钟）：@c --input-seconds 按它计时，
        // 因此同样的 --frames + --input-seconds 组合与渲染帧率无关。
        double RunSeconds{0.0};

        /** 当前移动意图已连续按住的时长，单位 s；驱动 @c ComputeCharge（规范 §8.2）。 */
        double HoldSeconds{0.0};

        /** 实测统计：高度范围、峰值水平速率、物理步数与着地步数（验收报告用）。 */
        double MinHeightMeters{0.0};

        /** 上一步是否着地（照抄工业界的 snap_to_ground："刚刚还在上面"才允许按回地面）。 */
        bool SnapGrounded{false};

        /**
         * 根骨偏移门控 / 抬步前探用的 @c stepMax，单位 m（**与内核抬步量解耦**）。
         *
         * 场景实际台阶高 0.18 m。内核 @c Slide 的 @c MaxStepHeight 可以调小以获得多帧平滑爬升，
         * 但不该连带压掉这里的门控（否则坡上静止落点会从 1.7781 掉到 1.6433）。
         */
        double RootStepMaxMeters{0.18};

        /** 前探距离（制动距离或下限），m；诊断用。 */
        double LastLookAheadMeters{0.0};

        /** 前方地面相对模型原点的高差，m；诊断用。 */
        double LastStepAheadMeters{0.0};

        /** 本步是否因"前方不可跨越"而清掉了主动推力；诊断用。 */
        bool LastStepBlocked{false};

        /** Step D（问题五）：本次**跨步意图**指定的探针下标（0xFFFFFFFF = 无意图）。 */
        std::uint32_t SwingProbe{0xFFFFFFFFU};

        /** Step D：该脚在跨步窗口内要抬起的盒底高度，m（= 障碍顶面 + 余量）。 */
        double SwingLiftMeters{0.0};

        /** 上一步的状态高度，供 @c --trace-velocity 打印逐帧位置跳变（第 5 项定位用）。 */
        double TracePreviousHeightMeters{0.0};
        double MaxHeightMeters{0.0};
        double PeakSpeedMps{0.0};
        std::uint32_t PhysicsSteps{0U};
        std::uint32_t GroundedSteps{0U};

        /** 最近一步的诊断值：蓄力量、请求加速度、所选档位名与目标速率（HUD 用）。 */
        double LastCharge{0.0};

        double LastRequestedAcceleration{0.0};

        const char* ActiveProfileName{"走路"};

        double TargetSpeedMps{0.0};

        // ===== ★⑤ 步态片段切换 =====
        // |v| 低于阈值播 Idle，否则播 Walk（冲刺档播 Sprint）；播放率 = |v| / v_target（规范 §13.5
        // 的 Distance Matching 雏形：位移由内核给出，动画只按速率对齐播放率，避免脚滑）。
        int32_t IdleClipIndex{-1};

        int32_t WalkClipIndex{-1};

        int32_t SprintClipIndex{-1};

        /** 与 @c --anim none / --no-anim-switch 互斥：关闭时退回固定片段 + 固定倍速。 */
        bool AnimSwitchEnabled{false};

        /** 步态滞回状态：@c true = 当前在 Walk / Sprint 档；@c false = Idle。 */
        bool GaitWalking{false};

        // ===== 0d/1：物理 -> 动画回程（只作用于姿势；绝不写回 CanonicalState）=====
        /** 当前根骨竖直偏移，m（Demo 世界 +Y）；由 proxyFollowRate 限速。 */
        double RootVerticalOffsetMeters{0.0};

        /** 本帧目标偏移，m（实测支撑面 − 内核驱动的模型原点高度），仅诊断 / HUD 用。 */
        double RootVerticalOffsetTargetMeters{0.0};

        /** 最近一帧是否因为超过 stepMax / slopeOK 而回退（该帧不做整体抬升）。 */
        bool RootOffsetFellBack{false};

        // ===== 0d/1 第 2 条：逐子体 IK 的腿链缓存与上报（无 left/right 字面量）=====
        /**
         * 一条腿链的三关节：踝（foot）/ 膝（calf）/ 髋（thigh）。
         *
         * 由 @ref ResolveLegChain 从子体的 @c BoneNode 沿 @c NodeParents **按链结构**解出（爬到位阶节点、
         * 再取最靠近髋的三个节点），因此趾 / 跟两个子体会落到同一条链上，代码里没有「左 / 右」分支。
         */
        struct LegChain
        {
            std::int32_t Hip{-1};
            std::int32_t Knee{-1};
            std::int32_t Ankle{-1};
            std::uint8_t Valid{0U};
        };

        /** 一条腿链上一帧的 IK 结果（验收原始读数 + 可上报的回退标志）。 */
        struct LegIkReport
        {
            std::int32_t Hip{-1};
            std::int32_t Knee{-1};
            std::int32_t Ankle{-1};
            std::uint32_t AnchorProbe{0U};
            std::uint8_t Valid{0U};
            std::uint8_t Applied{0U};
            /** 因超出 stepDown / 关节限位 / 不可达而**跳过** IK（安全网交给包含层）。 */
            std::uint8_t FellBack{0U};
            std::uint8_t Confirmed{0U};
            std::int64_t SupportZRaw{0};
            std::int64_t TargetCenterZRaw{0};
            std::int64_t CorrectionRaw{0};
            /** IK 自己算出的锚点**盒底**世界 Z（1/2^24 m）——与宿主实测的盒底逐位对照用。 */
            std::int64_t IkBoxBottomRaw{0};
            /** 宿主支撑表里同一个锚点的 @c Origin.Z / @c VerticalHalfRaw / @c SupportZRaw。 */
            std::int64_t HostOriginZRaw{0};
            std::int64_t HostVerticalHalfRaw{0};
            std::int64_t HostSupportZRaw{0};
            double ReachRatio{0.0};
            double KneeAngleDegrees{0.0};
        };

        /** 逐探针的腿链缓存；下标 = 探针表下标（与支撑表同一编号空间）。 */
        LegChain LegChains[HostBackend::MaxDemoProbes]{};

        /** 逐腿链的 IK 上报；下标 = 锚点探针下标。 */
        LegIkReport LegIk[HostBackend::MaxDemoProbes]{};

        // ===== 0d/1 第 3 条：包含代理的 proxy.up（§9.7 量 6/7）=====
        /** 根固定包含体当前朝向的「上」向量（内核系，单位向量）；初值 = 内核 +Z。 */
        double ProxyUpX{0.0};
        double ProxyUpY{0.0};
        double ProxyUpZ{1.0};

        /** 本帧参与聚合的已确认法线条数（0 时保持上一帧朝向）。 */
        std::uint32_t ProxyNormalCount{0U};

        /** 本帧 proxy.up 相对世界 +Z 的倾角，单位度（仅诊断）。 */
        double ProxyTiltDegrees{0.0};

        /**
         * 根固定包含体的 **authored** 姿态快照；tilt 每帧从它算起（q_tilt × authored），
         * 否则逐帧回写 @c HostConfig 会让倾角无限累积。
         */
        HostBackend::DemoContactProbe AuthoredProbes[HostBackend::MaxDemoProbes]{};

        std::uint32_t AuthoredProbeCount{0U};

        /**
         * 脚部包含体是否切成 role = Both（实验档 @c --both-feet）；默认 false = 分层架构。
         *
         * IK 口径随它分叉：分层档用 §24 的**对称死区 + 支撑面跨度门控**（整体抬升覆盖同一张面）；
         * Both 档用 **raise-only 穿透保护**（包含层扫掠是物理 − skin，浮空不追，也不再门控）。
         */
        bool BothFeet{false};

        /** §13.6 脚滑健康度：代码累计位移 / 动画距离曲线累计推进（每秒一个窗口）。 */
        Coupling::FootSlipAccumulator FootSlip{};

        /** M2（规范 §2.3 D4）：上行量的 **1 帧闩锁**——本步求解器读到的是上一步的感知量。 */
        Coupling::CouplingLatch GaitLatch{};

        /** 本物理步动画推进的**秒数**（`Advance` 的实参）。 */
        double LastAnimationAdvanceSeconds{0.0};

        /** 当前步态的 authoring 参考速度，m/s；Idle 为 0。 */
        double LastGaitReferenceSpeed{0.0};

        /**
         * Both 档阻尼用的上一帧**盒底**世界 Z（内核系）与有效标志。
         *
         * 关键：存的是本帧 Evaluate 出的、**尚未被 IK 改写**的盒底（动画 + 根骨偏移分量），差分得到的
         * v_z **不含 IK 修正量**——上一版存「盒底 + 修正」，差分把修正量本身当速度，导致 +0.021 → +0.104
         * → +0.425 → +1.645 → +6.357 m 的正反馈（§26.5）。
         */
        double BoxBottomPreviousZ[HostBackend::MaxDemoProbes]{};

        std::uint8_t BoxBottomPreviousValid[HostBackend::MaxDemoProbes]{};

        /** Walk / Sprint 片段的 authoring 速度（启动时测量），m/s；≤ 0 表示测不到，回落 v_target。 */
        double WalkReferenceSpeedMps{0.0};
        double SprintReferenceSpeedMps{0.0};

        /** 当前档位名（Idle / Walk / Sprint），HUD 与 --trace-height 用。 */
        const char* ActiveGaitName{"Idle"};

        /**
         * 逐子体绑定的骨骼节点，下标 = 足部子体序号（对应 @ref FootBoneBindings）；资产缺失时为 −1。
         *
         * 用数组而不是 @c LeftToeNode / @c RightToeNode 这样的命名：多足只是这张表更长，
         * 后续的支撑表 / HUD / 调试视图一律按子体序号遍历（规范 §9.2 "每个发力点一个检测体"）。
         */
        int32_t FootNodes[4]{-1, -1, -1, -1};

        int32_t HeadNode{-1};

        // 供 HUD 显示。
        const char* GlVersion{"?"};
        const char* RendererName{"?"};
    };

    /** **世界坐标系**的移动基底在内核系（Z 上）的分量；见 @ref MakeWorldMoveBasis。 */
    struct KernelWorldBasis
    {
        double ForwardX{0.0};
        double ForwardY{1.0};
        double RightX{-1.0};
        double RightY{0.0};
    };

    /**
     * @brief **世界坐标系**的移动基底（内核系 Z 上）：W/A/S/D 与相机无关（★②）。
     *
     * 产品要求：移动方向按 **Demo 世界坐标系**，不随相机视角变化。因此不再从相机取水平基底，
     * 而是喂**常量单位向量**（规范 §11.3 的 @c CameraRelative 只作为能力保留，本演示改用 World 参照）。
     *
     * 取轴依据：模型脚盒的拟合给出**趾盒中心 z = +0.1606 m、跟盒中心 z = +0.0129 m**（趾在 +Z），
     * 因此角色朝向 = **Demo +Z** ⇒ 前向 = Demo +Z；右向 = @c cross(前向, up) = **Demo −X**。
     *
     * 参照系换算：Demo 世界 Y 上 → 内核 Z 上，@c 内核(X, Y) = Demo(X, Z)；前向与右向在**同一处**
     * 做这次轴序置换——Demo → 内核的轴交换是镜像，只换前向会让左右反过来（按 D 方向相反）。
     */
    [[nodiscard]] constexpr KernelWorldBasis MakeWorldMoveBasis() noexcept
    {
        constexpr double demoForwardX{0.0};  // Demo 前向 = +Z
        constexpr double demoForwardZ{1.0};
        constexpr double demoRightX{-1.0};  // Demo 右向 = cross(+Z, +Y) = −X
        constexpr double demoRightZ{0.0};
        // Demo(X, Z) → 内核(X, Y)。
        return KernelWorldBasis{demoForwardX, demoForwardZ, demoRightX, demoRightZ};
    }

    /**
     * @brief 相机模式仲裁（★①）：自由（@c Fly）相机独占移动键；轨道（角色）模式交给角色。
     *
     * "跟随"只是轨道模式下的构图开关，不构成第二种相机；只有 @c Fly 才是自由相机。
     */
    [[nodiscard]] bool IsFreeCameraMode(const DemoContext& InContext) noexcept
    {
        return InContext.Camera.GetMode() == Scene::CameraMode::Fly;
    }

    /**
     * @brief 由**上一物理步**的接触预算折出牵引预算视图（规范 §9.6）。
     *
     * 产出 traction 的那段就是 @c StepDemoHostCharacter 里的 @c BuildContactBudget：它把
     * @c HostCharacter.Budget 留在角色状态上。这里复用同一份数据，HUD 与主动通道因此读到
     * 同一个 @c B_actual / @c a_eff，不存在第二份牵引口径。
     */
    [[nodiscard]] Kernel::Contacts::TractionBudget MakeCharacterTractionBudget(const DemoContext& InContext) noexcept
    {
        return Kernel::Contacts::MakeTractionBudget(InContext.HostCharacter.Budget,
                                                    InContext.HostConfig.MassKilograms,
                                                    InContext.HostConfig.Gravity,
                                                    InContext.HostConfig.Pattern.Alpha,
                                                    InContext.HostConfig.PatternFriction);
    }

    /**
     * @brief 用**蒙皮网格**在绑定姿势的模型空间拟合一块子碰撞体（定向盒）。
     *
     * 取权重落在这根骨骼上的顶点，在**模型空间**（Y 上、脚底为原点）取轴对齐包围盒：盒的局部轴就是
     * 模型轴，因此盒底面正好落在脚底平面上，而不会像包围球那样探到脚底下面去（脚骨局部轴与模型轴差
     * 得越多，包围球 / 骨骼局部盒越虚胖）。盒心再换算到**骨骼局部空间**（乘逆绑定矩阵），每帧左乘
     * 骨骼矩阵即可让盒跟随脚的位置。
     *
     * @note 盒**刚性跟随骨骼**（旋转 + 平移）：绑定姿势下盒轴 = 模型轴、盒底 = 脚底，此后脚怎么转盒
     *       就怎么转，盒底始终压在脚底平面上——既不用逐顶点求最低点，也不会跟脚脱开。
     *
     * @param InAsset 资产。
     * @param InBoneNode 骨骼节点下标。
     * @param OutLocalCenter 输出：盒心，骨骼局部空间，单位 m；写入 @c DemoContactProbe::LocalOffset。
     * @param OutModelCenter 输出：盒心，**模型空间**，单位 m。装配期用它算这颗盒自己的下包络
     *        （盒底 = 盒心 y − 竖直半长），与包含层最低底一起打印（见 @c BuildHostWorld）。
     * @param OutHalfExtents 输出：逐轴半长（盒局部轴 = 模型轴），单位 m。
     * @param OutLocalRotation 输出：盒局部轴 → 骨骼局部空间 的姿态四元数（= 逆绑定矩阵的旋转部分）。
     * @return 找到足够权重顶点、且三轴半长均为正时为 true。
     */
    [[nodiscard]] bool FitFootBox(const Asset::GltfAsset& InAsset,
                                  int32_t InBoneNode,
                                  Math::Vec3& OutLocalCenter,
                                  Math::Vec3& OutModelCenter,
                                  Math::Vec3& OutHalfExtents,
                                  Math::Quat& OutLocalRotation) noexcept
    {
        OutLocalCenter = Math::Vec3{0.0F, 0.0F, 0.0F};
        OutModelCenter = Math::Vec3{0.0F, 0.0F, 0.0F};
        OutHalfExtents = Math::Vec3{0.0F, 0.0F, 0.0F};
        OutLocalRotation = Math::Quat{1.0F, 0.0F, 0.0F, 0.0F};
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

        // 网格空间 → **骨骼局部空间**：按 glTF 蒙皮定义，这个变换就是逆绑定矩阵本身。
        // （写成 inverse(逆绑定矩阵) 会得到 bind 全局矩阵，等于把顶点又变回绑定世界空间，
        //   再乘当前骨骼矩阵就是多乘了一次 —— 检测体因此跑到脚外面去。）
        const Math::Mat4 toLocal{InAsset.Skin.InverseBindMatrices[joint]};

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

            // 包围盒直接在**模型空间**取：模型轴就是脚的自然轴（X 宽、Y 高、Z 长）。
            lower = glm::min(lower, vertex.Position);
            upper = glm::max(upper, vertex.Position);
            any = true;
        }
        if (!any)
        {
            return false;
        }
        OutHalfExtents = (upper - lower) * 0.5F;

        const Math::Vec3 meshCenter{(lower + upper) * 0.5F};
        OutModelCenter = meshCenter;
        const Math::Vec4 local{toLocal * Math::Vec4{meshCenter, 1.0F}};
        OutLocalCenter = Math::Vec3{local.x, local.y, local.z};

        // 盒局部轴 → 骨骼局部空间的姿态（= 逆绑定矩阵的旋转部分，列归一化吸收蒙皮里的微小缩放）。
        glm::mat3 rotation{toLocal};
        rotation[0] = Math::SafeNormalize(rotation[0], Math::Vec3{1.0F, 0.0F, 0.0F});
        rotation[1] = Math::SafeNormalize(rotation[1], Math::Vec3{0.0F, 1.0F, 0.0F});
        rotation[2] = Math::SafeNormalize(rotation[2], Math::Vec3{0.0F, 0.0F, 1.0F});
        OutLocalRotation = Math::SafeNormalize(glm::quat_cast(rotation));

        return (OutHalfExtents.x > 0.0F) && (OutHalfExtents.y > 0.0F) && (OutHalfExtents.z > 0.0F);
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

    /** @return 该 @c contactKind 是否参与 §9.7 的地面判定（向下 sweep 的接触子体集合）。 */
    [[nodiscard]] constexpr bool IsGroundContactKind(Kernel::Contacts::ContactKind InKind) noexcept
    {
        return (InKind == Kernel::Contacts::ContactKind::FootToe) ||
               (InKind == Kernel::Contacts::ContactKind::FootHeel) || (InKind == Kernel::Contacts::ContactKind::Hand) ||
               (InKind == Kernel::Contacts::ContactKind::Knee) || (InKind == Kernel::Contacts::ContactKind::Tail);
    }

    /**
     * @brief 从足部子体解析「踝 / 膝 / 髋」三节点（规范 §9.2 的 @c SubBody → §9.7 的逐子体 IK）。
     *
     * **为什么不用名字**：@c ball_l / @c foot_l 是资产里的骨骼名，用它做分支等于把「左 / 右」写死进
     * 「谁是脚」的判定；规范 §9.2 把足泛化成子体集合，多足 / 手 / 尾只是集合更大。这里只读**链结构**：
     * 从子体骨沿 @c NodeParents 向上爬到**位阶分叉点**（父节点有 ≥ 2 个子节点的那个节点）——那就是髋；
     * 再取最靠近髋的三个节点，从下到上依次是踝 / 膝 / 髋。
     *
     * 于是趾（@c ball）与跟（@c foot）两个子体会解析出**同一条链**：从 @c ball 爬是
     * @c [ball, foot, calf, thigh]，从 @c foot 爬是 @c [foot, calf, thigh]，两者最靠髋的三个节点相同。
     *
     * @param InAsset 资产（提供 @c NodeParents 与节点数）。
     * @param InFootNode 子体绑定的骨骼节点。
     * @return 腿链；结构不足三个节点时 @c Valid = 0。
     */
    [[nodiscard]] DemoContext::LegChain ResolveLegChain(const Asset::GltfAsset& InAsset,
                                                        std::int32_t InFootNode) noexcept
    {
        DemoContext::LegChain chain{};
        const std::int32_t nodeCount{static_cast<std::int32_t>(InAsset.NodeParents.size())};
        if ((InFootNode < 0) || (InFootNode >= nodeCount))
        {
            return chain;
        }

        // 逐节点子数：由 NodeParents 现算，避免依赖资产的第二份拓扑（67 个节点，代价可忽略）。
        std::vector<std::int32_t> children(InAsset.NodeParents.size(), 0);
        for (std::int32_t node{0}; node < nodeCount; ++node)
        {
            const std::int32_t parent{InAsset.NodeParents[static_cast<std::size_t>(node)]};
            if ((parent >= 0) && (parent < nodeCount))
            {
                ++children[static_cast<std::size_t>(parent)];
            }
        }

        // 从子体骨向上爬，直到当前节点的父节点是位阶分叉点（父有 ≥ 2 个子节点）——当前节点即髋。
        std::vector<std::int32_t> path;
        std::int32_t node{InFootNode};
        bool foundHip{false};
        for (std::int32_t guard{0}; guard < nodeCount; ++guard)
        {
            path.push_back(node);
            const std::int32_t parent{InAsset.NodeParents[static_cast<std::size_t>(node)]};
            if (parent < 0)
            {
                break;
            }
            if (children[static_cast<std::size_t>(parent)] >= 2)
            {
                foundHip = true;
                break;
            }
            node = parent;
        }
        if (!foundHip || (path.size() < 3U))
        {
            return chain;
        }

        // 最靠近髋的三个节点（path 末尾是髋）：从下到上 = 踝 / 膝 / 髋。
        chain.Ankle = path[path.size() - 3U];
        chain.Knee = path[path.size() - 2U];
        chain.Hip = path[path.size() - 1U];
        chain.Valid = 1U;
        return chain;
    }

    /** @return 某节点在**模型空间**的全局旋转；无效节点返回单位四元数。 */
    [[nodiscard]] Math::Quat NodeModelRotation(const std::vector<Math::Mat4>& InGlobals, std::int32_t InNode) noexcept
    {
        if ((InNode < 0) || (InNode >= static_cast<std::int32_t>(InGlobals.size())))
        {
            return Math::Quat{1.0F, 0.0F, 0.0F, 0.0F};
        }
        glm::mat3 basis{InGlobals[static_cast<std::size_t>(InNode)]};
        basis[0] = Math::SafeNormalize(basis[0], Math::Vec3{1.0F, 0.0F, 0.0F});
        basis[1] = Math::SafeNormalize(basis[1], Math::Vec3{0.0F, 1.0F, 0.0F});
        basis[2] = Math::SafeNormalize(basis[2], Math::Vec3{0.0F, 0.0F, 1.0F});
        return Math::SafeNormalize(glm::quat_cast(basis));
    }

    /**
     * @brief 两单位向量之间的**最短弧**旋转（把 @p InFrom 旋到 @p InTo）。
     *
     * 反向（180°）时叉积退化为零，取与 @p InFrom 正交的任一轴构造半圈；否则用 (1+cosθ, sinθ·轴)。
     */
    [[nodiscard]] Math::Quat ShortestArcRotation(const Math::Vec3& InFrom, const Math::Vec3& InTo) noexcept
    {
        const Math::Vec3 from{Math::SafeNormalize(InFrom, Math::Vec3{0.0F, 0.0F, 1.0F})};
        const Math::Vec3 to{Math::SafeNormalize(InTo, Math::Vec3{0.0F, 0.0F, 1.0F})};
        const float dot{glm::clamp(glm::dot(from, to), -1.0F, 1.0F)};
        if (dot > 0.999999F)
        {
            return Math::Quat{1.0F, 0.0F, 0.0F, 0.0F};
        }
        if (dot < -0.999999F)
        {
            Math::Vec3 axis{glm::cross(Math::Vec3{1.0F, 0.0F, 0.0F}, from)};
            if (Math::LengthSquared(axis) <= 1.0e-8F)
            {
                axis = glm::cross(Math::Vec3{0.0F, 0.0F, 1.0F}, from);
            }
            axis = Math::SafeNormalize(axis, Math::Vec3{0.0F, 1.0F, 0.0F});
            return Math::Quat{0.0F, axis.x, axis.y, axis.z};
        }
        const Math::Vec3 cross{glm::cross(from, to)};
        return Math::SafeNormalize(Math::Quat{1.0F + dot, cross.x, cross.y, cross.z});
    }

    /** @return 子碰撞体中心在骨骼局部空间的位置，单位 m。 */
    [[nodiscard]] Math::Vec3 ProbeLocalCenterMeters(const HostBackend::DemoContactProbe& InProbe) noexcept
    {
        constexpr double localQuantum{1.0 / 16777216.0};
        return Math::Vec3{static_cast<float>(static_cast<double>(InProbe.LocalOffset.X) * localQuantum),
                          static_cast<float>(static_cast<double>(InProbe.LocalOffset.Y) * localQuantum),
                          static_cast<float>(static_cast<double>(InProbe.LocalOffset.Z) * localQuantum)};
    }

    /** @return 探针 authored 姿态（盒局部轴 → 骨骼局部空间），由 Q0.15 反量化。 */
    [[nodiscard]] Math::Quat ProbeAuthoredRotation(const HostBackend::DemoContactProbe& InProbe) noexcept
    {
        return Math::FromXyzw(static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InProbe.LocalRotationX)),
                              static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InProbe.LocalRotationY)),
                              static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InProbe.LocalRotationZ)),
                              static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(InProbe.LocalRotationW)));
    }

    /** @return 子碰撞体在**内核系**的姿态（骨骼旋转 × 局部姿态 → 轴序置换）。与接触层查询同一口径。 */
    [[nodiscard]] Math::Quat KernelProbeOrientation(const std::vector<Math::Mat4>& InGlobals,
                                                    std::int32_t InBoneNode,
                                                    const Math::Quat& InLocalRotation) noexcept
    {
        if ((InBoneNode < 0) || (InBoneNode >= static_cast<std::int32_t>(InGlobals.size())))
        {
            return Math::Quat{1.0F, 0.0F, 0.0F, 0.0F};
        }
        glm::mat3 boneRotation{InGlobals[static_cast<std::size_t>(InBoneNode)]};
        boneRotation[0] = Math::SafeNormalize(boneRotation[0], Math::Vec3{1.0F, 0.0F, 0.0F});
        boneRotation[1] = Math::SafeNormalize(boneRotation[1], Math::Vec3{0.0F, 1.0F, 0.0F});
        boneRotation[2] = Math::SafeNormalize(boneRotation[2], Math::Vec3{0.0F, 0.0F, 1.0F});
        const glm::mat3 worldRotation{
            glm::mat3_cast(Math::SafeNormalize(glm::quat_cast(boneRotation) * InLocalRotation))};
        glm::mat3 kernelRotation{worldRotation[0].x,
                                 worldRotation[0].z,
                                 worldRotation[0].y,
                                 worldRotation[1].x,
                                 worldRotation[1].z,
                                 worldRotation[1].y,
                                 worldRotation[2].x,
                                 worldRotation[2].z,
                                 worldRotation[2].y};
        kernelRotation[2] = -kernelRotation[2];
        return Math::SafeNormalize(glm::quat_cast(kernelRotation));
    }

    /** @return 定向盒在内核**竖直轴**上的 AABB 投影半长（与支撑表下包络同口径），1/2^24 m。 */
    [[nodiscard]] std::int64_t ProbeKernelVerticalHalfRaw(const HostBackend::DemoContactProbe& InProbe,
                                                          const Math::Quat& InKernelOrientation) noexcept
    {
        if (InProbe.Shape == Kernel::Contacts::ShapeKind::Sphere)
        {
            return InProbe.RadiusRaw;
        }
        if (InProbe.Shape == Kernel::Contacts::ShapeKind::Capsule)
        {
            return InProbe.CapsuleHalfHeightRaw + InProbe.RadiusRaw;
        }
        const glm::mat3 basis{glm::mat3_cast(InKernelOrientation)};
        const double hx{static_cast<double>(InProbe.HalfExtents.X)};
        const double hy{static_cast<double>(InProbe.HalfExtents.Y)};
        const double hz{static_cast<double>(InProbe.HalfExtents.Z)};
        return static_cast<std::int64_t>(std::llround((std::fabs(static_cast<double>(basis[0][2])) * hx) +
                                                      (std::fabs(static_cast<double>(basis[1][2])) * hy) +
                                                      (std::fabs(static_cast<double>(basis[2][2])) * hz)));
    }

    /**
     * @brief 世界装配：把 @c SceneCollision 里**应当参与物理**的全部 authored 几何装进参考世界。
     *
     * 这是本宿主**唯一**的物理查询世界构造点。渲染与 debug 读的是同一份 @c SceneCollision，因此
     * 两者不可能再对同一个场景给出互相矛盾的地面。规范 §9.1 把几何留给宿主（接触层只做"多接触
     * 判定、逐点发力、力加总"，形状是宿主 @c ContainmentProxy 的义务，见
     * @c Cbl/Core/Contacts/Slide.h:213），内核只吃「命中点 + 法线 + 材质 + 穿透」——同一个世界
     * 只有一份几何，正是这条分工的宿主侧前提。
     */
    void BuildHostWorld(DemoContext& InOutContext, const CommandLine& InOptions)
    {
        const Scene::SceneCollision& collision{InOutContext.Scene.GetCollision()};

        // 验收用：--ground 把全部地面分区的材质统一成一种。TestScene 沿 Z 把地面切成四带
        // （沥青 / 湿滑草地 / 沙地 / 冰面），四方向验收会走出四种摩擦系数、速率不可比；
        // 统一材质后四方向落在同一 μ 上。默认（-1）保留分区。
        const bool uniformGround{InOptions.GroundMaterialIndex >= 0};
        const auto materialOf = [uniformGround, &InOptions](Scene::SurfaceMaterial InMaterial) noexcept
        { return uniformGround ? static_cast<Scene::SurfaceMaterial>(InOptions.GroundMaterialIndex) : InMaterial; };

        // 量化口径与下面的场景盒体完全一致（@c RawFromMeters：先就近到 1/1000 m，再定标到 1/2^24 m）。
        // 旧写法是 @c RawMeters(static_cast<int64_t>(x))，会把非整米的地面坐标**静默截断**；当前地面
        // 都落在整米上，因此这次替换逐位不变，但换算全树只剩这一种，不再有一个"凑巧够用"的分支。
        std::vector<HostBackend::DemoGroundRegion> regions;
        collision.ForEachGroundRegion(
            [&regions, &materialOf](float InMinX,
                                    float InMaxX,
                                    float InMinZ,
                                    float InMaxZ,
                                    float InHeight,
                                    Scene::SurfaceMaterial InMaterial)
            {
                HostBackend::DemoGroundRegion region{};
                // 面板字段名是**内核系**的（MinY 是内核 Y = Demo Z），轴序置换在这里就已发生。
                region.MinX = RawFromMeters(static_cast<double>(InMinX));
                region.MaxX = RawFromMeters(static_cast<double>(InMaxX));
                region.MinY = RawFromMeters(static_cast<double>(InMinZ));
                region.MaxY = RawFromMeters(static_cast<double>(InMaxZ));
                region.Height = RawFromMeters(static_cast<double>(InHeight));
                region.Material = static_cast<std::uint16_t>(materialOf(InMaterial));
                region.Flags = static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable);
                regions.push_back(region);
            });

        // ===== 台阶 / 坡 / 障碍：与地面**同源**的 authored 几何 =====
        // 必须从 @c SceneCollision 派生，而不是在这里再抄一份坐标表，理由有三条：
        //   * 规范 §9.1 把几何留给宿主的 @c ContainmentProxy / @c ContactSensor（Slide.h:213）；
        //   * 依赖方向是 @c host → data → core（规范 §16.3）：@c Host::Backend 不认识场景类型，
        //     @c SceneCollision 的所有权在 Demo 侧，换算只能落在本文件这一处；
        //   * 内核把台阶 / 坡 / 障碍 / 平地一视同仁——它们都只是「AABB + 材质 + 标志位」。
        //
        // 坐标换算：Demo 是 Y 上、内核是 Z 上，@c 内核(X, Y, Z) = Demo(X, Z, Y)。这与地面分区用的是
        // **同一套轴序**（地面走 @c DemoGroundRegion 的既有路径，本处只补轴序置换），不新造刻度、
        // 不做第二次量化；@c RawFromMeters 就是装配探针时用的那个 1/2^24 m 换算。
        //
        // 材质：台阶与坡是 @c Structure、障碍是 @c Obstacle / @c Structure，直接按 @c SurfaceMaterial
        // 的序号写入——下面的摩擦表按同一序号整体建立，所以新增几何不会退化成中性占位。@c --ground
        // 仍然只统一**地面分区**（它的语义是"四方向验收踩同一片地"）；场景盒体沿用 authored 材质
        // （本场景 Structure / Obstacle 的 μ 都是 0.90，与 asphalt 同值，四方向可比性不受影响）。
        //
        // 标志位：全部 @c SupportCapable。台阶 / 坡本来就是可站立面；矮墙 / 立柱 / 高台的顶面同样
        // 可以站，竖直面由内核的坡度判据自然排除（与 @c CBLKernelBench 的复杂地形同口径）。
        std::vector<HostBackend::DemoWorldBox> sceneBoxes;
        collision.ForEachBox(
            [&sceneBoxes](const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
            {
                HostBackend::DemoWorldBox box{};
                // 轴序置换是逐分量的，AABB 的最小 / 最大角各自置换即可（每个轴独立，无需重排 min/max）。
                box.Min = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InMin.x)),
                                                   RawFromMeters(static_cast<double>(InMin.z)),
                                                   RawFromMeters(static_cast<double>(InMin.y))};
                box.Max = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InMax.x)),
                                                   RawFromMeters(static_cast<double>(InMax.z)),
                                                   RawFromMeters(static_cast<double>(InMax.y))};
                box.Material = static_cast<std::uint16_t>(InMaterial);
                box.Flags = static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable);
                sceneBoxes.push_back(box);
            });

        std::uint32_t dropped{0U};
        InOutContext.HostWorld = HostBackend::BuildDemoHostWorld(
            regions.data(), regions.size(), sceneBoxes.data(), sceneBoxes.size(), &dropped);
        InOutContext.HostGroundCount = static_cast<std::uint32_t>(regions.size());
        InOutContext.HostSceneBoxCount = static_cast<std::uint32_t>(sceneBoxes.size());

        // ===== 三角面（真正倾斜的楔形盒）与盒体进**同一个**参考世界 =====
        // §9.1 把几何留给宿主的 @c ContainmentProxy：这里把 authored 三角面追加成一个 mesh，
        // 内核查询 / 包含扫掠与渲染因此读的是同一份几何（TestScene 的楔形盒就是这么作者化的）。
        if (collision.GetTriangleCount() > 0U)
        {
            const std::uint32_t mesh{
                HostGeometry::AddMesh(InOutContext.HostWorld,
                                      InOutContext.HostWorld.BoxCount + 1U,
                                      static_cast<std::uint16_t>(Scene::SurfaceMaterial::Structure),
                                      static_cast<std::uint16_t>(Kernel::Contacts::SurfaceFlag::SupportCapable))};
            if (mesh < HostGeometry::MaxGeometryMeshes)
            {
                collision.ForEachTriangle(
                    [&InOutContext, mesh](const Math::Vec3& InA,
                                          const Math::Vec3& InB,
                                          const Math::Vec3& InC,
                                          Scene::SurfaceMaterial) noexcept
                    {
                        // Demo(X, Y, Z) → 内核(X, Z, Y)，与盒体走同一套轴序置换。
                        (void)HostGeometry::AddMeshTriangle(
                            InOutContext.HostWorld,
                            mesh,
                            HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InA.x)),
                                                     RawFromMeters(static_cast<double>(InA.z)),
                                                     RawFromMeters(static_cast<double>(InA.y))},
                            HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InB.x)),
                                                     RawFromMeters(static_cast<double>(InB.z)),
                                                     RawFromMeters(static_cast<double>(InB.y))},
                            HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(InC.x)),
                                                     RawFromMeters(static_cast<double>(InC.z)),
                                                     RawFromMeters(static_cast<double>(InC.y))});
                    });
            }
        }

        // 材质摩擦表：索引 = 材质编号（SurfaceMaterial 的序号）。
        for (int32_t material = 0; material < 6; ++material)
        {
            const float friction{Scene::SceneCollision::FrictionOf(static_cast<Scene::SurfaceMaterial>(material))};
            (void)HostGeometry::SetMaterialFriction(InOutContext.HostWorld,
                                                    static_cast<std::uint32_t>(material),
                                                    static_cast<std::uint16_t>(Kernel::Math::QuantizeToRawBits(
                                                        static_cast<double>(friction), 32768.0, 0, 32767)));
        }

        // ===== stand 形状组装配（规范 §9.3）=====
        // **单一装配口径**：探针表由 @c HostBackend::BuildDemoStandProbes 装配——Demo 与
        // @c HostBackendTest 读同一份实现，避免"测试锁的 stand"与"实机装配的 stand"再次漂移
        // （R7 / R8 可测性的前提，见 Docs/ContractGaps.md §6.2）。这里只负责两件事：从资产拟合足部盒、
        // 把命令行开关翻译成装配输入。
        InOutContext.HostConfig = HostBackend::MakeDemoHostCharacterConfig(CharacterMassKilograms);

        // ===== 每个发力点一个检测体（规范 §9.2 的 SubBody）=====
        // 探针绑定到实际骨骼，偏移每帧由骨骼的场景空间位置推出；不再用一个大球代表整个角色。
        for (std::size_t index{0U}; index < std::size(FootBoneBindings); ++index)
        {
            InOutContext.FootNodes[index] =
                FindFirstNode(InOutContext.Asset, FootBoneBindings[index].Primary, FootBoneBindings[index].Fallback);
        }
        InOutContext.HeadNode = InOutContext.Asset.FindNode("Head");

        // ===== 每只脚两个盒（趾盒 + 跟盒）= 四个独立接触探针 =====
        // 四个盒子**逐骨拟合**：趾盒绑 @c ball_l / @c ball_r、跟盒绑 @c foot_l / @c foot_r，盒心 +
        // 逐轴半长 + 局部姿态全部由 @c FitFootBox 从蒙皮网格解出（骨骼局部空间的 Box 是唯一一份几何）。
        //
        // **为什么每只脚两个盒**（规范 §9.1:524「多接触判定、逐点发力、力加总」）：趾盒绑 @c ball_l
        // 是为了让**趾关节的离地蹬伸**被接触层看见；把同侧趾 / 跟盒并成跟 @c foot_l 的整脚盒后，
        // 趾关节转动不再产生接触，HUD 接触条数从 4 掉到 2——这是能力降级，与规范条款无关。
        struct FootFit
        {
            std::int32_t BoneNode{-1};
            Kernel::Contacts::ContactKind Kind{Kernel::Contacts::ContactKind::FootToe};
            Math::Vec3 LocalCenter{};
            Math::Vec3 ModelCenter{};
            Math::Vec3 HalfExtents{};
            Math::Quat LocalRotation{1.0F, 0.0F, 0.0F, 0.0F};
            bool Valid{false};
        };
        FootFit footFits[4]{};
        for (size_t index = 0U; index < 4U; ++index)
        {
            FootFit& fit{footFits[index]};
            fit.BoneNode = InOutContext.FootNodes[index];
            fit.Kind = FootBoneBindings[index].Kind;
            fit.Valid = (fit.BoneNode >= 0) && FitFootBox(InOutContext.Asset,
                                                          fit.BoneNode,
                                                          fit.LocalCenter,
                                                          fit.ModelCenter,
                                                          fit.HalfExtents,
                                                          fit.LocalRotation);
        }

        // 命令行开关 → 装配输入：全部自由度都在这里，装配函数本身只是确定性的字段填充。
        const bool bothFeet{InOptions.BothFeet};
        // Stage 5 之前的回退档：把 2 个根固定合并脚盒放回包含层（默认关闭，保留为回滚开关）。
        constexpr bool kContainmentFootBoxes{false};
        HostBackend::DemoStandAssemblyInput standInput{};
        standInput.IncludeCapsule = !InOptions.NoCapsule && !(bothFeet && InOptions.BothNoTrunk);
        // **默认 Both**（第 5 项）：躯干胶囊同时作为接触探针。它只在**真的穿透**时才产生接触——平地 /
        // 坡 / 台阶静止下胶囊底端都不穿地，四种场景实测**逐位不变**；但一旦穿透（侧移跨台阶棱时），
        // 接触求解就会把法向速度**杀死**。否则位置层只挡位置、速度被重力一路累加到 -10.5 m/s
        // （实测 vz），随后被一次落地冲量打回 => "每 ~2 秒一次 0.3 m 跳变"。
        // 传 --capsule-containment 可退回旧行为（只做包含层）。
        standInput.CapsuleRole =
            InOptions.CapsuleContainment ? Kernel::Contacts::ProbeRole::Containment : Kernel::Contacts::ProbeRole::Both;
        standInput.CapsuleKind =
            InOptions.CapsuleKindKnee ? Kernel::Contacts::ContactKind::Knee : Kernel::Contacts::ContactKind::Hip;
        standInput.CapsuleRadiusMeters = ContainmentRadiusMeters;
        standInput.CapsuleHalfHeightMeters = ContainmentHalfHeightMeters;
        standInput.ModelOriginOffsetMeters = ModelOriginOffsetMeters;
        standInput.BothFeet = bothFeet;
        standInput.ContainmentFootBoxes = kContainmentFootBoxes;
        standInput.FootCount = 4U;
        for (std::uint32_t index{0U}; index < 4U; ++index)
        {
            const FootFit& fit{footFits[index]};
            HostBackend::DemoFootSubBody& foot{standInput.Feet[index]};
            foot.BoneNode = fit.BoneNode;
            foot.Kind = fit.Kind;
            foot.LocalCenter = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.LocalCenter.x)),
                                                        RawFromMeters(static_cast<double>(fit.LocalCenter.y)),
                                                        RawFromMeters(static_cast<double>(fit.LocalCenter.z))};
            foot.ModelCenter = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.ModelCenter.x)),
                                                        RawFromMeters(static_cast<double>(fit.ModelCenter.y)),
                                                        RawFromMeters(static_cast<double>(fit.ModelCenter.z))};
            foot.HalfExtents = HostGeometry::KernelRaw3{RawFromMeters(static_cast<double>(fit.HalfExtents.x)),
                                                        RawFromMeters(static_cast<double>(fit.HalfExtents.y)),
                                                        RawFromMeters(static_cast<double>(fit.HalfExtents.z))};
            foot.LocalRotationX = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.x));
            foot.LocalRotationY = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.y));
            foot.LocalRotationZ = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.z));
            foot.LocalRotationW = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(fit.LocalRotation.w));
        }

        const HostBackend::DemoStandAssembly stand{
            HostBackend::BuildDemoStandProbes(standInput, InOutContext.HostConfig)};
        InOutContext.BothFeet = bothFeet;

        // ===== 验收打印：逐足盒 + 两层 skin =====
        const auto minHalfOf = [](const HostBackend::DemoContactProbe& InProbe) noexcept
        {
            std::int64_t minHalf{InProbe.HalfExtents.X};
            minHalf = (InProbe.HalfExtents.Y < minHalf) ? InProbe.HalfExtents.Y : minHalf;
            return (InProbe.HalfExtents.Z < minHalf) ? InProbe.HalfExtents.Z : minHalf;
        };
        for (const FootFit& fit : footFits)
        {
            if (!fit.Valid)
            {
                continue;
            }
            std::printf("脚盒: 骨=%d 角色=%s 形状=盒 盒心(模型)=(%.4f, %.4f, %.4f) 半长=%.4f/%.4f/%.4f m "
                        "盒底(绑定)=%.5f m\n",
                        fit.BoneNode,
                        bothFeet ? "Both" : "接触",
                        static_cast<double>(fit.ModelCenter.x),
                        static_cast<double>(fit.ModelCenter.y),
                        static_cast<double>(fit.ModelCenter.z),
                        static_cast<double>(fit.HalfExtents.x),
                        static_cast<double>(fit.HalfExtents.y),
                        static_cast<double>(fit.HalfExtents.z),
                        static_cast<double>(fit.ModelCenter.y - fit.HalfExtents.y));
        }
        for (std::uint32_t index{0U}; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if (probe.Shape != Kernel::Contacts::ShapeKind::Box)
            {
                continue;
            }
            std::printf("脚部 skin: 子体=%u 类别=%u 层=%s 最小半长=%.4f m 10%%口径=%.3f mm 生效=%.3f mm\n",
                        index,
                        static_cast<unsigned int>(probe.Kind),
                        HostBackend::IsDemoContainmentProbe(probe) ? (bothFeet ? "Both" : "包含") : "接触",
                        Kernel::Contacts::DequantizeContactPosition(minHalfOf(probe)),
                        Kernel::Contacts::DequantizeContactPosition(minHalfOf(probe) / 10) * 1000.0,
                        Kernel::Contacts::DequantizeContactPosition(probe.SkinWidthRaw) * 1000.0);
        }
        std::printf("两层 skin: 接触层生效=%.3f mm；包含层生效=%.3f mm（整组同值）；包含体=%u 接触探针=%u；"
                    "脚部 role=%s\n",
                    Kernel::Contacts::DequantizeContactPosition(stand.ContactSkinRaw) * 1000.0,
                    Kernel::Contacts::DequantizeContactPosition(stand.ContainmentSkinRaw) * 1000.0,
                    static_cast<unsigned int>(stand.ContainmentShapeCount),
                    static_cast<unsigned int>(stand.ContactProbeCount),
                    bothFeet ? "Both（实验档，实测不达验收）" : "分层（接触跟骨骼 / 包含根固定）");

        // ===== 0d/1 第 2/3 条的装配期缓存 =====
        // ① 腿链：按**链结构**从接地子体的骨向上解析（无 left/right 字面量），只算一次。
        for (std::uint32_t index{0U}; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if ((probe.BoneNode >= 0) && IsGroundContactKind(probe.Kind))
            {
                InOutContext.LegChains[index] = ResolveLegChain(InOutContext.Asset, probe.BoneNode);
            }
        }
        for (std::uint32_t index{0U}; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            const DemoContext::LegChain& chain{InOutContext.LegChains[index]};
            if (chain.Valid != 0U)
            {
                std::printf("腿链: 子体=%u 骨=%d → 踝=%d 膝=%d 髋=%d（按链结构解析，无 left/right）\n",
                            index,
                            InOutContext.HostConfig.Probes[index].BoneNode,
                            chain.Ankle,
                            chain.Knee,
                            chain.Hip);
            }
        }

        // ② 根固定包含体的 authored 姿态快照：tilt 每帧从它算起（q_tilt × authored），否则逐帧回写会累积。
        InOutContext.AuthoredProbeCount = InOutContext.HostConfig.ProbeCount;
        for (std::uint32_t index{0U}; index < InOutContext.AuthoredProbeCount; ++index)
        {
            InOutContext.AuthoredProbes[index] = InOutContext.HostConfig.Probes[index];
        }

        // 初始状态：胶囊下球略高于**脚下表面**，随后由重力落到静止高度
        // （静止时 状态高度 = 胶囊半高 + 容体半径，此时胶囊底端正好在脚底平面上）。
        //
        // @c --spawn 只挪水平位置（验收要站到台阶 / 坡附近）：脚下表面高度用 authored 场景的向下
        // 射线取，读的是渲染 / debug 用的同一份 @c SceneCollision，因此不引入第二个几何来源；射线
        // 没命中（出生点在场景外）时按 0 处理，与默认行为一致。
        const double spawnX{InOptions.SpawnSet ? static_cast<double>(InOptions.SpawnXMeters) : DefaultSpawnXMeters};
        const double spawnZ{InOptions.SpawnSet ? static_cast<double>(InOptions.SpawnZMeters) : DefaultSpawnZMeters};
        double spawnSurfaceY{0.0};
        const Scene::SurfaceHit spawnHit{
            collision.RaycastDown(Math::Vec3{static_cast<float>(spawnX), 100.0F, static_cast<float>(spawnZ)}, 200.0F)};
        if (spawnHit.HasHit)
        {
            spawnSurfaceY = static_cast<double>(spawnHit.Point.y);
        }

        Kernel::Physics::CanonicalStateSpec spec{};
        spec.PositionX = spawnX;
        spec.PositionY = spawnZ;
        spec.PositionZ = spawnSurfaceY + ContainmentHalfHeightMeters + ContainmentRadiusMeters + 0.02;
        spec.MassKilograms = CharacterMassKilograms;
        InOutContext.HostCharacter.State = Kernel::Physics::MakeCanonicalState(spec);

        // 高度统计以初始状态为起点：否则 @c MinHeightMeters 的默认 0 会伪装成"穿到地面以下"。
        InOutContext.MinHeightMeters = Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ);
        InOutContext.MaxHeightMeters = InOutContext.MinHeightMeters;

        InOutContext.HostStep.World = InOutContext.HostWorld;
        // E-A 只读诊断（默认 −1 关闭）：按子体索引打印其在 ContactBudget 里的处境。
        InOutContext.HostStep.TraceBudgetProbe = InOptions.TraceBudgetProbe;
        InOutContext.HostActive = true;

        std::printf("内核宿主: 地面分区 %u、场景盒体 %u、图元已装入 %u（丢弃 %u）、探针 %u；"
                    "足子体骨=[%d %d %d %d] 头=%d\n",
                    InOutContext.HostGroundCount,
                    InOutContext.HostSceneBoxCount,
                    InOutContext.HostWorld.BoxCount,
                    dropped,
                    InOutContext.HostConfig.ProbeCount,
                    InOutContext.FootNodes[0],
                    InOutContext.FootNodes[1],
                    InOutContext.FootNodes[2],
                    InOutContext.FootNodes[3],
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
        const Math::Mat4 translated{glm::translate(
            Math::Mat4{1.0F}, KernelToDemoPosition(InContext.HostCharacter.State, ModelOriginOffsetMeters))};
        const float yaw{InContext.MotionMatchingEnabled ? InContext.CharacterFacingYaw : 0.0F};
        return glm::rotate(translated, yaw, Math::Vec3{0.0F, 1.0F, 0.0F});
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

    /** @return 接触类别（规范 §9.2 @c contactKind）的短名；验收轨迹与 HUD 行标签共用。 */
    [[nodiscard]] const char* ContactKindName(Kernel::Contacts::ContactKind InKind) noexcept
    {
        switch (InKind)
        {
            case Kernel::Contacts::ContactKind::FootToe:
                return "趾";
            case Kernel::Contacts::ContactKind::FootHeel:
                return "跟";
            case Kernel::Contacts::ContactKind::Hand:
                return "手";
            case Kernel::Contacts::ContactKind::Knee:
                return "膝";
            case Kernel::Contacts::ContactKind::Hip:
                return "髋";
            case Kernel::Contacts::ContactKind::Tail:
                return "尾";
            case Kernel::Contacts::ContactKind::Anchor:
                return "锚";
            case Kernel::Contacts::ContactKind::Water:
                return "水";
            case Kernel::Contacts::ContactKind::Wall:
                return "墙";
            case Kernel::Contacts::ContactKind::OneWay:
                return "单向";
        }
        return "?";
    }

    /**
     * @brief 验收诊断：逐帧并排打印**内核接触点**与**宿主逐子体支撑表**的高度读数。
     *
     * 两个数据源必须给出同一个地面，而且它们现在读的是**同一个世界**：
     *   * 内核接触点来自本帧快照的冷区（@c ProbeIndex 指明是哪个子体）；
     *   * 逐子体支撑来自宿主 @c DemoHostCharacter::SubBodySupport（0b 从调试层搬到宿主侧），
     *     它向下查的就是 @c BuildHostWorld 装出来的那个统一世界。
     *
     * 两侧都换算到内核系高度（Z）后打印，差值一眼可读：本任务要求它们一致（只允许量子级差）。
     * 只读诊断，不参与仿真，也不改任何状态。
     */
    void TraceContactHeights(const DemoContext& InContext)
    {
        const Kernel::Contacts::ActorContacts segment{
            Kernel::Contacts::GetActorContacts(InContext.HostCharacter.Snapshot, 0U)};

        std::printf("接触轨迹: 帧=%d 步=%llu 状态高度=%.5f m 着地=%s 支撑接触=%u 内核接触=%u\n",
                    InContext.RenderedFrames,
                    static_cast<unsigned long long>(InContext.HostCharacter.StepIndex),
                    Kernel::Math::DequantizePosition(InContext.HostCharacter.State.PositionZ),
                    (InContext.HostCharacter.Frame.Grounded != 0U) ? "是" : "否",
                    InContext.HostCharacter.Frame.SupportContactCount,
                    segment.Cold != nullptr ? segment.Count : 0U);

        for (std::uint32_t index = 0U; (segment.Hot != nullptr) && (segment.Cold != nullptr) && (index < segment.Count);
             ++index)
        {
            const Kernel::Contacts::ContactCold& cold{segment.Cold[index]};
            // 内核 (X, Y, Z) → Demo (X, Z, Y)：接触点高度就是冷区的 PointZ。
            std::printf("接触轨迹:   探针=%u 图元=%u 材质=%u 点=(%.5f, %.5f, %.5f) m 法线Z=%.4f\n",
                        segment.Hot[index].Key.ProbeIndex,
                        segment.Hot[index].Key.PrimitiveId,
                        static_cast<unsigned int>(cold.Material),
                        Kernel::Contacts::DequantizeContactPosition(cold.PointX),
                        Kernel::Contacts::DequantizeContactPosition(cold.PointZ),
                        Kernel::Contacts::DequantizeContactPosition(cold.PointY),
                        static_cast<double>(Kernel::Contacts::DequantizeNormalAxis(segment.Hot[index].NormalZ)));
        }

        // 逐子体支撑（宿主侧真值）：与上面同一帧的内核接触点并排打印，差值一眼可读。
        // 数据只有一份——HUD 与 debug 视图读的就是这张表（见 @c DrawFrame 里的 @c DebugInput.Support）。
        const HostBackend::DemoSubBodySupportTable& support{InContext.HostCharacter.SubBodySupport};
        for (std::uint32_t index{0U}; index < support.Count; ++index)
        {
            const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
            // 盒底余量 = 盒底（Origin.Z − 竖直半长）− 实测支撑面：§9.7 逐子体 IK 的原始读数，
            // 用来逐脚核对「盒底是否落在 [-skin, 小正值]」。
            const double boxBottomZ{
                Kernel::Contacts::DequantizeContactPosition(entry.Origin.Z - entry.VerticalHalfRaw)};
            const double supportZ{Kernel::Contacts::DequantizeContactPosition(entry.SupportZRaw)};
            std::printf("接触轨迹:   子体=%u 探针=%u 类别=%s 命中=%s 高度=%.5f m 内核Z=%s%.5f m 材质=%u "
                        "法线Z=%.4f 确认=%s 连续=%u stepMax=%.5f stepDown=%.5f slopeOK=%s "
                        "proxyBottomZ=%.5f 偏移=%.5f 盒底=%.5f 余量=%.5f 竖直半长=%.5f\n",
                        entry.SubBodyIndex,
                        entry.ProbeIndex,
                        ContactKindName(entry.Kind),
                        entry.HasSupport != 0U ? "是" : "否",
                        supportZ,
                        entry.KernelContacted != 0U ? "" : "(无)",
                        Kernel::Contacts::DequantizeContactPosition(entry.KernelSupportZRaw),
                        static_cast<unsigned int>(entry.Material),
                        static_cast<double>(Kernel::Contacts::DequantizeNormalAxis(entry.NormalZ)),
                        entry.Confirmed != 0U ? "是" : "否",
                        entry.HitStreak,
                        Kernel::Contacts::DequantizeContactPosition(static_cast<std::int64_t>(entry.StepMaxRaw)),
                        Kernel::Contacts::DequantizeContactPosition(entry.StepDownRaw),
                        entry.SlopeOK != 0U ? "是" : "否",
                        Kernel::Contacts::DequantizeContactPosition(entry.ProxyBottomZRaw),
                        Kernel::Contacts::DequantizeContactPosition(entry.ProxyBottomOffsetRaw),
                        boxBottomZ,
                        boxBottomZ - supportZ,
                        Kernel::Contacts::DequantizeContactPosition(entry.VerticalHalfRaw));
        }

        // §9.7 的 proxyFollowRate（全角色一个值）：目标 = 包含组下包络的最低点；限速后的值供根骨 / IK 读。
        std::printf("接触轨迹:   proxyFollow 目标=%.5f 限速后=%.5f 本步Δ=%.5f m (rate=%.3f m/s)\n",
                    Kernel::Contacts::DequantizeContactPosition(support.ProxyBottomMinZRaw),
                    Kernel::Contacts::DequantizeContactPosition(support.ProxyFollowZRaw),
                    Kernel::Contacts::DequantizeContactPosition(support.ProxyFollowDeltaRaw),
                    Kernel::Contacts::DequantizeContactPosition(InContext.HostConfig.ProxyFollowRateRaw));

        // 0d/1 第 2 条：逐腿链 IK 上报。支撑表里的 @c 盒底 / @c 余量 是**应用后**的实测值
        // （探针偏移由 IK 之后的姿势算出），与这里的「目标盒心 / 修正」并排就是改前 / 改后的原始读数。
        for (std::uint32_t leg{0U}; leg < HostBackend::MaxDemoProbes; ++leg)
        {
            const DemoContext::LegIkReport& report{InContext.LegIk[leg]};
            if (report.Valid == 0U)
            {
                continue;
            }
            std::printf("接触轨迹:   IK 腿=髋%d/膝%d/踝%d 锚探针=%u 支撑=%.5f 目标盒心=%.5f 修正=%+.5f "
                        "膝角=%.2f° 可达=%.3f 施加=%s 回退=%s\n",
                        report.Hip,
                        report.Knee,
                        report.Ankle,
                        report.AnchorProbe,
                        Kernel::Contacts::DequantizeContactPosition(report.SupportZRaw),
                        Kernel::Contacts::DequantizeContactPosition(report.TargetCenterZRaw),
                        Kernel::Contacts::DequantizeContactPosition(report.CorrectionRaw),
                        report.KneeAngleDegrees,
                        report.ReachRatio,
                        report.Applied != 0U ? "是" : "否",
                        report.FellBack != 0U ? "是" : "否");
            // 同一步对照：IK 自己算的盒底/余量 vs 宿主支撑表实测的盒底/余量。
            const auto dequant = [](std::int64_t InRaw) { return Kernel::Contacts::DequantizeContactPosition(InRaw); };
            std::printf("接触轨迹:     IK盒底=%.5f 宿主盒底=%.5f | IK余量=%+.5f 宿主余量=%+.5f | "
                        "宿主OriginZ=%.5f 竖直半长=%.5f 支撑=%.5f\n",
                        dequant(report.IkBoxBottomRaw),
                        dequant(report.HostOriginZRaw - report.HostVerticalHalfRaw),
                        dequant(report.IkBoxBottomRaw - report.HostSupportZRaw),
                        dequant(report.HostOriginZRaw - report.HostVerticalHalfRaw - report.HostSupportZRaw),
                        dequant(report.HostOriginZRaw),
                        dequant(report.HostVerticalHalfRaw),
                        dequant(report.HostSupportZRaw));
        }

        // 0d/1 第 3 条：proxy.up（各确认子体法线聚合 → tiltMax 钳制 → tiltRate 限速）。
        std::printf("接触轨迹:   proxy.up=(%.4f, %.4f, %.4f) 倾角=%.2f° 确认法线=%u\n",
                    InContext.ProxyUpX,
                    InContext.ProxyUpY,
                    InContext.ProxyUpZ,
                    InContext.ProxyTiltDegrees,
                    InContext.ProxyNormalCount);
    }

    /** 跟随：轨道相机每帧对齐角色（Demo 系）。注视点高度可用命令行覆盖，便于拍脚部特写。 */
    void SyncFollowCamera(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
    {
        if (!InOutContext.HostActive || (InOutContext.Camera.GetMode() != Scene::CameraMode::Orbit) ||
            !InOutContext.Input.FollowCharacter)
        {
            // 关闭跟随后角色可能已移动；重新开启时从当前目标直接接上，不追旧高度。
            InOutContext.FollowCamera.Initialized = false;
            return;
        }

        const float targetHeight{(InOptions.CameraTargetHeightMeters >= 0.0F) ? InOptions.CameraTargetHeightMeters
                                                                              : FollowEyeHeightMeters};
        const Math::Vec3 desired{
            KernelToDemoPosition(InOutContext.HostCharacter.State, targetHeight + ModelOriginOffsetMeters)};
        InOutContext.Camera.SetTarget(Scene::SmoothFollowTarget(InOutContext.FollowCamera, desired, InDeltaSeconds));
    }

    /**
     * @brief 把 @c --input / @c --auto-walk 的键列表写进设备输入位（★④）。
     *
     * @c --input-seconds 按 @c DemoContext::RunSeconds（**仿真时间**）计时，<= 0 表示全程按住；
     * 到点后输入位**清零**（而不是留下按下的状态），因此"按住 → 松开"的完整过程可复现。
     */
    void ApplyScriptedInput(DemoContext& InOutContext, const CommandLine& InOptions) noexcept
    {
        const CommandLine::ScriptedInput& scripted{InOptions.Scripted};
        if (!scripted.Active)
        {
            return;
        }

        const bool held{(scripted.HoldSeconds <= 0.0F) ||
                        (InOutContext.RunSeconds < static_cast<double>(scripted.HoldSeconds))};
        InOutContext.Input.MoveForward = held && scripted.Forward;
        InOutContext.Input.MoveBackward = held && scripted.Backward;
        InOutContext.Input.MoveLeft = held && scripted.Left;
        InOutContext.Input.MoveRight = held && scripted.Right;
        InOutContext.Input.MoveUp = held && scripted.Up;
        InOutContext.Input.MoveDown = held && scripted.Down;
        InOutContext.Input.Sprint = held && scripted.Sprint;
    }

    /**
     * @brief 前置声明：物理→动画回程（根骨偏移 + 逐子体 IK + proxy.up）。
     *
     * 它定义在本文件后段，但**固定物理步循环**要每步调用一次（相位由物理步驱动），因此这里先声明。
     */
    void ApplyPoseReturn(DemoContext& InOutContext, float InDeltaSeconds) noexcept;

    /** 前置声明：第 3 项的**动态包含胶囊**（定义在后段，物理步循环每步调用一次）。 */
    void UpdateDynamicContainmentCapsule(DemoContext& InOutContext) noexcept;

    /** 推进内核：固定物理率累加 + 意图/授权 + 一步闭环 + 速度驱动动画。 */
    void UpdateHostCharacter(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
    {
        if (!InOutContext.HostActive || !InOutContext.AssetLoaded)
        {
            return;
        }

        const double deltaSeconds{static_cast<double>(InDeltaSeconds)};
        InOutContext.AccumulatedSeconds += (deltaSeconds > InOutContext.HostConfig.MaxFrameDeltaSeconds)
                                               ? InOutContext.HostConfig.MaxFrameDeltaSeconds
                                               : deltaSeconds;

        // 无人值守 / 截图 / CI：把 --input 的键列表写进设备输入位；此后链路与真实按键逐位一致。
        InOutContext.RunSeconds += deltaSeconds;
        ApplyScriptedInput(InOutContext, InOptions);

        const double fixedDelta{Kernel::Time::GetDeltaSeconds(InOutContext.HostConfig.Delta)};
        if (!(fixedDelta > 0.0))
        {
            return;
        }

        // 探针偏移每帧由**骨骼在当前姿势下的模型空间位置**推出（探针 = 骨骼上的检测体）。
        // 坐标系换算：Demo / glTF 是 (x, y, z)_Yup，内核是 (x, z, y)_Zup；偏移的参照点是内核的
        // **状态位置**（胶囊中心），不是模型原点（脚底）——见 MakeStateRelativeProbeOffset。
        const std::vector<Math::Mat4>& nodeGlobals{InOutContext.Player.GetNodeGlobals()};
        const float modelYaw{InOutContext.MotionMatchingEnabled ? InOutContext.CharacterFacingYaw : 0.0F};
        const Math::Quat modelYawQuat{glm::angleAxis(modelYaw, Math::Vec3{0.0F, 1.0F, 0.0F})};

        // 骨骼局部姿态 → 内核系 Q0.15 四元数。接触探针与包含层子体是**同一个探针**，共用这一套换算口径
        // （骨骼旋转 × 局部姿态、Demo(x,y,z)→内核(x,z,y) 轴序置换、取反第三列恢复右手性）。
        const auto kernelOrientationOf =
            [&nodeGlobals, modelYawQuat](std::int32_t InBoneNode, const Math::Quat& InLocalRotation)
        {
            glm::mat3 boneRotation{nodeGlobals[static_cast<size_t>(InBoneNode)]};
            boneRotation[0] = Math::SafeNormalize(boneRotation[0], Math::Vec3{1.0F, 0.0F, 0.0F});
            boneRotation[1] = Math::SafeNormalize(boneRotation[1], Math::Vec3{0.0F, 1.0F, 0.0F});
            boneRotation[2] = Math::SafeNormalize(boneRotation[2], Math::Vec3{0.0F, 0.0F, 1.0F});
            // 盒的姿态刚性跟随骨骼：模型空间姿态 = 骨骼旋转 × 盒的局部姿态（= 逆绑定矩阵的旋转部分），
            // 绑定姿势下两者相乘为单位阵 ⇒ 盒轴 = 模型轴、盒底 = 脚底；此后脚歪盒就歪。
            const glm::mat3 worldRotation{
                glm::mat3_cast(Math::SafeNormalize(modelYawQuat * glm::quat_cast(boneRotation) * InLocalRotation))};
            // Demo 的 (x, y, z)_Yup → 内核的 (x, z, y)_Zup：对旋转矩阵的列做一次轴序置换。
            glm::mat3 kernelRotation{worldRotation[0].x,
                                     worldRotation[0].z,
                                     worldRotation[0].y,
                                     worldRotation[1].x,
                                     worldRotation[1].z,
                                     worldRotation[1].y,
                                     worldRotation[2].x,
                                     worldRotation[2].z,
                                     worldRotation[2].y};
            // 交换两根轴是**镜像**（行列式 = −1），直接 quat_cast 会得到无意义的四元数，盒子朝向就全错了。
            // 盒是中心对称的，把第三根轴取反即可恢复右手性，形状完全不变。
            kernelRotation[2] = -kernelRotation[2];
            return Math::SafeNormalize(glm::quat_cast(kernelRotation));
        };
        // 把每根骨骼上的子碰撞体换算成**相对状态位置**的内核偏移（**每个物理步**调用一次）。
        const auto buildProbeOffsets = [&]() noexcept
        {
            std::uint32_t probeOffsetCount{0U};
            for (std::uint32_t index = 0U; index < InOutContext.HostConfig.ProbeCount; ++index)
            {
                const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
                if ((probe.BoneNode < 0) || (probe.BoneNode >= static_cast<int32_t>(nodeGlobals.size())))
                {
                    continue;
                }

                // 子碰撞体定义在**骨骼局部空间**：每帧用骨骼当前（动画）全局矩阵变换到模型空间，
                // 再换算到内核**状态空间** ⇒ 任何姿势下都贴在脚上，且内核查询的就是这一行数据。
                // 状态位置在胶囊中心、模型原点在脚底，竖直方向差半个身高（ModelOriginOffsetMeters）：
                // 这一步由 MakeStateRelativeProbeOffset 负责，漏掉它检测体会整体高出半个身高。
                const Math::Mat4& boneMatrix{nodeGlobals[static_cast<size_t>(probe.BoneNode)]};
                constexpr double LocalQuantum{1.0 / 16777216.0};
                const Math::Vec3 local{static_cast<float>(static_cast<double>(probe.LocalOffset.X) * LocalQuantum),
                                       static_cast<float>(static_cast<double>(probe.LocalOffset.Y) * LocalQuantum),
                                       static_cast<float>(static_cast<double>(probe.LocalOffset.Z) * LocalQuantum)};
                Math::Vec4 model{boneMatrix * Math::Vec4{local, 1.0F}};
                // 球接触探头：球心沿**模型竖直**上抬 (半径 − 盒竖直半长)，使球底与拟合盒底重合（第 37 条）。
                if (probe.Shape == Kernel::Contacts::ShapeKind::Sphere)
                {
                    const double lift{Kernel::Contacts::DequantizeContactPosition(probe.RadiusRaw) -
                                      Kernel::Contacts::DequantizeContactPosition(probe.HalfExtents.Y)};
                    model.y += static_cast<float>(lift);
                }

                // 盒心刚性跟随骨骼：骨骼矩阵 × 骨骼局部盒心即模型空间盒心（绑定姿势下就是拟合盒心）。
                HostBackend::DemoProbePosition& entry{InOutContext.HostStep.ProbeOffsets[probeOffsetCount]};
                entry.ProbeIndex = probe.ProbeIndex;
                const Math::Vec3 rotatedModel{glm::mat3_cast(modelYawQuat) * Math::Vec3{model.x, model.y, model.z}};
                entry.Offset = HostBackend::MakeStateRelativeProbeOffset(static_cast<double>(rotatedModel.x),
                                                                         static_cast<double>(rotatedModel.y),
                                                                         static_cast<double>(rotatedModel.z),
                                                                         ModelOriginOffsetMeters);

                // 盒的姿态**刚性跟随骨骼**：绑定姿势下盒轴 = 模型轴、盒底 = 脚底；此后脚歪盒就歪，盒底
                // 始终压在脚底平面上，因此既不需要逐顶点求最低点，也不会跟脚脱开。
                const Math::Quat localRotation{
                    Math::FromXyzw(static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(probe.LocalRotationX)),
                                   static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(probe.LocalRotationY)),
                                   static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(probe.LocalRotationZ)),
                                   static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(probe.LocalRotationW)))};
                const Math::Quat kernelOrientation{kernelOrientationOf(probe.BoneNode, localRotation)};
                entry.OrientationX = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.x));
                entry.OrientationY = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.y));
                entry.OrientationZ = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.z));
                entry.OrientationW = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(kernelOrientation.w));
                ++probeOffsetCount;
            }
            InOutContext.HostStep.ProbeOffsetCount = probeOffsetCount;
        };

        // ===== v0 移动系统：纯移动、不接转向（规范 §4 单帧顺序 2–5）=====
        //
        // ★① 相机模式仲裁：自由（Fly）相机独占移动键；轨道（角色）模式才把移动键交给角色。
        //     同一帧里移动键只会进其中一条通道，因此不存在"相机与角色抢 W"。
        // ★③ 主动通道：意图经 §8 的蓄力 / 地面加速包络，再经 §9.6 的牵引混合折算成冲量，
        //     最后写进 HostStep.BaseImpulse。转向速率恒 0（TurnRateRadPerSec 不赋值），
        //     本函数不写任何 yaw / 朝向 / Orientation 字段。
        const bool characterDriven{!IsFreeCameraMode(InOutContext)};
        const HostBackend::HostMoveKeys moveKeys{
            characterDriven && InOutContext.Input.MoveForward,
            characterDriven && InOutContext.Input.MoveBackward,
            characterDriven && InOutContext.Input.MoveLeft,
            characterDriven && InOutContext.Input.MoveRight,
        };
        const HostBackend::HostMoveAxes moveAxes{HostBackend::ResolveMoveAxes(moveKeys)};
        // 默认移动基底 = 世界坐标系（与相机无关）；--camera-relative 切到相机水平基底，
        // 角色面向相机前向，A/D/S 自然产生侧移/后退，这是 8 向动画的常规第三人称入口。
        KernelWorldBasis worldBasis{MakeWorldMoveBasis()};
        if (InOptions.CameraRelative && InOutContext.MotionMatchingEnabled)
        {
            const Math::Vec3 cameraForward{InOutContext.Camera.GetForwardDirection()};
            const float horizontalLength{
                std::sqrt((cameraForward.x * cameraForward.x) + (cameraForward.z * cameraForward.z))};
            if (horizontalLength > 1.0e-4F)
            {
                const float forwardX{cameraForward.x / horizontalLength};
                const float forwardZ{cameraForward.z / horizontalLength};
                worldBasis.ForwardX = static_cast<double>(forwardX);
                worldBasis.ForwardY = static_cast<double>(forwardZ);
                worldBasis.RightX = static_cast<double>(forwardZ);
                worldBasis.RightY = static_cast<double>(-forwardX);
            }
        }

        // ★⑤ 步态片段切换与播放率（物理步驱动：每个固定步推进一次）。
        const auto advanceAnimation = [&](float InStepDelta) noexcept
        {
            if (InOutContext.MotionMatchingEnabled)
            {
                const Kernel::Physics::VelocityVector velocity{
                    Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
                const Math::Vec3 demoVelocity{
                    static_cast<float>(velocity.X), static_cast<float>(velocity.Z), static_cast<float>(velocity.Y)};
                const float planarSpeed{
                    std::sqrt((demoVelocity.x * demoVelocity.x) + (demoVelocity.z * demoVelocity.z))};
                float facingRate{0.0F};
                if (InOptions.CameraRelative && InOutContext.MotionMatchingEnabled)
                {
                    const float desiredYaw{static_cast<float>(std::atan2(worldBasis.ForwardX, worldBasis.ForwardY))};
                    const float delta{std::atan2(std::sin(desiredYaw - InOutContext.CharacterFacingYaw),
                                                 std::cos(desiredYaw - InOutContext.CharacterFacingYaw))};
                    const float maxStep{8.0F * InStepDelta};
                    const float step{std::max(-maxStep, std::min(maxStep, delta))};
                    InOutContext.CharacterFacingYaw += step;
                    facingRate = (InStepDelta > 1.0e-5F) ? (step / InStepDelta) : 0.0F;
                }
                else if (!InOptions.StrafeMode && (planarSpeed > 0.05F))
                {
                    const float desiredYaw{std::atan2(demoVelocity.x, demoVelocity.z)};
                    const float delta{std::atan2(std::sin(desiredYaw - InOutContext.CharacterFacingYaw),
                                                 std::cos(desiredYaw - InOutContext.CharacterFacingYaw))};
                    const float maxStep{8.0F * InStepDelta};
                    const float step{std::max(-maxStep, std::min(maxStep, delta))};
                    InOutContext.CharacterFacingYaw += step;
                    facingRate = (InStepDelta > 1.0e-5F) ? (step / InStepDelta) : 0.0F;
                }

                const auto rotateY = [](const Math::Vec3& InValue, float InYaw)
                { return glm::mat3_cast(glm::angleAxis(InYaw, Math::Vec3{0.0F, 1.0F, 0.0F})) * InValue; };
                const Math::Vec3 queryModelOrigin{
                    KernelToDemoPosition(InOutContext.HostCharacter.State, ModelOriginOffsetMeters)};

                Anim::MotionQuery query{};
                query.Tick = InOutContext.HostCharacter.StepIndex;
                query.DeltaSeconds = InStepDelta;
                query.Position = Anim::Vec3{queryModelOrigin.x, queryModelOrigin.y, queryModelOrigin.z};
                query.Velocity = Anim::Vec3{demoVelocity.x, demoVelocity.y, demoVelocity.z};
                query.Yaw = InOutContext.CharacterFacingYaw;
                query.YawRate = facingRate;

                query.Mode = Anim::AuthorityMode::Blended;
                query.Grounded = InOutContext.HostCharacter.Frame.Grounded;
                query.Gravity = static_cast<float>(InOutContext.HostConfig.Gravity);
                query.TimeScale = 1.0F;

                const HostBackend::DemoSubBodySupportTable& supportTable{InOutContext.HostCharacter.SubBodySupport};
                for (std::uint32_t supportIndex{0U};
                     (supportIndex < supportTable.Count) && (query.SupportCount < Anim::MaxSupports);
                     ++supportIndex)
                {
                    const HostBackend::DemoSubBodySupport& entry{supportTable.Entries[supportIndex]};
                    if ((entry.BoneNode < 0) || (entry.Confirmed == 0U) || (entry.HasSupport == 0U) ||
                        (entry.SlopeOK == 0U))
                    {
                        continue;
                    }
                    int32_t footIndex{-1};
                    bool isToe{false};
                    for (std::uint32_t binding{0U}; binding < 4U; ++binding)
                    {
                        if (entry.BoneNode == InOutContext.FootNodes[binding])
                        {
                            footIndex = static_cast<int32_t>(binding / 2U);
                            isToe = (binding % 2U) == 0U;
                            break;
                        }
                    }
                    if (footIndex < 0)
                    {
                        continue;
                    }
                    const Math::Vec3 worldPoint{
                        static_cast<float>(Kernel::Contacts::DequantizeContactPosition(entry.Point.X)),
                        static_cast<float>(Kernel::Contacts::DequantizeContactPosition(entry.Point.Z)),
                        static_cast<float>(Kernel::Contacts::DequantizeContactPosition(entry.Point.Y))};
                    const Math::Vec3 worldNormal{
                        static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(entry.NormalX)),
                        static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(entry.NormalZ)),
                        static_cast<float>(Kernel::Contacts::DequantizeNormalAxis(entry.NormalY))};
                    const Math::Vec3 pointModel{rotateY(worldPoint - queryModelOrigin, -query.Yaw)};
                    const Math::Vec3 normalModel{rotateY(worldNormal, -query.Yaw)};
                    Anim::SupportPlane& plane{query.Supports[query.SupportCount++]};
                    plane.Point = Anim::Vec3{pointModel.x, pointModel.y, pointModel.z};
                    plane.Normal = Anim::Normalize(Anim::Vec3{normalModel.x, normalModel.y, normalModel.z},
                                                   Anim::Vec3{0.0F, 1.0F, 0.0F});
                    plane.Friction = 0.9F;
                    plane.FootIndex = static_cast<std::uint32_t>(footIndex);
                    plane.Flags =
                        static_cast<std::uint32_t>(Anim::SupportPlaneFlag::Confirmed) |
                        static_cast<std::uint32_t>(isToe ? Anim::SupportPlaneFlag::Toe : Anim::SupportPlaneFlag::Heel);
                }

                // 环境足迹：把角色附近的场景盒体折成 2D 椭圆 + 垂直范围；只读 authored 场景，
                // 不做几何查询，因此动画层看不到第二份碰撞世界。
                InOutContext.Scene.GetCollision().ForEachBox(
                    [&query, &queryModelOrigin](
                        const Math::Vec3& InMin, const Math::Vec3& InMax, Scene::SurfaceMaterial InMaterial)
                    {
                        if (query.EnvironmentCount >= Anim::MaxEnvironmentProxies)
                        {
                            return;
                        }
                        const Math::Vec3 center{
                            (InMin.x + InMax.x) * 0.5F, (InMin.y + InMax.y) * 0.5F, (InMin.z + InMax.z) * 0.5F};
                        const float dx{center.x - queryModelOrigin.x};
                        const float dz{center.z - queryModelOrigin.z};
                        if ((dx * dx) + (dz * dz) > 36.0F)
                        {
                            return;
                        }
                        Anim::EnvironmentProxy& proxy{query.Environment[query.EnvironmentCount++]};
                        proxy.Center = Anim::Vec3{center.x, center.y, center.z};
                        proxy.Radii = Anim::Vec2{std::max(0.05F, (InMax.x - InMin.x) * 0.5F),
                                                 std::max(0.05F, (InMax.z - InMin.z) * 0.5F)};
                        proxy.HeightMin = InMin.y;
                        proxy.HeightMax = InMax.y;
                        proxy.Type = static_cast<std::uint32_t>(InMaterial);
                        proxy.Confidence = 1.0F;
                    });

                const Math::Vec3 localVelocity{rotateY(demoVelocity, -InOutContext.CharacterFacingYaw)};
                const float forwardAxis{static_cast<float>(moveAxes.ForwardAxis)};
                const float rightAxis{static_cast<float>(moveAxes.RightAxis)};
                const Math::Vec3 desiredWorld{
                    static_cast<float>(worldBasis.ForwardX * forwardAxis + worldBasis.RightX * rightAxis),
                    0.0F,
                    static_cast<float>(worldBasis.ForwardY * forwardAxis + worldBasis.RightY * rightAxis)};
                if (!InOptions.StrafeMode && !InOptions.CameraRelative &&
                    ((std::fabs(forwardAxis) + std::fabs(rightAxis)) > 0.10F))
                {
                    const float desiredYaw{std::atan2(desiredWorld.x, desiredWorld.z)};
                    const float turnError{std::atan2(std::sin(desiredYaw - InOutContext.CharacterFacingYaw),
                                                     std::cos(desiredYaw - InOutContext.CharacterFacingYaw))};
                    if (std::fabs(turnError) > 1.0F)
                    {
                        query.Flags |=
                            (turnError > 0.0F) ? Anim::MotionQueryFlagTurnRight : Anim::MotionQueryFlagTurnLeft;
                        query.YawRate = std::max(-8.0F, std::min(8.0F, turnError / std::max(InStepDelta, 1.0e-5F)));
                    }
                }
                const Kernel::Locomotion::ImpulseProfile& activeProfile{(characterDriven && InOutContext.Input.Sprint)
                                                                            ? InOutContext.HostConfig.SprintProfile
                                                                            : InOutContext.HostConfig.WalkProfile};
                const float inputMagnitude{
                    std::min(1.0F, std::sqrt((forwardAxis * forwardAxis) + (rightAxis * rightAxis)))};
                const Math::Vec3 desiredVelocityLocal{rotateY(desiredWorld, -InOutContext.CharacterFacingYaw) *
                                                      (static_cast<float>(activeProfile.VTargetMps) * inputMagnitude)};
                for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
                {
                    // 采样时刻来自数据库，保证查询与特征布局、长时程外推同一组契约。
                    const float time{InOutContext.MotionRuntime.GetDatabase().TrajectoryTimes[sample]};
                    query.Trajectory[sample].Time = time;
                    const float blend{std::min(1.0F, time / 0.25F)};
                    const Math::Vec3 velocityAt{localVelocity * (1.0F - blend) + desiredVelocityLocal * blend};
                    const Math::Vec3 position{velocityAt.x * time, 0.0F, velocityAt.z * time};
                    query.Trajectory[sample].Position = Anim::Vec2{position.x, position.z};
                    const Anim::Vec2 direction{Anim::Normalize(Anim::Vec2{position.x, position.z})};
                    query.Trajectory[sample].Direction = direction;
                }
                InOutContext.LastMotionQuery = query;

                InOutContext.MotionRuntime.Tick(query, InStepDelta);
                InOutContext.LastMotionReport = InOutContext.MotionRuntime.GetReport();
                const Anim::MotionReport& report{InOutContext.LastMotionReport};
                const Anim::MotionDatabase& database{InOutContext.MotionRuntime.GetDatabase()};
                if (report.SelectedClip < database.Clips.size())
                {
                    InOutContext.ActiveGaitName = database.Clips[report.SelectedClip].Name.c_str();
                    const int32_t assetClip{
                        Animation::GetAssetClipIndex(InOutContext.MotionAssets, report.SelectedClip)};
                    if (assetClip >= 0)
                    {
                        InOutContext.Player.SetClip(assetClip);
                        InOutContext.Player.SetTime(report.FrameTime);
                    }
                }
                (void)Animation::ApplyMotionPose(InOutContext.Player,
                                                 InOutContext.Asset,
                                                 InOutContext.MotionAssets,
                                                 InOutContext.MotionRuntime.GetFinalPose(),
                                                 InOutContext.JointMatrices);
                InOutContext.RootVerticalOffsetMeters = -report.Height.Delta;
                InOutContext.RootVerticalOffsetTargetMeters = InOutContext.RootVerticalOffsetMeters;
                const float authoredSpeed{(report.SelectedClip < database.Clips.size())
                                              ? database.Clips[report.SelectedClip].AuthoredSpeedMps
                                              : 0.0F};
                InOutContext.LastGaitReferenceSpeed = authoredSpeed;
                InOutContext.LastAnimationAdvanceSeconds =
                    (authoredSpeed > 1.0e-3F) ? (report.DistanceDelta / authoredSpeed) : 0.0;
                if (InOptions.TraceMotionMatching)
                {
                    std::printf("MM: 步=%llu 片段=%s(%u) 帧=%u t=%.3f cost=%.3f cur=%.3f eval=%u us=%.1f 支撑=%u "
                                "环境=%u 脚=%u 锁=%u/%u 释=%u/%u 锚Y=%.3f/%.3f 根=%.4f 混合=%.2f "
                                "hf=0x%08X 夹=%u/%u qf=0x%08X\n",
                                static_cast<unsigned long long>(InOutContext.HostCharacter.StepIndex),
                                InOutContext.ActiveGaitName,
                                report.SelectedClip,
                                report.SelectedFrame,
                                static_cast<double>(report.FrameTime),
                                static_cast<double>(report.Cost),
                                static_cast<double>(report.CurrentCost),
                                report.EvaluatedFrames,
                                static_cast<double>(report.SearchMicroseconds),
                                query.SupportCount,
                                query.EnvironmentCount,
                                report.FootCount,
                                static_cast<unsigned>(report.Feet[0].LockPhase),
                                static_cast<unsigned>(report.Feet[1].LockPhase),
                                static_cast<unsigned>(report.Feet[0].Release),
                                static_cast<unsigned>(report.Feet[1].Release),
                                static_cast<double>(report.Feet[0].Anchor.Y),
                                static_cast<double>(report.Feet[1].Anchor.Y),
                                static_cast<double>(report.Height.Delta),
                                static_cast<double>(report.TransitionWeight),
                                report.Height.Flags,
                                static_cast<unsigned>((report.Feet[0].Flags >> 2U) & 1U),
                                static_cast<unsigned>((report.Feet[1].Flags >> 2U) & 1U),
                                report.QualityFlags);
                }
                return;
            }

            // ★⑤ 步态片段切换（**默认开启**）+ 播放率 = |v| / 参考速度（规范 §13.5 Distance Matching 的雏形）：
            // 位移完全由内核给出，动画只按内核速率对齐播放率，避免「位移 4 m/s、动画 6 m/s」的脚滑。
            // 参考速度是片段的 authoring 速度（启动时测量，见 @ref MeasureClipTravelSpeed）；
            // @c --no-anim-switch / --anim none 时 @c AnimSwitchEnabled 为假，退回固定片段 + 固定倍速。
            if (InOutContext.AnimSwitchEnabled)
            {
                const Kernel::Physics::VelocityVector gaitVelocity{
                    Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
                const double gaitSpeed{
                    std::sqrt((gaitVelocity.X * gaitVelocity.X) + (gaitVelocity.Y * gaitVelocity.Y))};
                const bool sprintRequested{characterDriven && InOutContext.Input.Sprint};

                // 阈值**滞回**（进入 0.30 / 退出 0.15 m/s）：带内保持上一帧状态，避免在阈值附近来回闪。
                if (gaitSpeed >= GaitEnterWalkSpeedMps)
                {
                    InOutContext.GaitWalking = true;
                }
                else if (gaitSpeed <= GaitExitWalkSpeedMps)
                {
                    InOutContext.GaitWalking = false;
                }

                int32_t desiredClip{InOutContext.IdleClipIndex};
                double referenceSpeed{0.0};
                const char* gaitName{"Idle"};
                if (InOutContext.GaitWalking)
                {
                    const bool sprinting{sprintRequested && (InOutContext.SprintClipIndex >= 0)};
                    desiredClip = sprinting ? InOutContext.SprintClipIndex : InOutContext.WalkClipIndex;
                    referenceSpeed =
                        sprinting ? InOutContext.SprintReferenceSpeedMps : InOutContext.WalkReferenceSpeedMps;
                    gaitName = sprinting ? "Sprint" : "Walk";
                    if (referenceSpeed <= 0.0)
                    {
                        // 测不到 authoring 速度时回落该档 v_target（残余打滑风险见 ImplementationNotes §22.5）。
                        referenceSpeed = sprinting ? InOutContext.HostConfig.SprintProfile.VTargetMps
                                                   : InOutContext.HostConfig.WalkProfile.VTargetMps;
                    }
                }
                InOutContext.ActiveGaitName = gaitName;

                if ((desiredClip >= 0) && (desiredClip != InOutContext.Player.GetClipIndex()))
                {
                    // 切换帧的原始读数：片段名 / 索引 / 触发时的水平速率。
                    std::printf("步态切换: 帧=%d 片段=%s(%d) |v|=%.4f m/s\n",
                                InOutContext.RenderedFrames,
                                gaitName,
                                desiredClip,
                                gaitSpeed);
                    InOutContext.Player.SetClip(desiredClip);
                }

                double rate{1.0};
                if (InOutContext.GaitWalking && (referenceSpeed > 0.0))
                {
                    rate = gaitSpeed / referenceSpeed;
                    rate = (rate < MinGaitPlaybackRate) ? MinGaitPlaybackRate : rate;
                    rate = (rate > MaxGaitPlaybackRate) ? MaxGaitPlaybackRate : rate;
                }
                InOutContext.LastAnimationAdvanceSeconds =
                    static_cast<double>(InStepDelta) * InOptions.AnimationSpeed * rate;
                InOutContext.LastGaitReferenceSpeed = referenceSpeed;
                InOutContext.Player.Advance(static_cast<float>(InOutContext.LastAnimationAdvanceSeconds));
            }
            else
            {
                InOutContext.LastAnimationAdvanceSeconds = static_cast<double>(InStepDelta) * InOptions.AnimationSpeed;
                InOutContext.LastGaitReferenceSpeed = 0.0;
                InOutContext.Player.Advance(static_cast<float>(InOutContext.LastAnimationAdvanceSeconds));
            }
        };

        std::uint32_t steps{0U};
        while ((InOutContext.AccumulatedSeconds >= fixedDelta) &&
               (steps < InOutContext.HostConfig.MaxPhysicsStepsPerFrame))
        {
            InOutContext.AccumulatedSeconds -= fixedDelta;

            // ① 相位由**固定物理步**驱动：动画推进 → 姿势求值 → 物理→动画回程 → 探针取样，全部每步一次。
            //    同一物理时间在不同渲染帧率下因此给出**逐位相同**的接触几何（规范 §5.2 D3 / 第 35 条；
            //    此前动画用渲染 delta 推进，放置侧同一场景实测能差到 1.8 m vs 3.7 m）。
            advanceAnimation(static_cast<float>(fixedDelta));
            if (!InOutContext.MotionMatchingEnabled)
            {
                InOutContext.Player.Evaluate(InOutContext.JointMatrices);
                ApplyPoseReturn(InOutContext, static_cast<float>(fixedDelta));
            }
            buildProbeOffsets();

            // ② 冲量档：走 / 冲刺由 Shift 选择；目标速率与功率预算都取自该档（唯一真值源，§8.1）。
            const Kernel::Locomotion::ImpulseProfile& profile{(characterDriven && InOutContext.Input.Sprint)
                                                                  ? InOutContext.HostConfig.SprintProfile
                                                                  : InOutContext.HostConfig.WalkProfile};

            HostBackend::HostMoveInput moveInput{};
            moveInput.ForwardAxis = moveAxes.ForwardAxis;
            moveInput.RightAxis = moveAxes.RightAxis;
            moveInput.ForwardX = worldBasis.ForwardX;
            moveInput.ForwardY = worldBasis.ForwardY;
            moveInput.RightX = worldBasis.RightX;
            moveInput.RightY = worldBasis.RightY;
            moveInput.Profile = &profile;
            moveInput.Sprint = characterDriven && InOutContext.Input.Sprint;
            moveInput.Tick = InOutContext.HostCharacter.StepIndex;

            Kernel::Locomotion::MotionIntent intent{HostBackend::ResolveIntentFromAxes(moveInput)};

            // ③ 蓄力（§8.2 charge = clamp01(t_hold / t_max)）：按住时长按物理步累加，方向归零
            //    即清零。Ramp 档下 Δv ∝ 按住时长，因此把蓄力量乘进请求加速度。
            const bool hasDirection{(intent.DesiredDirX != 0.0) || (intent.DesiredDirY != 0.0)};
            if (hasDirection)
            {
                InOutContext.HoldSeconds += fixedDelta;
            }
            else
            {
                InOutContext.HoldSeconds = 0.0;
            }
            const double charge{Kernel::Locomotion::ComputeCharge(profile, InOutContext.HoldSeconds)};
            intent.Charge = static_cast<std::uint8_t>(Kernel::Math::QuantizeToRawBits(charge, 255.0, 0, 255));
            InOutContext.LastCharge = charge;
            InOutContext.ActiveProfileName = (characterDriven && InOutContext.Input.Sprint) ? "冲刺" : "走路";
            InOutContext.TargetSpeedMps = profile.VTargetMps;

            // ④ 设计包络（§8.3）：沿意图方向的地面加速度 a = min(F_max/m, (v_target − v)/dt)，
            //    受 F_max 与 v_target 双重钳制。步长必须传进去——v_target 项是"在 dt 内补齐速度差"。
            const Kernel::Physics::VelocityVector velocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            const Kernel::Physics::VelocityVector intentDir{intent.DesiredDirX, intent.DesiredDirY, 0.0};
            const double requestedAcceleration{
                Kernel::Locomotion::ComputeGroundAcceleration(
                    profile, velocity, intentDir, InOutContext.HostConfig.MassKilograms, fixedDelta) *
                charge};

            // ⑤ 牵引混合（§9.6）：复用上一物理步留下的 @c ContactBudget（与 HUD 同一段产出），
            //    折出可用加速度后取 J = min(a_requested, a_eff)·m·dt，方向沿意图。
            const Kernel::Contacts::TractionBudget traction{MakeCharacterTractionBudget(InOutContext)};
            Kernel::Physics::ImpulseVector impulse{Kernel::Locomotion::ComputeBlendedTractionImpulse(
                traction, intentDir, requestedAcceleration, InOutContext.HostConfig.MassKilograms, fixedDelta)};
            // ===== Step A/B（问题一/二/三）：前探 → 决策 → **干净停止** =====
            // 前探距离由**能量守恒**给出：动能要被摩擦做功削到零 ⇒ d = v²/(2·a_max)，带 0.20 m 下限。
            // **速度越高看得越远**——跑起来才不会撞上突然出现的不可跨越障碍（被绊倒）。
            // 决策：前方地面高出模型原点超过 stepOverMax（正常人行走可跨越高度 0.20 m）⇒ **清掉本步
            // 主动推力**，让摩擦把角色刹停；否则保持推力，由内核三段扫掠跨上去。
            // 旧行为对任何垂直面都持续施力 ⇒ 顶墙、反复试抬步、下坠 ⇒ 来回抖动（问题一）。
            {
                const double planarSpeed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
                const double intentLength{std::sqrt((intentDir.X * intentDir.X) + (intentDir.Y * intentDir.Y))};
                if ((planarSpeed > 0.05) && (intentLength > 1.0e-9))
                {
                    // 前进限高（问题四）：可配（@c --step-over），默认 0.20 m = 正常人行走可跨越高度。
                    const double StepOverMaxMeters{
                        (InOptions.StepOverMeters > 0.0F) ? static_cast<double>(InOptions.StepOverMeters) : 0.20};
                    constexpr double LookAheadFloorMeters{0.20};  // 静止附近不退化为 0
                    constexpr double BrakeFriction{0.9};          // a_max 的保守取值（μ = 0.9）
                    constexpr double ProbeRadiusMeters{0.02};
                    // **探测上限与限高必须分离**：探针只负责"前方地面多高"，起点必须高于任何可能的限高，
                    // 否则调小限高会让起点低于障碍 ⇒ 漏检（实测 --step-over 0.10 时 0.18 台阶探测不到）。
                    constexpr double ProbeCeilingMeters{0.35};
                    const double brake{InOutContext.HostConfig.Gravity * BrakeFriction};
                    const double lookAhead{std::max(LookAheadFloorMeters, (planarSpeed * planarSpeed) / (2.0 * brake))};
                    const double directionX{intentDir.X / intentLength};
                    const double directionY{intentDir.Y / intentLength};
                    const std::int64_t lookAheadRaw{RawFromMeters(lookAhead)};
                    const std::int64_t originXRaw{
                        RawFromMeters(Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionX))};
                    const std::int64_t originYRaw{
                        RawFromMeters(Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionY))};
                    const std::int64_t stateZRaw{
                        RawFromMeters(Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ))};
                    const std::int64_t originZRaw{stateZRaw + RawFromMeters(ModelOriginOffsetMeters)};
                    const HostGeometry::KernelRaw3 probeFrom{
                        originXRaw + static_cast<std::int64_t>(directionX * static_cast<double>(lookAheadRaw)),
                        originYRaw + static_cast<std::int64_t>(directionY * static_cast<double>(lookAheadRaw)),
                        originZRaw + RawFromMeters(ProbeCeilingMeters)};
                    const HostGeometry::KernelRaw3 probeTo{
                        probeFrom.X, probeFrom.Y, originZRaw - RawFromMeters(ProbeRadiusMeters)};
                    const Kernel::Contacts::SweepHit ahead{HostGeometry::SweepSphere(
                        InOutContext.HostWorld, probeFrom, probeTo, RawFromMeters(ProbeRadiusMeters))};
                    if (ahead.HasHit != 0U)
                    {
                        const double aheadZ{Kernel::Contacts::DequantizeContactPosition(ahead.HitPoint.Z) -
                                            ProbeRadiusMeters};
                        const double originZ{
                            Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ) +
                            ModelOriginOffsetMeters};
                        const double stepAhead{aheadZ - originZ};
                        InOutContext.LastLookAheadMeters = lookAhead;
                        InOutContext.LastStepAheadMeters = stepAhead;
                        InOutContext.LastStepBlocked = (stepAhead > StepOverMaxMeters);
                        // Step D：前方有**可跨越**的障碍 ⇒ 发跨步意图，两脚交替抬起（步态式）。
                        if (!InOutContext.LastStepBlocked && (stepAhead > 0.02))
                        {
                            const HostBackend::DemoSubBodySupportTable& feet{InOutContext.HostCharacter.SubBodySupport};
                            constexpr std::uint32_t NoSwing{0xFFFFFFFFU};
                            const std::uint32_t previous{InOutContext.SwingProbe};
                            std::uint32_t next{NoSwing};
                            bool foundPrevious{false};
                            for (std::uint32_t footIndex{0U}; footIndex < feet.Count; ++footIndex)
                            {
                                const HostBackend::DemoSubBodySupport& foot{feet.Entries[footIndex]};
                                if ((foot.BoneNode < 0) || (foot.Kind != Kernel::Contacts::ContactKind::FootToe))
                                {
                                    continue;
                                }
                                if (foundPrevious)
                                {
                                    next = foot.ProbeIndex;
                                    break;
                                }
                                if (foot.ProbeIndex == previous)
                                {
                                    foundPrevious = true;
                                }
                            }
                            if ((next == NoSwing) && (!foundPrevious))
                            {
                                for (std::uint32_t footIndex{0U}; footIndex < feet.Count; ++footIndex)
                                {
                                    const HostBackend::DemoSubBodySupport& foot{feet.Entries[footIndex]};
                                    if ((foot.BoneNode >= 0) && (foot.Kind == Kernel::Contacts::ContactKind::FootToe))
                                    {
                                        next = foot.ProbeIndex;
                                        break;
                                    }
                                }
                            }
                            if (next != NoSwing)
                            {
                                InOutContext.SwingProbe = next;
                                InOutContext.SwingLiftMeters = stepAhead + 0.02;
                            }
                        }
                        if (InOutContext.LastStepBlocked)
                        {
                            impulse = Kernel::Physics::ImpulseVector{};  // 不可跨越 ⇒ 不发力，交给摩擦刹停
                        }
                    }
                    else
                    {
                        InOutContext.LastLookAheadMeters = lookAhead;
                        InOutContext.LastStepAheadMeters = 0.0;
                        InOutContext.LastStepBlocked = false;
                    }
                }
            }

            // ⑥ 预算配置：把请求加速度声明给接触预算（§9.4 消耗源第 1 项）。不声明时摩擦会正当地把
            //    主动冲量整条抵掉——那是正确行为，不是缺陷（见 Docs/HostIntegration.md §3.7）。
            InOutContext.LastRequestedAcceleration = requestedAcceleration;
            InOutContext.HostConfig.Solve.Budget = Kernel::Locomotion::MakeContactBudgetConfig(
                InOutContext.HostConfig.MassKilograms, InOutContext.HostConfig.Gravity, requestedAcceleration, 0.0);
            // ⑦ 授权（§10.3 规则 ④"无授权不发力"）：常开通道 + 本档功率预算 / 速率上限；
            //    预算为 0 时求解层按契约整条撤销主动通道。
            InOutContext.HostConfig.Thrust = HostBackend::MakeThrustGrant(profile.BudgetWatts, profile.VTargetMps, 1U);

            // 落地吸收**归接触层**：统一接触法则的法向分支含 m·max(0, −v_n)（见 @c SolvePassivePoint），
            // 由 @c StepWithContacts 送进**持续**通道。主动通道只承载意图冲量——主动通道按契约拒绝刹车
            // （刹车且动能 ≥ 本 tick 预算时 α 归零），把落地吸收塞进去只会被整条撤销，角色就会带着落地的
            // 下沉速度，位置层每步被迫去穿透修正，静止时上下抖动。
            // 规范 §9.4 统一式：法向力由竖直恒等式反解（默认关 = 旧口径）。
            InOutContext.HostConfig.Support.NormalFromKinematics = InOptions.NormalFromKinematics ? 1U : 0U;
            // 照抄 Rapier @c CharacterAutostep 的 @c max_height：抬升量可调，调小即多帧平滑爬升。
            if (InOptions.StepMaxMeters > 0.0F)
            {
                InOutContext.HostConfig.Support.MaxStepHeight =
                    static_cast<std::uint32_t>(RawFromMeters(static_cast<double>(InOptions.StepMaxMeters)));
            }
            InOutContext.HostStep.BaseImpulse = impulse;
            InOutContext.HostStep.PowerBudgetWatts = profile.BudgetWatts;
            // ⑧ 第 3 项：包含胶囊**只从顶端缩短**，顶端跟住网格头顶（根骨偏移为 0 时逐位不变）。
            UpdateDynamicContainmentCapsule(InOutContext);
            const double preStepX{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionX)};
            const double preStepY{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionY)};
            const double preStepZKernel{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
            const Kernel::Physics::VelocityVector preStepVelocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            (void)HostBackend::StepDemoHostCharacter(
                InOutContext.HostCharacter, InOutContext.HostConfig, InOutContext.HostStep);
            // ===== 照抄工业界的 @c snap_to_ground（Rapier @c KinematicCharacterController，默认 0.2×身高）=====
            //
            // 病：坡上/台阶移动时法向托底与竖直需求出现缺额（等高线移动实测缺 0.225 kg·m/s），身体持续
            // 下陷直到脱离地面，然后自由落体、以单帧 **144.93（11 倍体重）** 的冲量砸回来、被弹飞，循环。
            // 工业界的做法不是去修受力账，而是每帧把角色**按回地面**（阈值内），于是"脱离地面"这一段根本
            // 不会发生。且它**只向下**修正 ⇒ 只移除势能、绝不注入，满足规范 §9.4 的位置层能量条款。
            // 门控 = **路径 A 的"按需下扫到接触"**：真正悬空的定义是"已确认脚**离支撑面的最小余量超过阈值**"
            //（没有已确认支撑 ⇒ 视为悬空）。
            //
            // 为什么不用包含层的 @c Frame.Grounded：抬步后角色仍被判为着地，它在台阶面上方悬空却不被按回
            // —— 那正是用户看到的"浮空"。
            // 为什么不用"只要上一帧着地就拉"：静止/坡上本来就有接触，snap 会去和根骨偏移对抗（实测平地
            // 0.9153 → 0.9131、坡上静止 1.7781 → 1.6040）。
            // 用**余量**作判据：平地 0.0003、坡上贴住的脚 ≈ 0.005 ⇒ 都不触发；抬步过冲 0.12 ⇒ 触发并按回。
            double minimumFootClearance{1.0e9};
            double minimumFootNormalX{0.0};
            double minimumFootNormalY{0.0};
            double minimumFootNormalZ{1.0};
            const HostBackend::DemoSubBodySupportTable& footSupports{InOutContext.HostCharacter.SubBodySupport};
            for (std::uint32_t supportIndex{0U}; supportIndex < footSupports.Count; ++supportIndex)
            {
                const HostBackend::DemoSubBodySupport& entry{footSupports.Entries[supportIndex]};
                if ((entry.BoneNode < 0) || (entry.Confirmed == 0U) || (entry.HasSupport == 0U) ||
                    (entry.SlopeOK == 0U))
                {
                    continue;
                }
                // @c ClearanceRaw 是**形状中心**到支撑面的高度差，要减掉竖直半长才是「盒底余量」。
                const double boxBottomClearance{Kernel::Contacts::DequantizeContactPosition(entry.ClearanceRaw) -
                                                Kernel::Contacts::DequantizeContactPosition(entry.VerticalHalfRaw)};
                if (boxBottomClearance < minimumFootClearance)
                {
                    minimumFootClearance = boxBottomClearance;
                    // 记下这只脚的**真实落点法线**：速度投影要用它，而不是中心轴扫掠的法线。
                    minimumFootNormalX = Kernel::Contacts::DequantizeNormalAxis(entry.NormalX);
                    minimumFootNormalY = Kernel::Contacts::DequantizeNormalAxis(entry.NormalY);
                    minimumFootNormalZ = Kernel::Contacts::DequantizeNormalAxis(entry.NormalZ);
                }
            }
            constexpr double FloatingClearanceMeters{0.02};
            constexpr double SnapDistanceMeters{0.37};   // 0.2 × 身高 1.83（Rapier 默认 Relative(0.2)）
            constexpr double GroundOffsetMeters{0.018};  // 0.01 × 身高：离地留一个小间隙
            // **只按脚的真实落点判定与修正**（用户明确：删掉角色正中心轴那个竖直探测点）。
            // 悬空量 = 已确认脚的盒底余量**最小值**；速度按该脚支撑面的法线投影。全程不碰中心轴。
            if (InOptions.SnapToGround && InOutContext.SnapGrounded &&
                (minimumFootClearance > FloatingClearanceMeters) && (minimumFootClearance < SnapDistanceMeters))
            {
                const double stateZ{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
                InOutContext.HostCharacter.State.PositionZ =
                    Kernel::Math::QuantizePosition(stateZ - (minimumFootClearance - GroundOffsetMeters));

                // 工业界的另一半（Rapier @c detect_grounded_status_and_apply_friction）：在地面上把**速度**
                // 投影到地面切平面，去掉指向地面的分量。只按位置不够：累积的下沉速度还在，下一步接触仍会按
                // m·|v_n| 打出巨大冲量（实测只做位置那一半时 Jz 仍有 258.56 ≈ 20 倍体重）。
                const Kernel::Physics::VelocityVector snapVelocity{
                    Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
                double normalX{minimumFootNormalX};
                double normalY{minimumFootNormalY};
                double normalZ{minimumFootNormalZ};
                const double normalLength{std::sqrt((normalX * normalX) + (normalY * normalY) + (normalZ * normalZ))};
                if (normalLength > 1.0e-9)
                {
                    normalX /= normalLength;
                    normalY /= normalLength;
                    normalZ /= normalLength;
                    const double intoGround{(snapVelocity.X * normalX) + (snapVelocity.Y * normalY) +
                                            (snapVelocity.Z * normalZ)};
                    if (intoGround < 0.0)
                    {
                        const Kernel::Physics::VelocityVector projected{snapVelocity.X - (intoGround * normalX),
                                                                        snapVelocity.Y - (intoGround * normalY),
                                                                        snapVelocity.Z - (intoGround * normalZ)};
                        InOutContext.HostCharacter.State =
                            Kernel::Physics::SetVelocity(InOutContext.HostCharacter.State, projected);
                    }
                }
            }
            InOutContext.SnapGrounded = (InOutContext.HostCharacter.Frame.Grounded != 0U);
            // 第 5 项定位：单步竖直位移与"梯形积分预测"对账（p += ½(v_i+v_f)·dt）。

            // 第 5 项定位：单步竖直位移与"梯形积分预测"对账（`p += ½(v_i+v_f)·dt`）。
            if (InOptions.TraceVelocity)
            {
                const double postZKernel{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
                const Kernel::Physics::VelocityVector postVelocity{
                    Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
                const double actualZ{postZKernel - preStepZKernel};
                if (std::fabs(actualZ) > 0.05)
                {
                    std::printf("跳变: dZ_kernel=%+.5f vz_i=%+.5f vz_f=%+.5f 梯形预测=%+.5f 差值=%+.5f\n",
                                actualZ,
                                preStepVelocity.Z,
                                postVelocity.Z,
                                0.5 * (preStepVelocity.Z + postVelocity.Z) * fixedDelta,
                                actualZ - (0.5 * (preStepVelocity.Z + postVelocity.Z) * fixedDelta));
                }
            }

            // ⑨ §13.6 脚滑健康度：代码位移 = 本步水平位移；动画推进 = 本步动画时长 × 片段 authoring 速度。
            //    播放率按 |v|/参考速度对齐时二者应当相等（比值 ≈ 1，±5% 内为正常）。
            const double postStepX{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionX)};
            const double postStepY{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionY)};
            const double codeDeltaX{postStepX - preStepX};
            const double codeDeltaY{postStepY - preStepY};
            const double codeDelta{std::sqrt((codeDeltaX * codeDeltaX) + (codeDeltaY * codeDeltaY))};
            const double animationDelta{InOutContext.LastAnimationAdvanceSeconds * InOutContext.LastGaitReferenceSpeed};
            const Coupling::FootSlipSample slip{
                Coupling::FootSlipTick(InOutContext.FootSlip, codeDelta, animationDelta, fixedDelta)};
            if ((slip.WindowClosed != 0U) && InOptions.TraceFootSlip)
            {
                const char* verdict{"正常"};
                if (Coupling::HasFootSlipFlag(slip.Flags, Coupling::FootSlipFlag::AlarmHigh))
                {
                    verdict = "报警（代码快于动画）";
                }
                else if (Coupling::HasFootSlipFlag(slip.Flags, Coupling::FootSlipFlag::AlarmLow))
                {
                    verdict = "报警（动画快于代码）";
                }
                else if (Coupling::HasFootSlipFlag(slip.Flags, Coupling::FootSlipFlag::NoAnimationAdvance))
                {
                    verdict = "无动画推进（Idle）";
                }
                std::printf("脚滑健康度: 代码=%.4f m 动画=%.4f m 比值=%.4f %s\n",
                            slip.CodeMeters,
                            slip.AnimationMeters,
                            slip.Ratio,
                            verdict);
            }

            // ⑩ M2（规范 §13.1）：把宿主逐子体支撑表折成**四类感知量**并过协同层的 1 帧闩锁。
            //    ① 逐脚接触标志 ② 逐脚地面平面 ③ 着力点世界坐标 ④ 质心投影（本宿主暂无骨骼质量表，
            //    以位移状态的水平位置为代理，接上质量表后即可替换）。
            {
                const HostBackend::DemoSubBodySupportTable& supportTable{InOutContext.HostCharacter.SubBodySupport};
                Coupling::AnimGaitState sensors{};
                double plantedX{0.0};
                double plantedY{0.0};
                double plantedZ{0.0};
                std::uint32_t plantedCount{0U};
                std::uint32_t channel{0U};
                for (std::uint32_t index{0U}; (index < supportTable.Count) && (channel < Coupling::MaxCouplingChannels);
                     ++index)
                {
                    const HostBackend::DemoSubBodySupport& entry{supportTable.Entries[index]};
                    if (entry.Role == Kernel::Contacts::ProbeRole::Containment)
                    {
                        continue;  // 包含层不参与地面判定（§9.7 的参与集合）
                    }
                    // ① 逐脚接触标志用**内核合并后的本帧支撑接触**（@c KernelContacted）；
                    //    宿主向下 sweep 的 @c HasSupport 只说明"脚下有面"，摆动腿也有，不能当接触标志。
                    const bool contacted{entry.KernelContacted != 0U};
                    sensors.Phases[channel] = contacted ? Coupling::FootPhase::Support : Coupling::FootPhase::Swing;
                    sensors.ContactChannels[channel] = contacted ? 1U : 0U;
                    sensors.GroundNormalX[channel] = entry.NormalX;
                    sensors.GroundNormalY[channel] = entry.NormalY;
                    sensors.GroundNormalZ[channel] = entry.NormalZ;
                    const double pointX{static_cast<double>(entry.Point.X) / Kernel::Contacts::PenetrationScale};
                    const double pointY{static_cast<double>(entry.Point.Y) / Kernel::Contacts::PenetrationScale};
                    const double pointZ{static_cast<double>(entry.Point.Z) / Kernel::Contacts::PenetrationScale};
                    sensors.AnchorX[channel] = Kernel::Math::QuantizePosition(pointX);
                    sensors.AnchorY[channel] = Kernel::Math::QuantizePosition(pointY);
                    sensors.AnchorZ[channel] = Kernel::Math::QuantizePosition(pointZ);
                    sensors.GroundOffset[channel] = Kernel::Math::QuantizePosition(
                        static_cast<double>(entry.SupportZRaw) / Kernel::Contacts::PenetrationScale);
                    if (contacted)
                    {
                        plantedX += pointX;
                        plantedY += pointY;
                        plantedZ += pointZ;
                        ++plantedCount;
                    }
                    ++channel;
                }
                sensors.ChannelCount = channel;
                if (plantedCount > 0U)
                {
                    const double inverse{1.0 / static_cast<double>(plantedCount)};
                    sensors.PlantedPointX = Kernel::Math::QuantizePosition(plantedX * inverse);
                    sensors.PlantedPointY = Kernel::Math::QuantizePosition(plantedY * inverse);
                    sensors.PlantedPointZ = Kernel::Math::QuantizePosition(plantedZ * inverse);
                    sensors.Flags |= static_cast<std::uint32_t>(Coupling::CouplingFlag::HasPropelAnchor);
                }
                sensors.BalanceProjectionX = Kernel::Math::QuantizePosition(
                    Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionX));
                sensors.BalanceProjectionY = Kernel::Math::QuantizePosition(
                    Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionY));
                const Coupling::AnimGaitState& served{Coupling::CouplingTick(sensors, InOutContext.GaitLatch)};
                if (InOptions.TraceCoupling && (InOutContext.PhysicsSteps % 30U == 0U))
                {
                    std::printf("协同层: 步=%llu 通道=%u 本步相位=[%u %u %u %u] 闩锁相位=[%u %u %u %u] 着力点=(%.3f, "
                                "%.3f, %.3f)\n",
                                static_cast<unsigned long long>(InOutContext.PhysicsSteps),
                                channel,
                                static_cast<unsigned>(sensors.Phases[0]),
                                static_cast<unsigned>(sensors.Phases[1]),
                                static_cast<unsigned>(sensors.Phases[2]),
                                static_cast<unsigned>(sensors.Phases[3]),
                                static_cast<unsigned>(served.Phases[0]),
                                static_cast<unsigned>(served.Phases[1]),
                                static_cast<unsigned>(served.Phases[2]),
                                static_cast<unsigned>(served.Phases[3]),
                                plantedX,
                                plantedY,
                                plantedZ);
                }
            }

            // ⑧ 实测统计（验收报告）：高度范围、峰值水平速率、着地步数。
            ++InOutContext.PhysicsSteps;
            const double height{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
            if (height < InOutContext.MinHeightMeters)
            {
                InOutContext.MinHeightMeters = height;
            }
            if (height > InOutContext.MaxHeightMeters)
            {
                InOutContext.MaxHeightMeters = height;
            }
            const Kernel::Physics::VelocityVector stepVelocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            const double speed{std::sqrt((stepVelocity.X * stepVelocity.X) + (stepVelocity.Y * stepVelocity.Y))};
            if (speed > InOutContext.PeakSpeedMps)
            {
                InOutContext.PeakSpeedMps = speed;
            }
            if (InOutContext.HostCharacter.Frame.Grounded != 0U)
            {
                ++InOutContext.GroundedSteps;
            }

            // 验收诊断（--trace-velocity）：逐物理步打印 |v|、意图、请求 / 解算的两条冲量通道。
            // 只读，不参与仿真。
            if (InOptions.TraceVelocity)
            {
                const Kernel::Physics::ImpulseVector& active{InOutContext.HostCharacter.Wrench.JActive};
                const Kernel::Physics::ImpulseVector& passive{InOutContext.HostCharacter.Wrench.JPassive};
                const double activeMagnitude{std::sqrt((active.X * active.X) + (active.Y * active.Y))};
                const double passiveMagnitude{std::sqrt((passive.X * passive.X) + (passive.Y * passive.Y))};
                const double intentMagnitude{
                    std::sqrt((intent.DesiredDirX * intent.DesiredDirX) + (intent.DesiredDirY * intent.DesiredDirY))};
                const double requestedMagnitude{std::sqrt((impulse.X * impulse.X) + (impulse.Y * impulse.Y))};
                const Kernel::Contacts::ContactBudget& budget{InOutContext.HostCharacter.Budget};
                const double stepDeltaZ{height - InOutContext.TracePreviousHeightMeters};
                InOutContext.TracePreviousHeightMeters = height;
                std::printf(
                    "速度轨迹: 步=%llu |v|=%.5f vz=%+.5f dZ=%+.5f 意图速度=%.3f 意图方向=%.3f 请求主动=%.5f "
                    "解算主动=%.5f 主动Z=%+.5f 被动力学=%.5f 被动法向=%.5f 着地=%u N总=%.3f N 摩擦锥=%.3f N 点数=%u "
                    "摩擦剩余=%.3f N\n",
                    static_cast<unsigned long long>(InOutContext.HostCharacter.StepIndex),
                    speed,
                    stepVelocity.Z,
                    stepDeltaZ,
                    intent.DesiredSpeedMps,
                    intentMagnitude,
                    requestedMagnitude,
                    activeMagnitude,
                    active.Z,
                    passiveMagnitude,
                    passive.Z,
                    static_cast<unsigned int>(InOutContext.HostCharacter.Frame.Grounded),
                    Kernel::Contacts::DequantizeForceRaw(budget.TotalForceRaw),
                    Kernel::Contacts::DequantizeForceRaw(budget.TractionForceRaw),
                    static_cast<unsigned int>(budget.ParticipantCount),
                    Kernel::Contacts::DequantizeForceRaw(budget.Traction.RemainingRaw));
            }

            ++steps;
        }

        SyncFollowCamera(InOutContext, InOptions, InDeltaSeconds);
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

        InOutContext.MotionMatchingAvailable = false;
        InOutContext.MotionMatchingEnabled = false;
        InOutContext.MotionMatchingStatus.clear();
        if (InOptions.MotionMatching)
        {
            std::string error{};
            if (!Animation::BuildMotionAssets(
                    InOutContext.Player, InOutContext.Asset, InOutContext.MotionAssets, error))
            {
                InOutContext.MotionMatchingStatus = "资产适配失败: " + error;
                std::fprintf(
                    stderr, "动画运行时: %s；回退到 legacy 步态切换。\n", InOutContext.MotionMatchingStatus.c_str());
                return true;
            }

            Anim::MotionDatabase database{};
            const Anim::DatabaseBuildResult build{Animation::BuildMotionDatabase(InOutContext.MotionAssets, database)};
            if (!build.Success)
            {
                InOutContext.MotionMatchingStatus = "数据库构建失败: " + build.Error;
                std::fprintf(
                    stderr, "动画运行时: %s；回退到 legacy 步态切换。\n", InOutContext.MotionMatchingStatus.c_str());
                return true;
            }
            for (const std::string& warning : build.Warnings)
            {
                std::printf("动画运行时警告: %s\n", warning.c_str());
            }

            Anim::RuntimeConfig runtimeConfig{};
            runtimeConfig.SearchRateHz = 30.0F;
            runtimeConfig.Inertialization.HalfLifeSeconds = 0.22F;
            runtimeConfig.FootLock.MaxReachScale = 1.0F;
            runtimeConfig.FootLock.BreakDistance = 0.12F;
            runtimeConfig.FootLock.MaxRootDelta = 0.08F;
            runtimeConfig.Rebase.MaxIterations = 3U;
            runtimeConfig.Rebase.FloatTolerance = 0.04F;
            runtimeConfig.EnableLongHorizon = true;
            runtimeConfig.Search.ExcludedTags = Anim::ToMask(Anim::ClipTag::Jump) | Anim::ToMask(Anim::ClipTag::Land) |
                                                Anim::ToMask(Anim::ClipTag::Roll) | Anim::ToMask(Anim::ClipTag::Swim) |
                                                Anim::ToMask(Anim::ClipTag::Crouch);
            runtimeConfig.Search.ImprovementThreshold = 0.78F;
            runtimeConfig.Search.IgnoreSurroundingFrames = 24U;
            runtimeConfig.Search.CooldownTicks = 8U;
            if (!InOutContext.MotionRuntime.Initialize(std::move(database), runtimeConfig))
            {
                InOutContext.MotionMatchingStatus = "运行时初始化失败";
                std::fprintf(
                    stderr, "动画运行时: %s；回退到 legacy 步态切换。\n", InOutContext.MotionMatchingStatus.c_str());
                return true;
            }
            InOutContext.MotionMatchingAvailable = true;
            InOutContext.MotionMatchingEnabled = true;
            InOutContext.MotionMatchingStatus = "就绪";
            std::printf("动画运行时: Motion Matching 就绪（%u 帧 / %zu 片段）\n",
                        InOutContext.MotionRuntime.GetDatabase().FrameCount(),
                        InOutContext.MotionRuntime.GetDatabase().Clips.size());
        }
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

    /** 一个步态片段的 authoring 速度测量结果（规范 §13.5 Distance Matching 的参考速度）。 */
    struct GaitSpeedMeasurement
    {
        double DurationSeconds{0.0};

        /** 每只脚在支撑相里相对身体后退的水平速度（逐样本速度的中位数），m/s；下标对应 @ref FootBoneBindings。 */
        double FootStanceSpeedMps[4]{0.0, 0.0, 0.0, 0.0};

        /** 每只脚的水平峰峰位移（步幅估计），m。 */
        double FootExcursionMeters[4]{0.0, 0.0, 0.0, 0.0};

        std::uint32_t ValidFeet{0U};

        /** **主估计**：@c 2 × 平均步幅 / 时长，m/s；测不到时为 0。 */
        double AverageSpeedMps{0.0};

        /** **交叉校验**：支撑相逐样本水平速度的中位数（四脚平均），m/s。 */
        double StanceMedianSpeedMps{0.0};
    };

    /**
     * @brief 量一个片段的 **authoring 速度**（in-place 步态片段的设计行进速度）。
     *
     * 口径：本资产的步态片段是 **in-place**（根平移恒 0，ImplementationNotes §19.3），因此脚在模型
     * 空间的水平位移就等于「脚相对身体」的位移。
     *
     * 主估计用**步幅 / 时长**的标准推导：in-place 片段里，一只脚相对身体的后退量 = 支撑相内身体
     * 前进的距离 = 一个步长；一个循环两步 ⇒ `速度 = 2 × 平均步幅 / 时长`（假设支撑相占半周期，与
     * 常规 root-motion 提取同口径）。步幅 = 该脚水平峰峰位移（与轴向无关）。
     *
     * 交叉校验用**支撑相逐样本速度的中位数**（支撑带 = 脚高量程最低的 30%）：支撑脚相对身体匀速
     * 后退，中位数应接近主估计；两者差得远说明步幅估计被摆动相的过冲抬高了。
     *
     * 为什么需要它：直接把 @c v_target 当播放率参考会让「动画一步的距离」与「内核一步的距离」不等
     * （脚打滑）。参考速度取片段自身标定的行进速度，@c |v| / 参考速度 才让动画与位移对齐。
     *
     * @note 采样会改变 @c Player 的片段与时间，函数返回前恢复。
     */
    [[nodiscard]] GaitSpeedMeasurement MeasureClipTravelSpeed(DemoContext& InOutContext, int32_t InClipIndex) noexcept
    {
        GaitSpeedMeasurement measurement{};
        if ((InClipIndex < 0) || (InClipIndex >= static_cast<int32_t>(InOutContext.Asset.Animations.size())))
        {
            return measurement;
        }
        const Asset::AnimationClip& clip{InOutContext.Asset.Animations[static_cast<std::size_t>(InClipIndex)]};
        measurement.DurationSeconds = static_cast<double>(clip.Duration);
        if (!(measurement.DurationSeconds > 0.0))
        {
            return measurement;
        }

        const int32_t savedClip{InOutContext.Player.GetClipIndex()};
        const float savedTime{InOutContext.Player.GetTime()};
        InOutContext.Player.SetClip(InClipIndex);

        constexpr int32_t SampleCount{128};
        int32_t footNodes[4]{-1, -1, -1, -1};
        for (int32_t foot{0}; foot < 4; ++foot)
        {
            footNodes[foot] = InOutContext.Asset.FindNode(FootBoneBindings[foot].Primary);
        }

        std::vector<Math::Vec3> samples[4];
        for (int32_t foot{0}; foot < 4; ++foot)
        {
            samples[foot].resize(static_cast<std::size_t>(SampleCount));
        }
        for (int32_t sample{0}; sample < SampleCount; ++sample)
        {
            const float time{static_cast<float>(measurement.DurationSeconds * sample / SampleCount)};
            InOutContext.Player.SetTime(time);
            InOutContext.Player.Evaluate(InOutContext.JointMatrices);
            const std::vector<Math::Mat4>& globals{InOutContext.Player.GetNodeGlobals()};
            for (int32_t foot{0}; foot < 4; ++foot)
            {
                const int32_t node{footNodes[foot]};
                if ((node >= 0) && (node < static_cast<int32_t>(globals.size())))
                {
                    const Math::Vec4 point{globals[static_cast<std::size_t>(node)] *
                                           Math::Vec4{0.0F, 0.0F, 0.0F, 1.0F}};
                    samples[foot][static_cast<std::size_t>(sample)] = Math::Vec3{point.x, point.y, point.z};
                }
            }
        }

        const double sampleDelta{measurement.DurationSeconds / SampleCount};
        double speedSum{0.0};
        for (int32_t foot{0}; foot < 4; ++foot)
        {
            if (footNodes[foot] < 0)
            {
                continue;
            }
            double lowest{1.0e9};
            double highest{-1.0e9};
            for (int32_t sample{0}; sample < SampleCount; ++sample)
            {
                const double y{samples[foot][static_cast<std::size_t>(sample)].y};
                lowest = (y < lowest) ? y : lowest;
                highest = (y > highest) ? y : highest;
            }
            // 支撑带 = 最低点起、脚高量程的 30%：步行约有半个周期落在带内（支撑相）。
            const double band{lowest + (0.30 * (highest - lowest))};
            // 支撑相内**逐样本水平速度的中位数**：支撑脚相对身体匀速后退（≈ 行进速度），
            // 摆动相明显更快。中位数比「首末位移 / 时间」稳健——后者会把两次接触之间的净位移
            // 算成 ~0（同一个脚在一周期里可能两次进入带内，方向相反）。
            double stanceSpeeds[SampleCount]{};
            int32_t stanceCount{0};
            for (int32_t sample{0}; (sample + 1) < SampleCount; ++sample)
            {
                const Math::Vec3& from{samples[foot][static_cast<std::size_t>(sample)]};
                const Math::Vec3& to{samples[foot][static_cast<std::size_t>(sample + 1)]};
                if ((from.y > band) || (to.y > band))
                {
                    continue;
                }
                const double dx{static_cast<double>(to.x - from.x)};
                const double dz{static_cast<double>(to.z - from.z)};
                stanceSpeeds[stanceCount] = std::sqrt((dx * dx) + (dz * dz)) / sampleDelta;
                ++stanceCount;
            }
            if (stanceCount > 0)
            {
                std::sort(stanceSpeeds, stanceSpeeds + stanceCount);
                measurement.FootStanceSpeedMps[foot] = stanceSpeeds[stanceCount / 2];
                speedSum += measurement.FootStanceSpeedMps[foot];
                ++measurement.ValidFeet;
            }
            double excursion{0.0};
            for (int32_t i{0}; i < SampleCount; ++i)
            {
                for (int32_t j{i + 1}; j < SampleCount; ++j)
                {
                    const double ex{static_cast<double>(samples[foot][static_cast<std::size_t>(i)].x -
                                                        samples[foot][static_cast<std::size_t>(j)].x)};
                    const double ez{static_cast<double>(samples[foot][static_cast<std::size_t>(i)].z -
                                                        samples[foot][static_cast<std::size_t>(j)].z)};
                    const double distance{std::sqrt((ex * ex) + (ez * ez))};
                    excursion = (distance > excursion) ? distance : excursion;
                }
            }
            measurement.FootExcursionMeters[foot] = excursion;
        }
        if (measurement.ValidFeet > 0U)
        {
            measurement.StanceMedianSpeedMps = speedSum / static_cast<double>(measurement.ValidFeet);
        }
        // 主估计：2 × 平均步幅 / 时长（一个循环两步）。Idle 的步幅为 0 ⇒ 速度为 0。
        double excursionSum{0.0};
        std::uint32_t excursionFeet{0U};
        for (int32_t foot{0}; foot < 4; ++foot)
        {
            if (measurement.FootExcursionMeters[foot] > 0.0)
            {
                excursionSum += measurement.FootExcursionMeters[foot];
                ++excursionFeet;
            }
        }
        if (excursionFeet > 0U)
        {
            measurement.AverageSpeedMps =
                (2.0 * (excursionSum / static_cast<double>(excursionFeet))) / measurement.DurationSeconds;
        }

        InOutContext.Player.SetClip(savedClip);
        InOutContext.Player.SetTime(savedTime);
        return measurement;
    }

    /** @return 片段里名为 @p InNodeName 的节点的平移通道幅度（m）；无通道时返回 −1。 */
    [[nodiscard]] double TranslationChannelAmplitude(const Asset::GltfAsset& InAsset,
                                                     int32_t InClipIndex,
                                                     const char* InNodeName) noexcept
    {
        if ((InClipIndex < 0) || (InClipIndex >= static_cast<int32_t>(InAsset.Animations.size())))
        {
            return -1.0;
        }
        for (const Asset::AnimationChannel& channel :
             InAsset.Animations[static_cast<std::size_t>(InClipIndex)].Channels)
        {
            if ((channel.Path != Asset::AnimationPath::Translation) || (channel.TargetNode < 0) ||
                (channel.TargetNode >= static_cast<int32_t>(InAsset.NodeNames.size())))
            {
                continue;
            }
            if (InAsset.NodeNames[static_cast<std::size_t>(channel.TargetNode)] != InNodeName)
            {
                continue;
            }
            double minimum[3]{1.0e9, 1.0e9, 1.0e9};
            double maximum[3]{-1.0e9, -1.0e9, -1.0e9};
            for (std::size_t k{0U}; (k + 2U) < channel.Values.size(); k += 3U)
            {
                for (std::size_t axis{0U}; axis < 3U; ++axis)
                {
                    const double value{static_cast<double>(channel.Values[k + axis])};
                    minimum[axis] = (value < minimum[axis]) ? value : minimum[axis];
                    maximum[axis] = (value > maximum[axis]) ? value : maximum[axis];
                }
            }
            double amplitude{0.0};
            for (std::size_t axis{0U}; axis < 3U; ++axis)
            {
                amplitude = ((maximum[axis] - minimum[axis]) > amplitude) ? (maximum[axis] - minimum[axis]) : amplitude;
            }
            return amplitude;
        }
        return -1.0;
    }

    /** `--measure-gait`：打印 Idle / Walk / Sprint 的 authoring 速度（不需要窗口）。 */
    void MeasureGait(DemoContext& InOutContext)
    {
        const char* const clipNames[4]{"Idle_Loop", "Walk_Loop", "Jog_Fwd_Loop", "Sprint_Loop"};
        for (const char* name : clipNames)
        {
            const int32_t clip{InOutContext.Asset.FindAnimation(name)};
            if (clip < 0)
            {
                std::printf("步态测量: %s 不存在\n", name);
                continue;
            }
            const GaitSpeedMeasurement measurement{MeasureClipTravelSpeed(InOutContext, clip)};
            std::printf("步态测量: %s 时长=%.3f s 根平移幅度=%.5f m；步幅/时长估计=%.4f m/s"
                        "（交叉校验 支撑相中位=%.4f m/s）\n",
                        name,
                        measurement.DurationSeconds,
                        TranslationChannelAmplitude(InOutContext.Asset, clip, "root"),
                        measurement.AverageSpeedMps,
                        measurement.StanceMedianSpeedMps);
            for (int32_t foot{0}; foot < 4; ++foot)
            {
                std::printf("  脚=%s 步幅(水平峰峰)=%.4f m 支撑速度=%.4f m/s\n",
                            FootBoneBindings[foot].Primary,
                            measurement.FootExcursionMeters[foot],
                            measurement.FootStanceSpeedMps[foot]);
            }
        }
    }
    /**
     * @brief 解析步态片段（★⑤）：Idle / Walk / Sprint，测量参考速度，并决定是否开启切换。
     *
     * **默认开启**：@c --no-anim-switch 关闭，@c --anim none 同样关闭，资产里缺 Idle 或 Walk 时关闭。
     * 播放率由每帧的 @c |v| / 参考速度 给出，参考速度是片段的 **authoring 速度**
     * （@ref MeasureClipTravelSpeed）；测不到时回落该档的 @c v_target。
     */
    void ResolveGaitClips(DemoContext& InOutContext, const CommandLine& InOptions) noexcept
    {
        InOutContext.AnimSwitchEnabled = false;
        InOutContext.GaitWalking = false;
        InOutContext.WalkReferenceSpeedMps = 0.0;
        InOutContext.SprintReferenceSpeedMps = 0.0;
        if (!InOptions.GaitSwitch || (InOptions.AnimationName == nullptr))
        {
            return;
        }

        InOutContext.IdleClipIndex = InOutContext.Asset.FindAnimation("Idle_Loop");
        InOutContext.WalkClipIndex = InOutContext.Asset.FindAnimation("Walk_Loop");
        InOutContext.SprintClipIndex = InOutContext.Asset.FindAnimation("Sprint_Loop");
        InOutContext.AnimSwitchEnabled = (InOutContext.IdleClipIndex >= 0) && (InOutContext.WalkClipIndex >= 0);
        if (!InOutContext.AnimSwitchEnabled)
        {
            return;
        }

        if (InOutContext.WalkClipIndex >= 0)
        {
            InOutContext.WalkReferenceSpeedMps =
                MeasureClipTravelSpeed(InOutContext, InOutContext.WalkClipIndex).AverageSpeedMps;
        }
        if (InOutContext.SprintClipIndex >= 0)
        {
            InOutContext.SprintReferenceSpeedMps =
                MeasureClipTravelSpeed(InOutContext, InOutContext.SprintClipIndex).AverageSpeedMps;
        }

        std::printf("步态片段: Idle=%d Walk=%d Sprint=%d；进入阈值 %.2f / 退出阈值 %.2f m/s；"
                    "播放率 = |v| / 参考速度（Walk=%.4f Sprint=%.4f m/s，测不到时回落 v_target）\n",
                    InOutContext.IdleClipIndex,
                    InOutContext.WalkClipIndex,
                    InOutContext.SprintClipIndex,
                    GaitEnterWalkSpeedMps,
                    GaitExitWalkSpeedMps,
                    InOutContext.WalkReferenceSpeedMps,
                    InOutContext.SprintReferenceSpeedMps);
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
        BuildHostWorld(InOutContext, InOptions);
        return true;
    }

    bool CreateOverlayAndInput(const CommandLine& InOptions, DemoContext& InOutContext)
    {
        if (!InOutContext.Overlay.Initialize(InOutContext.WindowHandle->GetHandle(), SDL_GL_GetCurrentContext()))
        {
            std::fprintf(stderr, "调试 HUD 初始化失败。\n");
            return false;
        }

        // HUD 的勾选值每帧回写到 DebugViewOptions，所以必须先用命令行解析出的开关**初始化**勾选状态，
        // 否则 --debug 会被 HUD 的硬编码默认值覆盖（表现就是"这些图层关不掉"）。
        {
            const Debug::DebugViewOptions& fromOptions{InOptions.DebugOptions};
            Debug::OverlayToggles toggles{InOutContext.Overlay.GetToggles()};
            toggles.DrawSkeleton = fromOptions.DrawSkeleton;
            toggles.DrawJoints = fromOptions.DrawJoints;
            toggles.DrawTrails = fromOptions.DrawTrails;
            toggles.DrawFootRays = fromOptions.DrawFootRays;
            toggles.DrawProbes = fromOptions.DrawProbes;
            toggles.DrawCollisionSpheres = fromOptions.DrawCollisionSpheres;
            toggles.DrawCollisionBoxes = fromOptions.DrawCollisionBoxes;
            toggles.DrawContainment = fromOptions.DrawContainment;
            toggles.DrawSupport = fromOptions.DrawSupport;
            toggles.DrawStateFrame = fromOptions.DrawStateFrame;
            InOutContext.Overlay.SetToggles(toggles);
        }

        if (InOptions.CameraDistance > 0.0F)
        {
            InOutContext.Camera.SetDistance(InOptions.CameraDistance);
        }
        InOutContext.Camera.SetMode(InOptions.CameraMode);
        if (InOptions.CameraAnglesSet)
        {
            // 固定机位截图用：俯仰 0 得到水平地平线，便于判断碰撞代理与模型是否贴合。
            InOutContext.Camera.SetOrbitAngles(InOptions.CameraYawDegrees * DegreesToRadians,
                                               InOptions.CameraPitchDegrees * DegreesToRadians);
        }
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
        // HUD 显示**实际播放**的片段：步态切换每帧可能改片段，显示 --anim 的请求值会与画面不符。
        const int32_t activeClip{InContext.Player.GetClipIndex()};
        OutState.AnimationName =
            ((activeClip >= 0) && (activeClip < static_cast<int32_t>(InContext.Asset.Animations.size())))
                ? InContext.Asset.Animations[static_cast<std::size_t>(activeClip)].Name.c_str()
                : InOptions.AnimationName;
        OutState.AnimationTime = InContext.Player.GetTime();
        OutState.AnimationDuration = InContext.Player.GetDuration();
        OutState.MotionMatchingEnabled = InContext.MotionMatchingEnabled;
        OutState.MotionMatchingStatus = InContext.MotionMatchingStatus.c_str();
        OutState.MotionClipName = InContext.ActiveGaitName;
        OutState.MotionCost = InContext.LastMotionReport.Cost;
        OutState.MotionSupportCount = static_cast<int32_t>(InContext.LastMotionQuery.SupportCount);
        OutState.MotionEnvironmentCount = static_cast<int32_t>(InContext.LastMotionQuery.EnvironmentCount);
        OutState.MotionTransitionWeight = InContext.LastMotionReport.TransitionWeight;
        OutState.MotionRootOffset = -InContext.LastMotionReport.Height.Delta;
        OutState.FramesPerSecond =
            (InContext.SmoothedFrameMilliseconds > 0.0F) ? (1000.0F / InContext.SmoothedFrameMilliseconds) : 0.0F;
        OutState.FrameMilliseconds = InContext.SmoothedFrameMilliseconds;
        OutState.RenderedFrames = InContext.RenderedFrames;
        // 逐子体支撑：HUD 直接消费宿主那张表（规范 §9.7 的逐脚地面判定），不再经调试层的探针——
        // 这就是"数据只有一份"的 HUD 侧证据。按子体列表遍历，没有"左足 / 右足"两个槽位。
        const HostBackend::DemoSubBodySupportTable& supportTable{InContext.HostCharacter.SubBodySupport};
        const std::uint32_t rowCapacity{static_cast<std::uint32_t>(HostBackend::MaxDemoProbes)};
        const std::uint32_t rowCount{(supportTable.Count < rowCapacity) ? supportTable.Count : rowCapacity};
        OutState.SubBodyCount = static_cast<std::int32_t>(rowCount);
        for (std::uint32_t index{0U}; index < rowCount; ++index)
        {
            const HostBackend::DemoSubBodySupport& entry{supportTable.Entries[index]};
            Debug::OverlayState::SubBodyRow& row{OutState.SubBodies[index]};
            std::snprintf(OutState.SubBodyLabels[index],
                          sizeof(OutState.SubBodyLabels[index]),
                          "子体#%u %s",
                          entry.ProbeIndex,
                          ContactKindName(entry.Kind));
            row.Label = OutState.SubBodyLabels[index];
            row.Surface = (entry.HasSupport != 0U)
                              ? Scene::ToString(static_cast<Scene::SurfaceMaterial>(entry.Material))
                              : nullptr;
            row.HasSupport = entry.HasSupport != 0U;
            row.Confirmed = entry.Confirmed != 0U;
            row.KernelContacted = entry.KernelContacted != 0U;
            row.SupportZ = static_cast<float>(Kernel::Contacts::DequantizeContactPosition(entry.SupportZRaw));
            row.Clearance = static_cast<float>(Kernel::Contacts::DequantizeContactPosition(entry.ClearanceRaw));
        }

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
        OutState.SweepCount = static_cast<int32_t>(InContext.HostCharacter.LastShapeSweepCount);
        OutState.ActiveImpulse = static_cast<float>(std::sqrt(
            (InContext.HostCharacter.Ledger.ActiveImpulse.X * InContext.HostCharacter.Ledger.ActiveImpulse.X) +
            (InContext.HostCharacter.Ledger.ActiveImpulse.Y * InContext.HostCharacter.Ledger.ActiveImpulse.Y) +
            (InContext.HostCharacter.Ledger.ActiveImpulse.Z * InContext.HostCharacter.Ledger.ActiveImpulse.Z)));
        OutState.PassiveImpulse = static_cast<float>(std::sqrt(
            (InContext.HostCharacter.Ledger.PassiveImpulse.X * InContext.HostCharacter.Ledger.PassiveImpulse.X) +
            (InContext.HostCharacter.Ledger.PassiveImpulse.Y * InContext.HostCharacter.Ledger.PassiveImpulse.Y) +
            (InContext.HostCharacter.Ledger.PassiveImpulse.Z * InContext.HostCharacter.Ledger.PassiveImpulse.Z)));
        OutState.StepIndex = InContext.HostCharacter.StepIndex;

        // 与主动通道读的是**同一段** traction 产出（见 @ref MakeCharacterTractionBudget）。
        const Kernel::Contacts::TractionBudget traction{MakeCharacterTractionBudget(InContext)};
        OutState.TractionActual = static_cast<float>(traction.ActualTractionNewtons);
        OutState.TractionEffective =
            static_cast<float>(traction.EffectiveAccelMps2 * InContext.HostConfig.MassKilograms);

        // ===== 朝向读数（★⑤）=====
        // 内核 v0 **没有**独立的朝向状态：@c CanonicalState 里只有速度方向 @c Direction* 与角速度
        // @c YawRate，没有 @c Orientation 字段；渲染用的模型矩阵（@c MakeCharacterModelTransform）
        // 也是**纯平移**。因此这里把三件事分开显示，人工核对"朝向锁"时不会把位移方向误当朝向：
        //   * 速度方向 yaw：位移方向（会随移动方向改变，那是移动不是转向）；
        //   * 角速度 @c State.YawRate：恒 0（v0 不接转向速率控制器，规范 §6.3 / §6.5）；
        //   * 模型朝向：纯平移矩阵 ⇒ 恒 0°。
        OutState.VelocityYawDegrees = static_cast<float>(std::atan2(velocity.Y, velocity.X)) / DegreesToRadians;
        OutState.FacingYawDegrees = static_cast<float>(InContext.CharacterFacingYaw / DegreesToRadians);
        OutState.TurnRateRadPerSec =
            static_cast<float>(Kernel::Math::DequantizeYawRate(InContext.HostCharacter.State.YawRate));

        // ===== v0 移动系统读数 =====
        OutState.CharacterInputEnabled = (InContext.Camera.GetMode() != Scene::CameraMode::Fly);
        OutState.InputName = InOptions.Scripted.Active ? InOptions.Scripted.Keys : nullptr;
        OutState.ActiveProfileName = InContext.ActiveProfileName;
        OutState.TargetSpeedMps = static_cast<float>(InContext.TargetSpeedMps);
        OutState.Charge = static_cast<float>(InContext.LastCharge);
        OutState.RequestedAccelerationMps2 = static_cast<float>(InContext.LastRequestedAcceleration);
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
        options.DrawProbes = toggles.DrawProbes;
        options.DrawCollisionSpheres = toggles.DrawCollisionSpheres;
        options.DrawCollisionBoxes = toggles.DrawCollisionBoxes;
        options.DrawContainment = toggles.DrawContainment;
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

            Debug::CollisionBox boxes[HostBackend::MaxDemoProbes]{};
            Debug::CollisionSphere spheres[HostBackend::MaxDemoProbes]{};
            Debug::ContainmentShape containmentShapes[HostBackend::MaxDemoProbes]{};

            Debug::EmitInput DebugInput{};
            DebugInput.NodeGlobals = &InOutContext.Player.GetNodeGlobals();
            // 逐子体支撑：debug 视图**只读**宿主那份表（0b 把真值从 Debug/ 搬到了宿主侧，
            // 依赖方向因此是 debug → host → core（规范 §16.3），不再有 gameplay → debug 的倒挂）。
            DebugInput.Support = &InOutContext.HostCharacter.SubBodySupport;
            DebugInput.DeltaSeconds = InDeltaSeconds;
            // 与渲染同一个模型矩阵：骨骼求值是模型空间，不乘它就会与模型错位。
            DebugInput.ModelTransform = MakeCharacterModelTransform(InOutContext);
            // 状态位置（胶囊中心）是**唯一的参照点**：子碰撞体的 Offset 相对它给出，内核查询也相对它，
            // 因此"画出来的球心"与"检测到的球心"逐位一致（HUD 的位置、状态十字同样取这里）。
            DebugInput.CharacterPosition = KernelToDemoPosition(InOutContext.HostCharacter.State, 0.0);
            // 包含层形状组（规范 §9.3）= 探针集合里 @c Role != @c ContactProbe 的**子集视图**：与位置层
            // 扫掠读的是同一行数据（状态相对偏移 + 半径 / 半高 / 盒的半长与姿态），所以"画出来的形状"
            // 与"扫掠的形状"逐位一致。脚底盒的偏移与姿态每帧来自骨骼矩阵与骨骼旋转，与接触层共用
            // @c ProbeOffsets。
            DebugInput.Containment = containmentShapes;
            DebugInput.ContainmentCount = 0U;
            for (std::uint32_t index = 0U; (index < InOutContext.HostConfig.ProbeCount) &&
                                           (DebugInput.ContainmentCount < HostBackend::MaxDemoProbes);
                 ++index)
            {
                const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
                if (!HostBackend::IsDemoContainmentProbe(probe))
                {
                    continue;
                }
                const HostBackend::DemoProbePosition* pose{nullptr};
                for (std::uint32_t slot = 0U; slot < InOutContext.HostStep.ProbeOffsetCount; ++slot)
                {
                    if (InOutContext.HostStep.ProbeOffsets[slot].ProbeIndex == probe.ProbeIndex)
                    {
                        pose = &InOutContext.HostStep.ProbeOffsets[slot];
                        break;
                    }
                }
                // 跟骨骼的子体拿不到本帧姿态时根本不参与扫掠（见 @ref DemoStepInput::ProbeOffsets 的
                // @warning），画出来只会骗人。
                if ((pose == nullptr) && (probe.BoneNode >= 0))
                {
                    continue;
                }
                const HostGeometry::KernelRaw3 offset{pose != nullptr ? pose->Offset : probe.Offset};
                Debug::ContainmentShape& entry{containmentShapes[DebugInput.ContainmentCount]};
                entry.OffsetX = offset.X;
                entry.OffsetY = offset.Y;
                entry.OffsetZ = offset.Z;
                entry.RadiusRaw = probe.RadiusRaw;
                entry.CapsuleHalfHeightRaw = probe.CapsuleHalfHeightRaw;
                entry.HalfExtentsX = probe.HalfExtents.X;
                entry.HalfExtentsY = probe.HalfExtents.Y;
                entry.HalfExtentsZ = probe.HalfExtents.Z;
                entry.OrientationX = pose != nullptr ? pose->OrientationX : probe.LocalRotationX;
                entry.OrientationY = pose != nullptr ? pose->OrientationY : probe.LocalRotationY;
                entry.OrientationZ = pose != nullptr ? pose->OrientationZ : probe.LocalRotationZ;
                entry.OrientationW = pose != nullptr ? pose->OrientationW : probe.LocalRotationW;
                ++DebugInput.ContainmentCount;
            }
            // 子碰撞体：位置与姿态都取内核查询用的同一行数据，并**按子体实际的查询形状分流**
            // （规范 §9.2 的 localShape）。此前不论形状一律按 @c HalfExtents 画盒，于是接触层从盒
            // 改成球以后，脚部在 debug 里仍显示为盒、而且"盒底 = 盒心 − 竖直半长"与真正查询的
            // "球底 = 球心 − 半径"并不重合——正是"显示还是盒、且没对齐脚底"的根因。
            DebugInput.Spheres = spheres;
            DebugInput.SphereCount = 0U;
            DebugInput.Boxes = boxes;
            DebugInput.BoxCount = 0U;
            for (std::uint32_t index = 0U; index < InOutContext.HostStep.ProbeOffsetCount; ++index)
            {
                const HostBackend::DemoProbePosition& offset{InOutContext.HostStep.ProbeOffsets[index]};
                const std::uint32_t probeIndex{offset.ProbeIndex};
                if (probeIndex >= InOutContext.HostConfig.ProbeCount)
                {
                    continue;
                }
                const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[probeIndex]};
                if (probe.Shape == Kernel::Contacts::ShapeKind::Sphere)
                {
                    if (DebugInput.SphereCount >= HostBackend::MaxDemoProbes)
                    {
                        continue;
                    }
                    Debug::CollisionSphere& sphere{spheres[DebugInput.SphereCount]};
                    sphere.OffsetX = offset.Offset.X;
                    sphere.OffsetY = offset.Offset.Y;
                    sphere.OffsetZ = offset.Offset.Z;
                    sphere.RadiusRaw = probe.RadiusRaw;
                    sphere.SkinWidthRaw = probe.SkinWidthRaw;
                    sphere.Kind = static_cast<std::uint8_t>(probe.Kind);
                    sphere.ProbeIndex = probe.ProbeIndex;
                    ++DebugInput.SphereCount;
                    continue;
                }
                if (probe.Shape != Kernel::Contacts::ShapeKind::Box)
                {
                    continue;  // 胶囊走包含层通道（Containment）；其余形状本宿主不使用
                }
                if (DebugInput.BoxCount >= HostBackend::MaxDemoProbes)
                {
                    continue;
                }
                Debug::CollisionBox& box{boxes[DebugInput.BoxCount]};
                box.OffsetX = offset.Offset.X;
                box.OffsetY = offset.Offset.Y;
                box.OffsetZ = offset.Offset.Z;
                box.HalfExtentsX = probe.HalfExtents.X;
                box.HalfExtentsY = probe.HalfExtents.Y;
                box.HalfExtentsZ = probe.HalfExtents.Z;
                box.OrientationX = offset.OrientationX;
                box.OrientationY = offset.OrientationY;
                box.OrientationZ = offset.OrientationZ;
                box.OrientationW = offset.OrientationW;
                box.SkinWidthRaw = probe.SkinWidthRaw;
                box.Kind = static_cast<std::uint8_t>(probe.Kind);
                box.ProbeIndex = probe.ProbeIndex;
                ++DebugInput.BoxCount;
            }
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

            // Motion Matching 前向预测：青色 = 查询轨迹（0.2/0.4/0.6 s），琥珀 = 当前选中候选的未来轨迹。
            // 数据直接取运行时使用的同一份 MotionQuery / MotionFrame，调试层不另做一次预测。
            if (InOutContext.MotionMatchingEnabled && InOutContext.DebugView.GetOptions().DrawMotionMatching)
            {
                const Anim::MotionQuery& query{InOutContext.LastMotionQuery};
                const Anim::MotionReport& report{InOutContext.LastMotionReport};
                const Anim::MotionDatabase& database{InOutContext.MotionRuntime.GetDatabase()};
                const glm::mat3 yawMatrix{glm::mat3_cast(glm::angleAxis(query.Yaw, Math::Vec3{0.0F, 1.0F, 0.0F}))};
                const Math::Vec3 origin{query.Position.X, query.Position.Y + 0.04F, query.Position.Z};
                const auto toWorld = [&yawMatrix, &origin](float InX, float InZ)
                { return origin + (yawMatrix * Math::Vec3{InX, 0.0F, InZ}); };

                const Math::Vec3 queryColor{0.15F, 0.85F, 1.0F};
                Math::Vec3 previous{origin};
                for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
                {
                    const Math::Vec3 point{
                        toWorld(query.Trajectory[sample].Position.X, query.Trajectory[sample].Position.Y)};
                    InOutContext.DebugDrawer.AddArrow(previous, point, queryColor, 0.055F);
                    InOutContext.DebugDrawer.AddCross(point, 0.045F, queryColor);
                    previous = point;
                }
                InOutContext.DebugDrawer.AddArrow(
                    origin, origin + (yawMatrix * Math::Vec3{0.0F, 0.0F, 0.75F}), Math::Vec3{1.0F, 0.3F, 0.85F}, 0.05F);

                if (const Anim::MotionFrame* frame{database.GetFrame(report.SelectedFrame)}; frame != nullptr)
                {
                    const Math::Vec3 candidateColor{1.0F, 0.72F, 0.12F};
                    previous = origin;
                    for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
                    {
                        const Math::Vec3 point{
                            toWorld(frame->Features[(sample * 2U) + 0U], frame->Features[(sample * 2U) + 1U])};
                        InOutContext.DebugDrawer.AddArrow(previous, point, candidateColor, 0.045F);
                        InOutContext.DebugDrawer.AddCross(point, 0.035F, candidateColor);
                        previous = point;
                    }
                }
            }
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

    /**
     * @brief 0d/1 第 3 条：把已确认子体的法线聚合成 @c proxy.up 并写进根固定包含体（规范 §9.7 量 6/7）。
     *
     * 口径（规范 §9.7:738-739）：
     *   * @c averageNormal = 全部**已确认**子体法线的聚合（无确认时保持上一帧朝向，初值 = 内核 +Z）；
     *   * 误差角先按 @c tiltMax（π/6）**钳制**、再按 @c tiltRate·dt（π/2·dt）**限速**，得到 @c proxy.up；
     *   * 把 @c q_tilt = 「内核 +Z → proxy.up」左乘 authored 姿态写进**根固定包含体**的 @c LocalRotation，
     *     使斜面上原本水平的代理随坡度倾斜。authored 姿态来自 @ref DemoContext::AuthoredProbes，
     *     因此倾角不会逐帧累积。
     *
     * 只用姿势 / 查询几何，不写回内核 @c CanonicalState。
     */
    void UpdateProxyUp(DemoContext& InOutContext, float InDeltaSeconds) noexcept
    {
        const HostBackend::DemoSubBodySupportTable& support{InOutContext.HostCharacter.SubBodySupport};
        const double deltaSeconds{static_cast<double>(InDeltaSeconds)};

        double sumX{0.0};
        double sumY{0.0};
        double sumZ{0.0};
        std::uint32_t count{0U};
        for (std::uint32_t index{0U}; index < support.Count; ++index)
        {
            const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
            // 只聚合**可爬面**（§9.7 的 @c slopeOK）：确认但坡度超限的法线（台阶踢面 / 陡棱）不该把代理
            // 的朝向拽过去，否则一根陡棱就能在 tiltMax 内把根固定代理拧歪。
            if ((entry.Confirmed == 0U) || (entry.HasSupport == 0U) || (entry.SlopeOK == 0U))
            {
                continue;
            }
            sumX += Kernel::Contacts::DequantizeNormalAxis(entry.NormalX);
            sumY += Kernel::Contacts::DequantizeNormalAxis(entry.NormalY);
            sumZ += Kernel::Contacts::DequantizeNormalAxis(entry.NormalZ);
            ++count;
        }
        InOutContext.ProxyNormalCount = count;
        if (count == 0U)
        {
            return;
        }
        const double length{std::sqrt((sumX * sumX) + (sumY * sumY) + (sumZ * sumZ))};
        if (!(length > 0.0))
        {
            return;
        }
        const Math::Vec3 averageNormal{
            static_cast<float>(sumX / length), static_cast<float>(sumY / length), static_cast<float>(sumZ / length)};

        Math::Vec3 up{Math::SafeNormalize(Math::Vec3{static_cast<float>(InOutContext.ProxyUpX),
                                                     static_cast<float>(InOutContext.ProxyUpY),
                                                     static_cast<float>(InOutContext.ProxyUpZ)},
                                          Math::Vec3{0.0F, 0.0F, 1.0F})};
        const double cosine{static_cast<double>(glm::clamp(glm::dot(up, averageNormal), -1.0F, 1.0F))};
        const double errorAngle{std::acos(cosine)};
        if (errorAngle > 1.0e-9)
        {
            const double capped{std::min(errorAngle, ProxyTiltMaxRadians)};
            const double rated{ProxyTiltRateRadPerSec * deltaSeconds};
            const double step{std::min(capped, rated)};
            const Math::Quat full{ShortestArcRotation(up, averageNormal)};
            const Math::Quat partial{
                Math::SafeSlerp(Math::Quat{1.0F, 0.0F, 0.0F, 0.0F}, full, static_cast<float>(step / errorAngle))};
            up = Math::SafeNormalize(partial * up, Math::Vec3{0.0F, 0.0F, 1.0F});
        }
        InOutContext.ProxyUpX = static_cast<double>(up.x);
        InOutContext.ProxyUpY = static_cast<double>(up.y);
        InOutContext.ProxyUpZ = static_cast<double>(up.z);
        InOutContext.ProxyTiltDegrees =
            std::acos(static_cast<double>(glm::clamp(up.z, -1.0F, 1.0F))) * 180.0 / 3.14159265358979323846;

        // 写进**根固定**包含体（BoneNode < 0）：LocalRotation = q_tilt × authored。
        const Math::Quat tilt{ShortestArcRotation(Math::Vec3{0.0F, 0.0F, 1.0F}, up)};
        for (std::uint32_t index{0U}; index < InOutContext.AuthoredProbeCount; ++index)
        {
            HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if (!HostBackend::IsDemoContainmentProbe(probe) || (probe.BoneNode >= 0))
            {
                continue;
            }
            const Math::Quat tilted{
                Math::SafeNormalize(tilt * ProbeAuthoredRotation(InOutContext.AuthoredProbes[index]))};
            probe.LocalRotationX = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(tilted.x));
            probe.LocalRotationY = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(tilted.y));
            probe.LocalRotationZ = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(tilted.z));
            probe.LocalRotationW = Kernel::Contacts::QuantizeNormalAxis(static_cast<double>(tilted.w));
        }
    }

    /**
     * @brief 0d/1 第 2 条：逐子体两骨解析 IK（规范 §9.7 的 @c footTarget_F = @c groundZ_F）。
     *
     * 步骤：
     *   1. 只取**已确认支撑且 @c slopeOK** 的接地子体；它们按 @ref DemoContext::LegChains 的链结构分组；
     *   2. 目标 = 「该子体实测支撑面 + 盒的竖直半长」− 当前盒心世界高度，即把**盒底**落到支撑面上；
     *   3. 余弦定理定膝角、当前膝（去掉沿髋→踝方向的分量）作**极点**定腿平面；
     *   4. 用最短弧把髋 / 膝的骨向旋到目标骨向，换算回父空间写入 @ref Animation::AnimationPlayer。
     *
     * 回退（@c FellBack，由包含层作安全网）：|修正| > @c stepDown、膝内角超出 [10°,170°]（不许拉直 /
     * 不许对折）、目标不可达。**修正不做每帧限幅**：姿势每帧都从动画重建，IK 偏移不跨帧累积，因此
     * "限幅"只会让盒底永远停在目标之上（第 40 条实测：18 mm 余量每次只修 6.4 mm，越修不到越不接触）；
     * 竖直速率由 @c proxyFollowRate 在**根骨偏移**那一层限，IK 只负责把盒底放进 skin 带。
     *
     * @note 脚部包含体切成 role = Both 之后，这条 IK 同时是**位置层的穿透保护**：包含层扫掠用的是
     *       物理 − skin 的盒子，只要某个跟骨骼的脚盒被动画插进地面超过 skin，Slide 就会把身体顶起来。
     *       分层档（默认）脚盒不是包含形状，IK 只影响接触探针与观感；但仍必须**把盒底放进 skin 带**，
     *       否则"较远那条腿插进地面 ⇒ 接触求解给大法向冲量 ⇒ 身体被顶起来"（第 40 条修复中的实测）。
     */
    void ApplySubBodyIk(DemoContext& InOutContext, float InDeltaSeconds) noexcept
    {
        for (DemoContext::LegIkReport& report : InOutContext.LegIk)
        {
            report = DemoContext::LegIkReport{};
        }

        const double deltaSeconds{static_cast<double>(InDeltaSeconds)};
        if (!(deltaSeconds > 0.0))
        {
            return;
        }

        const HostBackend::DemoSubBodySupportTable& support{InOutContext.HostCharacter.SubBodySupport};
        const HostBackend::DemoContactProbe* probes{InOutContext.HostConfig.Probes};
        const std::uint32_t probeCount{InOutContext.HostConfig.ProbeCount};
        const double stateZ{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
        const double modelOriginZ{stateZ + ModelOriginOffsetMeters};

        std::int64_t minSupport{0};
        std::int64_t maxSupport{0};
        std::uint32_t confirmed{0U};
        for (std::uint32_t index{0U}; index < probeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{probes[index]};
            if (!IsGroundContactKind(probe.Kind) || (probe.BoneNode < 0) || (InOutContext.LegChains[index].Valid == 0U))
            {
                continue;
            }
            const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
            if ((entry.Confirmed == 0U) || (entry.HasSupport == 0U) || (entry.SlopeOK == 0U))
            {
                continue;
            }
            if (confirmed == 0U)
            {
                minSupport = entry.SupportZRaw;
                maxSupport = entry.SupportZRaw;
            }
            else
            {
                minSupport = (entry.SupportZRaw < minSupport) ? entry.SupportZRaw : minSupport;
                maxSupport = (entry.SupportZRaw > maxSupport) ? entry.SupportZRaw : maxSupport;
            }
            ++confirmed;
        }
        if (confirmed == 0U)
        {
            return;
        }
        // **分层档**：确认支撑面跨度 ≤ §9.7 的 2 cm 迟滞带 = 同一张面，整体抬升已覆盖全部脚，逐脚 IK
        // 在那里只会把摆动相拽下并自激，因此不做。**Both 档**是位置层的穿透保护，每帧都要跑，不受门控。
        if (!InOutContext.BothFeet &&
            ((maxSupport - minSupport) <= static_cast<std::int64_t>(std::llround(IkEngageBandMeters * 16777216.0))))
        {
            return;
        }

        // **单趟姿态求值**（规范 §2.1）：逐子体 IK 会把 4 条腿 × 2 个关节写进姿势，批处理让这 8 次写入
        // 只在结束时解算**一次**整棵树（此前每个 setter 都 ResolveAllGlobals + BuildJointMatrices）。
        InOutContext.Player.BeginBatch();
        bool solved[HostBackend::MaxDemoProbes]{};
        for (std::uint32_t index{0U}; index < probeCount; ++index)
        {
            const HostBackend::DemoContactProbe& probe{probes[index]};
            const DemoContext::LegChain& chain{InOutContext.LegChains[index]};
            if (!IsGroundContactKind(probe.Kind) || (probe.BoneNode < 0) || (chain.Valid == 0U))
            {
                continue;
            }
            const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
            if ((entry.Confirmed == 0U) || (entry.HasSupport == 0U) || (entry.SlopeOK == 0U))
            {
                continue;
            }

            // 同链锚点 = 同一条腿里**盒底最低**（最可能穿透）的已确认子体。raise-only 的穿透保护必须看
            // 整条腿的最低盒底：趾 / 跟共踝，只修支撑面最高的那个会让另一个继续插进地面（实测左跟
            // −9.5 mm、锚点却是趾 ⇒ 校正为 0，包含层扫掠随即把身体顶起）。
            const std::vector<Math::Mat4>& globals{InOutContext.Player.GetNodeGlobals()};
            const auto boxBottomMargin = [&](std::uint32_t InProbeIndex) noexcept
            {
                const HostBackend::DemoContactProbe& candidate{probes[InProbeIndex]};
                const HostBackend::DemoSubBodySupport& candidateEntry{support.Entries[InProbeIndex]};
                const Math::Vec4 center{globals[static_cast<std::size_t>(candidate.BoneNode)] *
                                        Math::Vec4{ProbeLocalCenterMeters(candidate), 1.0F}};
                // 竖直半长必须用**当前姿势**的朝向算：支撑表里的是上一物理步的，脚在摆动相里转动可达几十度，
                // 用旧的投影会让 IK 少抬（盒角继续插进地面，包含层扫掠随即把身体顶起来）。
                const Math::Quat orientation{
                    KernelProbeOrientation(globals, candidate.BoneNode, ProbeAuthoredRotation(candidate))};
                return (modelOriginZ + static_cast<double>(center.y) -
                        Kernel::Contacts::DequantizeContactPosition(
                            ProbeKernelVerticalHalfRaw(candidate, orientation))) -
                       Kernel::Contacts::DequantizeContactPosition(candidateEntry.SupportZRaw);
            };

            // 锚点选择分两档：
            //   * 分层档（§24）：支撑面**最高**的已确认子体（整体抬升覆盖同一张面；逐脚只处理差异）。
            //   * Both 档：盒底**最低**（最可能穿透）的子体——趾 / 跟共踝，只修最高的那个会让另一个继续
            //     插进地面（实测左跟 −9.5 mm、锚点却是趾 ⇒ 校正为 0，包含层扫掠随即把身体顶起）。
            // 同键时按**最小探针下标**确定性收敛，否则趾 / 跟会各自解一次。
            std::uint32_t anchor{index};
            double anchorMargin{boxBottomMargin(index)};
            std::int64_t anchorSupport{entry.SupportZRaw};
            for (std::uint32_t other{0U}; other < probeCount; ++other)
            {
                const DemoContext::LegChain& otherChain{InOutContext.LegChains[other]};
                if ((otherChain.Valid == 0U) || (otherChain.Hip != chain.Hip) || (otherChain.Knee != chain.Knee) ||
                    (otherChain.Ankle != chain.Ankle))
                {
                    continue;
                }
                const HostBackend::DemoSubBodySupport& otherEntry{support.Entries[other]};
                if ((otherEntry.Confirmed == 0U) || (otherEntry.HasSupport == 0U) || (otherEntry.SlopeOK == 0U))
                {
                    continue;
                }
                const double otherMargin{boxBottomMargin(other)};
                const std::int64_t otherSupport{otherEntry.SupportZRaw};
                const bool pick{
                    InOutContext.BothFeet
                        ? ((otherMargin < anchorMargin) || ((otherMargin == anchorMargin) && (other < anchor)))
                        : ((otherSupport > anchorSupport) || ((otherSupport == anchorSupport) && (other < anchor)))};
                if (pick)
                {
                    anchorMargin = otherMargin;
                    anchorSupport = otherSupport;
                    anchor = other;
                }
            }
            if (solved[anchor])
            {
                continue;
            }
            solved[anchor] = true;

            DemoContext::LegIkReport& report{InOutContext.LegIk[anchor]};
            report.Hip = chain.Hip;
            report.Knee = chain.Knee;
            report.Ankle = chain.Ankle;
            report.AnchorProbe = probes[anchor].ProbeIndex;
            report.Valid = 1U;
            report.Confirmed = 1U;
            const HostBackend::DemoSubBodySupport& anchorEntry{support.Entries[anchor]};

            const Math::Vec3 hipPosition{globals[static_cast<std::size_t>(chain.Hip)][3]};
            const Math::Vec3 kneePosition{globals[static_cast<std::size_t>(chain.Knee)][3]};
            const Math::Vec3 anklePosition{globals[static_cast<std::size_t>(chain.Ankle)][3]};

            Math::Vec4 boxCenterModel{globals[static_cast<std::size_t>(probes[anchor].BoneNode)] *
                                      Math::Vec4{ProbeLocalCenterMeters(probes[anchor]), 1.0F}};
            if (probes[anchor].Shape == Kernel::Contacts::ShapeKind::Sphere)
            {
                const double lift{Kernel::Contacts::DequantizeContactPosition(probes[anchor].RadiusRaw) -
                                  Kernel::Contacts::DequantizeContactPosition(probes[anchor].HalfExtents.Y)};
                boxCenterModel.y += static_cast<float>(lift);
            }
            const double verticalHalf{Kernel::Contacts::DequantizeContactPosition(ProbeKernelVerticalHalfRaw(
                probes[anchor],
                KernelProbeOrientation(globals, probes[anchor].BoneNode, ProbeAuthoredRotation(probes[anchor]))))};
            const double supportZ{Kernel::Contacts::DequantizeContactPosition(anchorEntry.SupportZRaw)};
            // ===== Step D（问题五）：IK 合成抬脚（**美术资产零改动**）=====
            // 控制器探测到前方可跨越障碍时发出跨步意图；该脚在窗口内把盒底抬到
            // `障碍顶面 + 余量`。脚一离地，接触层自然不再给它支撑——**不需要显式把脚摘出支撑帧**，
            // 这正好符合"美术资产固定、抬脚由 IK 合成"的约束。
            const double swingLift{(InOutContext.SwingProbe == anchorEntry.ProbeIndex) ? InOutContext.SwingLiftMeters
                                                                                       : 0.0};
            // 精确目标（验收上报）：盒底落在实测支撑面上 ⇒ 盒心 = 支撑面 + 竖直半长（跨步脚再抬 swingLift）。
            const double targetCenterZ{supportZ + verticalHalf + swingLift};
            const double boxCenterWorldZ{modelOriginZ + static_cast<double>(boxCenterModel.y)};

            report.SupportZRaw = anchorEntry.SupportZRaw;
            report.TargetCenterZRaw = static_cast<std::int64_t>(std::llround(targetCenterZ * 16777216.0));

            // 死区 = 该子体的生效 skin（§9.3 的允许静止互穿带 [−skin, +skin]）。带内**没有放置法则**，
            // 追逐亚皮肤误差只会与下一帧探针构成自激（这正是 §9.7 第 8 个量要压住的回路），所以带内不动；
            // 只有盒底跑出带宽才把目标压到带沿。它与 stepDown / 关节限位一起构成"够不到 ⇒ 跳过"的回退。
            const double skin{Kernel::Contacts::DequantizeContactPosition(static_cast<std::int64_t>(
                HostBackend::EffectiveProbeSkinRaw(probes[anchor], InOutContext.HostConfig.Support)))};
            const double boxBottomZ{boxCenterWorldZ - verticalHalf};
            const double margin{boxBottomZ - supportZ};
            // 误差信号说明（第 2 项）：宿主支撑表的 @c Origin / @c VerticalHalfRaw 来自**上一个物理步 IK 之后**
            // 的姿势（接触层用的就是它），而 @c globals 是本步 IK **之前**的新姿势；两者相差一个上一步的修正量。
            // 实测把闭环切到宿主读数会**变差**（坡 599 → 598、落点 1.644 → 1.779），所以这里仍用本步姿势的
            // @c margin 做闭环（配合上面的踝抵消，盒底位移与修正量已是 1:1）。
            double correction{0.0};
            if (InOutContext.BothFeet)
            {
                // **脚部 IK 跟踪支撑面**（标准第三人称控制器做法）：目标盒底 = 实测支撑面（上下双向），
                // 带 ±skin 死区。只对**在支撑面上或贴着它**（margin ≤ skin）的脚施加——摆动相脚（动画把
                // 它抬起来，margin 远大于 skin）不追，否则会把摆动腿拽下去（§24 的教训）。
                // 阻尼：v_z 取**本帧 Evaluate 出的、尚未被 IK 改写**的盒底差分（纯动画分量），把一个物理步的
                // 下潜预测进去，目标抬到「带沿 + |v_z|·dt」；差分不含修正量，不会重演 §26.5 的正反馈。
                constexpr double PhysicsDeltaSeconds{1.0 / 60.0};
                if (margin <= skin)
                {
                    double verticalSpeed{0.0};
                    if (InOutContext.BoxBottomPreviousValid[anchor] != 0U)
                    {
                        const double frameDelta{static_cast<double>(InDeltaSeconds)};
                        if (frameDelta > 1.0e-6)
                        {
                            verticalSpeed =
                                std::fabs(boxBottomZ - InOutContext.BoxBottomPreviousZ[anchor]) / frameDelta;
                        }
                    }
                    const double desiredMargin{std::clamp(margin, -skin, skin) + (verticalSpeed * PhysicsDeltaSeconds)};
                    correction = desiredMargin - margin;
                }
                // 记下**未修正**的盒底（动画分量），供下一帧求 v_z。
                InOutContext.BoxBottomPreviousZ[anchor] = boxBottomZ;
                InOutContext.BoxBottomPreviousValid[anchor] = 1U;
            }
            else
            {
                // 分层档保留 §24 的**对称死区**：带内不动，跑出带宽才压回带沿。
                correction = std::clamp(margin, -skin, skin) - margin;
            }
            const bool withinBand{std::fabs(correction) <= (1.0 / 16777216.0)};
            if (withinBand)
            {
                correction = 0.0;  // 带内：不做修正（仍解一次以取得当前膝角 / 可达率上报，但不写姿势）
            }

            // 「够不到 = 不许拉直」：未限幅的竖向修正超出 stepDown 直接跳过，包含层是安全网。
            const double stepDown{Kernel::Contacts::DequantizeContactPosition(anchorEntry.StepDownRaw)};
            if (std::fabs(correction) > stepDown)
            {
                report.FellBack = 1U;
                report.CorrectionRaw = static_cast<std::int64_t>(std::llround(correction * 16777216.0));
                continue;
            }
            report.CorrectionRaw = static_cast<std::int64_t>(std::llround(correction * 16777216.0));
            report.IkBoxBottomRaw = static_cast<std::int64_t>(std::llround(boxBottomZ * 16777216.0));
            report.HostOriginZRaw = anchorEntry.Origin.Z;
            report.HostVerticalHalfRaw = anchorEntry.VerticalHalfRaw;
            report.HostSupportZRaw = anchorEntry.SupportZRaw;

            const double l1{static_cast<double>(glm::length(kneePosition - hipPosition))};
            const double l2{static_cast<double>(glm::length(anklePosition - kneePosition))};
            if (!(l1 > 1.0e-6) || !(l2 > 1.0e-6))
            {
                report.FellBack = 1U;
                continue;
            }
            const Math::Vec3 target{anklePosition + Math::Vec3{0.0F, static_cast<float>(correction), 0.0F}};
            const Math::Vec3 dVector{target - hipPosition};
            const double distance{static_cast<double>(glm::length(dVector))};
            report.ReachRatio = distance / (l1 + l2);
            if (!(distance > 1.0e-6))
            {
                report.FellBack = 1U;
                continue;
            }
            const double cosineKnee{((l1 * l1) + (l2 * l2) - (distance * distance)) / (2.0 * l1 * l2)};
            if ((cosineKnee > 1.0) || (cosineKnee < -1.0))
            {
                report.FellBack = 1U;
                continue;
            }
            const double kneeAngle{std::acos(cosineKnee)};
            report.KneeAngleDegrees = kneeAngle * 180.0 / 3.14159265358979323846;
            if ((kneeAngle > IkMaxKneeAngleRadians) || (kneeAngle < IkMinKneeAngleRadians))
            {
                report.FellBack = 1U;
                continue;
            }

            const Math::Vec3 axisHat{dVector / static_cast<float>(distance)};
            // **极点 = 脚的前向**（模型 +Z）投影到垂直于髋→踝轴（第 4 项）。
            // 旧写法取"当前动画膝向去掉轴分量"：踝目标的横向偏移一小，投影就收敛到**内侧**，于是膝往内拐
            // （膝内扣）。人形的膝只有一个稳定解——**向前弯**——所以极点直接取前向，与动画姿势无关。
            const Math::Vec3 forwardAxis{0.0F, 0.0F, 1.0F};
            const Math::Vec3 poleProjected{forwardAxis - (axisHat * glm::dot(forwardAxis, axisHat))};
            Math::Vec3 pole{Math::SafeNormalize(poleProjected, Math::Vec3{1.0F, 0.0F, 0.0F})};
            if (Math::LengthSquared(poleProjected) <= 1.0e-6F)
            {
                // 前向与轴几乎平行（腿几乎水平指向前，或轴退化）：退回"当前膝向"，再不行用 +Y。
                const Math::Vec3 kneeOffset{kneePosition - hipPosition};
                const Math::Vec3 poleRaw{kneeOffset - (axisHat * glm::dot(kneeOffset, axisHat))};
                pole = Math::SafeNormalize(poleRaw, Math::Vec3{0.0F, 1.0F, 0.0F});
            }
            const double cosineHip{((l1 * l1) + (distance * distance) - (l2 * l2)) / (2.0 * l1 * distance)};
            const double sineHip{std::sqrt(std::max(0.0, 1.0 - (cosineHip * cosineHip)))};
            const Math::Vec3 kneeNew{hipPosition + (axisHat * static_cast<float>(l1 * cosineHip)) +
                                     (pole * static_cast<float>(l1 * sineHip))};

            const Math::Quat hipRotationNow{NodeModelRotation(globals, chain.Hip)};
            const Math::Quat kneeRotationNow{NodeModelRotation(globals, chain.Knee)};
            const std::int32_t hipParent{
                ((chain.Hip >= 0) && (chain.Hip < static_cast<std::int32_t>(InOutContext.Asset.NodeParents.size())))
                    ? InOutContext.Asset.NodeParents[static_cast<std::size_t>(chain.Hip)]
                    : -1};
            const Math::Quat hipParentRotation{NodeModelRotation(globals, hipParent)};

            const Math::Quat deltaThigh{
                ShortestArcRotation(Math::SafeNormalize(kneePosition - hipPosition, Math::Vec3{0.0F, 1.0F, 0.0F}),
                                    Math::SafeNormalize(kneeNew - hipPosition, Math::Vec3{0.0F, 1.0F, 0.0F}))};
            const Math::Quat hipGlobalNew{Math::SafeNormalize(deltaThigh * hipRotationNow)};
            const Math::Quat deltaCalf{
                ShortestArcRotation(Math::SafeNormalize(anklePosition - kneePosition, Math::Vec3{0.0F, 1.0F, 0.0F}),
                                    Math::SafeNormalize(target - kneeNew, Math::Vec3{0.0F, 1.0F, 0.0F}))};
            const Math::Quat kneeGlobalNew{Math::SafeNormalize(deltaCalf * kneeRotationNow)};

            const Math::Quat hipLocalNew{Math::SafeNormalize(glm::inverse(hipParentRotation) * hipGlobalNew)};
            const Math::Quat kneeLocalNew{Math::SafeNormalize(glm::inverse(hipGlobalNew) * kneeGlobalNew)};

            if (!withinBand)
            {
                InOutContext.Player.SetNodeLocalRotation(chain.Hip, hipLocalNew, InOutContext.JointMatrices);
                InOutContext.Player.SetNodeLocalRotation(chain.Knee, kneeLocalNew, InOutContext.JointMatrices);
                // **踝抵消小腿旋转**（第 2 项，本轮修正）：髋/膝解出的是**踝的位置**，但小腿旋转会把脚掌
                // 一起带着转。目标全局朝向 = **IK 之前**的踝朝向 ⇒ deltaCalf 被完全抵消，脚掌只平移不转动，
                // 于是「盒底位移 = 踝位移 = correction」，IK 精确命中目标，趾与跟也同时落进 skin 带。
                // （旧写法多乘了一次 inverse(deltaCalf)，脚掌额外转了一个 deltaCalf ⇒ 盒底位移约为修正量的
                //   2 倍，台阶因此恒在带外振荡；这也是本轮修掉的关键一步。）
                const Math::Quat ankleRotationNow{NodeModelRotation(globals, chain.Ankle)};
                const Math::Quat ankleLocalNew{Math::SafeNormalize(glm::inverse(kneeGlobalNew) * ankleRotationNow)};
                InOutContext.Player.SetNodeLocalRotation(chain.Ankle, ankleLocalNew, InOutContext.JointMatrices);
                report.Applied = 1U;
            }
        }
        InOutContext.Player.EndBatch(InOutContext.JointMatrices);
    }

    /**
     * @brief 第 3 项：**动态缩短包含胶囊** —— 底端跟随地形，顶端保持不动。
     *
     * 胶囊原本「总高 = 身高、底端 = 模型原点（脚底）、中心 = 状态位置」。走上台阶 / 斜坡后，IK 按地形
     * 抬起 / 放低双脚，胶囊却仍挂在状态位置上 ⇒ **底端悬空**（台阶实测吊空 18 cm），上方因此留空。
     *
     * 方案 a：**半径不变**，只改半高与中心。以「最低的**已确认脚部支撑面**」为新底端、顶端保持
     * @c state + 身高/2：
     * @code
     *   extent = topZ − bottomZ                      // 期望总高
     *   半高    = extent/2 − R      （钳到 ≥ 0）
     *   中心    = bottomZ + extent/2 ⇒ Offset.Z = 中心 − state
     * @endcode
     *
     * **平地必须是空操作**：平地时 @c bottomZ ≈ state − 身高/2，@c extent 只比身高多出亚毫米级的
     * 静止带；因此设 1 cm 死区，@c extent ≤ 身高 + 死区时**一个字节都不写**，平地 Idle 铁律不受影响。
     */
    void UpdateDynamicContainmentCapsule(DemoContext& InOutContext) noexcept
    {
        HostBackend::DemoContactProbe* trunk{nullptr};
        for (std::uint32_t index{0U}; index < InOutContext.HostConfig.ProbeCount; ++index)
        {
            HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[index]};
            if ((probe.BoneNode < 0) && (probe.Shape == Kernel::Contacts::ShapeKind::Capsule))
            {
                trunk = &probe;
                break;
            }
        }
        if (trunk == nullptr)
        {
            return;
        }

        // ===== **只从顶端缩短**（第 3 项，第三版；前两版见函数头注释）=====
        //
        // 底端（真正触地的那个球）**恒定不动**，因此静止高度与平地铁律 0.9153 丝毫不受影响；顶端跟住
        // **网格头顶**（= state + 根骨偏移 + 身高/2）。台阶 / 斜坡上 IK 把网格压低多少，胶囊就缩短多少，
        // 头顶上方不再留空 —— 这正是第 3 项要的现象。
        //
        // 与"改底端"的两版相比，这一版在位置层是**只缩小**的操作：形状只会变小，**不可能产生新的穿透
        // 命中**，所以不会像那两版那样喂出抖动（改尺寸版使台阶侧移着地 225→19，改位置版使方向反转 5→10）。
        //
        // 解出「底端不动、顶端跟头」的两个未知量：
        // @code
        //   bottom = state + Offset.Z − (halfHeight + R) = state − H/2        (恒定)
        //   top    = state + Offset.Z + (halfHeight + R) = state + Δroot + H/2
        //   ⇒ halfHeight = H/2 − R + Δroot/2 ，Offset.Z = Δroot/2
        // @endcode
        // 平地 / 斜坡静止时 Δroot = 0 ⇒ 两个量都回到原值 ⇒ **一个字节都不写**。
        const double rootOffset{InOutContext.RootVerticalOffsetMeters};
        const double halfHeight{((CharacterHeightMeters * 0.5) - ContainmentRadiusMeters) + (rootOffset * 0.5)};
        constexpr double MinimumHalfHeightMeters{0.05};
        if (halfHeight < MinimumHalfHeightMeters)
        {
            return;  // 退化保护：偏移大到胶囊已不成形时保持原状，位置层仍是安全网
        }
        const std::int64_t halfRaw{RawFromMeters(halfHeight)};
        const std::int64_t offsetRaw{RawFromMeters(rootOffset * 0.5)};
        if ((trunk->CapsuleHalfHeightRaw == halfRaw) && (trunk->Offset.Z == offsetRaw))
        {
            return;
        }
        trunk->CapsuleHalfHeightRaw = halfRaw;
        trunk->Offset.Z = offsetRaw;
    }

    /**
     * @brief 物理→动画回程（0d/1 的第 1 条）：根骨竖直偏移，受 proxyFollowRate 限速。
     *
     * 偏移量 = 「实测支撑面」−「内核驱动的模型原点高度」，只写进**骨骼变换**（姿势），**绝不写回**
     * @c CanonicalState。门控用 §9.7 的两个门：整体抬升只在 @c Δh ∈ (0, stepMax] 且该子体
     * @c slopeOK 时执行；超限则回退（该帧不做整体抬升，包含层仍是安全网）。
     *
     * @note 在 @ref UpdateHostCharacter **之前**调用：探针 / 包含形状随后读到的就是这份带偏移的姿势，
     *       渲染、接触层、包含层三条路径自动一致。
     */
    void ApplyPoseReturn(DemoContext& InOutContext, float InDeltaSeconds) noexcept
    {
        const HostBackend::DemoSubBodySupportTable& support{InOutContext.HostCharacter.SubBodySupport};
        const double stateZ{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ)};
        const double modelOriginZ{stateZ + ModelOriginOffsetMeters};

        // 实测支撑面（**已确认、坡度可爬**的接地子体）：取**最低**与**最高**两个极值。
        // §9.7 的两向跟随以**最低**支撑面为目标（见下），最高值只用于诊断与上界判断。
        double supportZ{0.0};
        double minSupportZ{0.0};
        bool foundSupport{false};
        for (std::uint32_t index{0U}; index < support.Count; ++index)
        {
            const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
            const bool groundContact{(entry.Kind == Kernel::Contacts::ContactKind::FootToe) ||
                                     (entry.Kind == Kernel::Contacts::ContactKind::FootHeel) ||
                                     (entry.Kind == Kernel::Contacts::ContactKind::Hand) ||
                                     (entry.Kind == Kernel::Contacts::ContactKind::Knee) ||
                                     (entry.Kind == Kernel::Contacts::ContactKind::Tail)};
            if ((entry.Confirmed == 0U) || (entry.HasSupport == 0U) || !groundContact || (entry.SlopeOK == 0U))
            {
                continue;
            }
            const double candidate{Kernel::Contacts::DequantizeContactPosition(entry.SupportZRaw)};
            if (!foundSupport)
            {
                supportZ = candidate;
                minSupportZ = candidate;
                foundSupport = true;
                continue;
            }
            supportZ = (candidate > supportZ) ? candidate : supportZ;
            minSupportZ = (candidate < minSupportZ) ? candidate : minSupportZ;
        }

        // **与内核抬步解耦**：内核 @c Slide 的 @c MaxStepHeight 只想影响"单帧抬多高"（调小 ⇒ 多帧平滑
        // 爬升），而这里的根骨偏移门控（@c delta ∈ (0, stepMax]）与抬步前探需要的是**场景实际台阶高**。
        // 两者共用一个量时，调小抬升量会连带把坡上的根骨偏移压掉（实测坡上静止落点 1.7781 → 1.6433）。
        const double stepMax{InOutContext.RootStepMaxMeters};
        double target{0.0};
        InOutContext.RootOffsetFellBack = false;
        if (foundSupport)
        {
            // 支撑面**跨度**：跨度 ≤ 2 cm 视为同一张面（§9.7 的迟滞带），沿用旧的 **raise-only** 语义。
            // 平地 Idle 的静止高度由包含层胶囊决定（铁律 **0.9150**），不能让姿势根去追脚面：实测无条件的
            // 下行通道会把身体抬到 **0.91870**（脚面替代胶囊承重），破坏铁律。跨度超过迟滞带（坡 / 台阶）时
            // 才启用两向跟随——那正是"较远那条腿够不到面"的场景。
            const double span{supportZ - minSupportZ};
            if (span > IkEngageBandMeters)
            {
                // ===== §9.7 的**两向**根骨跟随（vNext Stage 2 / 第 40 条修复）=====
                // 把姿势根**下压一个支撑面跨度**，使较远的那条腿不必靠**伸直**去够地面——这正是
                // 「脚够不到面 ⇒ 无摩擦 ⇒ 溜坡」的放置侧修复。
                //
                // **必须是前馈量**（只由跨度给出，不看当前状态）：若用 `minSupportZ - modelOriginZ` 这类
                // **反馈**量，姿势根会一路去追脚面、把脚"焊"在地面上，接触求解随后一步步把身体顶起来
                // （实测：给到逐子体 stepDown ≈0.75 m ⇒ 身体升到 **3.8 m**；给到 stepMax 0.3 m ⇒ 升 0.2 m）。
                // 跨度是**地形量**、与姿势根无关，因此 `target = -(span + 2×迟滞带)` 不会形成回路。
                //
                // 之所以是**跨度**而不是最高 / 最低支撑面：根固定在**最高**支撑面时，较远那条腿的盒底落在
                // 其支撑面**上方**一个跨度，IK 只能靠**伸腿**把它压下去；而 Idle 姿势的膝角本就近伸直
                // （第 40 条实测 177.8° > 170° 限位）⇒ 必然回退。下压一个跨度后，较远那条腿落到其支撑面
                // **下方**，IK 只需**抬**它（屈膝），而屈膝永远可达。
                double delta{-(span + (2.0 * IkEngageBandMeters))};
                // **下界钳制：不许把模型原点压到最低支撑面之下**（第 5 项根因修复）。
                // 台阶上跨度 0.18 ⇒ 前馈量 0.22，比"够到最低那级"所需的 0.1836 还深 36 mm；模型原点因此落到
                // 最低台阶**下方**，双脚插进台阶 2–4 倍 skin，接触层逐帧把身体弹起来 —— 实测侧移
                // 单帧跳 0.18 m、IK 可达比 1.47 全部回退、身体被抛到 2.1 m。钳到"最低支撑面"即不再穿透，
                // 同时仍保留"下压一个跨度"的初衷（较低那条腿从"要伸腿够"变成"屈膝抬"）。
                // 只在下界越界时接管，因此坡 / 平地的既有行为不变。
                const double floorOffset{minSupportZ - modelOriginZ};
                if (delta < floorOffset)
                {
                    delta = floorOffset;
                }
                if (delta > 0.0)
                {
                    delta = 0.0;
                }
                // **规范 §9.7:671：上行受 stepMax 夹紧，下行受 stepDown 夹紧**。
                //
                // 旧实现把**两个方向都**用 stepMax 夹紧，于是"一脚在台阶上、一脚在台阶下"时：
                //   delta = −(跨度 0.18 + 2×迟滞带 0.04) = −0.22  <  −stepMax(0.18)  ⇒ **回退**
                // 根骨偏移因此恒为 0、模型停在**上一级台阶**的高度，台阶下那条腿够不到支撑
                //（实测 可达 = 1.192 > 1、膝角 0°、回退=是、该脚余量 +0.185 m 悬空）——
                // 这才是"一只脚在台阶上一只脚在台阶下时不正确"的根因：应该是一腿伸下去、一腿屈起来，
                // 骨盆留在中间；现在变成整条腿够不到、模型浮在上一级。
                // 下行的许可量取支撑表里各已确认脚的 stepDown（实测 0.743 m）中的最大值。
                double stepDownLimit{stepMax};
                for (std::uint32_t footIndex{0U}; footIndex < InOutContext.HostCharacter.SubBodySupport.Count;
                     ++footIndex)
                {
                    const HostBackend::DemoSubBodySupport& foot{
                        InOutContext.HostCharacter.SubBodySupport.Entries[footIndex]};
                    if ((foot.BoneNode < 0) || (foot.Confirmed == 0U) || (foot.HasSupport == 0U))
                    {
                        continue;
                    }
                    const double footStepDown{Kernel::Contacts::DequantizeContactPosition(foot.StepDownRaw)};
                    if (footStepDown > stepDownLimit)
                    {
                        stepDownLimit = footStepDown;
                    }
                }
                if (delta >= -stepDownLimit)
                {
                    target = delta;
                }
                else
                {
                    InOutContext.RootOffsetFellBack = true;  // 跨度超过 stepMax：回退，交给逐子体 IK
                }
            }
            else
            {
                // 同一张面：只按**最高**确认支撑面抬升（旧语义），不产生下行偏移 ⇒ 平地 Idle 铁律 0.9150 不变。
                // **基准改用脚的真实落点**（各已确认脚盒底的最低值），不再用角色正中心轴。
                double lowestFootBottomZ{modelOriginZ};
                bool haveFoot{false};
                for (std::uint32_t index{0U}; index < support.Count; ++index)
                {
                    const HostBackend::DemoSubBodySupport& entry{support.Entries[index]};
                    if ((entry.BoneNode < 0) || (entry.Confirmed == 0U) || (entry.HasSupport == 0U))
                    {
                        continue;
                    }
                    const double bottom{Kernel::Contacts::DequantizeContactPosition(entry.Origin.Z) -
                                        Kernel::Contacts::DequantizeContactPosition(entry.VerticalHalfRaw)};
                    if ((!haveFoot) || (bottom < lowestFootBottomZ))
                    {
                        lowestFootBottomZ = bottom;
                        haveFoot = true;
                    }
                }
                const double delta{supportZ - lowestFootBottomZ};
                if ((delta > 0.0) && (delta <= stepMax))
                {
                    target = delta;
                }
                else if (delta > stepMax)
                {
                    InOutContext.RootOffsetFellBack = true;  // 超过 stepMax：交给逐子体 IK
                }
            }
        }
        // ===== 抬步规则（规范 §9.7 的 @c stepMax / §4 步骤 5.7 的硬几何）=====
        // 包含代理是**根固定竖立胶囊**，撞上台阶**立面**时只能被位置层按 MaxRecoverySpeed 反复推出来
        // （第 5 项实测：台阶侧移高度带宽 1.21 m、单帧跳 0.26 m；加 @c --no-capsule 后精确为 0）。
        // 规范要求的是**踏上去**：向移动方向前探一个胶囊半径做一次向下扫掠，若"前方地面"比模型原点高
        // 且不超过 @c stepMax，就把根骨竖直偏移抬到那个高度（与"同一张面抬升"共用 proxyFollowRate 限速）。
        if ((stepMax > 0.0) && (InOutContext.HostCharacter.Frame.Grounded != 0U))
        {
            const Kernel::Physics::VelocityVector moveVelocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            const double horizontalSpeed{
                std::sqrt((moveVelocity.X * moveVelocity.X) + (moveVelocity.Y * moveVelocity.Y))};
            if (horizontalSpeed > 1.0e-3)
            {
                const double directionX{moveVelocity.X / horizontalSpeed};
                const double directionY{moveVelocity.Y / horizontalSpeed};
                const double originX{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionX)};
                const double originY{Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionY)};
                const double probeX{originX + (directionX * ContainmentRadiusMeters)};
                const double probeY{originY + (directionY * ContainmentRadiusMeters)};
                const HostGeometry::KernelRaw3 from{
                    RawFromMeters(probeX), RawFromMeters(probeY), RawFromMeters(modelOriginZ + stepMax + 0.02)};
                const HostGeometry::KernelRaw3 to{from.X, from.Y, RawFromMeters(modelOriginZ - 0.02)};
                const Kernel::Contacts::SweepHit hit{
                    HostGeometry::SweepSphere(InOutContext.HostWorld, from, to, RawFromMeters(0.02))};
                if (hit.HasHit != 0U)
                {
                    const double surfaceZ{Kernel::Contacts::DequantizeContactPosition(hit.HitPoint.Z)};
                    const double stepHeight{surfaceZ - modelOriginZ};
                    const double normalUp{static_cast<double>(hit.NormalZ) * Kernel::Contacts::NormalQuantum};
                    if ((stepHeight > 0.0) && (stepHeight <= stepMax) && (normalUp > 0.5) && (stepHeight > target))
                    {
                        target = stepHeight;
                    }
                }
            }
        }

        InOutContext.RootVerticalOffsetTargetMeters = target;

        // 速率限制：proxyFollowRate（宿主配置，1/2^24 m/s）折算成每帧上限。
        const double rate{Kernel::Contacts::DequantizeContactPosition(InOutContext.HostConfig.ProxyFollowRateRaw)};
        double maxStep{(rate > 0.0) ? (rate * static_cast<double>(InDeltaSeconds)) : 0.0};
        if (!(maxStep > 0.0))
        {
            maxStep = 1.0;  // 非有限 / 非正步长时不做限速，退化为直接跟随
        }
        double diff{target - InOutContext.RootVerticalOffsetMeters};
        diff = (diff > maxStep) ? maxStep : diff;
        diff = (diff < -maxStep) ? -maxStep : diff;
        InOutContext.RootVerticalOffsetMeters += diff;

        // 写进骨骼变换（模型空间 +Y）；只作用于姿势。
        InOutContext.Player.AddRootOffset(
            Math::Vec3{0.0F, static_cast<float>(InOutContext.RootVerticalOffsetMeters), 0.0F},
            InOutContext.JointMatrices);

        // 与根骨偏移**共用同一个姿势应用点**：根骨偏移先落地，逐子体 IK 在带偏移的姿势上解，最后
        // proxy.up 写进根固定包含体的朝向。三条路径（渲染 / 接触探针 / 包含形状）读到的仍是同一份姿势。
        ApplySubBodyIk(InOutContext, InDeltaSeconds);
        UpdateProxyUp(InOutContext, InDeltaSeconds);
    }

    /** 推进内核与动画求值，并上传关节矩阵。 */
    void StepSimulation(DemoContext& InOutContext, const CommandLine& InOptions, float InDeltaSeconds) noexcept
    {
        if (!InOutContext.AssetLoaded)
        {
            return;
        }

        // 姿态求值 / 物理→动画回程 / 探针取样现在都在 @ref UpdateHostCharacter 的**固定物理步循环**里
        // （每个物理步一次）：顺序反过来的话，探针会用到上一帧（首帧甚至是单位矩阵）的骨骼位置，
        // 脚就会与骨架脱节。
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

        float DeltaSeconds{AdvanceTiming(InOutContext)};
        if (InOptions.FixedDeltaSeconds > 0.0F)
        {
            // 验收 / CI 的可复现模式：把每帧步长钉成常量，物理步数于是与机器负载无关。
            DeltaSeconds = InOptions.FixedDeltaSeconds;
        }

        // ★① 相机模式仲裁：只有自由（@c Fly）相机消费移动键；轨道（角色）模式下这些键交给角色。
        // 仲裁写在调用点，而不是只靠 @c UpdateFlyMovement 内部的模式判断：同一帧里移动键必须
        // **恰好**进一条通道，否则相机与角色会同时响应 W。
        if (IsFreeCameraMode(InOutContext))
        {
            Core::UpdateFlyMovement(InOutContext.Input, DeltaSeconds);
        }

        glPolygonMode(GL_FRONT_AND_BACK, InOutContext.Overlay.GetToggles().DrawWireframe ? GL_LINE : GL_FILL);

        // HUD 的开关要在本帧仿真之前生效（否则勾选后要等一帧）。
        ApplyOverlayToggles(InOutContext);

        StepSimulation(InOutContext, InOptions, DeltaSeconds);

        // 逐帧高度 / 片段轨迹（--trace-height）：验收"Idle→Walk→Idle 切换时身高是否跳动"的原始序列。
        // 只读诊断，不参与仿真。
        if (InOptions.TraceHeight && InOutContext.HostActive)
        {
            // 第 3 项证据：躯干包含胶囊的当前（半高, 中心偏移）。底端 = state + Offset − (半高 + R) 必须恒等于
            // state − 身高/2（脚底平面），因此这两个量一增一减、总高随根骨偏移缩短。
            double capsuleHalf{0.0};
            double capsuleOffset{0.0};
            for (std::uint32_t probeIndex{0U}; probeIndex < InOutContext.HostConfig.ProbeCount; ++probeIndex)
            {
                const HostBackend::DemoContactProbe& probe{InOutContext.HostConfig.Probes[probeIndex]};
                if ((probe.BoneNode < 0) && (probe.Shape == Kernel::Contacts::ShapeKind::Capsule))
                {
                    capsuleHalf = Kernel::Contacts::DequantizeContactPosition(probe.CapsuleHalfHeightRaw);
                    capsuleOffset = Kernel::Contacts::DequantizeContactPosition(probe.Offset.Z);
                    break;
                }
            }
            std::printf("帧=%d 高度=%.5f m 片段=%s(%d) 动画时间=%.3f s 根骨偏移=%.5f/%.5f m 回退=%s "
                        "胶囊半高=%.5f 中心=%.5f 总高=%.5f\n",
                        InOutContext.RenderedFrames,
                        Kernel::Math::DequantizePosition(InOutContext.HostCharacter.State.PositionZ),
                        InOutContext.ActiveGaitName,
                        InOutContext.Player.GetClipIndex(),
                        static_cast<double>(InOutContext.Player.GetTime()),
                        InOutContext.RootVerticalOffsetMeters,
                        InOutContext.RootVerticalOffsetTargetMeters,
                        InOutContext.RootOffsetFellBack ? "是" : "否",
                        capsuleHalf,
                        capsuleOffset,
                        (2.0 * (capsuleHalf + ContainmentRadiusMeters)));
        }

        // HUD 读的是**本帧**推进后的状态：放在仿真之后、绘制之前。
        Debug::OverlayState OverlayState{};
        BuildOverlayState(InOutContext, InOptions, OverlayState);
        InOutContext.Overlay.BeginFrame(OverlayState);

        DrawFrame(InOutContext, InOptions, DeltaSeconds);
        ++InOutContext.RenderedFrames;

        // 验收诊断：必须放在 DrawFrame 之后 —— 足端射线是在调试视图 Emit 时更新的，
        // 这样"内核接触点"与"debug 射线命中"读的是**同一帧**的两侧数据。
        if (InOptions.TraceContacts && InOutContext.HostActive)
        {
            TraceContactHeights(InOutContext);
        }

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
    int32_t FinishRun(DemoContext& InOutContext, const CommandLine& InOptions)
    {
        InOutContext.Overlay.Shutdown();

        // ===== 无人值守实测报告（★④ 验收用的原始读数）=====
        // 四方向端到端只需要读这一行：末速率、高度范围、着地占比、速度方向 yaw。
        if (InOutContext.HostActive)
        {
            const Kernel::Physics::VelocityVector velocity{
                Kernel::Physics::GetVelocity(InOutContext.HostCharacter.State)};
            const double finalSpeed{std::sqrt((velocity.X * velocity.X) + (velocity.Y * velocity.Y))};
            const double finalYawDegrees{std::atan2(velocity.Y, velocity.X) / DegreesToRadians};
            const Math::Vec3 position{KernelToDemoPosition(InOutContext.HostCharacter.State, 0.0)};
            const bool inputActive{InOptions.Scripted.Active && (InOptions.Scripted.Keys != nullptr)};

            std::printf("实测: 输入=%s 物理步=%u（仿真 %.3f s）着地=%u/%u\n",
                        inputActive ? InOptions.Scripted.Keys : "(无)",
                        InOutContext.PhysicsSteps,
                        InOutContext.RunSeconds,
                        InOutContext.GroundedSteps,
                        InOutContext.PhysicsSteps);
            std::printf("      末速率=%.4f m/s 峰值=%.4f m/s 末位置=(%.4f, %.4f, %.4f) m 高度范围=[%.5f, %.5f] m\n",
                        finalSpeed,
                        InOutContext.PeakSpeedMps,
                        static_cast<double>(position.x),
                        static_cast<double>(position.y),
                        static_cast<double>(position.z),
                        InOutContext.MinHeightMeters,
                        InOutContext.MaxHeightMeters);
            std::printf("      速度方向yaw=%.2f° 模型朝向yaw=%.2f° 角速度=%.6f rad/s TurnRate=0（v0 不接转向）\n",
                        finalYawDegrees,
                        InOutContext.CharacterFacingYaw / DegreesToRadians,
                        Kernel::Math::DequantizeYawRate(InOutContext.HostCharacter.State.YawRate));
        }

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

        if (Context.AssetLoaded && InOptions.MeasureGaitRequested)
        {
            MeasureGait(Context);
            return 0;
        }

        if (Context.AssetLoaded)
        {
            SelectAnimation(Context, InOptions.AnimationName);
            ResolveGaitClips(Context, InOptions);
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
        return FinishRun(Context, InOptions);
    }
}  // namespace Cbl::Demo::Core
