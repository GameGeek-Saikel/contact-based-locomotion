// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabState.h
 * @brief 动画 Lab 的进程内状态与跨文件共享的函数声明。
 */

#pragma once

// 这里是动画 Lab 的**内部**头：只有 Demo/App/AnimationLab 下的翻译单元包含它，
// 不进安装集、不属于宿主契约。Lab/ 下按「状态 → 指标 → 移动/动画/查询 → 探针 → 录制」
// 分层；可视化主循环只保留在 Visual/AnimationLabMain.cpp。

#include <Demo/Animation/AnimationPlayer.h>
#include <Demo/Animation/MotionAdapter.h>
#include <Demo/Asset/GltfAsset.h>
#include <Demo/Kit/Debug/DebugDraw.h>
#include <Demo/Kit/Render/SceneRenderer.h>
#include <Demo/Kit/Render/SkinnedModel.h>
#include <Demo/Kit/Scene/Camera.h>
#include <Demo/Kit/Scene/SceneCollision.h>
#include <Demo/Kit/Scene/TestScene.h>

#include <Animation/Runtime.h>
#include <Animation/Trajectory.h>

#include <Cbl/Coupling/Scheduler.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Locomotion/InputMerge.h>
#include <Cbl/Core/Locomotion/Intent.h>

#include <AnimationLab/Lab/LabFootGrounding.h>
#include <AnimationLab/Lab/LabKernel.h>

#include <glm/glm.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    namespace Anim = Cbl::Anim;
    namespace Asset = Cbl::Demo::Asset;
    namespace HostAnim = Cbl::Demo::Animation;
    namespace Debug = Cbl::Demo::Debug;
    namespace Math = Cbl::Demo::Math;
    namespace Render = Cbl::Demo::Render;
    namespace Scene = Cbl::Demo::Scene;
    namespace CouplingKernel = Cbl::Kernel::Coupling;
    namespace Locomotion = Cbl::Kernel::Locomotion;

    /** 动画 Lab 的场景形态。 */
    enum class LabScene : std::uint8_t
    {
        Flat = 0,
        Full = 1,
        Course = 2,
    };

    /** @return 场景名，用于命令行、录制头与日志。 */
    [[nodiscard]] inline const char* ToString(LabScene InScene) noexcept
    {
        switch (InScene)
        {
            case LabScene::Flat:
                return "flat";
            case LabScene::Full:
                return "full";
            case LabScene::Course:
                return "course";
        }
        return "flat";
    }

    /** 启动时固定下来的 Lab 运行设置；探针与可视化共享同一份，不再用全局可变变量。 */
    struct LabSettings
    {
        /** true = target + 衰减偏移的 inertialization；false = 旧 source/target crossfade。 */
        bool Inertialization{true};
        /** 宿主侧保守脚部修正；平地无穿透时不做任何 IK。 */
        bool FootGrounding{true};
        /** 身体高度按脚部需求跟随（下台阶预判下探）；`--no-foot-body-follow` 关闭。 */
        bool FootBodyFollow{true};
        /**
         * @brief 是否由 CBL 内核接管位移。
         *
         * true = 融合 Demo：位移权威在内核，接地门控推动、地形材质决定摩擦、逐脚接触
         * 驱动滑移测量；false = 纯动画子集：沿用输入积分位移（\c --mode internal-reference-animation）。
         */
        bool ContactLocomotion{true};
        /**
         * @brief 运动循环里把身体水平速度锁到支撑脚步幅（非物理，默认关闭）。
         *
         * 锁速把速度方向直接写成步幅方向，绕开了接触冲量预算：CBL 里横向加速度
         * 只能来自 μ·N，跑步支撑相占空比 12–14% 时平均只有 ~1.5 m/s²；锁速能做出
         * 16 m/s² 的转向，视觉上是“浮空转向”。保留为 A/B（`--stride-lock`），
         * 默认走物理的接触驱动。
         */
        bool StrideLockedVelocity{false};
        /** 只允许已接地的脚产生主动冲量（规范 §9 的接触驱动）。 */
        bool ContactGating{true};
        /** 材料摩擦表进入接触预算；关闭后统一按设计牵引。 */
        bool MaterialFriction{true};
        /** 身体高度由支撑面决定（坡面 / 台阶）；关闭后回到胶囊球面定高。 */
        bool GroundFollow{true};
        /** 接地时沿支撑面法线吸收法向速度；关闭后退回只清竖直速度。 */
        bool SupportImpulse{true};
        /** 逐探针把 -FootModelVelocity 写进表面速度。 */
        bool PerFootSurfaceVelocity{true};
        /** 逐 tick 打印接触/牵引/滑移读数。 */
        bool TraceContact{false};
        /** 滑移超过门限时降低目标速度（实验项，默认关闭：它会把步幅本身压小）。 */
        bool SlipGovernor{false};
        /**
         * @brief 融合档的运行时脚锁。
         *
         * 默认关闭：接触驱动位移让身体跟着支撑脚的步幅走，支撑脚在世界里本来就是静止的，
         * 不需要 IK 去拉；开启后 IK 会与过渡姿态对抗（实测显示姿态关节加速度 285 m/s²、
         * 种植脚速度 3 m/s）。保留开关只为 A/B。
         */
        bool FootLock{false};
        /** 反向输入急停（A→D 等 >90° 换向先制动再加速）；探针可 A/B。 */
        bool ReverseBrake{true};
        /**
         * @brief 显示层双支撑副脚锚点（默认关闭）。
         *
         * 它把慢速双支撑的副脚锚在世界里，但减速/收跑时身体相对脚要移动 0.1–0.3 m，
         * 锚点会把腿拉长、释放时整条腿弹回（实测显示姿态关节加速度 170–460 m/s²，
         * 而运行时动画本身只有 20）。接触驱动位移下副脚本来就不需要水平锚定。
         */
        bool SecondaryFootLock{false};
        /**
         * @brief 移动相机转向时把支撑脚锚在世界里（默认开启）。
         *
         * 转向时身体绕支撑脚转，而不是让鞋底跟着身体横移；关闭后回到纯动画姿态，
         * 横向脚速会直接等于身体旋转在该脚的线速度。
         */
        bool TurnPivot{true};
        /** --camera-freeze：相机快转时冻结控制帧（检查模式）。 */
        bool CameraFreeze{false};
        /** --trace-coupling：逐 tick 打印协同层对账（残差/偏移/高度请求）。 */
        bool TraceCoupling{false};
        /** --trace-timing：每 120 tick 打印移动/查询/运行时/姿态/接地/接触的分段耗时。 */
        bool TraceTiming{false};
        /** --trace-mm：逐 tick 打印搜索代价、评估帧数、脚锁相位与质量标记。 */
        bool TraceMm{false};
        /** --move-turn-rate / --fast-turn-rate 的覆盖值；0 表示用默认分档。 */
        float MoveTurnRate{0.0F};
        float FastTurnRate{0.0F};
        /** 调试：固定控制帧偏航，便于从侧面观察楼梯脚部。 */
        float FixedControlYaw{0.0F};
        bool FixedControlYawSet{false};
        /** 逐 tick 记录分段耗时（调试面板的性能页）；不改变 TraceTiming 的 120 tick 汇总。 */
        bool ProfileTick{false};
        /** 单片段展示：强制 UAL 片段、按片段方向自动播放。 */
        bool ClipShowcase{false};
        std::uint32_t ClipShowcaseIndex{0U};
    };

    /**
     * @brief 单条腿的内核发力覆盖（调试面板）。
     *
     * 这些值是**直接物理量**，不是动画数据或倍率：力用 N，时间用 s，方向用 deg，
     * 制动/滑移用无量纲系数。-1 表示继续使用速度伺服或内核全局值，因此默认覆盖
     * 与未接入面板时逐位一致。
     */
    struct LabLegTuning
    {
        /** 该腿请求的总推进力，单位 N；负值 = 使用速度伺服算出的请求份额。 */
        float ForceNewtons{-1.0F};
        /** 从支撑相开始到满力的时间，单位 s；负值 = 使用内核全局前摇。 */
        float WindupSeconds{-1.0F};
        /** 离开支撑相后仍允许接触发力的收敛时间，单位 s；0 = 立即断力。 */
        float FollowThroughSeconds{0.0F};
        /** 该腿推进力绕世界 Y 轴的偏转，单位 deg。 */
        float DirectionDegrees{0.0F};
        /** 该腿的制动系数 μ_b；负值 = 使用内核全局值。 */
        float BrakeCoefficient{-1.0F};
        /** 该腿的绝对滑移门限，单位 m；负值 = 使用内核全局值。 */
        float SlipLimitMeters{-1.0F};
    };

    /**
     * @brief 单个动画片段的内核发力覆盖（调试面板）。
     *
     * 覆盖只写宿主侧调参表；动画片段、数据库与 authored 资产保持不变。每条腿
     * 独立保存参数，左/右腿的差异就是面板要观察的“发力不均”。
     */
    struct LabClipTuning
    {
        std::array<LabLegTuning, 2> Legs{};
    };

    struct Options
    {
        std::string ModelPath{};
        std::string SupplementPath{};
        bool NoSupplement{false};
        bool Headless{false};
        bool Hidden{false};
        bool Monkey{false};
        bool Steady{false};
        bool StopProbe{false};
        bool StartProbe{false};
        bool TransitionProbe{false};
        /** 奔跑探针：W 走稳 → 加 Shift 切 Run/Jog → 松 Shift 回 Walk → 松 W 回 Idle。 */
        bool SprintProbe{false};
        bool CrossfadeTransition{false};
        /** 检查模式：相机快转时冻结控制帧（默认关闭，转向保持连续）。 */
        bool CameraFreeze{false};
        /** 相机竖直跟随平滑探针：校验台阶跳变不会直接带起注视点。 */
        bool CameraFollowProbe{false};
        bool CameraSpinProbe{false};
        bool ForeAftProbe{false};
        /** Jog 后退对齐诊断。 */
        bool JogBackwardProbe{false};
        /** 全八向 Walk/Jog 滑移与速度测量。 */
        bool SpeedSlipProbe{false};
        bool ContinuousProbe{false};
        bool Native8Probe{false};
        bool OppositeProbe{false};
        /** 键盘 45° 方向序列探针：W→WA→W→WD，检查连续层没有折角/停顿/尖峰。 */
        bool Keyboard8WayProbe{false};
        /** 默认启用 8 方向连续混合；--no-continuous 回到单片段 MM。 */
        bool Continuous{true};
        bool CostProbe{false};
        bool AutoWalk{false};
        /** `--auto-strafe`：按住 A 自动侧移（横移上/下坡的 A/B 与截图用）。 */
        bool AutoStrafe{false};
        /** 可视化自动演示：按住 W+Shift 展示奔跑生命周期（内部沿用 sprint 命名）。 */
        bool AutoSprint{false};
        /** 可视化自动演示：按住 W 并以固定角速度转相机，用来看移动转向的手感。 */
        bool AutoMoveTurn{false};
        bool AutoSpin{false};
        bool AutoTurn{false};
        bool Spin{false};
        bool TurnProbe{false};
        bool MovingTurnProbe{false};
        bool ReverseProbe{false};
        bool RecordSelfTest{false};
        const char* ReplayPath{nullptr};
        // pivot 软锁仍在实验：单脚固定会与 authored Turn 的脚部轨迹对抗，大角度时拉弯膝/踝。
        bool PivotLock{false};
        bool RootMotionAssets{false};
        bool NoRootMotionTurns{false};
        /** 场景形态；--scene 覆盖，默认平地。 */
        LabScene Scene{LabScene::Flat};
        /** 是否显式传过 --scene：地形探针只在未指定时自动选 course。 */
        bool SceneSpecified{false};
        /** 地形探针：逐分区驱动角色并校验墙/障碍/楼梯/坡/高台/窄梁。 */
        bool TerrainProbe{false};
        /** 预测探针：校验 1.2 s 前向可视距离、墙面截断与贴墙滑动。 */
        bool PredictionProbe{false};
        /** 融合档地形门禁：坡面高度跟随、台阶跨越、陡坡阻挡（走的是内核位移层）。 */
        bool FusedTerrainProbe{false};
        /** 预测轨迹的一致性门禁：0.2–1.2 s 后的实际位置必须落在预测点上。 */
        bool PredictionTrackProbe{false};
        /** 宿主侧保守脚部修正：穿透抬脚 + 坡面脚掌朝向；--no-foot-grounding 关闭。 */
        bool FootGrounding{true};
        /** 身体高度按脚部需求跟随时序（下台阶预判下探）；--no-foot-body-follow 关闭。 */
        bool FootBodyFollow{true};
        /** 融合位移层：默认开启；\c --mode internal-reference-animation 由分发层关掉。 */
        bool ContactLocomotion{true};
        /** \c --no-contact-gating：让所有接触（含未知支撑）承担推进，仅用于 A/B。 */
        bool ContactGating{true};
        /** \c --no-material-friction：关掉地形 μ 差异，只保留几何。 */
        bool MaterialFriction{true};
        /** \c --slip-governor：打开防滑调速器（实验项，默认关闭）。 */
        bool SlipGovernor{false};
        /** \c --foot-lock：融合档打开运行时脚锁（默认关闭，对比滑移读数用）。 */
        bool FootLock{false};
        /** \c --secondary-foot-lock：打开显示层双支撑副脚锚点（默认关闭，A/B 用）。 */
        bool SecondaryFootLock{false};
        /** \c --no-turn-pivot：关闭移动相机转向的支撑脚 pivot 锁（A/B 用）。 */
        bool TurnPivot{true};
        /** \c --contact-impulse：用预处理踝线速度做逐腿接触冲量，不设速度上限。 */
        bool ContactImpulse{false};
        /** 命令行是否显式给过 \c --contact / \c --no-contact；子集默认值据此让位。 */
        bool ContactExplicit{false};
        /** A/B：逐探针写入 -FootModelVelocity 作为表面速度。 */
        bool PerFootSurfaceVelocity{true};
        /** 融合档的身体地面跟随（坡面 / 台阶）；`--no-ground-follow` 退回胶囊球面定高。 */
        bool GroundFollow{true};
        /**
         * @brief 接地时把法向速度做成支撑冲量（沿支撑面法线），`--vertical-snap` 退回只清 `v_z`。
         *
         * 下坡 / 平地：冲量口径保留切向动量（下坡 32° 实测行程 5.18 → 5.96 m），落地入射动量进
         * 诊断账本；上坡：仍走旧口径——抬升那截势能由运动学吸附提供，纯投影会把上坡速度压到
         * 平地的 54–83%（驱动/摩擦预算里没有"抬升功"这一项）。
         */
        bool SupportImpulse{true};
        /** 逐 tick 打印接触、牵引、滑移读数。 */
        bool TraceContact{false};
        /** 逐 tick 打印协同层对账（残差/偏移/高度请求）。 */
        bool TraceCoupling{false};
        /** 每 120 tick 打印分段耗时（微秒/次）。 */
        bool TraceTiming{false};
        /** 逐 tick 打印 Motion Matching 状态。 */
        bool TraceMm{false};
        /** 融合位移探针：接地门控 + 地形摩擦 + 滑步门禁。 */
        bool ContactProbe{false};
        /** 方向性融合位移探针：逐方向比较支撑脚滑移与姿态抖动。 */
        bool DirectionProbe{false};
        /** 反向输入的急停 A/B：关闭后新方向推进会立刻抵消制动。 */
        bool ReverseBrake{true};
        /** 反向急停探针：A 走稳 → D，检查制动期间不产生新方向速度。 */
        bool QuickStopProbe{false};
        /** 变向预测探针：WASD 直线换向 vs 按住方向转视角的圆弧预测。 */
        bool DirectionPredictionProbe{false};
        /** 输入缓冲探针：WA→S 的松键噪声、土狼时间与 A→D 的直切过渡。 */
        bool InputBufferProbe{false};
        /** 快速 A/D 蠕动探针：方向切换快于步态周期时身体不应有净位移。 */
        bool JitterProbe{false};
        /** Idle 起步门禁：Enter 蓄力期身体位移、片段推进与 Enter→Loop 交接。 */
        bool EnterProbe{false};
        /** 只用移动键换向的制动门禁：峰值减速度、急停与反向防滑。 */
        bool KeyBrakeProbe{false};
        /** 按住方向转视角的制动/转向门禁：身体速度跟随、支撑脚滑移与 Lean 混合。 */
        bool CameraTurnProbe{false};
        /** 制动收尾的腿部门禁：显示姿态关节加速度、种植脚速度与副脚锚点拉伸。 */
        bool BrakeFootProbe{false};
        /** 侧移奔跑的发力对齐门禁：加速必须落在主发力脚的支撑相。 */
        bool SideDriveProbe{false};
        /** 奔跑中换向门禁：W↔WA↔WD 必须逐步转向，不能先停到 Idle。 */
        bool RunSteerProbe{false};
        /** 片段切换硬切门禁：切换那一 tick 必须有活动过渡。 */
        bool HardCutProbe{false};
        /** 零脚滑（非物理）：运动循环里把身体水平速度锁到支撑脚步幅。 */
        bool StrideLockedVelocity{false};
        /** 绘制脚底/目标/坡面法线。 */
        bool DrawFootGrounding{false};
        /** 用录制逐 tick 驱动视觉循环（可截图/录像），用于复现报告里的画面。 */
        bool ReplayVisual{false};
        /** 逐 tick 打印两脚的接地量（净空/抬脚/静止位移/相位/根偏移）：接地问题的现场数据。 */
        bool TraceGround{false};
        /** 单片段展示：真实 UAL 模型/动画，逐条播放并自动移动。 */
        bool ClipShowcase{false};
        std::uint32_t ClipShowcaseIndex{0U};
        bool ClipIndexSpecified{false};
        std::string ClipName{};
        /** 设计师发力配置文件；nullptr 使用默认 Demo/Assets/Config/MotionForceConfig.toml。 */
        const char* ForceConfigPath{nullptr};
        /** 调试：固定控制帧偏航，便于从侧面看楼梯脚部。 */
        float FixedControlYaw{0.0F};
        bool FixedControlYawSet{false};
        /** 原生 8 向 Walk 默认进入搜索；--no-diagonal 可回退 4 cardinal A/B。 */
        bool DiagonalClips{true};
        bool DrawTrajectory{true};
        /** 启动时显示调试面板；--no-debug-ui / --debug-ui 显式覆盖。 */
        bool DebugUi{true};
        bool DebugUiExplicit{false};
        /** 启动页签：0 选项、1 动画、2 性能、3 物理与脚部；--debug-page 覆盖。 */
        int32_t DebugPageIndex{0};
        bool DebugPageExplicit{false};
        /** 启动语言：false 中文、true 英文；--debug-language 覆盖。 */
        bool DebugLanguageEnglish{true};
        bool DebugLanguageExplicit{false};
        /** 启动时收起面板（验证展开/收回与折叠标题）。 */
        bool DebugUiCollapsed{false};
        std::uint32_t Seed{1U};
        int32_t FrameLimit{0};
        float FixedDeltaSeconds{1.0F / 60.0F};
        /** 起始水平位置；测试地形分区靠这个直接落位检查。 */
        Math::Vec3 Spawn{0.0F, 0.0F, 0.0F};
        /** 移动转向速率覆盖；0 表示用 LabMoveConfig 的默认分档。 */
        float MoveTurnRate{0.0F};
        float FastTurnRate{0.0F};
        /** 起始轨道相机；与 --cam-yaw / --cam-pitch / --cam-distance 同名同义。 */
        float CameraYaw{3.0F};
        float CameraPitch{0.28F};
        float CameraDistance{5.5F};
        const char* ScreenshotPath{nullptr};
    };

    /** 奔跑/冲刺动画阶段：Enter 一次性起跑、Loop 循环、Exit 一次性收跑。 */
    enum class LabSprintPhase : std::uint8_t
    {
        None = 0U,
        Enter = 1U,
        Loop = 2U,
        Exit = 3U,
    };

    /**
     * @brief 奔跑/冲刺片段的资产/数据库解析结果；加载时填一次，Tick 只读。
     *
     * 优先 Run_*（Run_Start/Run_Loop/Run_Stop），其次 UAL 的 8 向 Jog 循环。
     * Run/Jog 的起止片段若存在就播放；UAL 只有 Jog 循环、没有 Run 起止，因此
     * 使用循环 + 加速斜坡。Sprint 动画不再进入 Lab 的数据库/播放路径。
     */
    struct LabSprintProfile
    {
        bool Enabled{false};
        /** 查询用步态标签：Run / Jog；one-shot 用 Enter/Exit 标签。 */
        std::uint32_t GaitTag{Anim::ToMask(Anim::ClipTag::Run)};
        std::uint32_t EnterTag{Anim::ToMask(Anim::ClipTag::RunEnter)};
        std::uint32_t ExitTag{Anim::ToMask(Anim::ClipTag::RunExit)};
        /** Run/Jog 资产提供起止片段时自动播放。 */
        bool PlayOneShots{false};
        /** 进入 one-shot 的最大水平速度；Run 允许从 Walk 直接起跑。 */
        float EnterMaxEntrySpeedMps{0.35F};
        /**
         * @brief 允许播 authored Enter 的最小“输入前向分量”，wish·bodyForward。
         *
         * 只有 W / W+A / W+D 这类向前起跑有对应片段；纯侧移（A/D）与后退（S、
         * A+S、D+S）没有 authored 版本，应该直接从 8 向循环起步。0.55 ≈ 57°，
         * 让 45° 的对角起跑通过、90° 侧移与后退被排除。
         */
        float EnterMinForwardCosine{0.55F};
        std::int32_t EnterClip{-1};
        std::int32_t LoopClip{-1};
        std::int32_t ExitClip{-1};
        /**
         * 循环步态的 authoring 速度。
         *
         * InPlace 片段取数据库的步幅估计；RM 片段在 PrepareSprintDatabaseForRootMotion
         * 中改写为 2.8 m/s，避免使用与原地步幅不匹配的 RM 根速度。
         */
        float LoopSpeedMps{2.8F};
        float EnterSeconds{0.0F};
        /** 进入片段开头的蓄力时长：双脚在地、身体不移动。 */
        float EnterWindupSeconds{0.20F};
        float ExitSeconds{0.0F};
        /**
         * @brief 收跑步态的有效时长。
         *
         * Run/Jog 的 Run_Stop/Run_Exit 若存在按整段播放；没有 authored Stop 时
         * 直接减速交给 Walk/Idle。
         */
        float StopSeconds{0.0F};

        [[nodiscard]] bool HasEnter() const noexcept { return Enabled && (EnterClip >= 0); }

        [[nodiscard]] bool HasExit() const noexcept { return Enabled && (ExitClip >= 0) && (StopSeconds > 0.0F); }
    };

    /** 奔跑/冲刺运行状态：意图、阶段与阶段进入时的速度。 */
    struct LabSprintState
    {
        /** Shift + 任意移动输入；决定速度目标与是否请求 Run（Sprint 回退）。 */
        bool Intent{false};
        LabSprintPhase Phase{LabSprintPhase::None};
        /** 上一 tick 的阶段；MM 在变化沿上取消过渡并立即搜索。 */
        LabSprintPhase PreviousPhase{LabSprintPhase::None};
        /** 阶段时钟；以实际片段时间为准，搜索滞后时做兜底。 */
        float PhaseSeconds{0.0F};
        /** 本轮起步是否已经播过 Enter；输入顺序容错用它判断能否补播。 */
        bool EnterPlayed{false};
        /** 进入 Enter 时的水平速度，用来把加速斜坡对齐片段时长。 */
        float EntrySpeedMps{0.0F};
        /** 进入 Exit 时的水平速度，用来把制动斜坡对齐 StopSeconds。 */
        float ExitSpeedMps{0.0F};
        /** 因低速退回 Walk 后，阻止 Shift 立即把 Phase 重新拉回 Run。 */
        bool LowSpeedExit{false};
        /** 本轮奔跑曾达到过退出阈值；避免起步加速斜坡被误判成低速收跑。 */
        bool ReachedRunSpeed{false};
        /** 急转制动期间临时退出 Run，播 Walk 的支撑相来产生制动接触。 */
        bool BrakeWalk{false};
        /** 上一 tick 的 BrakeWalk；边沿上取消过渡并立即搜索 Walk。 */
        bool PreviousBrakeWalk{false};
        /** 本轮 Run 已经建立速度；松键后仍让触地脚按 μ_b 制动到低速。 */
        bool RunBraking{false};
        /** Run 松键后的主动制动保持时间；避免走进 Walk 后仍套用跑步制动。 */
        float RunBrakeSeconds{0.0F};
        /**
         * @brief 快速转向把速度压到 Walk 档以下时的免退 Run 宽限（秒）。
         *
         * WA→D 这类 135° 切向里接触摩擦只给得出有限的横向冲量，速度会瞬间掉到
         * 0.3 m/s 以下；若照常执行“低速退 Run”，显示姿态会在转体中途闪一帧 Walk
         * （玩家看到的“动画跳变”）。快速转向有自身上限（135° / 2.5 rad/s ≈ 0.94 s），
         * 宽限期过了仍低速就照常退。
         */
        float FastTurnGraceSeconds{0.0F};

        [[nodiscard]] bool Active() const noexcept { return Phase != LabSprintPhase::None; }
    };

    /** 资产片段在 Lab 内的分类缓存：避免每 tick 在片段名上做子串搜索。 */
    struct LabClipMeta
    {
        /** Turn 片段的控制器角速度（rad/s）；非 Turn 片段无意义。 */
        float TurnRateRadPerSec{8.0F};
        bool TurnClip{false};
    };

    struct LabAnimationSet
    {
        int32_t Idle{-1};
        /** Run_* 优先；UAL 没有 Run 时回退 Jog 循环。 */
        int32_t RunLoop{-1};
        int32_t RunEnter{-1};
        int32_t RunExit{-1};
        int32_t JogLoop{-1};
        int32_t JogEnter{-1};
        int32_t JogExit{-1};
    };

    struct LabMoveConfig
    {
        float MaxSpeedMps{1.1F};
        /**
         * @brief 八向 Walk/Run 片段各自的 authoring 速度，顺序与连续层方向表一致：
         *        前、前左、左、后左、后、后右、右、前右。
         *
         * 移动目标速度按输入方向在这张表里插值；侧移步幅比正向短，不能用同一个 1.1 m/s。
         * 0 表示缺失，回退 @c MaxSpeedMps / @c Sprint.LoopSpeedMps。
         */
        std::array<float, 8> WalkSpeeds{};
        std::array<float, 8> RunSpeeds{};
        /** 奔跑/冲刺片段与 authoring 速度；Enabled=false 时 Shift 退化为普通步行。 */
        LabSprintProfile Sprint{};
        /** Run/Jog one-shot 的强制调试开关；正常情况下 profile.PlayOneShots 自动决定。 */
        bool UseSprintOneShots{false};
        /** 进入 Loop 或缺少 Enter 时的追赶加速度。 */
        float SprintAccelerationMps2{10.0F};
        /** 奔跑中速度跌到该值以下时退回 Walk，避免 Jog 在 0.2× 下长时间摆腿。 */
        float SprintExitSpeedMps{0.80F};
        /** 达到该速度后才认为本轮 Run 已建立；起步斜坡不会触发低速退出。 */
        float SprintCruiseSpeedMps{1.00F};
        /** 退回 Walk 后，速度重新达到该值才恢复 Run。 */
        float SprintReenterSpeedMps{0.50F};
        /**
         * @brief 起步窗口，单位 s：这段窗口内补按到前向输入仍可补播 Enter。
         *
         * 玩家按 Shift+A 再按 W、或 Shift 晚一拍都是常态；窗口让输入顺序不影响
         * 起跑表现（“土狼时间”）。
         */
        float SprintEnterGraceSeconds{0.20F};
        /**
         * @brief 松 Shift 后从奔跑速度回落到 Walk 的目标减速度。
         *
         * 融合档里真正的减速由接触预算给出（μ_b·N/m ≈ 7 m/s²；实测 5.5 → 1.3 用
         * 0.72 s）。请求速度掉得比腿能兑现的速度快时，支撑脚会被地面拖着滑。取
         * 8 m/s² 与步行的 `DecelerationMps2` 同量级：融合档由接触封顶，纯动画子集
         * 也不会出现“奔跑转行走一帧落回步行档”的双标准。
         */
        float SprintDecelerationMps2{8.0F};
        /**
         * @brief 奔跑/冲刺中速度转向与身体跟随共用的角速度上限。
         *
         * Run/Sprint 只锁前向姿态；WASD 改变方向时速度按这段角速度画弧，身体跟随同一方向。
         * 旧实现身体按 6 rad/s 转、速度按 2.5 rad/s 转，两者夹角越大脚在地面扫得越厉害。
         */
        /** Run 转向的基础角速度下限；高速时由 RunTurnRadius 继续上调。 */
        float SprintTurnRateRadPerSec{4.0F};
        /** Run 的目标转弯半径；角速度 = speed / radius，再钳到上下限。 */
        float RunTurnRadiusMeters{0.35F};
        /** 高速 Run 的角速度上限，避免 8 向动画瞬间翻转。 */
        float RunMaxTurnRateRadPerSec{9.0F};
        float AccelerationMps2{6.0F};
        float DecelerationMps2{8.0F};
        /** 反向输入（>90°）的急停保持时间，单位 s；0 关闭。 */
        float ReverseBrakeSeconds{0.10F};
        /**
         * @brief 奔跑中反向（>90°）的急停保持时间，单位 s。
         *
         * 2.8 m/s 的旧动量比走路大，但用走路的 0.10 s 会把身体压到 0.2–0.4 m/s，
         * Jog 进入低速摆腿、支撑相迟迟不出现，收跑后要等半秒才重新加速。奔跑只
         * 刹掉约 0.05 s，保留足够速度让支撑脚继续换步，恢复明显更短。
         */
        float SprintBrakeSeconds{0.30F};
        /**
         * @brief 奔跑中 60°–180° 急转的制动保持时间，单位 s。
         *
         * W 跑起来后按 A/D 是 90° 切向；不制动时旧前向动量会继续把身体带出去，
         * 形成明显侧滑。这里用一次短促的急停把旧速度刹掉，再让新方向加速。
         * 纯反向（>101°）仍走更短的 SprintBrakeSeconds，避免 180° 来回时过度停顿。
         */
        float SprintTurnBrakeSeconds{0.30F};
        /**
         * @brief 奔跑急转的制动阈值：新 wish 与旧 wish 点积低于它才起短急停。
         *
         * 90°–135° 的切向保留 0.30 s 短急停：动画侧在输入变化的当帧就切到新方向
         * （连续方向层的 SnapAngleRadians 直切 + inertialization），但身体动量仍由
         * **腿部制动**吃掉——制动段里腿在贴地减速、新方向的腿同时在发力，两者叠加；
         * 不能因为动画换了就取消制动（否则旧动量把身体带出大弧线，支撑脚被横拖）。
         */
        float SprintTurnBrakeCosine{0.50F};
        /**
         * @brief 反向判定：新 wish 与上一 tick wish 的点积低于它才按“反向”处理。
         *
         * -0.80 ≈ 143°：WA→D（135°）这种切向要落到 SprintTurnBrake 分支（0.30 s
         * 制动 + BrakeWalk 的 Walk 支撑相），旧值 -0.2（101°）把它误判成反向，
         * 只走 0.10 s 反向急停、不置 BrakeWalk——制动窗口里几乎没有接触冲量，
         * 玩家看到的就是“完全没有制动效果、脚在滑”。
         */
        float ReverseBrakeCosine{-0.80F};
        /** 急停保持段的减速度，单位 m/s²；高于行走减速，保证“后摇”短。 */
        float BrakeDecelerationMps2{14.0F};
        /**
         * @brief 收油减速时 Walk 的播放率上限（1.07 × 3.2 ≈ 3.4 m/s）。
         *
         * Walk 的 authored 只有 1.07 m/s，1.5× 上限只能到 1.6 m/s；奔跑减速时
         * 支撑脚被身体拖着滑 3–4 m/s。播放率跟身体速度让鞋底行程等于身体位移，
         * 上限 3.2× 是姿态门禁（单帧关节步长 0.22 m）允许的最大值。
         */
        float TransitionWalkMaxPlayback{2.45F};
        /**
         * @brief 腿部能提供的峰值横向牵引加速度，单位 m/s²（≈ μ_b·g）。
         *
         * 入弯刹车的速度上限是它的反解：v <= a_turn / ω。只在身体真的跟不上控制帧
         * （差角持续）时才生效——正常奔跑转视角由 @ref TurnDirectionTractionMps2 的
         * 转速上限表达，不掉速。8 m/s² 是触地脚的横向摩擦量级，超过它一定滑。
         */
        float TurnTractionMps2{8.0F};
        /** 相机转向刹速的下限，单位 m/s；低于它不再继续压速度。 */
        float TurnMinSpeedMps{0.60F};
        /** Turn-in-Place 混合的角速度死区与满权重角速度，单位 rad/s。 */
        float TurnBlendStartRateRadPerSec{0.45F};
        float TurnBlendFullRateRadPerSec{2.40F};
        /** Turn-in-Place 混合要求的最小水平速度与前向输入。 */
        float TurnBlendMinSpeedMps{1.80F};
        float TurnBlendMinForwardInput{0.50F};
        /**
         * @brief 主动通道之外允许的腿部制动系数 μ_b（0 = 关闭）。
         *
         * 换向时主动推进只能沿“合速度误差”方向发力，吃掉旧动量的分量有限；
         * μ_b 按法向载荷在反方向补一份强制冲量，才是急停/入弯需要的制动力。
         */
        float LegBrakeCoefficient{0.70F};
        /** 触发腿部制动的速度方向误差，单位 rad；低于它只走主动通道。 */
        float LegBrakeAngleRad{0.35F};
        /**
         * @brief 转向的等效横向牵引预算，单位 m/s²；控制帧、身体、方向层共用。
         *
         * 三层每秒最多转 `该值 / 当前速度` rad。取接触实际能提供的量级：跑步支撑相
         * 占空比 12–14%、μ≈1.2，平均横向加速度 ~1.5 m/s²，支撑相峰值约 3–4 m/s²；
         * 取 3.5 → 5 m/s 下 0.7 rad/s，90° 约 2.2 s。想要更快的转向必须靠刹车降速
         * （物理上唯一的动能转移途径），把值调高就等于绕开接触预算（“浮空转向”）。
         */
        float TurnDirectionTractionMps2{3.5F};
        /**
         * @brief 低速转向的最小转弯半径，单位 m。
         *
         * Walk / 制动段的支撑相长（55–70%），身体每转 1 rad/s，鞋底就以"脚到髋的
         * 横向偏移 × ω"在世界里扫。接触预算 3.5/v 在 1 m/s 下给 3.27 rad/s、半径
         * 只有 0.33 m（像原地打转）；按最小半径再压一档，走路既转得动，也留得住
         * 承重脚。
         */
        float MinTurnRadiusMeters{0.60F};
        /**
         * @brief 相机转向时身体/控制帧/方向层的目标转速，单位 rad/s。
         *
         * Jog 的接触预算只有 0.64 rad/s（5.5 m/s），照它转要绕 8.6 m 半径的大圈。
         * 相机转向不改速度，改用 Lean 前导把身体快速拧向视角：身体按这个转速转，
         * 速度方向由接触冲量按支撑相逐步追（产生身体领先速度的倾角，正是 Lean 的
         * 观感），再用支撑脚 pivot 把鞋底按住。想更快/更慢调这个值。
         */
        float RunCameraTurnRateRadPerSec{2.5F};
        /**
         * @brief 步幅速度锁的加速度上限，单位 m/s²。
         *
         * 锁直接把身体速度写成支撑脚步幅，换脚/换相时步幅方向会跳 0.3–0.5 rad；
         * 不限速就是一帧 0.22 m 的横向瞬移（探针的支撑脚横向速度 13 m/s）。按
         * 这个上限逐 tick 追赶，方向变化仍有 ~5 rad/s，足够跟上 2.5 rad/s 的 Lean。
         */
        float StrideLockAccelerationMps2{30.0F};

        /**
         * @brief 数字方向在“松键”过渡后要稳定多久才被采纳（去抖），单位 s。
         *
         * WA→S 常先松开 A（原始方向短暂变成 W），或全松一帧再按 S；不足该时长的
         * 中间方向不进入移动/动画，玩家按住的新方向仍会正常生效。
         */
        float InputSettleSeconds{0.04F};
        /** 所有方向键松开后继续沿用上一条干净方向的土狼时间，单位 s。 */
        float InputReleaseGraceSeconds{0.10F};
        /**
         * @brief 内核速度伺服的比例响应时间，单位 s；0 表示“一 tick 追平”（bang-bang）。
         *
         * 比例项让推力在目标速度附近衰减，避免接触摩擦叠加后的 2 tick 极限环（侧移实测
         * 身体速度 0.55↔0.62 m/s 每帧交替）。材质摩擦 A/B 需要步进力请求，探针把它设 0。
         */
        float VelocityResponseSeconds{0.18F};
        float RadiusMeters{0.30F};
        float HeightMeters{1.70F};
        float StepHeightMeters{0.30F};
        /**
         * @brief 可行走坡度的余弦上限，默认 cos(45°)，与内核 MaxSlopeCosRaw 同口径。
         *
         * 陡于它的上坡按墙处理：水平位移回退，角色停在坡脚。否则地面吸附会把角色
         * 沿任意陡的坡面抬上去，45° 以上的测试肢形同虚设。
         */
        float MaxWalkableSlopeCos{0.70710678F};
        /**
         * 单 tick 允许的下降量上限（米/秒 × dt 的等价形式）。
         *
         * 台沿/台阶下落时地面射线会命中低得多的表面：旧实现只要命中点低于"脚底 + 台阶高"
         * 就直接把 Position.y 赋成命中点，1.2 m 高的平台一步踩空会被瞬间吸到地面
         * （表现为一次瞬移，脚锁与重基同时失效）。这里把下落改成限速下降。
         */
        float MaxFallSpeedMps{6.0F};
        /** 移动中小角度修正的朝向跟随速率；低于站立 Turn 片段/回退的 8 rad/s，给脚留出换步时间。 */
        float MovingTurnRateRadPerSec{2.5F};
        /**
         * @brief MM 前向预测的速度方向转向角速度，单位 rad/s。
         *
         * 预测不再把瞬时的身体 YawRate 外推整个 1.2 s（相机快甩时会画成回环），也
         * 不再让 WASD 直接换向瞬间跳到 wish（蓝线看似原地折 90°）。所有换向都从当前
         * 速度方向朝**当前 wish** 以该角速度收敛；相机持续转动时每 tick 重建，蓝线
         * 跟随但不会超前循环。
         */
        float PredictionTurnRateRadPerSec{2.5F};
        /**
         * @brief 预测跟踪速度转向的前瞻增益，单位 1/s。
         *
         * 速度方向朝身体朝向收敛的角速度约等于“身体领先速度的角度 × 该增益”
         * （0.22 rad 差角 ≈ 0.44 rad/s）。低通后的实际转速在转向刚开始时还接近 0，
         * 用差角补上前瞻，预测才不会在 1.2 s 后少拐 0.4 rad。
         */
        float PredictionLeadRatePerRadian{2.0F};
        /**
         * @brief 移动中大角度转身的朝向跟随速率（rad/s）。
         *
         * 单一 2.5 rad/s 下单按 W 甩视角 180° 要 1.26 s，手感是“转不动”。这里按朝向误差
         * 分两档：小误差仍走 @c MovingTurnRateRadPerSec（相机微动不会晃），大误差走这个档位，
         * 与输入层的快速转身档 6 rad/s 对齐；动画侧由 8 向连续层、inertialization、
         * 步频加成与上身先导负责过渡，见 @c MovingTurnCadenceGain / @c MovingTurnUpperBodyLeadRad。
         */
        float FastMovingTurnRateRadPerSec{6.0F};
        /** 朝向误差超过该值（rad）开始提速；0.35 rad ≈ 20°。 */
        float FastTurnStartRad{0.35F};
        /** 朝向误差达到该值（rad）用满速；1.05 rad ≈ 60°。 */
        float FastTurnFullRad{1.05F};
        /**
         * @brief 快速转身时的播放速率加成上限（1 + gain）。
         *
         * 转身时步频加快、支撑相变短：同样的身体角速度需要更频繁地换脚，脚被身体拖着
         * 扫过地面的距离随之减少。只调播放率，不改进位移（位移仍由输入速度积分）。
         */
        float MovingTurnCadenceGain{0.25F};
        /** 转身时上身先导的最大偏航（rad）：移动转身与站立等待 Turn 片段期间，头胸先朝目标方向。 */
        float MovingTurnUpperBodyLeadRad{0.2617994F};
        /**
         * @brief 相机角速度超过该值（rad/s）才冻结控制帧。
         *
         * 冻结是“相机比角色转得还快”时的检查模式：角色保持走向，相机绕角色观察。
         * 旧实现写死 3 rad/s，而鼠标转 180° 的常用速度就在 3 rad/s 附近，正常转视角会
         * 一直触发冻结，角色看起来“不跟着转”。现在按角色能力给：默认
         * @c FastMovingTurnRateRadPerSec 的 1.2 倍，由 @ref MakeMoveConfig 计算。
         */
        float ControlFreezeRateRadPerSec{7.2F};
        /** 相机快速旋转时冻结控制帧（检查模式，--camera-freeze）；默认关闭，转向连续。 */
        bool FreezeControlWhileCameraSpins{false};
        /**
         * @brief 控制帧跟随视角的角速度也按腿部牵引限速（仅融合档）。
         *
         * 只限身体不限控制帧时，控制帧会跑在身体前面：wish 与身体的夹角越来越大，
         * 8 向混合会先切成侧向跑，与“按住 W”矛盾。两者用同一个上限，输入方向
         * 始终贴着身体，转向靠速度方向与 Lean 混合表达。
         */
        bool LimitControlTurnByLegs{false};
        /** --fixed-control-yaw 调试覆盖；Set 为 false 时控制帧正常跟随视角。 */
        float FixedControlYaw{0.0F};
        bool FixedControlYawSet{false};

        /** --rm：位置由 RM 片段的 RootDelta 驱动，StepMovement 不再按输入速度积分。 */
        bool RootMotionDriven{false};
        /** 宿主侧保守脚部修正；默认开启，平地无穿透时不做任何 IK。 */
        bool EnableFootGrounding{true};
        /** 身体高度按脚部需求跟随（脚部软吸附 + 下台阶预判）；A/B 开关。 */
        bool RootFootDemand{true};
        /** 反向输入急停（A→D 等 >90° 换向先制动再加速）；探针可 A/B。 */
        bool ReverseBrake{true};
    };

    /**
     * @brief 输入层的唯一产物：内核 `MotionIntent`（规范 §11 L2）。
     *
     * 领域约定：`DesiredDirX/Y` 是**内核系**（X/Y 水平、Z 上）的单位方向，与 Lab 的
     * 模型系 (X, Z) 对应；`DesiredSpeedMps` 是本 tick 的请求速率。移动/制动标志是
     * 宿主状态（内核意图没有这两个字段），因此随结构一起放在 `LabMoveState` 里。
     */
    struct LabIntent
    {
        Locomotion::MotionIntent Motion{};
        bool WantsMove{false};
        bool Braking{false};

        /** @return 模型系的世界期望方向（Y 分量恒为 0）。 */
        [[nodiscard]] Math::Vec3 WishDirection() const noexcept
        {
            return Math::Vec3{static_cast<float>(Motion.DesiredDirX), 0.0F, static_cast<float>(Motion.DesiredDirY)};
        }
    };

    /** @brief 移动状态权威快照：身体速度与当前支撑脚，不读输入目标速度。 */
    struct LabMovementAuthority
    {
        Math::Vec3 BodyVelocity{0.0F, 0.0F, 0.0F};
        bool HasSupport{false};
        std::uint32_t SupportFoot{0xFFFFFFFFU};
        float ContactSeconds{0.0F};
        Math::Vec3 SupportModelVelocity{0.0F, 0.0F, 0.0F};
    };

    struct LabMoveState
    {
        Math::Vec3 Position{0.0F, 0.0F, 0.0F};
        /** 起跑蓄力：动画查询保持冲刺目标，但内核不施加推进。 */
        bool WindupHold{false};
        Math::Vec3 Velocity{0.0F, 0.0F, 0.0F};
        float Yaw{0.0F};
        /**
         * 相机相对控制帧的偏航：以角色可转速率跟随视角。
         *
         * 相机本体仍可自由绕角色旋转；WASD 与朝向使用这个控制帧，因此鼠标甩得再快，
         * 移动方向也不会瞬间翻 180°，身体/速度/查询始终在角色能力范围内变化。
         */
        float ControlYaw{0.0F};
        bool ControlValid{false};
        /** 相机快速旋转后的短暂冻结计时；冻结期间控制帧不追视角，角色保持走向。 */
        float ControlFreezeTimer{0.0F};
        float LastViewYaw{0.0F};
        /** 本 tick 视角的瞬时角速度，rad/s；相机转向的“需求角速度”从这里来。 */
        float ViewYawRate{0.0F};
        /** 本 tick 的视角偏航（控制帧/身体要追的目标），弧度。 */
        float ViewYaw{0.0F};
        /**
         * @brief 本 tick 控制帧的实际角速度，单位 rad/s。
         *
         * 控制帧已经按腿部牵引限速（@c TurnDirectionTractionMps2 ），因此它才是
         * 角色真正被要求转多快：相机甩得再快，输入方向也不会超过身体能力。
         * 入弯刹车用它而不是原始视角角速度，否则奔跑中任何快速转视角都会把身体压到
         * 走路档，Turn-in-Place 的 Lean 与支撑脚 pivot 也就永远不生效。
         */
        float ControlYawRate{0.0F};
        /**
         * @brief 身体**水平速度方向**的低通角速度，单位 rad/s。
         *
         * 跑步的转向冲量只在支撑相出现（占空比 12–14%），速度方向是脉冲式地转过去
         * 的：身体朝向可以按 a_turn/v 转 0.64 rad/s，速度方向的平均转速只有 ~0.2。
         * MM 的前向预测必须按这条**实际**转速外推，否则青色轨迹会比身体真正走的
         * 路多拐 0.4 rad（实测 1.2 s 后偏 2.16 m），搜索也会按转不过去的弧选片段。
         */
        float VelocityYawRate{0.0F};
        /** @brief 上一次采样的速度偏航与有效性，供 @ref VelocityYawRate 差分。 */
        float LastVelocityYaw{0.0F};
        bool VelocityYawValid{false};
        /**
         * @brief 本 tick 相机转向允许的最大身体速度，单位 m/s；0 表示不限。
         *
         * = a_turn / max(|需求角速度|, ε)：相机转得越快，角色越要先刹车，
         * 之后才能在可用牵引内把速度方向转过去。内核在步幅权威之后按它收速度。
         */
        float TurnSpeedLimitMps{0.0F};
        /**
         * @brief 入弯刹车的释放滞后，单位 s。
         *
         * 速度被刹到低于 a_turn/ω 的下限后，限速条件会自己失效；如果播放率随之
         * 在“距离匹配”和“authored 1×”之间逐帧来回切，腿会一时慢一时快，看起来
         * 就是抖一下。刹车状态用 0.25 s 滞后保持，等速度恢复或转向结束后才退出。
         */
        float TurnBrakeSeconds{0.0F};
        /**
         * @brief 急停保持段结束后的释放窗口，单位 s。
         *
         * 侧移的门控要覆盖“刚刹停、正在反向起跑”这一段：此时速度可能已经接近
         * 目标，按速度/需求角速度判据都不会触发，但动画还在过渡，副腿仍可能
         * 承担推进。
         */
        float BrakeReleaseSeconds{0.0F};
        /**
         * @brief 意图步幅速度（m/s），按输入与加减速包络独立积分；不读身体速度。
         *
         * 它决定**动画的步频**（播放率 = GaitSpeed / 片段标定速度）与内核的请求加速度，
         * 但身体实际速度由“发力 − 阻力 − 打滑”决定（§8.3 / §9.4）。地形摩擦不足或阻力
         * 过大时身体跟不上动画，脚在地面上真实滑动，由 §13.6 的比值如实测出。
         */
        float GaitSpeed{0.0F};
        /** 本 tick 的目标步幅速度（受档位/冲刺限制），用于前摇估计；GaitSpeed 是它的斜坡。 */
        float GaitTarget{0.0F};
        /**
         * @brief 本 tick 请求速度的斜坡速率，单位 m/s²。
         *
         * 内核把“期望速度差 ÷ dt”夹到这个值以内。它必须跟随当前档位（冲刺 Enter/Exit
         * 的斜坡由片段时长反算），不能固定用走路的 6/8 m/s²：否则冲刺的加速与制动都被
         * 截掉，片段时长与位移脱节。
         */
        float RequestRateMps2{0.0F};
        /** 模拟量输入（forward, right）；游戏手柄左摇杆或连续方向探针使用。 */
        glm::vec2 AnalogInput{};
        bool AnalogValid{false};
        /** 上一 tick 是否有移动输入；用于在按下 WASD 的沿上立即请求一次搜索。 */
        bool PreviousMoveInput{false};
        /** 奔跑/冲刺意图与阶段；片段选择和速度曲线都从这里读取。 */
        LabSprintState Sprint{};
        /** 停止输入后已经把 Walk→Idle 的搜索请求发出去，避免每 tick 重复取消过渡。 */
        bool StopRequested{false};
        /**
         * @brief 实际水平位移持续低于指令位移的累计时间。
         *
         * 移动壳的三角形侧墙、盒体转角或未建模在预测里的障碍都可能让角色被挡住，
         * 但预测轨迹仍然显示为“可走”。只看预测会把动画留在 Walk，表现为撞墙原地踏步。
         * 用真实位移兜底：累计超过 0.10 s 就进入 Blocked，查询只允许 Idle。
         */
        float BlockedSeconds{0.0F};
        /**
         * @brief 方向大幅改变后的 Blocked 宽限时间，单位 s。
         *
         * 90°/180° 换向时身体还带着旧方向动量，沿新 wish 的位移会短暂很小；这不是
         * 撞墙。宽限期内不累计 Blocked，避免查询被误切到 Idle 动画。
         */
        float BlockGraceSeconds{0.0F};
        bool Blocked{false};
        /** 本 tick 的 Blocked 变化沿；TickMotionMatching 用它立即取消过渡并搜索。 */
        bool BlockStarted{false};
        bool BlockReleased{false};
        /** 输入意图速度（方向 × 目标步幅），不含加减速斜坡；查询/预测读它。 */
        Math::Vec3 DesiredVelocity{0.0F, 0.0F, 0.0F};
        /**
         * @brief 本 tick 实际交给位移层的请求速度，含冲刺转向与加减速斜坡。
         *
         * 内核把支撑脚的表面速度设成它（摩擦作用在真实步幅上），移动壳也按它积分。
         * 与 @c DesiredVelocity 分开：预测要看“玩家想去哪”，摩擦要看“这一 tick 想走多快”。
         */
        Math::Vec3 RequestedVelocity{0.0F, 0.0F, 0.0F};
        /** 上一 tick RM 的根位移速度（m/s）；0 表示当前片段无根运动。 */
        float RootDistanceMps{0.0F};
        bool RootDistanceValid{false};
        /** 本 tick 是否走 Walk 1×（RM 前向/后退）。 */
        bool WalkOneX{false};
        /** 输入意图（内核 MotionIntent + 宿主移动/制动标志）；不表达速度权威。 */
        LabIntent Intent{};

        /** 输入归并配置：死区 0 保留摇杆模拟量，量化在归并时一次完成（规范 §11.7）。 */
        Locomotion::InputMergeConfig InputMerge{0.0, 1.0, 240U, 60U, 0U};

        /** 本 tick 的只读输入快照（规范 §11.7 的 8 字节定长量，可写入回放/报文）。 */
        Locomotion::InputSnapshot Input{};

        /** 本 tick 的权威仲裁报告（规范 §10.3）：接受数、冲突位与首个校验错误。 */
        Locomotion::ArbitrationReport AuthorityReport{};

        /** 仲裁结果里全序最前的授权（本 tick 的速率上限来源）。 */
        Locomotion::AuthorityGrant AuthorizedGrant{};
        /** 本 tick 的移动状态权威快照；内核/动画查询从这里读支撑脚。 */
        LabMovementAuthority MovementAuthority{};
        /** 本 tick 是否有 WASD 输入；用于区分“站立转身”和“移动中转向”。 */
        bool HasMoveInput{false};
        /**
         * @brief 反向输入的急停保持时间，单位 s；>0 时只制动，不接受新方向的推进。
         *
         * A→D 这类 >90° 的换向先按 c BrakeDecelerationMps2 把身体刹停，再进新方向；
         * 否则内核的推进向量会立刻指向新方向，把制动冲量反冲掉（“后摇被吃掉”）。
         */
        float BrakeHoldSeconds{0.0F};
        /**
         * @brief 本次保持段是否是**掉头**（新旧 wish 夹角 >150°），而不是切向变向。
         *
         * 只有掉头才把旧动量吃干净并临时播 Walk 制动步态；WA→D 这类 135° 切向
         * 变向保留 0.30 s 短急停、继续播 Jog 直接转新方向。状态必须在保持段期间
         * 存活：wish 在触发的那一 tick 之后就被覆盖，靠 dot 逐 tick 重算是错的。
         */
        bool BrakeHoldReverse{false};
        /**
         * @brief 收油减速（奔跑→行走/停止）：动画按身体速度重定时。
         *
         * 减速期间鞋底行程 = 身体位移（消除滑步），步幅权威让位给输入请求。
         * 只覆盖目标速度低于身体速度的减速，不碰加速与切向变向。
         */
        bool GaitTransition{false};
        /**
         * @brief 状态意图：输入意图解析成的“角色此刻要走向哪个世界方向”。
         *
         * 分层契约（[MovementAuthority](../../../../Docs/Architecture/Kernel.md)）：
         * 输入 → `MotionIntent`（控制帧相对的原始输入）→ **本结构**（世界方向 +
         * 允许转速 + 是否相机转向）→ 移动权威/内核 → 位移。内核、查询预测都不再
         * 自己读 `Intent` 或 `ViewYaw` 重新解析一遍输入：输入只在一处被翻译成状态，
         * 动画与移动读同一份状态，避免“移动按意图转、动画按另一套算”的分叉。
         *
         * - `Yaw`：输入在**视角坐标系**下的方向（W → 视角方向，A → 相对视角向左），
         *   与速度夹角 >120° 时退回 wish（仍在 >120° 则保持当前速度方向，不掉头）；
         * - `RateRadPerSec`：该方向允许的角速度——Lean 快速转向取 `RunCameraTurnRate`，
         *   其余走接触预算/最小转弯半径；
         * - `CameraTurn`：需求来自相机转向（支撑脚 pivot 只在身体真的绕脚转时启用）；
         * - `FastTurn`：使用 Lean 快速转向——相机转向，或冲刺中按住前向再按 A/D 的
         *   键位换向。两条路径共用 `Jog_Fwd_LeanL/R`，让行进方向追上步幅方向。
         */
        struct LabSteeringIntent
        {
            float Yaw{0.0F};
            float RateRadPerSec{0.0F};
            bool Valid{false};
            bool CameraTurn{false};
            bool FastTurn{false};
        };
        LabSteeringIntent Steering{};
        /** 上一 tick 的输入 wish（单位、水平），用于识别反向；无输入时无效。 */
        Math::Vec3 PreviousWish{0.0F, 0.0F, 0.0F};
        bool PreviousWishValid{false};
        /**
         * @brief 数字输入去抖后的**干净局部方向**（控制帧：x = 右，y = 前），单位向量。
         *
         * 去抖在控制帧做，不在世界方向做：转视角时局部方向不变，镜头跟随不会被
         * 当成输入噪声延迟；只有按键的松开/按下才进入去抖逻辑。
         */
        glm::vec2 CleanInput{0.0F, 0.0F};
        bool CleanInputValid{false};
        /** 松键后等待稳定的候选局部方向与已持续时长。 */
        glm::vec2 PendingInput{0.0F, 0.0F};
        float PendingSeconds{0.0F};
        /** 全松后的土狼计时；期间沿用上一条干净方向，避免过渡帧把 Walk 打断成 Idle。 */
        float InputReleaseSeconds{0.0F};
        /** 相反键同时按住时以最后按下的键为准（键盘不能像摇杆一样自然过零）。 */
        bool PrevW{false};
        bool PrevA{false};
        bool PrevS{false};
        bool PrevD{false};
        std::int8_t LateralKey{0};
        std::int8_t ForwardKey{0};
        /** 站立小角度转向的脊柱/颈/头 twist（上限 45°），脚和骨盆不动。 */
        float UpperBodyYaw{0.0F};
        bool TurnActive{false};
        /** Turn 结束后的冷却，避免相机在 50° 起手阈值附近抖动时反复起停片段。 */
        float TurnCooldown{0.0F};
        /** 移动方向相对身体偏转时，绕过 18% 改进阈值的强制搜索冷却。 */
        float DirectionSearchCooldown{0.0F};
        float YawRate{0.0F};
        float TurnRequestTimer{0.0F};
        /** 起手时的目标角（相对当时身体）；只用于 RootYawDelta 的方向过滤。 */
        float TurnRequestYaw{0.0F};
        /** 本次请求期间的最大目标角；只用于 Turn90/Turn180 片段分类。 */
        float TurnRequestPeakYaw{0.0F};
    };

    /** 分段耗时累计（微秒）；只在 --trace-timing 下累加，打印后清零。 */
    struct LabTickTiming
    {
        double Movement{0.0};  /**< 输入/权威分派 + 内核步。 */
        double Query{0.0};     /**< MotionQuery 组装（支撑面/轨迹/环境）。 */
        double Runtime{0.0};   /**< MotionRuntime::Tick（搜索 + 姿态求值）。 */
        double Pose{0.0};      /**< 显示姿态拷贝、上身扭转、pivot/副脚锚定。 */
        double Grounding{0.0}; /**< 显示层接地（探针/重基/IK）。 */
        double Contacts{0.0};  /**< 接地后接触/滑移采样与冲刺阶段推进。 */
        double Total{0.0};     /**< 整个 tick。 */
        std::uint32_t Ticks{0U};
    };

    /** 一脚踩地留下的脚印；渲染层只读，不参与仿真。 */
    struct LabFootDecal
    {
        Math::Vec3 Position{0.0F, 0.0F, 0.0F};
        Math::Vec3 Normal{0.0F, 1.0F, 0.0F};
        /** 鞋尖朝向（切平面内单位向量）。 */
        Math::Vec3 Forward{0.0F, 0.0F, 1.0F};
        float HalfLength{0.14F};
        float HalfWidth{0.055F};
        float AgeSeconds{0.0F};
        bool LeftFoot{true};
    };

    /** 固定容量的脚印环形缓冲；旧脚印超过容量后才被覆盖。 */
    struct LabFootDecalState
    {
        static constexpr int Capacity{32};

        std::array<LabFootDecal, Capacity> Decals{};
        int Head{0};
        int Count{0};
        /** 上一帧每只脚是否贴地，用于接触面/支撑面采样。 */
        std::array<bool, Anim::MaxFeet> WasTouching{};
        /** 上一帧每只脚是否处于步态支撑相，用于只在落脚边沿盖章。 */
        std::array<bool, Anim::MaxFeet> WasStance{};
    };

    struct LabApp
    {
        /** 启动设置；MakeMoveConfig / MakeMotionConfig 从这里读取，避免进程级可变全局。 */
        LabSettings Settings{};
        /** 本次实际加载的资产路径；录制/回放据此复用同一套动画数据。 */
        std::string ModelPath{};
        std::string SupplementPath{};
        Asset::GltfAsset Asset{};
        Cbl::Demo::Animation::AnimationPlayer Player{};
        Scene::TestScene Scene{};
        Render::SceneRenderer SceneRenderer{};
        Render::SkinnedModel CharacterModel{};
        std::vector<Math::Mat4> JointMatrices{};
        LabMoveState Movement{};
        LabAnimationSet Animations{};
        /** 奔跑/冲刺片段与速度；加载资产/数据库后由 ResolveSprintProfile 填一次。 */
        LabSprintProfile Sprint{};
        /** 与 Asset.Animations 等长；加载时填一次，Tick 只做 O(1) 查表。 */
        std::vector<LabClipMeta> ClipMeta{};
        HostAnim::MotionAssets MotionAssets{};
        Anim::MotionRuntime MotionRuntime{};
        Anim::MotionQuery MotionQuery{};
        Anim::MotionReport MotionReport{};
        /** 最近一次查询轨迹预测（含碰撞标记）；只读，供调试绘制与预测探针使用。 */
        Anim::TrajectoryPredictionResult LastPrediction{};
        /** LastPrediction 是否由本 tick 重建。连续层不搜索时只在 10 Hz 刷新，探针须据此取样。 */
        bool LastPredictionFresh{false};
        /** 保守脚部修正状态与最近一帧调试数据。 */
        FootGroundingState Grounding{};
        FootGroundingDebug GroundingDebug{};
        /** CBL 内核位移层：世界、足部探针、接地读数与滑移调速。 */
        LabKernelState Kernel{};
        /** 分段耗时累计（--trace-timing）。 */
        LabTickTiming Timing{};
        /** 逐 tick 分段耗时（调试面板的性能页）；ProfileTick 关闭时保持零值。 */
        LabTickTiming TickTiming{};
        /** 逐片段内核发力调参；与 MotionRuntime 数据库片段一一对应，加载资产后一次性建表。 */
        std::vector<LabClipTuning> ClipTuning{};
        /** 启动时的设置快照：调参面板的“恢复默认”回到这份状态。 */
        LabSettings StartupSettings{};
        LabKernelSettings StartupKernelSettings{};
        /** 协同层调度：本 tick 的下行查询与上行报告对账（§13.4；姿态修正写显示姿态）。 */
        CouplingKernel::CouplingScheduler Coupling{};
        CouplingKernel::CouplingConfig CouplingConfig{CouplingKernel::MakeCouplingConfig()};
        /** 本 tick 的对账输出；姿态修正由下一个显示姿态消费。 */
        CouplingKernel::PoseAdjustment CouplingPose{};
        std::uint32_t CouplingEvents{0U};
        /** 本 tick 产出的 §9.13 白名单快照（MotionReport 的投影）。 */
        CouplingKernel::AnimGaitState GaitState{};
        /** 单槽闩锁：求解层在下一 tick 读它，动画采样阶段在本 tick 末尾读它。 */
        CouplingKernel::AnimGaitState ServedGait{};
        /** 本次实际构建的场景；录制头与自检据此写入 scene 键。 */
        LabScene SceneKind{LabScene::Flat};
        Anim::Pose DisplayPose{};
        std::array<std::int32_t, 5> UpperBodyJoints{
            Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint, Anim::InvalidJoint};
        Debug::DebugDraw TrajectoryDraw{};
        /** 脚部接地贴花历史；只在可视化宿主更新，不改变仿真。 */
        LabFootDecalState FootDecals{};
        bool MotionMatchingReady{false};
        bool RootMotionDriven{false};
        bool PivotLockEnabled{false};
        /** 站立 Turn 的单脚世界锚定与双支撑副脚锚定：同一份 FootAnchorLock 原语。 */
        Anim::FootAnchorLock PivotLock{};
        Anim::FootAnchorLock SecondaryLock{};
        /** 副脚锚定的逐 tick 读数（探针）：权重与拉伸距离，用来抓“脚粘住、腿被拉长”。 */
        Anim::FootAnchorDebug SecondaryLockDebug{};
        /**
         * @brief 移动相机转向的支撑脚 pivot 锁。
         *
         * 身体绕支撑脚转，支撑鞋底在世界里按住；换脚时新旧锚点交叉淡化。它只写显示
         * 姿态（探针/接触从显示姿态取，所以内核看到的也是被按住的脚）。
         */
        Anim::FootAnchorLock TurnPivotLock{};
        Anim::FootAnchorDebug TurnPivotDebug{};
        std::uint64_t Tick{0U};
    };

    /**
     * @return 当前选中片段的调参覆盖；数据库未就绪或下标越界时返回 nullptr。
     *
     * 移动层在动画求值之前读取的是上一 tick 的 @c MotionReport，这正是 1 tick 闩锁的
     * 规范顺序；调参面板本身也只写这份覆盖，不直接改数据库。
     */
    [[nodiscard]] inline const LabClipTuning* ActiveClipTuning(const LabApp& InApp) noexcept
    {
        const std::uint32_t clip{InApp.MotionReport.SelectedClip};
        if (clip < InApp.ClipTuning.size())
        {
            return &InApp.ClipTuning[clip];
        }
        return nullptr;
    }

    /** @return 片段分类；越界返回安全默认值。 */
    [[nodiscard]] inline const LabClipMeta& ClipMetaAt(const LabApp& InApp, std::int32_t InClip) noexcept
    {
        static const LabClipMeta fallback{};
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InApp.ClipMeta.size()))
        {
            return fallback;
        }
        return InApp.ClipMeta[static_cast<std::size_t>(InClip)];
    }

    /**
     * @brief 脚的接触参考点：趾/跟中点（缺一）、趾或踝，再加鞋底偏移。
     *
     * 查询支撑面、FootGrounding、指标与录制都读同一个点；分散实现会在某一处漏掉
     * Toe/Heel 的回退顺序，支撑高度和脚滑读数随之分叉。
     */
    [[nodiscard]] inline Anim::Vec3 FootContactPoint(const Anim::Pose& InPose,
                                                     const Anim::FootDefinition& InFoot) noexcept
    {
        return Anim::FootSolePoint(InPose, InFoot);
    }

    /** @return 从 @p InStart 到现在的微秒数；仅用于 --trace-timing。 */
    [[nodiscard]] inline double MicrosecondsSince(const std::chrono::steady_clock::time_point& InStart) noexcept
    {
        return static_cast<double>(
                   std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - InStart)
                       .count()) /
               1000.0;
    }

    /** @return 移动参数；读取 LabApp::Settings 与 RootMotionDriven。 */
    [[nodiscard]] LabMoveConfig MakeMoveConfig(const LabApp& InApp) noexcept;

    /** @return 运行时配置：搜索率、过渡时长、脚锁/重基开关。 */
    [[nodiscard]] Anim::RuntimeConfig MakeMotionConfig(const LabApp& InApp, bool InAllowDiagonal) noexcept;

    /** 配置连续方向混合（8 段 Walk 循环）；MM 未就绪时返回 false。 */
    [[nodiscard]] bool ConfigureContinuousLocomotion(LabApp& InOutApp, bool InEnabled, bool InVerbose = true);

    /** 清空 pivot 支撑脚状态。 */
    void ResetPivot(LabApp& InOutApp) noexcept;

    /**
     * @brief 视觉循环与探针共用的唯一一步：移动 + Motion Matching。
     *
     * 探针走的就是实际运行时的更新路径，而不是另写一套“函数测试”。
     */
    void TickLab(LabApp& InOutApp,
                 const Scene::SceneCollision& InCollision,
                 const Scene::Camera& InCamera,
                 const bool* InKeys,
                 float InDeltaSeconds,
                 const LabMoveConfig& InConfig) noexcept;
}  // namespace Cbl::Demo::AnimationLab
