// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CommandLine.h
 * @brief 测试场景 Demo 的命令行参数。
 */

#pragma once

#include <Integrated/Debug/CharacterDebugView.h>
#include <Demo/Kit/Scene/Camera.h>

#include <cstdint>

namespace Cbl::Demo::Core
{
    // 步骤 1 只有原地站立：默认播放 Idle，位移完全由内核的重力与接触决定。
    inline constexpr const char* DefaultAnimationName = "Idle_Loop";

    struct CommandLine
    {
        int32_t Width{1280};
        int32_t Height{720};

        // 大于 0 时渲染指定帧数后退出，用于无人值守冒烟验证。
        int32_t FrameLimit{0};

        bool Hidden{false};

        bool NoVSync{false};

        // 退出前把最后一帧写成 PNG。
        const char* ScreenshotPath{nullptr};

        // 主版本为 0 表示按候选表自动回退。
        int32_t GlMajor{3};
        int32_t GlMinor{3};

        // 为空时使用资产目录下的默认模型。
        const char* ModelPath{nullptr};

        // 为空表示绑定姿势。
        const char* AnimationName{DefaultAnimationName};

        float AnimationSpeed{1.0F};

        // 仅列出模型内的动画后退出。
        bool ListAnimationsRequested{false};

        // 仅测量步态片段的 authoring 速度（每循环位移 / 时长）后退出；不需要窗口。
        bool MeasureGaitRequested{false};

        // 观察距离；<= 0 表示用默认值。
        float CameraDistance{-1.0F};

        // 轨道相机的初始偏航 / 俯仰角（度）；CameraAnglesSet 为假时保持内置默认构图。
        // 俯仰 0 得到水平地平线，便于从侧后方判断碰撞代理与模型是否贴合。
        float CameraYawDegrees{0.0F};

        float CameraPitchDegrees{0.0F};

        bool CameraAnglesSet{false};

        // 轨道注视点相对**模型原点（脚底）**的高度，单位 m；负值表示用内置默认（胸口高度）。
        // 配合 --cam-pitch 0 可以拍脚部特写又保持水平地平线。
        float CameraTargetHeightMeters{-1.0F};

        // 旋转灵敏度，单位度/像素。
        float LookSensitivityDegrees{0.35F};

        // 平移灵敏度倍率。
        float PanSensitivity{1.0F};

        bool InvertY{false};

        Scene::CameraMode CameraMode{Scene::CameraMode::Orbit};

        bool DebugEnabled{true};

        Debug::DebugViewOptions DebugOptions{};

        // 默认关闭，使骨架与探针始终可见。
        bool DebugDepthTest{false};

        /**
         * @brief 脚本化输入：把键列表折成与设备完全相同的输入位（无人值守 / 截图 / CI）。
         *
         * 注入点写在 @c InputContext 上，因此"意图 → 授权 → 探针 → 扫掠"这条链路与真实按键
         * 逐位一致，区别只在来源。@c --auto-walk 是 @c --input W 的等价简写。
         */
        struct ScriptedInput
        {
            /** 是否注入；@c --input none 或未给出时为假。 */
            bool Active{false};

            bool Forward{false};

            bool Backward{false};

            bool Left{false};

            bool Right{false};

            bool Up{false};

            bool Down{false};

            bool Sprint{false};

            /** 按住时长，单位 s；<= 0 表示整个运行期间一直按住。 */
            float HoldSeconds{0.0F};

            /** 原始键列表（日志用）；指向 argv，不做拷贝。 */
            const char* Keys{nullptr};
        };

        ScriptedInput Scripted{};

        /**
         * 验收用：把场景**全部**地面分区的材质统一成这一种，条目是 @c Scene::SurfaceMaterial 的序号；
         * @c -1 表示保留 TestScene 的四带分区（沥青 / 湿滑草地 / 沙地 / 冰面）。
         *
         * 为什么需要它：TestScene 沿 Z 把地面切成四种材质带，四方向验收的路径材质不同、牵引不同，
         * 速率不可比；统一材质后四方向才落在同一摩擦系数上。见 @c --ground。
         */
        int32_t GroundMaterialIndex{-1};

        /**
         * ★⑤ 步态片段切换：按 @c |v| 在 Idle / Walk（冲刺用 Sprint）之间切换，并把播放率设为
         * @c |v| / 参考速度（片段的 authoring 速度，测不到时回落 @c v_target）。
         *
         * **默认开启**：包含层改根固定（ImplementationNotes §17.1）之后，切到走循环不再把动画起伏
         * 变成支撑抖动，原先默认关闭的理由（grounded 掉到 ~55%、身高冲到 1.24 m）已经不存在。
         * @c --anim-switch 是显式开启（等价于默认）；@c --no-anim-switch 是逃生口，退回固定片段 +
         * 固定倍速（旧行为，用于对比 / 回归）。@c --anim none 时同样不做切换。
         */
        bool GaitSwitch{true};

        /** @c --mm：启用动画运行时 Motion Matching（默认关闭，保证旧行为可回归）。 */
        bool MotionMatching{true};

        /** @c --trace-mm：每个物理步打印搜索/脚锁/重基读数。 */
        bool TraceMotionMatching{false};

        /** @c --strafe：锁定角色朝向，A/D/S 用来演示侧移/后退/转向数据库。 */
        bool StrafeMode{false};

        /** W/A/S/D 相对角色/相机前向（默认）；--world-relative 回到地图绝对轴。 */
        bool CameraRelative{true};

        /**
         * 逐帧打印**状态高度**与当前片段（验收 Idle/Walk 切换时身高是否跳动用）。
         *
         * 只读诊断：不参与仿真，也不改任何状态。
         */
        bool TraceHeight{false};

        /**
         * 逐**物理步**打印速度与两条冲量通道（验收松键后的减速曲线与通道排查用）。
         *
         * 只读诊断：不参与仿真，也不改任何状态。
         */
        bool TraceVelocity{false};

        /**
         * 逐帧打印**内核接触点**与 **debug 足端射线**的高度读数（验收两个数据源是否一致用）。
         *
         * 只读诊断：接触点取自本帧内核快照的冷区，射线来自 @c CharacterDebugView 对
         * @c SceneCollision 的查询；两者都换算到 Demo 系高度后并排打印。需要调试视图是开启的
         * （默认开启），否则射线探针不会被更新。
         */
        bool TraceContacts{false};

        /**
         * 实验开关：脚部包含体切成 @c role = Both（同一批跟骨骼的趾 / 跟盒同时服务接触层与包含层）。
         *
         * **默认关闭**：Both 已实测**不达验收**（平地行走 grounded 98.4% → 81.7%、出现 ~36 mm 极限环、
         * 坡爬升 1.86 → 0.20 m/s），按「稳定性不过 = 回程未闭合」的判据不作默认。保留它用于复现与
         * 后续「按腿约束解身体高度」的验证（见 Docs/ImplementationNotes.md §25 / §26）。
         */
        bool BothFeet{false};

        /**
         * @brief @c --fixed-dt：把每帧步长钉成常量（秒），**默认 0 = 用真实帧时**。
         *
         * 用途：验收 / CI 的**可复现**测量。默认走真实帧时，物理步数随墙钟时间变化（同一
         * @c --frames 600 实测能在 152 与 921 个物理步之间浮动），位移结果因此不可复现。
         * 配上 `--fixed-dt 0.0166667` 后每渲染帧恰好推进一个固定步，序列与机器负载无关。
         */
        float FixedDeltaSeconds{0.0F};

        /** @c --trace-foot-slip：每个 1 s 窗口打印一次 §13.6 的脚滑健康度（代码位移 / 动画推进）。 */
        bool TraceFootSlip{false};

        /** @c --trace-coupling：每 30 步打印一次协同层四类感知量与**闩锁后**的相位（M2 验收）。 */
        bool TraceCoupling{false};

        /** 诊断开关：**完全不装配躯干胶囊**，用于二分"台阶侧移极限环来自包含层还是接触层"。 */
        bool NoCapsule{false};

        /** @c --normal-from-kinematics：法向力由竖直恒等式反解（规范 §9.4 统一式）。契约变更实验档。 */
        bool NormalFromKinematics{false};

        /**
         * 工业界的 @c snap_to_ground（照抄 Rapier @c KinematicCharacterController，默认阈值 0.2×身高）。
         *
         * 上一步着地、本步未起跳时，从脚底向下扫掠；若地面在阈值内就把状态**按回地面 + 小间隙**。
         * 它直接消灭"脱离地面 → 自由落体 → 单帧 11 倍体重落地冲量 → 弹飞"的循环，而且**只向下**
         * 修正（只移除势能、绝不注入，满足 §9.4 位置层能量条款）。默认开；@c --no-snap-to-ground 关闭。
         */
        bool SnapToGround{true};

        /**
         * @c --step-max <m>：单帧抬升上限（内核 @c Slide 的 @c MaxStepHeight）。
         *
         * 内核的抬步是"抬满 MaxStepHeight 再重试"，而**新一帧会继续累积**——所以把它调小就能把一次
         * 传送变成多帧平滑爬升（照抄 Rapier @c CharacterAutostep 的 @c max_height 精神）。@c 0 = 用默认。
         */
        float StepMaxMeters{0.0F};

        /**
         * @c --step-over <m>：**前进限高**（问题四）。独立于内核 @c MaxStepHeight 与根骨门控。
         *
         * 前方地面高出模型原点超过此值 ⇒ 判定"不可跨越" ⇒ 清掉主动推力、由摩擦干净刹停（问题一）。
         * 默认 0.20 m = 正常人行走可跨越高度。
         */
        float StepOverMeters{0.0F};

        /**
         * 第 3 项的**包含胶囊动态缩短**（只从顶端缩，底端球恒定在脚底平面）—— **默认开**。
         *
         * 说明：
         * - **静态**缩短（胶囊只罩躯干）已实测证伪：静止高度不再由包含层下球解出 ⇒ 平地铁律
         *   0.9153 掉到 **0.5574**。
         * - 改**底端**尺寸或位置也实测证伪：位置层把代理当刚性静止形状，形状每帧动就产生假命中
         *   （改尺寸版 着地 225→19/300、被抛到 2.22 m；改位置版 方向反转 5→10）。
         * - 本版**只从顶端缩**：底端（触地那个球）恒定 ⇒ 静止高度与铁律不变；形状只会变小 ⇒
         *   不可能产生新的穿透命中。平地 / 坡 / 台阶静止 / 侧移四种场景实测**逐位不变**。
         */
        bool DynamicCapsule{true};

        /** E1 实验：@c --both-feet 时把根固定躯干胶囊从包含集合里去掉（只留跟骨骼脚盒）。 */
        bool BothNoTrunk{false};

        /** E2 实验：@c --both-feet 时把躯干胶囊绑到骨盆（跟骨骼的躯干代理），替掉根固定胶囊。 */
        bool BothTrunkAttached{false};

        /** E-A1 实验：只把躯干胶囊从 @c Containment 改成 @c Both（其余不动）。 */
        bool CapsuleBoth{false};

        /** @c --capsule-containment：躯干胶囊**只做包含层**（第 5 项之前的旧行为），失败时回滚用。 */
        bool CapsuleContainment{false};

        /** E-A2 实验：把躯干胶囊的 @c contactKind 从 @c Hip 改成参与 §9.7 地面判定集合的 @c Knee。 */
        bool CapsuleKindKnee{false};

        /** E-A 只读诊断：≥ 0 时按子体索引打印其在 @c ContactBudget 里的处境；默认 −1 关闭。 */
        std::int32_t TraceBudgetProbe{-1};

        /**
         * 验收用：初始水平位置，Demo 系 (x, z)，单位 m；@c SpawnSet 为假时用世界原点。
         *
         * 内核接触 / 包含查询现在能看到台阶 / 坡 / 障碍，要量"接触点落在台阶面上"就得先站到台阶
         * 附近。初始高度由 authored 场景（@c SceneCollision）的向下射线给出，因此落在台阶上不会
         * 从深深的互穿开始。默认值不改变既有行为。
         */
        float SpawnXMeters{0.0F};

        float SpawnZMeters{0.0F};

        bool SpawnSet{false};
    };

    /** 解析命令行；显示帮助或参数非法时返回 false。 */
    [[nodiscard]] bool ParseCommandLine(int InArgc, char** InArgv, CommandLine& OutCommandLine);
}  // namespace Cbl::Demo::Core
