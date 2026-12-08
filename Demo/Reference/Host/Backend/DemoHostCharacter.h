// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoHostCharacter.h
 * @brief Demo 场景的无引擎宿主后端：把内核接进自带 3D 测试场景，且不依赖任何引擎。
 *
 * 本库只依赖 @c CBL::Kernel 与几何底座 @c CBL::HostGeometry（后者本身无 GPU、无第三方），
 * 因此可以在没有窗口、没有 GPU、没有引擎的环境里被测试与基准复用。
 *
 * 调用顺序（每个恒定物理步一次）：@ref StepDemoHostCharacter。
 */

#pragma once

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <Cbl/Core/Contacts/Solve.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Locomotion/ForcedMomentum.h>
#include <Demo/Reference/Locomotion/ImpulseProfile.h>
#include <Demo/Reference/Locomotion/LocomotionPattern.h>
#include <Cbl/Core/Physics/CanonicalState.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/WorkingState.h>
#include <Cbl/Core/Time/TickConfig.h>

#include <cmath>
#include <cstdint>

namespace Cbl::Host::Backend
{
    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Locomotion = Cbl::Kernel::Locomotion;

    namespace Math = Cbl::Kernel::Math;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Time = Cbl::Kernel::Time;

    namespace HostGeometry = Cbl::Host::Geometry;

    /** 标准重力加速度，单位 m/s²（CGPM 标称值 g₀）。 */
    inline constexpr double StandardGravityMps2{9.80665};

    /** 场景里的一个可站立面（地面分区）；坐标是内核系定标整数。 */
    struct DemoGroundRegion
    {
        std::int64_t MinX{0};

        std::int64_t MaxX{0};

        std::int64_t MinY{0};

        std::int64_t MaxY{0};

        /** 顶面高度，1/2^24 m。 */
        std::int64_t Height{0};

        std::uint16_t Material{0U};

        std::uint16_t Flags{0U};
    };

    /**
     * @brief 场景里的一个**轴对齐盒体**图元：台阶 / 坡 / 障碍与地面走同一种表示。
     *
     * 坐标已经是**内核系定标整数**（1/2^24 m）。有了它，参考世界就不再区分"地面"与"场景几何"：
     * 两者都是 AABB，内核只吃「命中点 + 法线 + 材质 + 穿透」（规范 §9.1 的三层职责把几何留给宿主，
     * 见 @c Cbl/Core/Contacts/Slide.h:213「形状是宿主 @c ContainmentProxy 的宿主义务」）。
     *
     * 为什么本库不直接读 Demo 的 @c Scene::SceneCollision：依赖方向是 @c host → data → core
     * （规范 §16.3），场景类型的所有权在 Demo 侧；由宿主把 authored 几何换算到这里，本库只负责装。
     */
    struct DemoWorldBox
    {
        /** 最小角，内核系、1/2^24 m。 */
        HostGeometry::KernelRaw3 Min{};

        /** 最大角，内核系、1/2^24 m；任一轴上 @c Min > @c Max 时该图元退化为无效并计入丢弃。 */
        HostGeometry::KernelRaw3 Max{};

        /** 材质编号，索引 @ref HostGeometry::SetMaterialFriction 写下的摩擦表。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码，取值见 @ref Contacts::SurfaceFlag。 */
        std::uint16_t Flags{0U};
    };

    /** 探针布局：一个探针绑定到动画骨架上的某个节点。 */
    struct DemoContactProbe
    {
        /** 角色内探针序号（回填 @ref Contacts::ContactKey::ProbeIndex）。 */
        std::uint32_t ProbeIndex{0U};

        /**
         * 子体归属（规范 §9.2 的 @c role）：@c ContactProbe 只喂接触层（Overlap），
         * @c Containment 只喂包含层（Sweep），@c Both 两者都喂——**一个子体、两种查询**。
         *
         * 包含层形状组（规范 §9.3）就是本数组里 @c Role != @c ContactProbe 的**子集视图**，
         * 不存在第二份平行几何；形状随 Role 一起在同一个结构里。见 @ref IsDemoContainmentProbe。
         */
        Contacts::ProbeRole Role{Contacts::ProbeRole::ContactProbe};

        Contacts::ContactKind Kind{Contacts::ContactKind::FootToe};

        /** 探针半径，1/2^24 m（物理半径，不含皮肤）。 */
        std::int64_t RadiusRaw{0};

        /**
         * 查询体积的皮肤厚度，1/2^24 m；≤ 0 时回落到 @ref DemoHostCharacterConfig::Support 的
         * @c SkinWidth。
         *
         * 皮肤按**形状自身的尺度**取（球的半径 / 盒最小半长的 10%）比全角色一个常数合理：常数会
         * 把脚部这种小形状整体放大，静止时凭空抬高角色。
         */
        std::int32_t SkinWidthRaw{0};

        /** 相对状态位置的偏移，1/2^24 m；为 0 时表示探针就在状态位置上（容体球）。 */
        HostGeometry::KernelRaw3 Offset{};

        /**
         * 绑定的骨骼节点下标；宿主若在 @ref DemoProbePosition 里给出这个探针的偏移，就用它覆盖
         * @ref Offset。
         *
         * @c -1 表示这个探针不绑骨骼（例如按固定偏移放置的躯干球）。足端探针必须绑定，
         * 否则脚会与骨架脱节——这正是"每个发力点都要有自己的检测体"（规范 §9.2）的实现方式。
         */
        std::int32_t BoneNode{-1};

        /** 形状：球（默认）、胶囊（用 @ref CapsuleHalfHeight）或盒（用 @ref HalfExtents）。 */
        Contacts::ShapeKind Shape{Contacts::ShapeKind::Sphere};

        /** 胶囊半高，1/2^24 m（球忽略）。 */
        std::int64_t CapsuleHalfHeightRaw{0};

        /**
         * 骨骼**局部空间**里的子碰撞体中心，1/2^24 m。
         *
         * 每帧用骨骼当前（动画）全局矩阵把它变换到模型空间 ⇒ 静止/走路/跳跃任何姿势下，
         * 检测体都贴在脚上。这是"检测体跟随动画"的唯一正确来源。
         */
        HostGeometry::KernelRaw3 LocalOffset{};

        /**
         * @c Box 的**逐轴半长**（盒局部轴 = 拟合时的模型轴），1/2^24 m；非 Box 忽略。
         *
         * 盒在自身局部系里轴对齐，**刚性跟随骨骼**（旋转 + 平移）：绑定姿势下盒轴 = 模型轴、盒底 =
         * 脚底，此后脚怎么转盒就怎么转。每帧朝向 = 骨骼旋转 × @ref LocalRotationX，见 @c DemoProbePosition。
         */
        HostGeometry::KernelRaw3 HalfExtents{};

        /**
         * 盒局部轴 → 骨骼局部空间 的姿态四元数，Q0.15，分量序 (x, y, z, w)。
         *
         * 它是**逆绑定矩阵的旋转部分**：左乘骨骼旋转即得盒在模型空间的姿态（绑定姿势下为单位阵）。
         */
        std::int16_t LocalRotationX{0};

        std::int16_t LocalRotationY{0};

        std::int16_t LocalRotationZ{0};

        std::int16_t LocalRotationW{0};
    };

    inline constexpr std::size_t MaxDemoProbes{8U};

    /** 足部子体表的容量（@ref DemoSubBodySupportInput::Feet）。 */
    inline constexpr std::size_t MaxDemoFeet{4U};

    /**
     * @brief 地面探针向下**量程**的默认值，1/2^24 m：**0.45 m**（Rapier `snap_to_ground` / Jolt
     *        `mStickToFloorStepDown` 同量级）。
     *
     * 量纲是长度。它只决定探针看多深，**不**决定身体能落多深（那是 @c DemoGroundFollowConfig
     * 的 `ProbeUp`：一级台阶以内才吸附，更深的落差算离地）。量程必须明显大于 `ProbeUp`，
     * 否则"台阶以内"与"台阶以外"会被混成同一个"有支撑"，走出 1.2 m 高台时角色会浮在台沿外。
     */
    inline constexpr std::int64_t DefaultGroundProbeDownRaw{HostGeometry::RawLength(45, 100)};

    /**
     * @brief 地面探针的球半径，1/2^24 m：**0.02 m**。
     *
     * 探针只回答"身体中心正下方的支撑面高度"，所以形状越小越好；半径 0 会让
     * @c HostGeometry::SweepSphere 直接返回未命中，因此取一个远小于台阶深度的可见球。
     */
    inline constexpr std::int64_t DefaultGroundProbeRadiusRaw{HostGeometry::RawLength(2, 100)};

    /**
     * @brief 低障碍判据的向内探测偏移，1/2^24 m：**0.02 m**。
     *
     * 判定"这个命中是不是能跨过去的低障碍"时，要从命中点沿法线的水平反方向往里挪一点再向下
     * 探一次：障碍的**顶面**必须可站立并落在上台阶窗口内。只按命中点高度判会把陡坡也算成台阶
     * ——50° 坡上胶囊底部球面的接触点同样贴近脚底（约 0.11 m）。
     */
    inline constexpr std::int64_t DefaultGroundStepAheadRaw{HostGeometry::RawLength(2, 100)};

    /**
     * @brief 落地判定的容差，1/2^24 m：**0.03 m**（台阶高与坡面球面余差之上）。
     *
     * 空中转地面时，探针给出的支撑面通常就在包含组下包络上方 0–5.4 cm（坡面上是胶囊底部
     * 球面与切点的高度差 `r·(1/cosθ − 1)`）；这个窗口内的差算"已经站上"，直接对齐并清掉
     * 竖直速度，否则会每 tick 多推一段下落位移。
     */
    inline constexpr std::int64_t DefaultGroundLandToleranceRaw{HostGeometry::RawLength(3, 100)};

    /**
     * @brief 身体高度的**地面跟随**参数（宿主层；规范 §9.7 的逐脚地面判定之外的"身体"通道）。
     *
     * **为什么需要单独一层。** 包含层是胶囊，它底部的球面与坡面 / 踏步棱接触时，求解沿接触法线
     * 把身体推开，法线带竖直分量 ⇒ 身体被抬起；下一 tick 重力又把它拉回。两个问题都从这里来：
     *
     *   * **坡面**：球面与斜坡的切点比身体中线高 `r·(1/cosθ − 1)`（32° 时 5.4 cm），逐 tick
     *     "推开 → 重力拉回"形成高度极限环（实测 32° 坡上 6–7 cm、约 8 Hz），脚底同时离地；
     *     包含层的剩余位移同时被投影到坡面法线上，水平分量每 tick 少 `sin²θ`，角色爬不上坡。
     *   * **台阶**：球面在踢面棱前 `√(r² − (r − rise)²)`（r = 0.30、rise = 0.18 时 0.275 m）
     *     就接触，法线随挤入越来越竖直；越过 45° 后内核的抬步判据（@c IsStepEligibleNormal）
     *     不再成立，身体被挤在棱上，只能沿踢面横向滑走（实测 300 tick 原地不动、z 方向漂 0.6 m）。
     *
     * **做法**（Rapier `snap_to_ground`、Jolt `CharacterVirtual::StickToFloor`、UE
     * `AdjustFloorHeight` 同一套原语）：
     *
     *   1. **可站立面不进包含层阻挡**：命中法线 `n·up ≥ WalkableCosRaw` 时，它按"地面"处理而不是
     *      "墙"，水平位移照常走完。这一条让坡面不再推身体、也不再吃掉水平位移。
     *   2. **逐 tick 精确吸附**：水平扫掠之后，从**包含组下包络**向上 `probeUp`、向下
     *      `probeUp + probeDown` 探一次支撑面，把下包络**同帧**放到该面上——不低通、不限速。
     *      下包络在 Demo 的 `stand` 装配里就是模型脚底平面，因此脚始终踩在地面上。
     *   3. **竖直速度归零**：吸附成立时清掉竖直速度，坡上不再累积重力。
     *
     * **为什么身体不能低通。** 低通让身体滞后于支撑面：上坡时滞后 = 胶囊沉进坡面，下坡时滞后 =
     * 悬在坡面上方。下沉之后两件事同时失效：包含层把自己的可站立面判据翻成"陡坡"（探针法线来自
     * 埋在面里的球），抬步判据又按**下沉后的**脚底量障碍高度，于是下一个踢面变成"墙"。实测
     * 5.5 m/s 上 32° 坡：每 tick 坡升 5.7 cm 超过按走路标定的 4 cm 直贴带宽，身体一路下沉
     * 0.25 m 后被包含层弹回，形成 0.16 m 的上下抖动。低通的时限也必须按**最快速度 × 最陡坡**
     * 标定才有意义（45°、5.5 m/s 时 9.2 cm/tick），那已经不是"低通"而是"瞬移"。
     *
     * 身体的竖向因此是地形的一个**精确分段函数**：坡面连续、踏面离散。离散跳变由显示层吸收
     * （`Animation::UpdateGrounding` 的显示根重基把 ±一级台阶摊成连续曲线，脚由逐脚 IK 各自
     * 落位），这正是"先埋后抬"里身体与姿态的分工：**身体贴地，姿态连续**。
     *
     * 关闭时行为与旧实现逐位一致：纯胶囊代理（物理 Lab 的 @c --world slope / stairs）继续由
     * 球面接触决定高度。
     *
     * @note 抬步仍由内核 @c Slide 的"抬满 @c MaxStepHeight 再重试"完成：地面跟随只负责"落到
     *       实测踏面"，它不替水平扫掠越过踢面。
     */
    struct DemoGroundFollowConfig
    {
        /** 是否启用地面跟随；默认关闭，融合 Demo 显式打开。 */
        bool Enabled{false};

        /**
         * @brief 可站立坡度的余弦，Q0.15，默认 cos(45°)。
         *
         * 与 @c SupportPolicy::MaxSlopeCosRaw 同口径（默认值相同）：包含层命中的法线 `n·up` ≥ 本值
         * 时按地面处理，不阻挡水平位移；更深的面仍按墙处理，角色停在坡脚。
         */
        std::int16_t WalkableCosRaw{Contacts::DefaultMaxSlopeCosRaw};

        /**
         * @brief 地面吸附的向上窗口，1/2^24 m；**0 表示取 @c SupportPolicy::MaxStepHeight**。
         *
         * 它同时是"这一 tick 允许把身体抬多高 / 落多低"（吸附的上下界对称）。与内核抬步同值，
         * 才不会出现"包含层抬得上、吸附抬不上"。超出的落差算**离地**：竖直速度保留，由重力下落。
         */
        std::int64_t ProbeUpRaw{0};

        /**
         * @brief 地面探针向下的**探测量程**，1/2^24 m；0 取 @ref DefaultGroundProbeDownRaw。
         *
         * 它必须明显大于 @ref ProbeUpRaw：探针要在"台阶以内"（贴上去）与"台阶以外"（离地）
         * 之间做区分，量程不足时两者会被混成同一个"有支撑"。
         */
        std::int64_t ProbeDownRaw{0};

        /** 地面探针的球半径，1/2^24 m；0 取 @ref DefaultGroundProbeRadiusRaw。 */
        std::int64_t ProbeRadiusRaw{0};

        /** 落地判定容差，1/2^24 m；0 取 @ref DefaultGroundLandToleranceRaw。 */
        std::int64_t LandToleranceRaw{0};

        /**
         * @brief 非可站立棱帧的**兜底**：把竖直速度清零（规范 §9.4.1 的地面约束）。
         *
         * 正常斜面 / 踏面走 @ref ProjectSupportNormal 的沿法线吸收；只有探到面但法线不可站立
         * （踏面棱、坡沿）或关闭 @ref ProjectSupportNormal 时才走这条旧口径。棱的法线不是支撑面，
         * 拿它做投影会把身体往棱的斜面方向推。
         */
        bool ZeroVerticalSpeed{true};

        /**
         * @brief 接地时沿**支撑面法线**吸收法向速度，而不是直接清零竖直速度（默认开）。
         *
         * 规范 §9.4.1 的接触法则（法向 / 切向分解）：
         *
         *     v ← v − min(0, v·n)·n,   J_n = m·max(0, −v_n)
         *
         * `ZeroVerticalSpeed` 清零的是**竖直**分量：斜面上下坡时它会把切向动量一起削掉
         * （`v` 沿坡向，清零 `v_z` 之后 `v·n ≠ 0`，下一 tick 再被约束吸掉一截），而且落地入射动量
         * 被静默删除、账本上没有任何记录。沿 n 吸收则只削法向、**不改切向**：上坡 / 下坡 / 平地
         * 同一条规则，冲量写进 @ref DemoGroundState::SupportImpulseNewtonSeconds 供诊断与回放。
         *
         * 这里**不做** maintain-speed 归一化：把切向速率重新缩回入射值等于支撑面凭空做切向功。
         * 平坡入射损失的那一点速率是非弹性法向投影的物理结果，由驱动在后续 tick 补回。
         *
         * 关闭时逐位退回旧口径（只清 `v_z`），供 A/B 与回放对照。
         */
        bool ProjectSupportNormal{true};
    };

    /** 本步的地面跟随读数；@ref StepDemoHostCharacter 每步改写一次。 */
    struct DemoGroundState
    {
        /** 本步是否启用地面跟随。 */
        std::uint8_t FollowEnabled{0U};

        /** 本步是否有可站立的地面（吸附成立）。 */
        std::uint8_t Grounded{0U};

        /** 本步的支撑面探针是否命中。 */
        std::uint8_t HasProbe{0U};

        /** 命中的支撑面是否可站立（`n·up ≥ WalkableCosRaw`）。 */
        std::uint8_t Walkable{0U};

        /** 命中的支撑面坡度余弦是否够陡（用于诊断"被陡坡挡住"）。 */
        std::uint8_t Steep{0U};

        /** 包含组下包络（世界 Z），1/2^24 m；= 模型脚底平面。 */
        std::int64_t FootBottomZRaw{0};

        /** 命中支撑面的高度（世界 Z），1/2^24 m；未命中为 0。 */
        std::int64_t SurfaceZRaw{0};

        /** 支撑面 − 下包络，1/2^24 m；正值要把身体抬高。 */
        std::int64_t SnapDeltaRaw{0};

        /**
         * @brief 本步实际施加的竖直修正，1/2^24 m。
         *
         * 吸附成立时恒等于 @c SnapDeltaRaw（逐 tick 精确落位，没有低通 / 限速截断）；离地或陡面
         * 保持接地时保持 0。
         */
        std::int64_t AppliedDeltaRaw{0};

        /** 命中法线（世界轴），Q0.15；显示层用它把身体位移投影到支撑面上。 */
        std::int16_t NormalX{0};

        std::int16_t NormalY{0};

        std::int16_t NormalZ{0};

        /**
         * @brief 本步的**支撑冲量**（kg·m/s，沿支撑面法线），以及被它吸收的法向速度（m/s）。
         *
         * 值 = @c m·max(0, −v_n)：这是规范 §9.4 接触法则里"吸收入射动量"的那一项，在身体层由
         * 地面跟随施加。落地那一帧它等于完整的入射法向动量（旧口径清零 `v_z` 时这个量被静默
         * 删除、账本上看不到）。
         */
        float SupportImpulseNewtonSeconds{0.0F};
        float AbsorbedNormalMps{0.0F};

        /**
         * @brief 本步地面跟随把身体**抬升**所做的势能功，J：@c m·g·max(0, Δh)。
         *
         * 坡面与踏面上的身体高度是地形约束（不是冲量积分）给的；上台阶时这一项是"台阶约束"
         * 注入的势能，必须进账本，否则上坡 / 上楼梯看起来像凭空获得能量。下坡与下台阶通常为 0
         * （踏面棱的毫米级修正除外）。
         */
        float SupportLiftWorkJoules{0.0F};
        /** 施加支撑冲量时使用的面法线（世界轴、单位向量）：与 @ref NormalX/Y/Z 同源。 */
        float SupportNormalX{0.0F};
        float SupportNormalY{1.0F};
        float SupportNormalZ{0.0F};

        /** 本步被"按地面放过"的包含层命中数（诊断：坡面 / 踏步面不再阻挡）。 */
        std::uint32_t WalkableHits{0U};

        /**
         * @brief 吸附后包含组下包络的高度（世界 Z），1/2^24 m。
         *
         * 与 @c FootBottomZRaw（吸附**前**的下包络）的差就是本步的竖直修正。坡面上它等于坡面，
         * 踏面上它是离散的一级——**身体不连续是设计的一部分**，连续由显示层负责。
         */
        std::int64_t FollowZRaw{0};
    };

    // 包含层容量口径：**当前默认档 = 规范 §9.3 的默认**「每套 ≤4 凸体、相对根固定」。
    //
    // 规范 §9.3 把每组凸体数列为「预算派生量、非固定上限」、把附着方式列为可配置的
    // @c RootFixed | @c BoneAttached，并要求取非默认值时按 §14.1 记录实测成本与理由。本仓库的取值是：
    // Demo 的 @c stand（**默认**）用 **1** 个包含体（根固定躯干胶囊）+ 4 个跟骨骼的**接触**探针，
    // 两层几何分开（vNext Stage 5 把那 2 个根固定合并脚盒移出了包含层，理由与实测见
    // See Docs/Architecture/Kernel.md for the contact, load, and support model.
    // `--both-feet` 实验档才把四个趾 / 跟盒切成 @c Both（包含体 5、有意偏离）；
    // `DemoStandAssemblyInput::ContainmentFootBoxes` 保留 Stage 5 之前的根固定合并盒作为**回退开关**。
    //
    // 无论哪一档，包含层的容量都是探针数组本身（@ref MaxDemoProbes），不再有 min(4, MaxDemoProbes) 上限。

    /**
     * @brief 该探针是否进入包含层（规范 §9.2 的 @c role / §9.3 的形状组）。
     *
     * @c ContactProbe 只写接触；@c Containment 与 @c Both 都进包含层。包含层的形状组因此是
     * @ref DemoHostCharacterConfig::Probes 的一个**子集视图**：@c Both 的同一个子体既做 Overlap
     * 又做 Sweep，@c Containment 只做 Sweep。不存在第二份平行几何（规范 §9.1：内核不碰形状，
     * 形状是宿主的 @c ContainmentProxy 义务）。
     */
    [[nodiscard]] constexpr bool IsDemoContainmentProbe(const DemoContactProbe& InProbe) noexcept
    {
        return InProbe.Role != Contacts::ProbeRole::ContactProbe;
    }

    /**
     * @brief **接触层**脚部盒子形状的查询 skin 下界，1/2^24 m；**8 mm**（规范 §9.3 / §9.7）。
     *
     * 由来：规范 §9.3 的默认口径是「形状自身尺度的 10%」，对 Demo 的脚盒（最小半长 0.024–0.056 m）
     * 只有 **2.4–5.6 mm**。而一帧（1/60 s）内盒底的竖直位移在 0.2–0.4 m/s 的行进速度下是
     * **3.3–6.7 mm**——一个帧间位移就可能跨过整条查询带，接触层会漏判一帧。取 8 mm 使查询 skin
     * 在 worst-case 帧间位移之上留 **1.3 mm** 余量。
     *
     * @note 它只约束**接触层**（Overlap 查询）的信号连续性；**包含组**按自身形状尺度的 10% 取、决定
     *       允许的静止互穿上限，两层可以不同值（见 [Docs/Architecture/Kernel.md](../../../Docs/Architecture/Kernel.md)
     *       §22）。只有同一个子体 @c role = @c Both 时，两层才要求读同一个值。
     */
    inline constexpr std::int64_t MinimumFootSkinRaw{HostGeometry::RawLength(8, 1000)};

    /**
     * @brief §9.7 的 @c proxyFollowRate 默认值，1/2^24 m/s；**1.5 m/s**。
     *
     * 量纲是长度/秒（内核 1/2^24 m 刻度）。它限制根骨偏移 / IK 目标的竖直变化率，取值依据见
     * 规范 §9.7：正常支撑跟随的竖直速度是 0.2–0.4 m/s（远在限速之下），而一个 0.18 m 的台阶跳变
     * 在无限制时等效 10.8 m/s（1/60 s 内跳完）；1.5 m/s 让 0.18 m 在 **7 个物理步（≈0.12 s）** 内
     * 平滑跟上，与 §9.7:676 的两帧确认 + 2 cm 迟滞同一时间尺度。
     */
    inline constexpr std::int64_t DefaultProxyFollowRateRaw{HostGeometry::RawLength(3, 2)};

    /**
     * @brief **接触层**脚盒的查询 skin：@c max(最小半长的 10%, @ref MinimumFootSkinRaw)（规范 §9.3 / §9.7）。
     *
     * 包含组**不**用这个下界：它按自身形状尺度的 10% 取（放置精度），见 §22。
     *
     * @param InMinHalfRaw 盒子最小半长，1/2^24 m；非正时只取 @ref MinimumFootSkinRaw。
     * @return 皮肤厚度，1/2^24 m。
     */
    [[nodiscard]] std::int32_t MakeFootSkinWidthRaw(std::int64_t InMinHalfRaw) noexcept;

    /**
     * @brief 一个子体**实际生效**的 skin：自身 @c SkinWidthRaw > 0 时用它，否则回落策略的 @c SkinWidth。
     *
     * 这是**逐形状**的唯一口径：接触层查询与包含层扫掠都调用它，所以同一个子体不会对两层报出两个
     * skin。两层是**各自独立**的——包含组是独立的根固定组（只被扫掠），它需要相抵的只有
     * @c SlideConfig::SkinWidth（整组同值）；只有某个子体 @c role = @c Both（同一几何同时服务两层，
     * §9.2）时，这个「同一个形状一个 skin」的约束才同时作用在两层上（C3 是 Both 的前置条件，不是
     * 通用不变量）。旧实现让包含层取「全部探针 skin 的最大值」，正是把两条本应独立的约束拧在了一起。
     *
     * @param InProbe 子体（规范 §9.2 的 @c SubBody）。
     * @param InPolicy 支撑策略（提供全局回落 skin）。
     * @return 生效 skin，1/2^24 m。
     */
    [[nodiscard]] std::int32_t EffectiveProbeSkinRaw(const DemoContactProbe& InProbe,
                                                     const Contacts::SupportPolicy& InPolicy) noexcept;

    /**
     * @brief 逐子体支撑去抖所需的**连续命中帧数**（规范 §9.7:676 的 @c debounce(nFrames = 2)）。
     *
     * 与内核的 @c HysteresisSteps（接触预算参与集的两帧确认，ImplementationNotes §9）不是同一件事：
     * 这里判的是**每个子体脚下的支撑面**，因此状态只能落在宿主——内核不引入持久状态。
     */
    inline constexpr std::uint32_t SupportDebounceFrames{2U};

    /**
     * @brief 去抖迟滞带，1/2^24 m（规范 §9.7:676 的 @c hysteresis = 2 cm）。
     *
     * 支撑面在带内变化视为"同一张面"，不打断已确认状态；跳出带才要求重新连续确认。
     */
    inline constexpr std::int64_t SupportDebounceHysteresisRaw{HostGeometry::RawLength(2, 100)};

    /**
     * @brief 逐子体向下支撑查询的默认量程 @c L，1/2^24 m（0.8 m）。
     *
     * 规范 §9.7:673 的 @c sweepDown 量程是 @c stepDown + @c proxyBottomOffset = @c L；@c L 取 0.8 m 与
     * 旧调试层足端射线同值，@c stepDown 则按 §9.7 的定义逐子体派生为 @c L − proxyBottomOffset。
     */
    inline constexpr std::int64_t DefaultSupportProbeRangeRaw{HostGeometry::RawLength(8, 10)};

    /**
     * @brief 一个子体的**支撑面读数**：宿主对统一世界向下查询的产物，并与内核接触结果合并。
     *
     * 分层（规范 §16.3）：这是**宿主侧**数据。@c Demo/Apps/Demo/Debug 只是它的消费者（可视化），
     * 游戏逻辑也读它，因此不存在 @c gameplay → debug 的反向依赖。
     *
     * 数据来源（规范 §9.7 的"逐脚地面判定"）：
     *   * **权威**是宿主向下的 @c sweepDown（§9.7:673）：字段 @c Origin / @c SupportZRaw / @c Point /
     *     @c Normal* / @c Material / @c PenetrationRaw / @c ClearanceRaw。它回答"这个子体脚下有什么面"，
     *     即使本帧还没接触也有答案（下落中、抬脚时），这正是 §9.7 的 @c stepDown 需要的量。
     *   * **合并**的是同一帧的内核接触（@c KernelContacted / @c KernelSupportZRaw /
     *     @c KernelMaterial / @c KernelPenetrationRaw）：内核接触由同一个 @c ReferenceWorld 产出
     *     （§9.1 把几何留给宿主的 @c ContainmentProxy，见 @c Cbl/Core/Contacts/Slide.h:213），
     *     因此它记录的是"本帧真的踩到了什么"，两份读数应逐量子一致（验收实测差 0）。
     *   * **contactKind 由宿主回填**：内核快照只有 @c ContactKey::ProbeIndex（规范 §9.2 的 @c contactKind
     *     没有进快照），identity 因此取自宿主探针表：@c ProbeIndex → @c Kind / @c BoneNode / @c Role。
     */
    struct DemoSubBodySupport
    {
        // ===== 身份：一个子体 = 探针表里的一条（规范 §9.2 的 SubBody / localShape）=====
        /** 角色内探针序号；与 @c ContactKey::ProbeIndex 同一编号空间。 */
        std::uint32_t ProbeIndex{0U};

        /** 子体序号 = 在 @c DemoHostCharacterConfig::Probes 里的下标（也是本表的下标）。 */
        std::uint32_t SubBodyIndex{0U};

        /** 子体角色（规范 §9.2 @c role）：@c ContactProbe / @c Containment / @c Both。 */
        Contacts::ProbeRole Role{Contacts::ProbeRole::ContactProbe};

        /** 接触类别（规范 §9.2 @c contactKind），由宿主用 @c ProbeIndex 回填。 */
        Contacts::ContactKind Kind{Contacts::ContactKind::FootToe};

        /** 绑定的骨骼节点下标；@c -1 表示根固定子体。 */
        std::int32_t BoneNode{-1};

        /** 查询形状（规范 §9.2 @c localShape）。 */
        Contacts::ShapeKind Shape{Contacts::ShapeKind::Sphere};

        // ===== 宿主向下查询（§9.7:673 的 sweepDown）：支撑面高度的**权威**来源 =====
        /** 本帧向下查询是否命中了一个**法线朝上**的可承载面。 */
        std::uint8_t HasSupport{0U};

        /** 支撑面高度，内核系 Z、1/2^24 m（与 0a 的统一世界同口径）。 */
        std::int64_t SupportZRaw{0};

        /** 子体参考点到支撑面的高度差，1/2^24 m；未命中时为 0。 */
        std::int64_t ClearanceRaw{0};

        /** 子体参考点（形状中心）的世界坐标，内核系、1/2^24 m。 */
        HostGeometry::KernelRaw3 Origin{};

        /**
         * 盒在**内核竖直轴**上的保守半长（OBB 的 AABB 投影），1/2^24 m；非盒为 0。
         *
         * 盒底（世界 Z）= @c Origin.Z − 本值。§9.7 的逐子体 IK 用它把「盒底落到实测支撑面上」
         * 折算成对子体参考点的竖直目标；它与 @c SampleContainmentEnvelope 的竖直半长同一口径
         * （@c ProjectOrientedBoxExtents），因此 IK 目标与包含层下包络不会各说各话。
         */
        std::int64_t VerticalHalfRaw{0};

        /** 命中点（世界坐标），1/2^24 m。 */
        HostGeometry::KernelRaw3 Point{};

        /** 命中法线 X，Q0.15（离开表面、指向子体）。 */
        std::int16_t NormalX{0};

        std::int16_t NormalY{0};

        std::int16_t NormalZ{0};

        /** 命中面材质编号（索引摩擦表）。 */
        std::uint16_t Material{0U};

        /** 命中处穿透深度，1/2^24 m；从 @c Contacts::SweepHit::Penetration 原样带出。 */
        std::int32_t PenetrationRaw{0};

        // ===== 内核接触合并（同一世界的交叉校验：本帧是否真的踩到）=====
        /** 本帧内核快照里是否存在该探针的**朝上支撑接触**。 */
        std::uint8_t KernelContacted{0U};

        /** 内核支撑接触点 Z，内核系、1/2^24 m；无接触时为 0。 */
        std::int64_t KernelSupportZRaw{0};

        /** 内核支撑接触的穿透，1/2^24 m（与 @c ContactHot::Penetration 同刻度）。 */
        std::int32_t KernelPenetrationRaw{0};

        /** 内核支撑接触的材质编号。 */
        std::uint16_t KernelMaterial{0U};

        // ===== 去抖（规范 §9.7:676）：状态必须落在宿主 =====
        /** 连续命中帧数，封顶在 @ref SupportDebounceFrames（只需知道是否达到帧数）。 */
        std::uint32_t HitStreak{0U};

        /** 已确认标志：连续 @ref SupportDebounceFrames 帧命中（或带内延续）后置位。 */
        std::uint8_t Confirmed{0U};

        // ===== 0c：规范 §9.7 的逐子体地面判定量（定义见规范正文）=====
        /**
         * §9.7 的 @c stepDown，1/2^24 m：从子体参考点向下寻支撑面的射线长度上限中，**代理下包络以下的**
         * 那一段。它与 @c ProxyBottomOffsetRaw 满足 §9.7:673 的定义式
         * @c len = stepDown + proxyBottomOffset（当 @c proxyBottomOffset ≤ @c RangeRaw 时逐量子成立；
         * 参与地面判定的足 / 膝 / 手 / 尾子体都满足）。
         */
        std::int64_t StepDownRaw{0};

        /**
         * §9.7 的 @c stepMax，1/2^24 m：单次允许的**整体抬升**台阶高。
         *
         * 取内核已冻结的 @c SupportPolicy::MaxStepHeight（0.3 m）**同值**，避免"包含层抬得上、IK 抬不了"。
         */
        std::uint32_t StepMaxRaw{0};

        /**
         * §9.7 的 @c slopeOK：支撑法线是否满足 @c normal·up ≥ @c MaxSlopeCosRaw（cos45° = 23170）。
         *
         * @c up 取内核 +Z（与 @c SupportContext::Up 全零的回退一致，ImplementationNotes §5）；命中法线
         * 来自**宿主向下查询**（§9.7:673 的权威来源）。无支撑面时为 0。
         */
        std::uint8_t SlopeOK{0U};

        /**
         * §9.7 的 @c proxyBottomZ：包含代理**下包络**在该子体水平位置的世界竖直位置，1/2^24 m。
         *
         * "在该子体处的下包络" = 包含组（@ref IsDemoContainmentProbe 的子集）中水平覆盖该子体参考点的
         * 形状的最低点；没有形状覆盖时回落为包含组的全局最低点（保守）。
         */
        std::int64_t ProxyBottomZRaw{0};

        /**
         * §9.7 的 @c proxyBottomOffset：子体参考点到代理下包络的竖直差，1/2^24 m（有符号）。
         *
         * @c Origin.Z − @c ProxyBottomZRaw。足 / 膝 / 手 / 尾子体在包络之上，取正值（长度语义）；
         * 躯干这类不参与地面判定的子体也可能出现较大值，此时 @c StepDownRaw 被钳到 0。
         */
        std::int64_t ProxyBottomOffsetRaw{0};
    };

    /**
     * @brief 逐子体支撑表：定容、零分配、值语义。
     *
     * 数组下标 = 子体序号 = 探针表下标；前 @ref Count 条有效。顺序与探针表**逐条对应**，
     * 不排序、不跳过：多足 / 其它 @c contactKind 只是这张表更长（规范 §9.2 "每个发力点一个检测体"）。
     *
     * 数据来源有两条：宿主向下的 @c sweepDown（量程 > 0 时的权威读数），以及同一帧的内核
     * 接触。宿主把 @ref DemoHostCharacterConfig::SupportProbeRangeRaw 设为 0 时**只**用内核
     * 接触（融合 Demo 走这条：每只脚只做一次接触查询），此时接地判定必须同时看
     * @c KernelContacted —— @c HasSupport 回答的是"脚下有什么面"，不是"有没有踩到"。
     */
    struct DemoSubBodySupportTable
    {
        DemoSubBodySupport Entries[MaxDemoProbes]{};

        std::uint32_t Count{0U};

        /** 本次构建用的向下查询量程，1/2^24 m；供可视化在未命中时画满量程射线。 */
        std::int64_t RangeRaw{0};

        // ===== §9.7 的 proxyFollowRate（全角色一个值；限速状态也落在这张表里）=====
        /** 包含组**全局**下包络的最低点（= 各条 @c ProxyBottomZRaw 的最小值），1/2^24 m。 */
        std::int64_t ProxyBottomMinZRaw{0};

        /**
         * @c proxyFollowRate 限速后的跟随目标，1/2^24 m；根骨竖直偏移 / IK 目标读它。
         *
         * 它是"限速后的代理下包络"：首帧（无上一帧基准）直接取 @c ProxyBottomMinZRaw，此后每步向目标
         * 最多移动 @c ProxyFollowRateRaw × dt。限速状态只能落在宿主——内核不引入持久状态。
         */
        std::int64_t ProxyFollowZRaw{0};

        /** 本步在 @c proxyFollowRate 下**实际允许**的竖直变化量，1/2^24 m（带符号）。 */
        std::int64_t ProxyFollowDeltaRaw{0};

        /** 限速器基准是否已建立（上一帧是否给出了可用的 @c ProxyFollowZRaw）。 */
        std::uint8_t ProxyFollowValid{0U};
    };

    /** Demo 后端的逐角色配置。 */
    struct DemoHostCharacterConfig
    {
        /** 恒定物理步长；必须与 @ref Solve / @ref Support 的 dt 口径一致。 */
        Time::TickDelta Delta{1U, 60U, 0U};

        Contacts::SupportPolicy Support{};

        Contacts::ContactSolveConfig Solve{};

        Physics::MediumResponse Medium{};

        Locomotion::LocomotionPattern Pattern{};

        /** 走路档（Ramp 蓄力、低速）。 */
        Locomotion::ImpulseProfile WalkProfile{};

        /** 冲刺档（Ramp 蓄力、高速）。 */
        Locomotion::ImpulseProfile SprintProfile{};

        /** 跳跃档（Instant，一次性冲量）。 */
        Locomotion::ImpulseProfile JumpProfile{};

        /** 每帧允许的最大物理步数，避免掉帧后一次补上几十步。 */
        std::uint32_t MaxPhysicsStepsPerFrame{4U};

        /** 帧步长上限，单位 s。 */
        double MaxFrameDeltaSeconds{0.1};

        /** 角色质量，单位 kg。 */
        double MassKilograms{80.0};

        /** 重力加速度，单位 m/s²。 */
        double Gravity{9.81};

        /** 地面设计牵引系数 @c mu_pattern（与 @ref Pattern 的字段同义，便于单独覆盖）。 */
        double PatternFriction{0.9};

        /** 本帧的探针布局。 */
        DemoContactProbe Probes[MaxDemoProbes]{};

        std::uint32_t ProbeCount{0U};

        /**
         * 逐子体向下支撑查询的量程 @c L，1/2^24 m（规范 §9.7:673 的 @c stepDown + @c proxyBottomOffset）。
         *
         * 默认 @ref DefaultSupportProbeRangeRaw（0.8 m）；@c stepDown 由本后端按 §9.7 逐子体派生，
         * 不单独配置（见 @ref DemoSubBodySupport::StepDownRaw）。
         */
        std::int64_t SupportProbeRangeRaw{DefaultSupportProbeRangeRaw};

        /**
         * §9.7 的 @c proxyFollowRate，1/2^24 m/s；限制每步的代理下包络 / 根骨竖直偏移变化率。
         *
         * 默认 @ref DefaultProxyFollowRateRaw（1.5 m/s）；≤ 0 关闭限速。逐帧限速状态落在
         * @ref DemoHostCharacter::SubBodySupport（宿主持有，内核零持久状态）。
         */
        std::int64_t ProxyFollowRateRaw{DefaultProxyFollowRateRaw};

        /**
         * @brief 身体高度的地面跟随（坡面 / 台阶）；默认关闭，融合 Demo 与测试显式打开。
         *
         * 关闭时行为与旧实现逐位一致：身体高度只由接触、重力与包含层扫掠决定。
         */
        DemoGroundFollowConfig Ground{};

        /**
         * 主动通道的授权。
         *
         * @c Contacts::SolveContacts 只对**通过门控**的接触开放主动通道：`Grants` 为空时
         * `BaseImpulse` 会被整条撤销（规范 §10.3 规则 ④ 的"无授权不发力"）。`GateKind::Always`
         * 是宿主显式声明"这个通道不受接触类别门控"，因此默认给出这一条。
         */
        Locomotion::AuthorityGrant Thrust{};
    };

    /** 运行期状态：全部值语义 POD，可整块快照。 */
    struct DemoHostCharacter
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        Contacts::CollisionSnapshot Snapshot{};

        Contacts::CollisionSnapshot PreviousSnapshot{};

        Contacts::SupportFrame Frame{};

        Contacts::ContactWrench Wrench{};

        Contacts::ContactLedger Ledger{};

        /** 本步构造的接触预算；保留下来供 HUD 与调试层读取牵引数据。 */
        Contacts::ContactBudget Budget{};

        Locomotion::ForcedMomentum PendingForced{};

        Locomotion::ForcedLedger Forced{};

        Physics::StepResult LastResult{};

        std::uint64_t StepIndex{0U};

        /** 本帧命中次数等诊断。 */
        std::uint32_t LastContactCount{0U};

        std::uint32_t LastSweepCount{0U};

        /** 本步实际几何扫掠次数（A-2 口径），见 @ref DemoStepResult::ShapeSweepCount。 */
        std::uint32_t LastShapeSweepCount{0U};

        /**
         * 逐子体支撑表（规范 §9.7 的逐脚地面判定）：@ref StepDemoHostCharacter 每一步重建一次。
         *
         * 表同时**承载去抖状态**（@c HitStreak / @c Confirmed）：内核不引入持久状态
         * （ImplementationNotes §9），逐子体支撑的帧确认只能由宿主跨帧保存。
         */
        DemoSubBodySupportTable SubBodySupport{};

        /**
         * @brief 地面跟随状态（跨步保持）：上一步是否站在地上与上一次的支撑面读数。
         *
         * @c Grounded 是**下一步**决定"水平扫掠是否放过可站立面"的依据，因此必须跨步保持；
         * 内核不引入持久状态（ImplementationNotes §9），与 @c SubBodySupport 的去抖状态同理。
         */
        DemoGroundState Ground{};
    };

    /** 一条探针在角色局部坐标系里的位置与姿态（由调用方从动画姿态算出）。 */
    struct DemoProbePosition
    {
        /** 与 @ref DemoContactProbe::ProbeIndex 对应；宿主按它精确匹配，不依赖数组顺序。 */
        std::uint32_t ProbeIndex{0U};

        HostGeometry::KernelRaw3 Offset{};

        /**
         * 盒局部轴 → 内核系 的姿态四元数，Q0.15，分量序 (x, y, z, w)；非 Box 忽略。
         *
         * 全零视为单位四元数（轴对齐盒），因此只跑球/胶囊的调用方无需写它。
         */
        std::int16_t OrientationX{0};

        std::int16_t OrientationY{0};

        std::int16_t OrientationZ{0};

        std::int16_t OrientationW{0};

        /**
         * @brief 该探针接触面的**附加表面速度**，内核系，1/2^16 m/s；零 = 静态地面。
         *
         * 用途：支撑脚在世界里不是静止的刚体接触点，而是随步态向后“走”的传送带。
         * 宿主给出脚相对身体的运动速度（取反即表面速度），摩擦因此作用在**真实滑移**
         * 上，而不是把整个身体当成在地面上滑动；脚与地面同步时摩擦为零，不同步时
         * 摩擦按 μ·N 把身体拉回步幅。这是接触驱动位移（CBL）与刚性体摩擦模型之间的
         * 唯一换算点，与移动平台的 @c ContactCold::SurfaceVelocity 同一语义。
         */
        HostGeometry::KernelSurfaceVelocity SurfaceVelocity{};
    };

    /**
     * @brief 逐子体支撑查询的输入：**宿主探针表** + 本帧状态相对姿势 + 统一世界（+ 可选内核快照）。
     *
     * 为什么把"世界"放在这里而不是让调用方自己查：查询必须落在 0a 统一后的**那一个**物理世界
     * （§9.1 的分层：几何归宿主的 @c ContainmentProxy，见 @c Cbl/Core/Contacts/Slide.h:213），
     * 这样"内核接触"与"宿主支撑读数"是同一个世界的两份读数，不可能互相矛盾。
     *
     * @note @ref StateOrigin 是**步首**的状态位置（内核系、1/2^24 m）；子体参考点 = 它 + 偏移，
     *       与内核探针查询用的是同一个点。也因此支撑读数与内核接触是**同一时刻**的口径。
     */
    struct DemoSubBodySupportInput
    {
        /** 统一世界；为空时表长为 0。 */
        const HostGeometry::ReferenceWorld* World{nullptr};

        /** 探针表；表长 = @ref ProbeCount（表长变化 ⇒ 支撑表长度跟着变）。 */
        const DemoContactProbe* Probes{nullptr};

        std::uint32_t ProbeCount{0U};

        /**
         * 每探针本帧相对状态位置的偏移与姿态（与内核查询共用同一份数组）。
         *
         * 每个子体**按 @c ProbeIndex 精确匹配**；匹配不到时回落到探针的静态 @c Offset——这与接触层
         * 查询的回退口径完全一致（@c StepDemoHostCharacter 的批次同样这么写），否则"宿主支撑读数"与
         * "内核接触"会读不同的点，合并就失去意义。
         */
        const DemoProbePosition* Poses{nullptr};

        std::uint32_t PoseCount{0U};

        /** 步首状态位置，内核系、1/2^24 m。 */
        HostGeometry::KernelRaw3 StateOrigin{};

        /** 向下查询量程，1/2^24 m；≤ 0 表示只登记身份、不查询。 */
        std::int64_t RangeRaw{0};

        /** 内核快照（只读 actor 0），可为空；非空时把同一帧的内核接触合并进表。 */
        const Contacts::CollisionSnapshot* Snapshot{nullptr};

        /**
         * 支撑策略（规范 §9.7）：提供 @c MaxStepHeight 与 @c MaxSlopeCosRaw。
         *
         * 为空时 @c StepMaxRaw 与 @c SlopeOK 保持 0——本表只登记几何读数，不猜策略。
         */
        const Contacts::SupportPolicy* Policy{nullptr};

        /** §9.7 的 @c proxyFollowRate，1/2^24 m/s；≤ 0 表示不限制（直接跟随目标）。 */
        std::int64_t ProxyFollowRateRaw{0};

        /** 物理步长；用于把 @c ProxyFollowRateRaw 折算成每步的竖直变化上限。 */
        Time::TickDelta Delta{};
    };

    /**
     * @brief 逐子体向下查询统一世界，产出支撑表（规范 §9.7 的逐脚地面判定）。
     *
     * 口径：
     *   * 按探针表**逐条**遍历（下标 = 子体序号 = 输出表下标）；不跳过包含层子体，多足 / 其它
     *     @c contactKind 只是表更长（规范 §9.2）。
     *   * 每个子体：参考点 = @ref DemoSubBodySupportInput::StateOrigin + 本帧偏移；向下扫掠
     *     **子体自身的形状**（盒走精确扫掠 SAT、胶囊 / 球走解析球扫掠），命中法线朝上才算支撑。
     *   * 去抖状态取自 @p InPrevious，写回 @p OutTable；两参数可以是同一个对象（实现先复制每个
     *     条目的上一帧值再写回，别名安全）。
     *
     * @param InInput 查询输入。
     * @param InPrevious 上一帧的支撑表（提供 @c HitStreak / @c Confirmed）。
     * @param OutTable 输出：支撑表；@c Count = 收录的子体数（= @ref ProbeCount，封顶 @ref MaxDemoProbes）。
     * @return @p OutTable 的 @c Count。
     */
    [[nodiscard]] std::uint32_t BuildDemoSubBodySupportTable(const DemoSubBodySupportInput& InInput,
                                                             const DemoSubBodySupportTable& InPrevious,
                                                             DemoSubBodySupportTable& OutTable) noexcept;

    /** 一次物理步的输入。 */
    struct DemoStepInput
    {
        HostGeometry::ReferenceWorld World{};

        /**
         * 每探针相对状态位置的偏移与姿态；未给出的探针回落到配置里的
         * @ref DemoContactProbe::Offset / @c LocalRotation*。
         *
         * 接触层与包含层**共用这一个数组**：包含层子集就是 @c Role != @c ContactProbe 的那些探针
         * （@ref IsDemoContainmentProbe），扫掠时直接读这里同一帧已经算好的 Offset + Orientation*，
         * 不再有第二份"容纳偏移 / 容纳姿态"。这正是"接触形状与包含形状是同一份数据"。
         *
         * @note 偏移**缺失**时：@c BoneNode < 0 的探针回落到 @c DemoContactProbe::Offset；
         *       @c BoneNode >= 0 的探针在包含层被**跳过**（骨骼局部偏移不能当状态相对偏移用）。
         *       @warning 因此"跟骨骼的包含子体忘了写偏移" = 该子体不参与扫掠，位置层会静默少一层防护。
         */
        DemoProbePosition ProbeOffsets[MaxDemoProbes]{};

        std::uint32_t ProbeOffsetCount{0U};

        /**
         * @brief 外部支撑高度（世界 Z），1/2^24 m：调用方按承重脚反解身体应该多高。
         *
         * Valid = 1 时地面跟随直接落到该高度，**不再用身体中心探针决定竖直**；探针仍跑，
         * 只作为接触证据。法线同源（承重脚法线的加权和），用于速度投影与坡度重力。
         * Valid = 0 时逐位退回探针吸附，行为与旧实现一致。
         *
         * 它把"身体多高"的唯一权威交给调用方：竖直不再是地面跟随的猜测，而是承重脚
         * 在地形上的最小二乘解（见 @c DemoHostGroundFollow）。
         */
        std::uint8_t SupportHeightValid{0U};
        std::int64_t SupportHeightRaw{0};
        std::int16_t SupportNormalX{0};
        std::int16_t SupportNormalY{0};
        std::int16_t SupportNormalZ{32767};

        /** 已仲裁的主动冲量（由意图与牵引混合算出），kg·m/s。 */
        Physics::ImpulseVector BaseImpulse{};

        /**
         * 逐探针主动冲量（规范 §4 步骤 5.4b）：与 @ref BaseImpulse 同总量，按接触点的
         * 发力份额分配；求解层把每条冲量施加在对应探针的接触锚点上，产生主动力矩。
         */
        Contacts::ChannelImpulse ChannelImpulses[MaxDemoProbes]{};

        std::uint32_t ChannelImpulseCount{0U};

        /**
         * E-A 只读诊断：≥ 0 时打印该**子体索引**在 @c ContactBudget 里的处境（默认 −1 关闭）。
         *
         * 用于判定「承重形状是否进入 §9.7 的参与集合」——@c ContactKind::Hip 默认不参与地面判定，
         * 因此 @c role = Both 的躯干胶囊即便产生接触，也可能 @c GateOpen = 0、@c N_k = 0、摩擦锥为空。
         */
        std::int32_t TraceBudgetProbe{-1};
    };

    /** 固定物理步的结果。 */
    struct DemoStepResult
    {
        Physics::CanonicalState State{};

        Physics::WorkingState Working{};

        /** 由可通行网格导出的支撑上下文（供下一帧复用）。 */
        Contacts::SupportContext Context{};

        /** 本步实际写入的接触数。 */
        std::uint32_t ContactCount{0U};

        /** 5.4b 逐通道主动冲量绕质心的力矩（N·m）；无通道输入时为 0。 */
        Physics::ImpulseVector ActiveTorque{};

        /** 本步容纳扫掠次数（内核账本口径：每条 Slide 命令一次；@c DisplacementLedger::SweepCount）。 */
        std::uint32_t SweepCount{0U};

        /**
         * 本步**实际几何扫掠**次数（规范 §14.1 A-2 的口径）：每个包含层子体、每条 Slide 命令各算一次。
         *
         * 与 @ref SweepCount 的关系：包含层形状组有 N 个子体（@ref IsDemoContainmentProbe）时，
         * 一条 Slide 命令就要对 N 个子体各扫一次，因此 @c ShapeSweepCount ≈ N × SweepCount
         * （被跳过的子体——半径 ≤ 皮肤、缺每帧姿态——不计）。
         * 内核账本数不出这个量：它只发命令、不碰形状（规范 §9.1 的分层）。
         */
        std::uint32_t ShapeSweepCount{0U};

        /** 本步的地面跟随读数（坡面 / 台阶吸附）；未启用时全 0。 */
        DemoGroundState Ground{};

        /** 本步容纳扫掠的标志位，取值见 @c Contacts::SlideFlag（诊断 / 台账口径）。 */
        std::uint32_t SlideFlags{0U};
    };

    /**
     * @brief 把**模型空间**的子碰撞体中心换算成相对**状态位置**的内核探针偏移。
     *
     * 约定：Demo / glTF 是 Y 上、模型原点在脚底；内核是 Z 上、状态位置在胶囊中心。两者的竖直差
     * 就是 @p InModelOriginOffsetMeters（= −身高/2），映射为
     * @c 内核(X, Y, Z) = (模型 Z, 模型 X, 模型 Y + 原点偏移)。
     *
     * @note 这是子碰撞体跟随动画的**唯一换算口径**。少加原点偏移，检测体会整体高出半个身高，
     *       接触层与位置层会同时失效（脚在空中、身体沉进地面）。
     *
     * @param InModelX 子碰撞体中心 X，模型空间、单位 m。
     * @param InModelY 子碰撞体中心 Y（竖直），模型空间、单位 m。
     * @param InModelZ 子碰撞体中心 Z，模型空间、单位 m。
     * @param InModelOriginOffsetMeters 模型原点相对状态位置的内核 Z 偏移，单位 m（通常为负）。
     * @return 相对状态位置的内核偏移，1/2^24 m；可直接写入 @ref DemoProbePosition::Offset。
     */
    [[nodiscard]] HostGeometry::KernelRaw3 MakeStateRelativeProbeOffset(double InModelX,
                                                                        double InModelY,
                                                                        double InModelZ,
                                                                        double InModelOriginOffsetMeters) noexcept;

    /**
     * @brief 由 Demo 场景构造内核参考世界：地面分区 + 场景盒体（台阶 / 坡 / 障碍）。
     *
     * 坐标映射：Demo 是 Y 上（glTF / SDL 惯例），内核是 Z 上，映射为
     * @c 内核(X, Y, Z) = Demo(-Z, X, Y)。地面按「顶面 z = 高度、向下 1 m」的盒体给出，场景盒体按
     * 调用方已经换算好的 @ref DemoWorldBox 装入；两者在同一个 @c AddBox 循环里写入——参考世界里
     * 不存在"地面"与"几何"之分，因此也不存在第二个物理查询世界。
     *
     * @param InGrounds 地面分区数组；可为 @c nullptr。
     * @param InGroundCount 地面分区数。
     * @param InBoxes 场景盒体数组（台阶 / 坡 / 障碍）；可为 @c nullptr。
     * @param InBoxCount 场景盒体数。
     * @param OutDropped 输出：被丢弃的图元数（容量满或退化盒体）。
     * @return 世界；超容量时返回已装入的部分并置 @p OutDropped 为被丢弃的图元数。
     *
     * @note 图元编号按「先地面、后盒体」的顺序从 1 递增，因此同一 authored 场景的编号是确定的。
     */
    [[nodiscard]] HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                                  std::size_t InGroundCount,
                                                                  const DemoWorldBox* InBoxes,
                                                                  std::size_t InBoxCount,
                                                                  std::uint32_t* OutDropped = nullptr) noexcept;

    /**
     * @brief 只有地面分区的便捷重载；转发到上面的完整版本（@p InBoxes 为空）。
     *
     * 保留它是为了不打断只关心平地的调用方与测试；Demo 的生产路径用的是完整版本，
     * 以免场景几何再次与物理世界脱节。
     */
    [[nodiscard]] HostGeometry::ReferenceWorld BuildDemoHostWorld(const DemoGroundRegion* InGrounds,
                                                                  std::size_t InGroundCount,
                                                                  std::uint32_t* OutDropped = nullptr) noexcept;

    /**
     * @brief 一个足部子碰撞体的**装配输入**：由宿主从骨架 / 蒙皮网格拟合得到。
     *
     * 它就是 `Demo/Animation/FootProbeFit` 的拟合产物。把它做成公开的**纯数据**接口，
     * 是为了让 Demo 与测试装配出**同一份** @c stand 形状组——此前宿主内联装配、测试另抄一份
     * 手写配置，两者已经漂移（测试锁的还是 Stage 5 之前的 3 个包含体），这正是 R7 / R8 无法自动化的
     * 直接原因（见 [Docs/Architecture/Kernel.md](../../../Docs/Architecture/Kernel.md) §6.2）。
     *
     * 空间约定：@c LocalCenter / @c HalfExtents / @c LocalRotation* 是**骨骼局部 / 盒局部**量；
     * @c ModelCenter 是绑定姿势下的**模型空间**盒心，只被 @c ContainmentFootBoxes 回退档的合并盒使用。
     */
    struct DemoFootSubBody
    {
        /** 绑定的骨骼节点下标；足端接触必须跟骨骼，因此应为 >= 0。 */
        std::int32_t BoneNode{-1};

        /** 接触类别（规范 §9.2 的 @c contactKind）：趾盒 @c FootToe、跟盒 @c FootHeel。 */
        Contacts::ContactKind Kind{Contacts::ContactKind::FootToe};

        /** 骨骼**局部空间**里的盒心，1/2^24 m。 */
        HostGeometry::KernelRaw3 LocalCenter{};

        /** 绑定姿势下的**模型空间**盒心，1/2^24 m（只用于 @c ContainmentFootBoxes 档位的合并盒）。 */
        HostGeometry::KernelRaw3 ModelCenter{};

        /** @c Box 的逐轴半长（盒局部轴 = 拟合时的模型轴），1/2^24 m。 */
        HostGeometry::KernelRaw3 HalfExtents{};

        /** 盒局部轴 → 骨骼局部空间 的姿态四元数，Q0.15，分量序 (x, y, z, w)。 */
        std::int16_t LocalRotationX{0};
        std::int16_t LocalRotationY{0};
        std::int16_t LocalRotationZ{0};
        std::int16_t LocalRotationW{0};
    };

    /**
     * @brief @c stand 形状组的**装配输入**（Demo 与测试同一份口径）。
     *
     * 它把"从动画资产与命令行开关里读到的全部自由度"收成一组纯数据：躯干胶囊的参数与角色、足部盒的
     * 拟合结果、以及两个实验开关。@ref BuildDemoStandProbes 只做确定性的字段填充，不碰骨架、不碰几何库，
     * 因此测试可以喂进与实机**逐位相同**的常量来复现 @c stand 的装配（R7 / R8）。
     */
    struct DemoStandAssemblyInput
    {
        /** 参与装配的足部子体数（@c Feet 的有效长度，封顶 4）。 */
        std::uint32_t FootCount{0U};

        /** 足部子体（趾 / 跟盒），由 @c FitFootBox 逐骨拟合。 */
        DemoFootSubBody Feet[MaxDemoFeet]{};

        /** 是否加入根固定躯干胶囊（`--both-no-trunk` 实验档会关掉它）。 */
        bool IncludeCapsule{true};

        /** 躯干胶囊的 @c role：默认 @c Containment（只做包含层扫掠）。 */
        Contacts::ProbeRole CapsuleRole{Contacts::ProbeRole::Containment};

        /** 躯干胶囊的 @c contactKind（诊断身份，默认 @c Hip）。 */
        Contacts::ContactKind CapsuleKind{Contacts::ContactKind::Hip};

        /** 躯干胶囊半径，单位 m。 */
        double CapsuleRadiusMeters{0.4};

        /** 躯干胶囊两球心到中心的距离，单位 m。 */
        double CapsuleHalfHeightMeters{0.515};

        /** 模型原点（脚底）相对状态位置的竖直偏移，单位 m（通常为负）。 */
        double ModelOriginOffsetMeters{-0.915};

        /**
         * 躯干胶囊中心相对**状态位置**的内核 Z 偏移，单位 m（第 3 项：胶囊只罩躯干而不插到脚底）。
         *
         * @c 0 = 旧行为（中心 = 状态位置）。
         */
        double CapsuleCenterOffsetMeters{0.0};

        /** `--both-feet` 实验档：足部盒切成 @c Both（同时进包含层），两层 skin 拧成一个值。 */
        bool BothFeet{false};

        /** @c BothFeet 关闭时是否额外加入 2 个根固定合并脚盒（Stage 5 之前的行为，回退开关）。 */
        bool ContainmentFootBoxes{false};

        /** 包含层 skin 的**离散化常量**，单位 m（规范 §9.3：与包含层形状集无关）。 */
        double ContainmentSkinMeters{0.006};
    };

    /** @ref BuildDemoStandProbes 的装配结果：容量计数与两层生效 skin。 */
    struct DemoStandAssembly
    {
        /** 写入 @ref DemoHostCharacterConfig::ProbeCount 的探针数。 */
        std::uint32_t ProbeCount{0U};

        /** 接触探针数（@c Role != @c Containment 的子体）。 */
        std::uint32_t ContactProbeCount{0U};

        /** 包含体数（@ref IsDemoContainmentProbe 的子体）。 */
        std::uint32_t ContainmentShapeCount{0U};

        /** 接触层生效 skin（诊断量；逐子体写在探针自己的 @c SkinWidthRaw 上），1/2^24 m。 */
        std::int32_t ContactSkinRaw{0};

        /** 包含层生效 skin（整组同值，同时写进 @ref DemoHostCharacterConfig::Support），1/2^24 m。 */
        std::int32_t ContainmentSkinRaw{0};

        /** 本次装配采用的实验档位。 */
        bool BothFeet{false};

        /** 足部子体数是否触到 @ref MaxDemoProbes 而被截断。 */
        bool Truncated{false};
    };

    /**
     * @brief 装配 @c stand 形状组的探针表与两层 skin（Demo 与测试的**单一**装配口径）。
     *
     * 装配顺序与字段来源（规范 §9.2 / §9.3）：
     *   1. 躯干胶囊（可选，根固定，默认 @c Containment）；
     *   2. 足部趾 / 跟盒（跟骨骼，默认 @c ContactProbe；@c BothFeet 档切成 @c Both）；
     *   3. @c ContainmentFootBoxes 回退档的两只根固定合并脚盒（默认关闭）。
     * 随后写入两层 skin：接触层逐子体 @c max(最小半长 10%, 8 mm)；包含层取
     * @ref DemoStandAssemblyInput::ContainmentSkinMeters 的**常量**（不随形状集变化）。
     *
     * @param InInput 装配输入；纯数据，不查询任何几何。
     * @param InOutConfig 就地写 @c Probes / @c ProbeCount / @c Support.SkinWidth；其余字段不动。
     * @return 装配结果（计数与两层 skin）。
     *
     * @note 这条函数只负责**装配**，不产生任何外观输出；验收打印在调用方完成。
     */
    [[nodiscard]] DemoStandAssembly BuildDemoStandProbes(const DemoStandAssemblyInput& InInput,
                                                         DemoHostCharacterConfig& InOutConfig) noexcept;

    /** @return 默认的人形地面配置（走 / 跑 / 跳三档 + 人形地面模式）。 */
    [[nodiscard]] DemoHostCharacterConfig MakeDemoHostCharacterConfig(double InMassKilograms) noexcept;

    /**
     * @brief 推进一个恒定物理步：探测 → 快照 → 支撑 → 接触求解 → 容纳扫掠。
     *
     * @return 本步的状态、工位层与诊断计数。
     */
    [[nodiscard]] DemoStepResult StepDemoHostCharacter(DemoHostCharacter& InOutCharacter,
                                                       const DemoHostCharacterConfig& InConfig,
                                                       const DemoStepInput& InInput) noexcept;

    /** @return 由规范化状态重建的速度，单位 m/s。 */
    [[nodiscard]] Physics::VelocityVector GetDemoHostVelocity(const DemoHostCharacter& InCharacter) noexcept;
}  // namespace Cbl::Host::Backend
