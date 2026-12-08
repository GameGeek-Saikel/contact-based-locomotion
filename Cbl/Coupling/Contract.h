// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Contract.h
 * @brief 协同层契约（规范 §2.2 / §13.3 / §13.7）：下行 \c MotionQuery、上行 \c MotionReport、
 *        根运动账 \c MotionLedger 与高度请求 \c HeightRequest 的**量化 POD 定义**。
 *
 * 边界：
 *   * 本文件只定义**跨层数据**：字段、容量、量化域与校验。不定义姿态求值、不写位移状态。
 *   * 全部字段是定标整数；浮点只出现在宿主侧的换算（见 \c Cbl/Math/Quantization.h）。
 *   * 朝向用 **Q0.15 单位向量**表达，与 \c Physics::CanonicalState 同口径：内核不引入三角函数，
 *     坐标旋转用单位向量做两次乘加即可（见 \c Coupling::RotateLocalToWorld）。
 *
 * 量化域：
 *   | 量 | 类型 | 量子 |
 *   |---|---|---|
 *   | 位置、锚点、位移 | \c Math::PositionScalar | 1/4096 m |
 *   | 速度、重力 | \c Math::SpeedScalar | 1/65536 m/s |
 *   | 角度、角速度 | \c Math::AngleScalar | 1/65536 rad |
 *   | 方向 | \c int16_t | Q0.15 |
 *   | 比例（摩擦、置信度、增益、衰减） | \c std::uint16_t | Q1.15，1.0 = 32767 |
 */

#pragma once

#include <Cbl/Coupling/MotionData.h>
#include <Cbl/Math/Detail/PodTraits.h>
#include <Cbl/Math/Scalars.h>

#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    /** Maximum per-limb coupling channels. */
    inline constexpr std::uint32_t MaxCouplingChannels{8U};

    // The fixed contract layout is identified by the build itself: all layers are compiled from
    // one source tree, so the query and the report carry no layout tag and validation never
    // compares one. A block that does not match the compiled layout is rejected by the capacity
    // and unit checks instead.

    /** 未来轨迹采样数（规范 §13.7 的 0.2 / 0.4 / 0.6 / 0.8 / 1.0 / 1.2 s）。 */
    inline constexpr std::uint32_t MaxTrajectorySamples{6U};

    /** 支撑平面容量：与上行通道同口径，逐脚一项。 */
    inline constexpr std::uint32_t MaxSupportPlanes{MaxCouplingChannels};

    /** 环境代理容量（规范 §13.1 的障碍足迹）。 */
    inline constexpr std::uint32_t MaxEnvironmentProxies{8U};

    /** Q1.15 的 1.0：16 位无符号分数量的满值。 */
    inline constexpr std::uint16_t UnitFraction{32767U};

    /**
     * @brief 位移权威模式（规范 §13.2）。
     *
     * \c Kernel 与 \c Decoupled 都由代码位移、账本把残差写进姿势偏移；\c Blended 把残差
     * 低通到有界偏移；\c Coupled 把根位移作为请求交回求解层，账本本身不写偏移。
     */
    enum class AuthorityMode : std::uint8_t
    {
        Kernel = 0U,

        Blended = 1U,

        Coupled = 2U,

        Decoupled = 3U,
    };

    /** \c MotionQuery::Flags 的取值。 */
    enum class QueryFlag : std::uint32_t
    {
        None = 0U,

        /** 至少一只脚由求解层确认接地；动画据此启用脚锁与重基。 */
        Grounded = 1U,

        /** 本 tick 发生过传送：账本、锚点与偏移全部清空。 */
        Teleport = 2U,

        /** 本 tick 是回滚重放：同上，且不累计残差。 */
        Rollback = 4U,
    };

    /** \c SupportPlane::Flags 的取值。 */
    enum class SupportPlaneFlag : std::uint32_t
    {
        None = 0U,

        /** 平面来自已确认接触，而不是包围盒下限的兜底估计。 */
        Confirmed = 1U,

        Toe = 2U,

        Heel = 4U,

        /** 移动平台：平面点随平台速度更新。 */
        Moving = 8U,
    };

    /** 上行报告的位移来源（决定账本拿什么与内核位移对账）。 */
    enum class MotionDeltaSource : std::uint8_t
    {
        /** 根运动提取：\c RootDelta 是本 tick 的动画根位移。 */
        RootMotion = 0U,

        /**
         * 原地片段 + 距离匹配：没有根位移，用距离曲线推进量 \c DistanceDelta 沿角色前向对账。
         *
         * 距离曲线只解释**水平**推进；竖直由地面重基负责，不参与残差。
         */
        DistanceCurve = 1U,
    };

    /** 账本、高度请求与对账结果共用的**事件位**：只描述本 tick 发生了什么。 */
    enum class CouplingEvent : std::uint32_t
    {
        None = 0U,

        /** 权威模式在本 tick 切换（切换 tick 单写）。 */
        ModeSwitched = 1U,

        /** 根残差超出账本上限，已按上限裁剪。 */
        ResidualClamped = 2U,

        /** 账本要求释放脚锚与脚锁（裁剪、模式切换、传送、报告过期）。 */
        ReleaseFootLocks = 4U,

        /** \c Coupled 模式：根位移已作为请求交回求解层。 */
        CoupledRequest = 8U,

        /** 高度请求被夹到 [-maxDrop, +maxStep]。 */
        HeightClamped = 16U,

        /** 账本因传送 / 回滚被清空。 */
        LedgerReset = 32U,

        /** 上行报告比当前 tick 更旧：锚点失效，本 tick 只用查询自身的数据。 */
        StaleReport = 64U,

        /** 本 tick 没有任何已确认支撑平面：高度请求保持 0。 */
        NoSupport = 128U,
    };

    [[nodiscard]] constexpr bool HasCouplingEvent(std::uint32_t InFlags, CouplingEvent InEvent) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InEvent)) != 0U;
    }

    [[nodiscard]] constexpr bool HasQueryFlag(std::uint32_t InFlags, QueryFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr bool HasSupportPlaneFlag(std::uint32_t InFlags, SupportPlaneFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** 一帧未来轨迹采样：相对查询位置的世界位移、速度方向与时刻。 */
    struct TrajectorySample
    {
        Math::PositionScalar X{};

        Math::PositionScalar Y{};

        Math::PositionScalar Z{};

        /** 该时刻的水平速度方向，Q0.15；零向量表示该段没有推进。 */
        std::int16_t DirectionX{0};

        std::int16_t DirectionY{0};

        std::int16_t DirectionZ{0};

        /** 采样时刻，单位 1/1024 s（6 段覆盖 0.2–1.2 s）。 */
        std::uint16_t TimeMilliseconds{0U};
    };

    static_assert(Math::IsPodContract<TrajectorySample>(), "轨迹采样必须可平凡复制且标准布局");

    /** 支撑平面：世界点 + 法线 + 表面速度 + 材质摩擦。 */
    struct SupportPlane
    {
        Math::PositionScalar PointX{};

        Math::PositionScalar PointY{};

        Math::PositionScalar PointZ{};

        std::int16_t NormalX{0};

        std::int16_t NormalY{0};

        std::int16_t NormalZ{0};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved1{0U};

        Math::SpeedScalar VelocityX{};

        Math::SpeedScalar VelocityY{};

        Math::SpeedScalar VelocityZ{};

        /** 静摩擦系数，Q1.15。 */
        std::uint16_t Friction{0U};

        /** 绑定的上行通道下标；与通道无对应关系时写 @c 0xFF。 */
        std::uint16_t Channel{0x00FFU};

        std::uint32_t Flags{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved0{0U};
    };

    static_assert(Math::IsPodContract<SupportPlane>(), "支撑平面必须可平凡复制且标准布局");

    /** 环境代理：水平足迹椭圆（X/Y）+ 竖直范围 Z（规范 §13.1）。 */
    struct EnvironmentProxy
    {
        Math::PositionScalar CenterX{};

        Math::PositionScalar CenterY{};

        Math::PositionScalar CenterZ{};

        Math::PositionScalar RadiusX{};

        Math::PositionScalar RadiusY{};

        Math::PositionScalar HeightMin{};

        Math::PositionScalar HeightMax{};

        std::uint16_t Type{0U};

        /** 置信度，Q1.15。 */
        std::uint16_t Confidence{0U};

        std::uint32_t Reserved{0U};
    };

    static_assert(Math::IsPodContract<EnvironmentProxy>(), "环境代理必须可平凡复制且标准布局");

    /**
     * @brief 下行查询（规范 §2.2 的"求解 -> 动画"边界）。
     *
     * 由求解层在状态写入之后生成；动画层只读。\c Trajectory / \c Supports / \c Environment
     * 是动画搜索的输入，求解层不解释它们。
     */
    struct MotionQuery
    {
        std::uint64_t Tick{0U};

        /** 本步时长，单位 µs（1/1e6 s）。 */
        std::uint32_t DeltaMicroseconds{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved10{0U};

        Math::PositionScalar PositionX{};

        Math::PositionScalar PositionY{};

        Math::PositionScalar PositionZ{};

        Math::SpeedScalar VelocityX{};

        Math::SpeedScalar VelocityY{};

        Math::SpeedScalar VelocityZ{};

        /** 身体前向：水平单位向量，Q0.15。零向量等价于 +X。 */
        std::int16_t FacingX{UnitFraction};

        std::int16_t FacingY{0};

        Math::AngleScalar YawRate{};

        AuthorityMode Mode{AuthorityMode::Blended};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        /** @ref QueryFlag 的位组合。 */
        std::uint32_t Flags{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved5{0U};

        TrajectorySample Trajectory[MaxTrajectorySamples]{};

        SupportPlane Supports[MaxSupportPlanes]{};

        std::uint32_t SupportCount{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved3{0U};

        EnvironmentProxy Environment[MaxEnvironmentProxies]{};

        std::uint32_t EnvironmentCount{0U};

        std::uint32_t RequiredClipTags{0U};

        std::uint32_t ExcludedClipTags{0U};

        std::uint32_t MaxCandidateFrameOffset{0xFFFFFFFFU};

        Math::SpeedScalar Gravity{};

        /** 动画时间缩放，Q1.15；1.0 为 authored 速率。 */
        std::uint16_t TimeScale{UnitFraction};

        std::uint16_t Reserved2{0U};

        // ===== Motion contract blocks =====
        // The fields above remain the kernel-authored base block. The blocks below
        // carry the contact plan, phase/pattern state, per-limb physical data, support
        // geometry, trajectory envelope, and aim target consumed by the PCMF.

        /** Canonical body position in the kernel frame, 20.12 m. */
        MotionVector BodyPosition{};

        /** Canonical body velocity, 16.16 m/s. */
        MotionVector BodyVelocity{};

        /** Body facing, Q0.15 horizontal unit vector. */
        MotionDirection BodyFacing{};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved6{0U};

        MotionAngle BodyYawRate{0};

        /** Accounted body height above the support plane, 20.12 m. */
        MotionHeight BodyHeight{0};

        std::uint32_t StateEpoch{0U};

        std::uint32_t ModeEpoch{0U};

        std::uint32_t FieldEpoch{0U};

        std::uint32_t SkeletonId{0U};

        std::uint16_t SnapshotAge{0U};

        std::uint16_t StyleId{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved7{0U};

        std::uint64_t HostProbeHash{0U};

        std::uint64_t SnapshotHash{0U};

        /** Body mass in grams; used for expected load/impulse and force response. */
        std::uint32_t MassGrams{0U};

        /** Motion-level flags (grounded, teleport, rollback, saturation). */
        std::uint32_t MotionFlags{0U};

        std::uint32_t PhaseEpoch{0U};

        MotionFraction BodyPhase{0U};

        MotionFraction LimbPhase[MaxMotionLimbs]{};

        MotionFraction PhaseRate{0U};

        MotionFraction PhaseConfidence[MaxMotionLimbs]{};

        std::uint32_t PatternId{0U};

        std::uint32_t ContactRegimeId{0U};

        std::uint32_t DirectionId{0U};

        std::uint32_t TerrainId{0U};

        std::uint32_t AppliedPlanId{0U};

        std::uint32_t ProposedPlanId{0U};

        std::uint16_t PlanLeaseTicks{0U};

        std::uint16_t PlanLeaseRemaining{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved11{0};

        MotionAngle AimYaw{0};

        MotionAngle TorsoYaw{0};

        MotionTrajectorySample MotionTrajectory[MaxMotionTrajectorySamples]{};

        std::uint32_t MotionTrajectoryCount{0U};

        MotionLimb Limbs[MaxMotionLimbs]{};

        std::uint32_t LimbCount{0U};

        MotionContactPoint ContactPoints[MaxContactPoints]{};

        std::uint32_t ContactPointCount{0U};

        MotionSupport MotionSupports[MaxMotionSupports]{};

        std::uint32_t MotionSupportCount{0U};

        MotionContactFrame ContactFrames[MaxContactFrames]{};

        std::uint32_t ContactFrameCount{0U};

        /** Committed plan in force for this tick; a draft never reaches the kernel. */
        ContactPlan AppliedPlan{};

        MotionPosition EnvironmentHeights[MaxEnvironmentHeights]{};

        std::uint32_t EnvironmentHeightCount{0U};

        MotionFraction EnvironmentConfidence{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint16_t Reserved8{0U};

        /** Tick kind resolved by the coupling layer for this tick. */
        PlanTickKind TickKind{PlanTickKind::Replan};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint8_t Reserved4[3]{};

        // ===== Intent block (drive model): unit direction, magnitude, drive enable =====

        /** Intent direction: horizontal unit vector, Q0.15. */
        MotionDirection IntentDirection{};

        /** Intent magnitude on the state ladder, Q0.15 in [0, 1]. */
        MotionFraction IntentMagnitude{0U};

        /** Drive-enable bit; the per-plant switch still gates the drive and the absorption. */
        std::uint8_t DriveEnable{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint8_t Reserved9[3]{};

        /** One-based ladder state selected from the baked profile; 0 when no state is selected. */
        std::uint32_t LadderStateId{0U};

        /** Explicit tail padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t ReservedTail{0U};
    };

    static_assert(alignof(MotionQuery) == 8U, "downlink query must be 8-byte aligned");
    static_assert(Math::IsPodContract<MotionQuery>(), "下行查询必须可平凡复制且标准布局");

    /**
     * @brief 上行报告（规范 §2.2 的"动画 -> 求解"边界，1 tick 闩锁）。
     *
     * \c RootDelta 是**角色局部**位移；求解层用 \c MotionQuery::Facing 把它转成世界，
     * 与自身位移对账。逐足物理量只有一个驱动块 \c Limbs，动画只回声、不创作。
     */
    struct MotionReport
    {
        std::uint64_t Tick{0U};

        /** Explicit padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved4{0U};

        /** Explicit padding: the first 20.12 position starts at an 8-byte boundary. */
        std::uint32_t Reserved5{0U};

        Math::PositionScalar RootDeltaX{};

        Math::PositionScalar RootDeltaY{};

        Math::PositionScalar RootDeltaZ{};

        /**
         * @brief 动画距离曲线在本 tick 的推进量（沿角色前向，m）。
         *
         * 原地片段没有根位移；距离匹配把播放位置按这条曲线对齐，它与代码位移的差
         * 就是规范 §13.6 的滑移来源。\c DeltaSource == DistanceCurve 时账本读它。
         */
        Math::PositionScalar DistanceDelta{};

        /** 本 tick 动画根的朝向增量。 */
        Math::AngleScalar RootDeltaYaw{};

        /** 根骨前向与代理前向的夹角（不是增量）；求解层的 50° 原地转身判据用它。 */
        Math::AngleScalar RootBoneYawOffset{};

        Math::PositionScalar BalanceProjectionX{};

        Math::PositionScalar BalanceProjectionY{};

        Math::PositionScalar BalanceProjectionZ{};

        Math::PositionScalar MinFootHeight{};

        /** 支撑脚世界滑移 ÷ 身体水平速度，Q1.15；0 = 完全锁定。 */
        std::uint16_t FootSlipRatio{UnitFraction};

        std::uint16_t Reserved0{0U};

        /** 动画质量标记（位定义由动画运行时给出，协同层只透传）。 */
        std::uint32_t QualityFlags{0U};

        /** @ref MotionDeltaSource 的取值。 */
        std::uint8_t DeltaSource{0U};

        std::uint8_t Reserved1{0U};

        std::uint16_t Reserved2{0U};

        // ===== Motion contract blocks =====

        std::uint32_t StateEpoch{0U};

        std::uint32_t FieldEpoch{0U};

        std::uint32_t SkeletonId{0U};

        /** Number of valid local joints in the caller-owned pose buffer. */
        std::uint32_t PoseJointCount{0U};

        std::uint32_t PhaseEpoch{0U};

        MotionFraction BodyPhase{0U};

        MotionFraction LimbPhase[MaxMotionLimbs]{};

        MotionFraction PhaseConfidence[MaxMotionLimbs]{};

        MotionFraction PhaseRate{0U};

        std::uint32_t PatternId{0U};

        std::uint32_t ContactRegimeId{0U};

        std::uint32_t DirectionId{0U};

        std::uint32_t TerrainId{0U};

        std::uint32_t PhaseFlags{0U};

        std::uint32_t AppliedPlanId{0U};

        std::uint32_t ProposedPlanId{0U};

        std::uint8_t TickKind{0U};

        /** True when \c PlanDraft contains a draft for the next tick. */
        std::uint8_t HasPlanDraft{0U};

        std::uint16_t MotionReserved0{0U};

        /** Draft for the next tick; produced only on a replan tick. */
        ContactPlan PlanDraft{};

        MotionAnchor Anchors[MaxMotionLimbs]{};

        MotionPosition RootTravel[3]{};

        MotionAngle RootTravelYaw{0};

        MotionPosition PoseRootOffset[3]{};

        MotionPosition PoseCorrection[3]{};

        MotionAngle PoseCorrectionYaw{0};

        MotionDisplayRoot DisplayRoot{};

        MotionForceResponse ForceResponse[MaxMotionLimbs]{};

        MotionImpulse ContactCorrection[MaxMotionLimbs]{};

        MotionImpulse PredictionDebt[MaxMotionLimbs]{};

        MotionImpulse PredictionRepay[MaxMotionLimbs]{};

        MotionEnergySummary Energy{};

        MotionAngularSummary Angular{};

        MotionContactHole ContactHoles[MaxContactHoles]{};

        std::uint32_t ContactHoleCount{0U};

        std::uint32_t MotionQualityFlags{0U};

        /**
         * @brief The per-limb drive block echoed from the evaluated plants.
         *
         * The animation layer copies the kernel's numbers; it never authors them. This is the
         * only report-side per-limb block and the only applied force and impulse channel.
         */
        MotionLimb Limbs[MaxMotionLimbs]{};

        /** Number of valid entries in \c Limbs; 0 when the host reports no drive echo. */
        std::uint32_t LimbCount{0U};

        /** Explicit tail padding: keeps the byte-wise contract free of implicit holes. */
        std::uint32_t Reserved3{0U};
    };

    static_assert(Math::IsPodContract<MotionReport>(), "上行报告必须可平凡复制且标准布局");

    /** 根运动账（规范 §13.4）：残差、衰减与模式迟滞的持久状态。 */
    struct MotionLedger
    {
        AuthorityMode Mode{AuthorityMode::Blended};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        /** 对请求模式的连续请求 tick 数（迟滞计数）；与当前模式一致或切换后清零。 */
        std::uint32_t ModeTicks{0U};

        /** 本 tick 的**未裁剪**根残差（世界，m）。 */
        Math::PositionScalar RootResidualX{};

        Math::PositionScalar RootResidualY{};

        Math::PositionScalar RootResidualZ{};

        /** 本 tick 的未裁剪朝向残差。 */
        Math::AngleScalar RootResidualYaw{};

        /** 本 tick 使用的衰减因子，Q1.15；用于回放核对。 */
        std::uint16_t ResidualDecay{UnitFraction};

        std::uint16_t Reserved2{0U};

        /** 残差模长上限（m），由配置写入账本以便回放复现同一裁剪。 */
        Math::PositionScalar MaxResidual{};

        /** @ref CouplingEvent 的位组合；只含**本 tick** 的事件。 */
        std::uint32_t Flags{0U};

        std::uint32_t Reserved3{0U};
    };

    static_assert(Math::HasSizeAndAlign<MotionLedger, 56U, 8U>(), "根运动账必须是 56 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<MotionLedger>(), "根运动账必须可平凡复制且标准布局");

    /**
     * @brief Coupling ledger for the motion loop.
     *
     * The ledger owns the plan handoff, predicted/anchor error, bounded pose/contact
     * correction, and prediction debt. It never carries canonical body state and it is
     * not a second displacement writer.
     */
    struct MotionLedgerState
    {
        std::uint32_t AppliedPlanId{0U};

        std::uint32_t ProposedPlanId{0U};

        std::uint8_t TickKind{0U};

        std::uint8_t PlanStateRaw{0U};

        std::uint16_t SnapshotAge{0U};

        std::uint32_t PlanValidFrom{0U};

        std::uint32_t PlanValidTo{0U};

        std::uint32_t PlanLeaseTicks{0U};

        std::uint32_t LeaseRemaining{0U};

        std::uint32_t PhaseEpoch{0U};

        std::uint32_t FieldEpoch{0U};

        std::uint32_t SkeletonId{0U};

        std::uint32_t PredictionFlags{0U};

        std::uint32_t Flags{0U};

        /** Per-limb absolute anchor error between prediction and actual, 20.12 m. */
        MotionPosition AnchorError[MaxMotionLimbs]{};

        /** Per-limb impulse debt and repayment, 1/65536 kg m/s. */
        MotionImpulse PredictionDebt[MaxMotionLimbs]{};

        MotionImpulse PredictionRepay[MaxMotionLimbs]{};

        /** Bounded pose correction in the kernel frame, 20.12 m. */
        MotionPosition PoseCorrection[3]{};

        MotionAngle PoseCorrectionYaw{0};

        /** Bounded contact/force correction for the next step, 1/65536 kg m/s. */
        MotionImpulse ContactCorrection[MaxMotionLimbs]{};

        /** Limbs whose anchors were released by a committed plan change. */
        std::uint32_t ReleasedAnchorMask{0U};

        /** Ticks since the last actual report used for prediction. */
        std::uint32_t PredictionAge{0U};

        MotionContactHole ContactHoles[MaxContactHoles]{};

        std::uint32_t ContactHoleCount{0U};

        std::uint32_t Reserved{0U};
    };

    static_assert(Math::IsPodContract<MotionLedgerState>(), "motion ledger must be trivially copyable");

    /** 高度请求（规范 §13.3）：求解层在包含层扫掠后应用。 */
    struct HeightRequest
    {
        /** 身体代理下包络目标位移，m。 */
        Math::PositionScalar Delta{};

        std::uint32_t Priority{0U};

        /** @ref CouplingEvent 中与高度相关的事件位。 */
        std::uint32_t Flags{0U};
    };

    static_assert(Math::HasSizeAndAlign<HeightRequest, 16U, 8U>(), "高度请求必须是 16 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<HeightRequest>(), "高度请求必须可平凡复制且标准布局");

    /** 1 tick 闩锁（上行报告）：本 tick 求解器读到的是上一 tick 的产出。 */
    struct MotionReportLatch
    {
        MotionReport Up{};

        MotionReport Served{};

        std::uint8_t Primed{0U};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        std::uint32_t Reserved2{0U};
    };

    static_assert(alignof(MotionReportLatch) == 8U, "report latch must be 8-byte aligned");
    static_assert(Math::IsPodContract<MotionReportLatch>(), "报告闩锁必须可平凡复制且标准布局");

    /** 三维姿态偏移，单位 m。 */
    struct PoseOffset
    {
        double X{0.0};

        double Y{0.0};

        double Z{0.0};
    };

    /** 账本输出的姿态修正（**内核系**：X/Y 水平、Z 上）：位移与朝向。桥接层负责换到模型轴序。 */
    struct PoseAdjustment
    {
        PoseOffset Translation{};

        float Yaw{0.0F};
    };

    static_assert(Math::IsPodContract<PoseAdjustment>(), "姿态修正必须可平凡复制且标准布局");

    /** 契约校验结果。 */
    enum class ContractError : std::uint32_t
    {
        None = 0U,

        SupportCountOutOfRange = 2U,

        EnvironmentCountOutOfRange = 4U,

        MotionCountOutOfRange = 6U,

        InvalidPlan = 7U,

        InvalidPose = 8U,

        PlanNotExecutable = 9U,

        /** 意图块：方向不是单位向量，或幅度/使能位越界。 */
        InvalidIntent = 10U,

        /** 逐足驱动块：植物 id、计数器、滑移或标志位不自洽。 */
        InvalidDriveLimb = 11U,

        /** 传给内核的计划视图：有效性窗口、掩码或逐足窗口不自洽。 */
        InvalidDrivePlan = 12U,
    };

    /**
     * @return 方向是否为 Q0.15 单位向量（每个轴允许一个量化步长以内的模长误差）。
     *
     * 意图方向必须可归一化成单位向量；零向量的模长为零，不满足单位模长，因此被拒绝。
     */
    [[nodiscard]] constexpr bool IsUnitDirection(const MotionDirection& InDirection) noexcept
    {
        constexpr std::int64_t one{static_cast<std::int64_t>(MotionFractionOne)};
        constexpr std::int64_t tolerance{4 * one};
        const std::int64_t x{static_cast<std::int64_t>(InDirection.X)};
        const std::int64_t y{static_cast<std::int64_t>(InDirection.Y)};
        const std::int64_t z{static_cast<std::int64_t>(InDirection.Z)};
        const std::int64_t lengthSquared{(x * x) + (y * y) + (z * z)};
        return (lengthSquared >= ((one * one) - tolerance)) && (lengthSquared <= ((one * one) + tolerance));
    }

    /**
     * @brief 校验逐足驱动块（查询与报告共用）。
     *
     * 只读取前 @p InCount 项。规则：摆动足不携带植物计数器；非摆动接触可以不带植物 id（宿主
     * 没有内核植物记录时），但一旦给出就必须非零；冲量/法向载荷/滑移非负；传动比是 Q0.15；
     * \c ImpulseShort 与非零剩余冲量一致；未定义的标志位被拒绝。@p InCount 为 0 表示宿主
     * 没有驱动块可校验。
     */
    [[nodiscard]] constexpr ContractError ValidateMotionLimbs(const MotionLimb* InLimbs, std::uint32_t InCount) noexcept
    {
        if (InCount > MaxMotionLimbs)
        {
            return ContractError::MotionCountOutOfRange;
        }
        for (std::uint32_t limb{0U}; limb < InCount; ++limb)
        {
            const MotionLimb& data{InLimbs[limb]};
            if ((data.Flags & static_cast<std::uint16_t>(~MotionLimbFlagMask)) != 0U)
            {
                return ContractError::InvalidDriveLimb;
            }
            if ((data.PlantId != 0U) && (data.Contact == ContactState::Swing))
            {
                return ContractError::InvalidDriveLimb;
            }
            if ((data.RemainingImpulse < 0) || (data.DeliveredImpulse < 0) || (data.NormalLoad < 0) ||
                (data.Traction < 0) || (data.Slip < 0))
            {
                return ContractError::InvalidDriveLimb;
            }
            if (data.Transmission > MotionFractionOne)
            {
                return ContractError::InvalidDriveLimb;
            }
            if (HasMotionLimbFlag(data.Flags, MotionLimbFlag::ImpulseShort) && (data.RemainingImpulse <= 0))
            {
                return ContractError::InvalidDriveLimb;
            }
            if (data.Contact == ContactState::Swing)
            {
                if ((data.PlantId != 0U) || (data.LimbClock != 0U) || (data.RemainingImpulse != 0) ||
                    (data.DeliveredImpulse != 0) || (data.NormalLoad != 0) || (data.Traction != 0) ||
                    (data.Transmission != 0U))
                {
                    return ContractError::InvalidDriveLimb;
                }
            }
        }
        return ContractError::None;
    }

    /**
     * @brief Validate plan capacity, validity window, lease, and frame references.
     *
     * The expected load arrays are checked only where the support schedule marks a
     * stance tick: each such tick must carry a positive normal impulse and a load
     * share that sums to one within one Q0.15 quantum.
     */
    [[nodiscard]] constexpr ContractError ValidateContactPlan(const ContactPlan& InPlan) noexcept
    {
        if (InPlan.PlanValidTo < InPlan.PlanValidFrom)
        {
            return ContractError::InvalidPlan;
        }
        if ((InPlan.PlanValidTo - InPlan.PlanValidFrom) > MaxPlanHorizon)
        {
            return ContractError::InvalidPlan;
        }
        if ((InPlan.PlanLeaseTicks > MaxPlanHorizon) || (InPlan.MaxLeaseTicks > MaxPlanHorizon) ||
            (InPlan.SupportScheduleCount > MaxPlanHorizon) ||
            (InPlan.CandidateCount > (MaxMotionLimbs * MaxFootholdCandidates)))
        {
            return ContractError::InvalidPlan;
        }
        if ((InPlan.State == PlanState::Rejected) || (InPlan.State == PlanState::NoPlan))
        {
            return ContractError::None;
        }
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            const MotionLimbPlan& limbPlan{InPlan.Limbs[limb]};
            if ((limbPlan.ContactFrameCount > MaxContactFrames) ||
                ((limbPlan.ContactFrameCount > 0U) &&
                 ((limbPlan.ContactFrameBase + limbPlan.ContactFrameCount) > MaxContactFrames)))
            {
                return ContractError::InvalidPlan;
            }
        }
        const std::uint32_t tickCount{(InPlan.SupportScheduleCount < MaxPlanHorizon) ? InPlan.SupportScheduleCount
                                                                                     : MaxPlanHorizon};
        for (std::uint32_t tick{0U}; tick < tickCount; ++tick)
        {
            const std::uint8_t mask{InPlan.SupportSchedule[tick]};
            std::uint32_t shareSum{0U};
            bool stance{false};
            for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
            {
                if ((mask & (1U << limb)) == 0U)
                {
                    continue;
                }
                stance = true;
                if ((InPlan.ExpectedNormalImpulse[limb][tick] <= 0) || (InPlan.ExpectedLoadShare[limb][tick] == 0U) ||
                    (InPlan.ExpectedLoadShare[limb][tick] > MotionFractionOne))
                {
                    return ContractError::InvalidPlan;
                }
                shareSum += InPlan.ExpectedLoadShare[limb][tick];
            }
            if (stance && ((shareSum + 2U) < static_cast<std::uint32_t>(MotionFractionOne)))
            {
                return ContractError::InvalidPlan;
            }
        }
        return ContractError::None;
    }

    /** @return Whether \p InPlan is committed and valid at \p InTick. */
    [[nodiscard]] constexpr bool IsPlanExecutable(const ContactPlan& InPlan, std::uint32_t InTick) noexcept
    {
        return (InPlan.State == PlanState::Committed) && (InPlan.PlanValidFrom <= InTick) &&
               (InTick < InPlan.PlanValidTo);
    }

    /**
     * @brief 校验宿主要传给内核的计划视图 \c DrivePlanView。
     *
     * 规则：有效性窗口非空且不超过计划地平线；掩码只使用 8 条腿的位；掩码位与逐足窗口
     * 一一对应（置位当且仅当 \c ReleaseTick > \c PlantTick）。计划 id 来自内核，不在这里比较。
     */
    [[nodiscard]] constexpr ContractError ValidateDrivePlanView(const DrivePlanView& InView) noexcept
    {
        if ((InView.ValidTo < InView.ValidFrom) || ((InView.ValidTo - InView.ValidFrom) > MaxPlanHorizon))
        {
            return ContractError::InvalidDrivePlan;
        }
        if ((InView.LimbMask & static_cast<std::uint32_t>(~MotionAllLimbsMask)) != 0U)
        {
            return ContractError::InvalidDrivePlan;
        }
        for (std::uint32_t limb{0U}; limb < MaxMotionLimbs; ++limb)
        {
            const bool listed{(InView.LimbMask & (1U << limb)) != 0U};
            const bool windowed{InView.ReleaseTick[limb] > InView.PlantTick[limb]};
            if (listed != windowed)
            {
                return ContractError::InvalidDrivePlan;
            }
        }
        return ContractError::None;
    }

    /**
     * @brief 校验查询的容量、意图块、逐足驱动块与计划块。
     *
     * 布局由同一源码树编译期确定，查询不带布局标签，因此这里不做标签比较。
     */
    [[nodiscard]] constexpr ContractError ValidateMotionQuery(const MotionQuery& InQuery) noexcept
    {
        if (InQuery.SupportCount > MaxSupportPlanes)
        {
            return ContractError::SupportCountOutOfRange;
        }
        if (InQuery.EnvironmentCount > MaxEnvironmentProxies)
        {
            return ContractError::EnvironmentCountOutOfRange;
        }
        if ((InQuery.LimbCount > MaxMotionLimbs) || (InQuery.ContactPointCount > MaxContactPoints) ||
            (InQuery.MotionSupportCount > MaxMotionSupports) || (InQuery.ContactFrameCount > MaxContactFrames) ||
            (InQuery.MotionTrajectoryCount > MaxMotionTrajectorySamples) ||
            (InQuery.EnvironmentHeightCount > MaxEnvironmentHeights))
        {
            return ContractError::MotionCountOutOfRange;
        }
        if ((InQuery.IntentMagnitude > MotionFractionOne) || (InQuery.DriveEnable > 1U))
        {
            return ContractError::InvalidIntent;
        }
        if (!IsUnitDirection(InQuery.IntentDirection))
        {
            return ContractError::InvalidIntent;
        }
        const ContractError limbError{ValidateMotionLimbs(InQuery.Limbs, InQuery.LimbCount)};
        if (limbError != ContractError::None)
        {
            return limbError;
        }
        if ((InQuery.AppliedPlanId != 0U) && (InQuery.AppliedPlan.State != PlanState::Committed))
        {
            return ContractError::PlanNotExecutable;
        }
        if (InQuery.AppliedPlanId != 0U)
        {
            if (InQuery.AppliedPlan.PlanId != InQuery.AppliedPlanId)
            {
                return ContractError::PlanNotExecutable;
            }
            const ContractError planError{ValidateContactPlan(InQuery.AppliedPlan)};
            if (planError != ContractError::None)
            {
                return planError;
            }
            if (!IsPlanExecutable(InQuery.AppliedPlan, static_cast<std::uint32_t>(InQuery.Tick)))
            {
                return ContractError::PlanNotExecutable;
            }
        }
        return ContractError::None;
    }

    /**
     * @brief 校验报告的通道数、逐足驱动回声与草稿计划。
     *
     * 布局由同一源码树编译期确定，报告不带布局标签，因此这里不做标签比较。
     */
    [[nodiscard]] constexpr ContractError ValidateMotionReport(const MotionReport& InReport) noexcept
    {
        if ((InReport.PoseJointCount > MaxPoseJoints) || (InReport.ContactHoleCount > MaxContactHoles))
        {
            return ContractError::MotionCountOutOfRange;
        }
        const ContractError limbError{ValidateMotionLimbs(InReport.Limbs, InReport.LimbCount)};
        if (limbError != ContractError::None)
        {
            return limbError;
        }
        if (InReport.HasPlanDraft != 0U)
        {
            if ((InReport.PlanDraft.State != PlanState::Draft) && (InReport.PlanDraft.State != PlanState::Rejected))
            {
                return ContractError::InvalidPlan;
            }
            const ContractError planError{ValidateContactPlan(InReport.PlanDraft)};
            if (planError != ContractError::None)
            {
                return planError;
            }
        }
        return ContractError::None;
    }

    /** @return Whether a caller-owned pose buffer matches the reported joint count. */
    [[nodiscard]] constexpr ContractError ValidatePoseBuffer(const MotionPoseBuffer& InPose) noexcept
    {
        if (InPose.JointCount > InPose.Capacity)
        {
            return ContractError::InvalidPose;
        }
        if ((InPose.JointCount > MaxPoseJoints) || (InPose.Capacity > MaxPoseJoints))
        {
            return ContractError::InvalidPose;
        }
        return ContractError::None;
    }

    /**
     * @brief 把 Q0.15 的比例向量归一化成水平朝向；零向量回退为 +X。
     *
     * @param InX 朝向 X，Q0.15。
     * @param InY 朝向 Y，Q0.15。
     * @param OutX 输出：单位化后的 X，Q0.15。
     * @param OutY 输出：单位化后的 Y，Q0.15。
     */
    void NormalizeFacing(std::int16_t InX, std::int16_t InY, std::int16_t& OutX, std::int16_t& OutY) noexcept;

    /**
     * @brief 局部水平向量 -> 世界水平向量（绕竖直轴的旋转）。
     *
     * L 帧里右向是 c (-facingY, facingX)，因此世界 = 局部X·右 + 局部Y·前。
     *
     * @param InLocalX 局部 X（右向）。
     * @param InLocalY 局部 Y（前向）。
     * @param InFacingX 朝向 X，Q0.15。
     * @param InFacingY 朝向 Y，Q0.15。
     * @param OutWorldX 输出：世界 X。
     * @param OutWorldY 输出：世界 Y。
     */
    void RotateLocalToWorld(std::int64_t InLocalX,
                            std::int64_t InLocalY,
                            std::int16_t InFacingX,
                            std::int16_t InFacingY,
                            std::int64_t& OutWorldX,
                            std::int64_t& OutWorldY) noexcept;

    /**
     * @brief 世界水平向量 -> 局部水平向量；是 @ref RotateLocalToWorld 的精确逆。
     */
    void RotateWorldToLocal(std::int64_t InWorldX,
                            std::int64_t InWorldY,
                            std::int16_t InFacingX,
                            std::int16_t InFacingY,
                            std::int64_t& OutLocalX,
                            std::int64_t& OutLocalY) noexcept;
}  // namespace Cbl::Kernel::Coupling
