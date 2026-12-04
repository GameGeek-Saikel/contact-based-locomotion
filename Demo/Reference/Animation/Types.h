// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Types.h
 * @brief 动画运行时的公共 POD 契约：查询、报告、账本、支撑面、环境代理与配置。
 *
 * 所有跨层结构按固定容量设计，不含指针、字符串与容器；运行时与桥接层可以整块复制/序列化。
 */

#pragma once

#include <Animation/Math.h>

#include <array>
#include <cstdint>

namespace Cbl::Anim
{
    inline constexpr std::uint32_t MaxFeet{8U};
    inline constexpr std::uint32_t MaxSupports{8U};
    /** 片段/关节数组里的无效下标。 */
    inline constexpr std::uint32_t InvalidClipIndex{0xFFFFFFFFU};
    inline constexpr std::uint32_t MaxEnvironmentProxies{8U};
    inline constexpr std::uint32_t MotionQueryFlagTeleport{1U};
    inline constexpr std::uint32_t MotionQueryFlagReset{2U};
    inline constexpr std::uint32_t MotionQueryFlagTurnLeft{4U};
    inline constexpr std::uint32_t MotionQueryFlagTurnRight{8U};
    inline constexpr std::uint32_t MotionQueryFlagTurn180{16U};
    inline constexpr std::uint32_t MotionQueryFlagTurn90{32U};
    /** 站立/转身收尾：下一次搜索只允许 Idle，避免 Turn 结束瞬间选到 Walk_Bwd。 */
    inline constexpr std::uint32_t MotionQueryFlagIdle{64U};
    /**
     * 移动中：搜索只允许 Walk/Jog。
     *
     * 4 cardinal 数据库下，对角输入（W+A/W+D）落在两片之间，Idle 的零位移特征反而
     * 可能比最近的 Walk 便宜，搜索会卡在 Idle（脚下滑行）。该 flag 把候选限制到
     * 移动片段；当前片段本来就不是 Walk/Jog 时强制切换，已经是 Walk/Jog 时仍走
     * 改进阈值，避免 10 Hz 反复重开过渡。
     */
    inline constexpr std::uint32_t MotionQueryFlagLocomotion{128U};
    /**
     * @brief 当前目标片段已确定：跳过周期性搜索，保留当前选择。
     *
     * 单片段步态（例如冲刺 Loop）或 one-shot 在选到目标片段后不需要每 10 Hz 再搜索：
     * 候选只有同一片段的不同相位，重开会打断脚部相位并多付一次搜索成本。宿主要在
     * 阶段变化时调用 @c MotionRuntime::RequestSearch()（或 @c CancelTransition()），
     * 它会设置 ForceSwitch，越过本 flag。
     *
     * 只有当当前帧满足 @ref MotionQuery::RequiredClipTags / ExcludedClipTags 时
     * 才真正跳过；尚未切到目标片段时仍会搜索。
     */
    inline constexpr std::uint32_t MotionQueryFlagLockSelection{256U};
    /** 当前查询处于 Run/Jog 8 向连续层；正常 Walk/Idle 查询不得启用 Run 混合。 */
    inline constexpr std::uint32_t MotionQueryFlagRun{512U};
    /**
     * @brief 查询轨迹的采样段数：0.2/0.4/0.6/0.8/1.0/1.2 s。
     *
     * 前三段保留旧查询契约，后三段把前向可见距离从 0.6 s 延长到 1.2 s。
     * 轨迹位置与方向各占 2 维/段，环境足迹占 3 维/段；双脚与髋的 15 维与段数无关。
     * 改动段数会改变特征布局与 .cblmm 布局，必须同步重建数据库格式标识。
     */
    inline constexpr std::uint32_t TrajectorySampleCount{6U};
    static_assert(TrajectorySampleCount >= 2U, "轨迹至少需要两段才能表达速度方向");

    inline constexpr std::uint32_t TrajectoryPositionFeatureOffset{0U};
    inline constexpr std::uint32_t TrajectoryDirectionFeatureOffset{TrajectoryPositionFeatureOffset +
                                                                    (TrajectorySampleCount * 2U)};
    inline constexpr std::uint32_t FootFeatureOffset{TrajectoryDirectionFeatureOffset + (TrajectorySampleCount * 2U)};
    inline constexpr std::uint32_t HipFeatureOffset{FootFeatureOffset + 12U};
    inline constexpr std::uint32_t EnvironmentFeatureOffset{HipFeatureOffset + 3U};
    inline constexpr std::uint32_t MotionFeatureCount{EnvironmentFeatureOffset + (TrajectorySampleCount * 3U)};

    /** 轨迹采样时刻（秒）；数据库构建与查询必须使用同一组值。 */
    inline constexpr std::array<float, TrajectorySampleCount> DefaultTrajectoryTimes{
        0.2F, 0.4F, 0.6F, 0.8F, 1.0F, 1.2F};
    inline constexpr float DefaultDatabaseFrameRate{60.0F};

    /** 片段标签位；数据库与搜索用它做候选过滤。 */
    enum class ClipTag : std::uint32_t
    {
        None = 0U,
        Idle = 1U,
        Walk = 2U,
        Jog = 4U,
        Sprint = 8U,
        Crouch = 16U,
        Jump = 32U,
        Land = 64U,
        Roll = 128U,
        Swim = 256U,
        Loop = 512U,
        InPlace = 1024U,
        Backward = 2048U,
        StrafeLeft = 4096U,
        StrafeRight = 8192U,
        TurnLeft = 16384U,
        TurnRight = 32768U,
        Turn90 = 65536U,
        Turn180 = 131072U,
        /** 身体朝对角线的 Walk/Jog/Crouch 变体；与“躯干朝前”的 cardinal 片段约定不同。 */
        Diagonal = 262144U,
        /** 冲刺起跑 one-shot。 */
        SprintEnter = 524288U,
        /** 冲刺收跑 one-shot。 */
        SprintExit = 1048576U,
        /** UAL2 的盾牌冲刺循环变体；普通冲刺默认不混入。 */
        SprintShield = 2097152U,
        /** 奔跑（Run/Jog）步态；与 Sprint 分开，宿主可按资产选择。 */
        Run = 4194304U,
        /** 奔跑起跑 one-shot（Run_Start/Run_Enter，或 Jog 对应片段）。 */
        RunEnter = 8388608U,
        /** 奔跑收跑 one-shot（Run_Stop/Run_End/Run_Exit）。 */
        RunExit = 16777216U,
        /**
         * @brief 移动转向的 Lean 循环（左/右）。
         *
         * 它们是与 8 向跑步同相位的循环变体（Jog_Fwd_LeanL/R），只在宿主请求
         * Turn-in-Place 混合时按相位混进当前步态；不参与常规 8 向搜索。
         */
        LeanLeft = 33554432U,
        LeanRight = 67108864U,
    };

    [[nodiscard]] constexpr std::uint32_t ToMask(ClipTag InTag) noexcept
    {
        return static_cast<std::uint32_t>(InTag);
    }

    [[nodiscard]] constexpr bool HasTag(std::uint32_t InMask, ClipTag InTag) noexcept
    {
        return (InMask & ToMask(InTag)) != 0U;
    }

    enum class FootPhase : std::uint8_t
    {
        None = 0U,
        Swing = 1U,
        Support = 2U,
    };

    enum class FootLockPhase : std::uint8_t
    {
        Swing = 0U,
        Pending = 1U,
        Planted = 2U,
        Release = 3U,
    };

    enum class ReleaseReason : std::uint8_t
    {
        None = 0U,
        Distance = 1U,
        Normal = 2U,
        RootDelta = 3U,
        SupportLost = 4U,
        Unreachable = 5U,
        ClipSwitch = 6U,
        Teleport = 7U,
        Timeout = 8U,
    };

    enum class AuthorityMode : std::uint8_t
    {
        Kernel = 0U,
        Blended = 1U,
        Coupled = 2U,
        Decoupled = 3U,
    };

    enum class RootMotionPolicy : std::uint8_t
    {
        Auto = 0U,
        Extract = 1U,
        InPlace = 2U,
        None = 3U,
    };

    enum class SearchMode : std::uint8_t
    {
        BruteForce = 0U,
        Aabb = 1U,
    };

    enum class QueryPoseSource : std::uint8_t
    {
        Character = 0U,
        Continuing = 1U,
    };

    enum class QualityFlag : std::uint32_t
    {
        None = 0U,
        NoDatabase = 1U << 0U,
        NoCandidates = 1U << 1U,
        NoCoverage = 1U << 2U,
        FallbackStale = 1U << 3U,
        TransitionTruncated = 1U << 4U,
        FootUnreachable = 1U << 5U,
        RebaseClamped = 1U << 6U,
        HeightClamped = 1U << 7U,
        NonFiniteInput = 1U << 8U,
        LodActive = 1U << 9U,
        ReplayMismatch = 1U << 10U,
        NoFootData = 1U << 11U,
        FootLockClamped = 1U << 15U,
        RootMotionClamped = 1U << 12U,
        /** 本帧动画根位移来自**根运动提取**；未置位表示原地片段，用距离曲线对账。 */
        RootMotionExtracted = 1U << 16U,
        CoupledRequest = 1U << 13U,
        ModeSwitched = 1U << 14U,
    };

    [[nodiscard]] constexpr bool HasQualityFlag(std::uint32_t InFlags, QualityFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    enum class SupportPlaneFlag : std::uint32_t
    {
        None = 0U,
        Toe = 1U << 0U,
        Heel = 1U << 1U,
        Confirmed = 1U << 2U,
        Moving = 1U << 3U,
    };

    [[nodiscard]] constexpr bool HasSupportFlag(std::uint32_t InFlags, SupportPlaneFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    struct SupportPlane
    {
        Vec3 Point{};
        Vec3 Normal{0.0F, 1.0F, 0.0F};
        Vec3 Velocity{};
        float Friction{0.9F};
        std::uint32_t FootIndex{0U};
        std::uint32_t Flags{0U};
    };

    struct EnvironmentProxy
    {
        Vec3 Center{};
        Vec2 Radii{0.5F, 0.5F};
        float HeightMin{0.0F};
        float HeightMax{2.0F};
        std::uint32_t Type{0U};
        float Confidence{1.0F};
    };

    struct TrajectorySample
    {
        Vec2 Position{};
        Vec2 Direction{};
        float Time{0.0F};
    };

    struct MotionQuery
    {
        std::uint64_t Tick{0U};
        float DeltaSeconds{0.0F};
        Vec3 Position{};
        Vec3 Velocity{};
        float Yaw{0.0F};
        float YawRate{0.0F};
        AuthorityMode Mode{AuthorityMode::Blended};
        std::uint32_t Grounded{0U};
        std::array<TrajectorySample, TrajectorySampleCount> Trajectory{};
        std::array<SupportPlane, MaxSupports> Supports{};
        std::uint32_t SupportCount{0U};
        std::array<EnvironmentProxy, MaxEnvironmentProxies> Environment{};
        std::uint32_t EnvironmentCount{0U};
        /**
         * @brief 宿主覆盖搜索候选的标签要求；0 表示使用运行时的默认步态规则。
         *
         * 非零时运行时按 all-of 语义过滤候选，并跳过 @c MotionQueryFlagLocomotion
         * 的 Walk 规则。用于冲刺等宿主自管的单片段步态：运行时不需要知道 Sprint
         * 的具体标签，只消费这里的掩码。
         */
        std::uint32_t RequiredClipTags{0U};
        /** 宿主覆盖搜索的排除标签；与运行时基础排除项合并。0 表示不额外排除。 */
        std::uint32_t ExcludedClipTags{0U};
        /** 宿主覆盖 one-shot 的起点窗口；0xFFFFFFFF 表示不限制。 */
        std::uint32_t MaxCandidateFrameOffset{0xFFFFFFFFU};
        float Gravity{9.81F};
        float TimeScale{1.0F};
        /**
         * @brief 固定播放率覆盖；>0 时跳过距离匹配，直接按该速率推进片段。
         *
         * 1 = authored 1×。Demo 的 Run/Jog 用它保证动作速率不随线性速度变化：
         * 加速/减速/制动只改变身体位移，不改变动画节拍与步频。
         */
        float PlaybackRateOverride{0.0F};
        /**
         * @brief 距离匹配使用的播放速度，单位 m/s；0 表示用 @c Velocity 的模长。
         *
         * 融合档的身体速度由接触冲量/摩擦积分，逐 tick 有接触纹波（实测侧移
         * 0.54–0.63 m/s）。拿它算播放率会让腿的步频跟着接触抖；步幅参考
         * @c LabMoveState::GaitSpeed 是独立积分出来的目标步频，播放率应该用它。
         * 搜索/方向混合仍读 @c Velocity（玩家实际在往哪走）。
         */
        float PlaybackSpeedMps{0.0F};
        /**
         * @brief 距离匹配最小播放率覆盖；<0 使用 c DistanceMatchingConfig::MinScale。
         *
         * 制动段宿主设为 0，让播放率 = body/authored 真正线性收到 0；正常步态仍保留
         * 运行时 0.2 下限，避免起步/低速接触纹波把腿完全冻住。
         */
        float DistanceMatchingMinScale{-1.0F};
        /**
         * @brief 连续方向层使用的转向方向（世界空间，水平）；零向量表示用 @c Velocity。
         *
         * 8 向混合过去跟随身体速度：融合档的身体速度是接触冲量的积分，换向时要先把
         * 动量刹掉，动画才慢慢转过去（WASD 反向/侧移的“粘滞”手感）。宿主把输入意图
         * 填进来后，姿态方向立即跟随输入；身体仍按物理加速。
         */
        Vec3 SteeringDirection{};
        /**
         * @brief 移动转向时 Turn-in-Place/Lean 混合的请求权重 [0, 1]。
         *
         * 宿主在“按住方向 + 转视角”时按身体偏航速率填写；仅用移动键换向时保持 0，
         * 8 向步态本身已经覆盖方向变化。运行时按相位把 Lean 循环混进当前姿态。
         */
        float TurnInPlaceWeight{0.0F};
        /** Lean 混合方向：+1 左转，-1 右转，0 未指定。 */
        std::int32_t TurnInPlaceDirection{0};
        /**
         * @brief 连续方向层每秒允许的最大方向变化，单位 rad/s；0 = 用配置值。
         *
         * 宿主按“步幅方向必须跟得上身体速度”给出上限（a_turn / v）。速度越高，
         * 方向转得越慢——脚才不会在转向时横向拖。
         */
        float DirectionRateOverrideRadPerSec{0.0F};
        /**
         * @brief 距离匹配的最大播放率覆盖；<0 使用默认值（1.5）。
         *
         * 急停/制动段把 Walk 的播放率放宽（按身体速度），脚才跟得上位移；默认
         * 1.5 会让 5 m/s 的制动只能把 Walk 播到 1.6 m/s，脚必滑。
         */
        float DistanceMatchingMaxScale{-1.0F};
        std::uint32_t Flags{0U};
    };

    struct HeightRequest
    {
        float Delta{0.0F};
        std::uint32_t Priority{0U};
        std::uint32_t Flags{0U};
    };

    struct FootReport
    {
        FootPhase Phase{FootPhase::None};
        FootLockPhase LockPhase{FootLockPhase::Swing};
        ReleaseReason Release{ReleaseReason::None};
        Vec3 Anchor{};
        Vec3 PlantedPoint{};
        Vec3 GroundNormal{0.0F, 1.0F, 0.0F};
        float GroundOffset{0.0F};
        float Blend{0.0F};
        float SlipRatio{1.0F};
        std::uint32_t Flags{0U};
    };

    struct MotionReport
    {
        /** 本次求值实际使用的播放率（1× 基准）；Run/Jog 固定 1× 探针读取。 */
        float PlaybackScale{1.0F};
        std::uint64_t Tick{0U};
        std::uint32_t SelectedClip{0U};
        std::uint32_t SelectedFrame{0U};
        std::uint32_t PreviousFrame{0U};
        float FrameTime{0.0F};
        float Cost{0.0F};
        float CurrentCost{0.0F};
        float RunnerUpCost{0.0F};
        std::uint32_t EvaluatedFrames{0U};
        std::uint32_t PrunedBlocks{0U};
        float SearchMicroseconds{0.0F};
        Vec3 RootDelta{};
        float RootDeltaYaw{0.0F};
        /**
         * @brief 根骨朝向相对代理朝向的偏差，弧度，已归一到 [-π, π]。
         *
         * 与 @ref RootDeltaYaw（本 tick 动画根的朝向增量）不是同一件事：协同层的
         * @c RootBoneDelta 要的是"root bone 与 agent 的夹角"，§13.3 用它做原地转身
         * 判定（超过 50° 置 RootBoneDeltaLarge）。拿增量去填那个字段，阈值永远
         * 达不到（50°/tick 在 60 Hz 下等于 3000°/s）。
         */
        float RootBoneYawOffset{0.0F};
        float DistanceDelta{0.0F};
        Vec3 PoseOffset{};
        std::array<FootReport, MaxFeet> Feet{};
        std::uint32_t FootCount{0U};
        Vec3 BalanceProjection{};
        float MinFootHeight{0.0F};
        /**
         * 支撑脚滑移速度 / 身体水平速度（0 = 完全锁定，无支撑脚时为 0）。
         *
         * 由支撑脚世界锚点的逐 tick 位移测得。规范 §13.6 的累计比值口径是
         * Cbl/Coupling/FootSlip.h（代码位移 / 动画距离曲线，每秒一次，±5% 报警）；
         * 这里是它的逐 tick 瞬时版本，用于诊断"HUD 里看到的滑步"。
         */
        float FootSlipRatio{0.0F};
        HeightRequest Height{};
        /**
         * @brief 移动转向时 Turn-in-Place/Lean 混合的权重 [0, 1]。
         *
         * 宿主在“按住方向 + 转视角”时把它写进查询；运行时按同一归一化相位把
         * Lean 循环混进当前步态。0 表示纯 8 向步态（只用移动键换向时就是这条路径）。
         */
        float TurnInPlaceWeight{0.0F};
        /** Lean 混合方向：+1 左转，-1 右转，0 未启用。 */
        std::int32_t TurnInPlaceDirection{0};
        std::uint32_t QualityFlags{0U};
        std::uint32_t TransitionFlags{0U};
        bool TransitionActive{false};
        bool TransitionStarted{false};
        float TransitionWeight{0.0F};
    };

    struct MotionLedgerConfig
    {
        AuthorityMode Mode{AuthorityMode::Blended};
        float PoseOffsetGain{1.0F};
        float ResidualHalfLife{0.20F};
        float MaxResidual{0.25F};
        float MaxYawResidual{0.5F};
        std::uint32_t ModeHysteresisTicks{6U};
    };

    struct MotionLedgerState
    {
        AuthorityMode Mode{AuthorityMode::Blended};
        std::uint32_t ModeTicks{0U};
        Vec3 RootResidual{};
        float RootResidualYaw{0.0F};
        Vec3 PoseOffset{};
        float YawOffset{0.0F};
        std::uint32_t Flags{0U};
    };

    struct FeatureNormalization
    {
        std::array<float, MotionFeatureCount> Mean{};
        std::array<float, MotionFeatureCount> StdDev{};
    };

    struct FeatureWeights
    {
        std::array<float, MotionFeatureCount> Weight{};
    };

    /** @return 单个特征维度的归一化标准差下限；防止小样本数据库把噪声放大成天文代价。 */
    [[nodiscard]] constexpr float FeatureStdDevFloor(std::uint32_t InFeature) noexcept
    {
        if (InFeature < TrajectoryDirectionFeatureOffset)
        {
            return 0.05F;  // 轨迹位置
        }
        if (InFeature < FootFeatureOffset)
        {
            return 0.10F;  // 轨迹方向
        }
        if (InFeature < HipFeatureOffset)
        {
            const std::uint32_t local{(InFeature - FootFeatureOffset) % 6U};
            return (local < 3U) ? 0.02F : 0.10F;  // 足位置 / 足速度
        }
        if (InFeature < EnvironmentFeatureOffset)
        {
            return 0.10F;  // 髋速度
        }
        const std::uint32_t local{(InFeature - EnvironmentFeatureOffset) % 3U};
        // Environment height carries a 5x weight. With a small clip set its spread can fall
        // to the floor, which makes the environment dominate the 8-way direction cost. The
        // authored library spreads the height by about 0.18 m, so use that as the stable floor.
        return (local < 2U) ? 0.05F : 0.18F;  // 环境中心 / 高度
    }

    [[nodiscard]] inline FeatureWeights MakeDefaultFeatureWeights() noexcept
    {
        FeatureWeights weights{};
        for (float& value : weights.Weight)
        {
            value = 1.0F;
        }
        for (std::uint32_t feature{EnvironmentFeatureOffset}; feature < MotionFeatureCount; ++feature)
        {
            weights.Weight[feature] = 5.0F;
        }
        return weights;
    }

    struct SearchConfig
    {
        SearchMode Mode{SearchMode::Aabb};
        QueryPoseSource PoseSource{QueryPoseSource::Character};
        float ImprovementThreshold{0.90F};
        std::uint32_t IgnoreEndFrames{20U};
        std::uint32_t IgnoreSurroundingFrames{20U};
        /** 只允许片段前 N 帧作为候选；0xFFFFFFFF 表示不限制。用于 one-shot 必须从起点播。 */
        std::uint32_t MaxFrameOffset{0xFFFFFFFFU};
        std::uint32_t SearchThrottleTicks{2U};
        std::uint32_t CooldownTicks{2U};
        float EnvironmentWeight{5.0F};
        float LogBarrierEpsilon{0.05F};
        bool LongHorizon{false};
        std::uint32_t LongHorizonDepth{3U};
        std::uint32_t LongHorizonBeam{8U};
        float LongHorizonDiscount{0.80F};
        float TurnMatchBonus{3.0F};
        float TurnMismatchPenalty{2.0F};
        float TurnIdlePenalty{0.5F};
        /** 是否把 EnvironmentProxy 纳入代价；由 RuntimeConfig::EnableEnvironment 同步。 */
        bool EnableEnvironment{true};
        /** 候选根位移方向与查询移动方向的夹角惩罚；0 表示关闭。 */
        float DirectionWeight{0.0F};
        /** 同一片段内候选帧离当前帧越远的惩罚（每帧）；0 表示关闭。 */
        float FrameContinuityWeight{0.0F};

        std::uint32_t RequiredTags{0U};
        std::uint32_t ExcludedTags{0U};
        /** 取消 turn/打断时强制切换，不再要求 18% 代价改进。 */
        bool ForceSwitch{false};

        /** 只允许该片段索引作为候选；0xFFFFFFFF 表示不限制（Demo 单片段展示）。 */
        std::uint32_t ForcedClip{0xFFFFFFFFU};
        /**
         * RequiredTags 的强制切换只作用于“当前片段不满足标签”的情况。
         *
         * 用于 MotionQueryFlagLocomotion：当前已是 Walk 时仍按 ImprovementThreshold
         * 决定是否换片段，避免每次搜索都重开 crossfade。
         */
        bool ForceSwitchWhenTagsMissing{false};
        FeatureWeights Weights{MakeDefaultFeatureWeights()};
    };

    struct SearchResult
    {
        std::uint32_t BestFrame{0U};
        std::uint32_t PreviousFrame{0U};
        float BestCost{0.0F};
        float CurrentCost{0.0F};
        float RunnerUpCost{0.0F};
        std::uint32_t EvaluatedFrames{0U};
        std::uint32_t PrunedBlocks{0U};
        bool Switched{false};
        bool NoCandidate{false};
    };

    struct FootLockConfig
    {
        float PlantHeight{0.04F};
        float BreakDistance{0.18F};
        float ReleaseDuration{0.15F};
        float MaxNormalAngleRadians{0.5235988F};
        float MaxRootDelta{0.12F};
        float MaxLift{0.30F};
        float Skin{0.006F};
        float TimeoutSeconds{1.5F};
        float MinPlantTime{0.05F};
        float MaxReachScale{0.98F};
    };

    struct GroundRebaseConfig
    {
        float Skin{0.006F};
        float MaxEmbed{0.30F};
        float MaxLift{0.30F};
        float FloatTolerance{0.02F};
        std::uint32_t MaxIterations{2U};
        float HeightPriority{1.0F};
    };

    struct InertializationConfig
    {
        float HalfLifeSeconds{0.15F};
        float MaxDurationSeconds{0.50F};
        bool IgnoreDeficit{true};
        /** 是否把 source/target 速度差积分进偏移；关闭后退化为纯姿态衰减，避免腿部过冲。 */
        bool UseVelocity{true};
        /** 使用固定时长的 smoothstep 姿态过渡，而不是无限尾部的指数衰减。 */
        bool UseFixedDuration{false};
        float BlendDurationSeconds{0.25F};
        /** 涉及 Turn 片段的过渡时长；转身的 root yaw/片段时长对时间敏感，通常比普通移动短。 */
        float TurnBlendDurationSeconds{0.20F};
        /** 起步（Idle → Walk）过渡时长；时间过长会让身体先走、脚还停在 Idle 相位，表现为起步平移。 */
        float StartBlendDurationSeconds{0.18F};
        /** 大角度换向（>= SnapAngleRadians）时直接切姿态的过渡时长；要短于普通移动过渡。 */
        float SnapBlendDurationSeconds{0.18F};
    };

    /**
     * @brief 连续方向混合：8 个循环片段按局部速度方向插值，实现无级 walk/run。
     *
     * ClipIndices/Directions 由宿主在数据库构建后手动填入（例如 Walk_Fwd/Fwd_L/.../Fwd_R
     * 或 Jog_Fwd/Fwd_L/.../Fwd_R）；运行时按当前片段标签选择 Walk 或 Run 配置。
     *
     * 方向权重用 4 个相邻片段的周期性 Catmull-Rom：段两端的切线都是
     * (next - previous) / 2，因此 45° 锚点处位置与速度都连续（C1），360° 换向
     * 没有接缝。两段线性/smoothstep 只能保证位置连续：前者在锚点折角，后者
     * 端点斜率为 0，会在锚点停一下，正是键盘 WA→W→WD 卡顿的来源。
     */
    struct LocomotionBlendConfig
    {
        bool Enabled{false};
        std::array<std::uint32_t, 8> ClipIndices{};
        /**
         * @brief Turn-in-Place 的 Lean 循环片段：[0] 左转、[1] 右转。
         *
         * 与 \c ClipIndices 的片段同周期；运行时按当前归一化相位采样，再按查询的
         * \c TurnInPlaceWeight 混进 8 向混合姿态。\c InvalidClipIndex 表示未配置。
         */
        std::array<std::uint32_t, 2> LeanClipIndices{InvalidClipIndex, InvalidClipIndex};
        /** 与 ClipIndices 对应的局部方向（弧度；0=前，+π/2=左，π=后，-π/2=右）。 */
        std::array<float, 8> DirectionsRadians{};
        float MinSpeedMps{0.10F};
        bool UseVelocity{true};
        /**
         * 基础方向跟随角速度。运行时默认 3 rad/s；Lab 的键盘 8 向路径覆盖为 4.3 rad/s，
         * 让方向层紧跟加速度限速后的速度方向，同时把 Catmull-Rom 的关节步长压在 0.12 m 内。
         */
        float MaxDirectionRateRadPerSec{3.0F};
        /** 超过 15° 的每弧度额外跟随速率；Lab 设为 0，避免大角度时出现速率折角。 */
        float DirectionRateGain{2.5F};
        /** 方向跟随角速度上限；Lab 设为 10 rad/s，只约束大角度跳变。 */
        float MaxDirectionRateLimitRadPerSec{6.5F};
        /**
         * @brief 方向差达到该角度时不再按速率扫过 8 向周期，直接切到目标并起一次短过渡。
         *
         * A→D、W→S、WD→A 这类键位换向如果按速率扫，会依次经过 W/S 等中间方向，
         * 玩家看到的是“完整走了一圈八向动画”。直接切姿态 + inertialization 才是
         * 一次换向过渡。默认不开启（3.2 rad > π）；Lab 设为 90°。
         */
        float SnapAngleRadians{3.2F};
    };

    struct RuntimeConfig
    {
        SearchConfig Search{};
        FootLockConfig FootLock{};
        GroundRebaseConfig Rebase{};
        InertializationConfig Inertialization{};
        LocomotionBlendConfig LocomotionBlend{};
        /** 奔跑/Jog 的 8 向连续混合；当前片段带 Jog/Run 且查询带 MotionQueryFlagRun 时启用。 */
        LocomotionBlendConfig RunLocomotionBlend{};
        MotionLedgerConfig Ledger{};
        float PoseRateHz{60.0F};
        float SearchRateHz{30.0F};
        bool EnableFootLock{true};
        bool EnableGroundRebase{true};
        bool EnableRootLedger{true};
        bool EnableEnvironment{true};
        bool EnableLongHorizon{false};
        /**
         * 把 Extract 片段的水平 root 位移从姿势中剥离，交给宿主消费 MotionReport::RootDelta。
         * 默认关闭；关闭时 RM 片段会保留动画根位移，适合不需要根运动的状态机/旧宿主。
         */
        bool EnableRootMotionExtraction{false};
        /** 是否把身体朝对角线的 Walk/Jog/Crouch 变体纳入搜索；默认关闭以保证相机朝向一致的腿型。 */
        bool EnableDiagonalClips{false};
        /**
         * 姿态过渡使用 target + 衰减偏移的 inertialization，而不是 source/target 双实例
         * crossfade。目标片段从切换瞬间起就按自己的播放率播放，过渡期间不会因为
         * blend 权重把目标速度从 0 拉到 1；默认关闭以保持既有 crossfade 行为。
         */
        bool UseInertialization{false};
        std::uint32_t LodLevel{0U};
    };

    struct DatabaseBuildOptions
    {
        float FrameRate{DefaultDatabaseFrameRate};
        std::array<float, TrajectorySampleCount> TrajectoryTimes{DefaultTrajectoryTimes};
        float ContactHeightMeters{0.03F};
        float ContactVerticalSpeedMps{0.45F};
        /** 接触相切换需要连续满足的帧数；0/1 等价于无迟滞。 */
        std::uint32_t ContactHysteresisFrames{2U};
        float InPlaceSpeedFloorMps{0.05F};
        float MaxRootChannelMeters{1.0e-4F};
        bool MirrorFeet{true};
        std::uint32_t DefaultTags{0U};
    };
}  // namespace Cbl::Anim
