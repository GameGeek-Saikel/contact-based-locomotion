// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Runtime.h
 * @brief 动画运行时：30 Hz 搜索、60 Hz 姿态推进、过渡、脚锁、重基与根账本。
 *
 * 运行时是单线程、固定容量的状态机；不写 CanonicalState，不持有渲染/引擎对象。
 */

#pragma once

#include <Animation/Database.h>
#include <Animation/FootLock.h>
#include <Animation/GroundRebase.h>
#include <Animation/Pose.h>
#include <Animation/RootMotion.h>
#include <Animation/Search.h>
#include <Animation/Serialization.h>
#include <Animation/Types.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace Cbl::Anim
{
    class MotionRuntime
    {
    public:
        [[nodiscard]] bool Initialize(MotionDatabase&& InDatabase, const RuntimeConfig& InConfig) noexcept;

        void Reset() noexcept;

        /** 用现有数据库重置并重新初始化运行时，避免调用方复制整个 MotionDatabase。 */
        [[nodiscard]] bool Restart(const RuntimeConfig& InConfig) noexcept;

        void SetLod(std::uint32_t InLodLevel) noexcept;

        /** 配置 Walk 连续方向混合（数据库片段索引 + 局部方向）；传默认值可关闭。 */
        void SetLocomotionBlend(const LocomotionBlendConfig& InConfig) noexcept;

        /** 配置 Run/Jog 连续方向混合；与 Walk 共用平滑方向角。 */
        void SetRunLocomotionBlend(const LocomotionBlendConfig& InConfig) noexcept;

        /** 当前片段/查询是否应走 Walk 或 Run/Jog 连续方向混合。 */
        [[nodiscard]] bool IsContinuousLocomotionActive(const MotionQuery& InQuery) const noexcept;

        /**
         * @brief 保守预测下一次 Tick 是否真的会执行搜索。
         *
         * 返回 false 时 Tick 一定不会搜索，因此宿主可以跳过支撑面/环境代理/轨迹预测等
         * 昂贵查询数据的构建。返回 true 只表示“可能搜索”：转向/选择锁等跳过条件仍由
         * Tick 内部决定，宿主按 true 构建只会多算，不会拿旧数据搜索。
         */
        [[nodiscard]] bool MaySearchThisTick(const MotionQuery& InQuery, float InDeltaSeconds) const noexcept;

        /** 以固定物理步推进；InQuery 的支撑面必须已转换到模型空间。 */
        void Tick(const MotionQuery& InQuery, float InDeltaSeconds) noexcept;

        /** 请求下一次搜索并绕过改进阈值；不取消 crossfade。 */
        void RequestSearch() noexcept;

        /** 只允许一个片段索引参与搜索；0xFFFFFFFF 恢复全库。 */
        void SetForcedClip(std::uint32_t InClip) noexcept;

        /** 宿主强制切到数据库中的某一帧（用于 Jog_Enter 这类 one-shot 的显示与推进）。 */
        void SetCurrentFrame(std::uint32_t InFrame) noexcept;

        /** 暂停/恢复动画时间推进（起跑蓄力段冻结 Enter 姿态，脚不再原地扫）。 */
        void SetPaused(bool InPaused) noexcept;

        /** 立即取消当前 crossfade 并请求下一次搜索（用于移动输入打断站立转身）。 */
        void CancelTransition() noexcept;

        [[nodiscard]] const Pose& GetFinalPose() const noexcept;

        [[nodiscard]] const MotionReport& GetReport() const noexcept;

        /** @return 连续方向层的平滑角（弧度，0=前，+π/2=左）；诊断用。 */
        [[nodiscard]] float GetLocomotionBlendAngle() const noexcept;

        [[nodiscard]] const MotionLedgerState& GetLedgerState() const noexcept;

        [[nodiscard]] const MotionDatabase& GetDatabase() const noexcept;

        [[nodiscard]] const FootLockState& GetFootLockState(std::uint32_t InFoot) const noexcept;

        [[nodiscard]] bool IsInitialized() const noexcept;

        [[nodiscard]] std::uint32_t GetCurrentFrame() const noexcept;

        /** 序列化回放/回滚所需的全部瞬态：当前帧、历史、过渡、脚锁与根账本。 */
        [[nodiscard]] bool SaveState(std::vector<std::uint8_t>& OutState) const;

        [[nodiscard]] bool LoadState(const std::uint8_t* InData, std::size_t InSize);

    private:
        /**
         * @brief 采样帧间姿态。
         *
         * @param InComputeGlobals 为 false 时只插值局部 TRS。连续方向层只读局部姿态，
         *        四次方向采样都求全局变换等于每 tick 多算四遍全骨架。
         */
        [[nodiscard]] bool SampleFrame(std::uint32_t InFrame,
                                       float InAlpha,
                                       Pose& OutPose,
                                       bool InComputeGlobals = true) const noexcept;

        [[nodiscard]] const LocomotionBlendConfig* ActiveLocomotionBlend() const noexcept;

        [[nodiscard]] bool BuildContinuousLocomotionPose(const MotionQuery& InQuery, Pose& OutPose) noexcept;

        void AdvanceFrame(float InDeltaSeconds, float InPlaybackScale) noexcept;

        /** 独立推进指定帧/alpha，供 crossfade 的 source 片段继续播放。 */
        void AdvanceFrameAt(std::uint32_t& InOutFrame,
                            float& InOutAlpha,
                            float InDeltaSeconds,
                            float InPlaybackScale) noexcept;

        [[nodiscard]] const MotionFrame* CurrentFrame() const noexcept;

        void BuildReport(const MotionQuery& InQuery,
                         const GroundRebaseResult& InRebase,
                         float InPlaybackScale,
                         float InDeltaSeconds) noexcept;

        MotionDatabase Database{};
        RuntimeConfig Config{};
        MotionSearch Search{};
        /** 最终输出姿态历史：供 inertialization 的 source 速度使用。 */
        PoseHistory History{};
        /** 未经 foot lock / rebase 的动画姿态：Motion Matching 查询必须读它，避免反馈污染。 */
        Pose QueryPose{};
        PoseHistory QueryHistory{};
        Inertialization Transition{};
        /** 切换瞬间的“当前显示姿态”，作为 inertialization 的 old pose（含上一段偏移）。 */
        Pose TransitionOldPose{};
        bool BeginTransition{false};
        FootLockSolver FootLocks{};
        GroundRebaseSolver Rebase{};
        RootMotionLedger Ledger{};
        Pose WorkingPose{};
        Pose FinalPose{};
        /**
         * 每 tick 复用的采样缓冲。
         *
         * 姿态与帧缓冲放在成员上而不是栈上：栈上临时对象每 tick 重新构造会为
         * Local/Global 各做一次堆分配，60 Hz 下每帧固定触发数次；成员缓冲只在
         * Initialize 后第一次使用时分配，之后靠 resize 命中已有容量。
         */
        Pose BlendLowerPose{};
        Pose BlendUpperPose{};
        /** 方向样条的前/后邻居；8 向 Catmull-Rom 需要 4 个方向姿态。 */
        Pose BlendPrevPose{};
        Pose BlendNextPose{};
        Pose BlendSourcePose{};
        /** crossfade 期间脚相位取自 source 时的临时帧；仅该分支写入，避免每 tick 整帧拷贝。 */
        MotionFrame FootPhaseFrame{};
        MotionReport Report{};
        SearchResult LastSearch{};
        std::uint32_t CurrentFrameIndex{0U};
        float FrameAlpha{0.0F};
        /** crossfade source：旧片段继续播放到 blend 结束。 */
        std::uint32_t BlendSourceFrameIndex{0U};
        float BlendSourceAlpha{0.0F};
        float BlendElapsedSeconds{0.0F};
        bool BlendActive{false};
        /** 本 tick 连续方向层发生了大角度直切（>= SnapAngleRadians），需要起一次短过渡。 */
        bool LocomotionDirectionSnapped{false};
        /** 当前进行中的过渡是否为大角度换向的快过渡（决定过渡时长）。 */
        bool SnapTransitionActive{false};
        bool Paused{false};
        float SearchAccumulator{0.0F};
        std::uint32_t SearchCooldown{0U};
        bool Initialized{false};
        /** 初始化时验证过一次数据库结构；每 tick 重跑 IsValid 会遍历全部帧特征。 */
        bool DatabaseValid{false};
        bool WasGrounded{false};
        bool TransitionStartedThisTick{false};
        bool ForceSwitch{false};
        /** 上一 tick 的支撑脚世界锚点；用于逐 tick 脚滑测量（见 MotionReport::FootSlipRatio）。 */
        std::array<Vec3, MaxFeet> PreviousAnchorWorld{};
        std::array<bool, MaxFeet> PreviousAnchorValid{};
        /** 连续方向混合的平滑方向（弧度，0=前，左正）；避免输入跳变直接打到姿态。 */
        float LocomotionBlendAngle{0.0F};
        bool LocomotionBlendAngleValid{false};
        /**
         * @brief Turn-in-Place 平滑权重与方向；宿主请求按 0.08 s 响应收敛。
         *
         * 方向翻转时先把权重压回 0（12/s 的衰减），避免左右 Lean 在同一相位交叉
         * 淡化出一个中间“S 形”姿态。
         */
        float TurnInPlaceBlend{0.0F};
        std::int32_t TurnInPlaceDirection{0};
        /** Lean 循环的采样缓冲；只在权重非零时使用。 */
        Pose LeanPose{};
        /**
         * @brief 上一 tick 连续方向层是否激活。
         *
         * 连续层开/关会整体换掉 WorkingPose（8 向混合 ↔ 主片段姿态）。如果这一 tick
         * 没有发生片段切换，就必须从上一帧最终姿态起一次过渡，否则姿态一帧跳过去
         * （表现为“过渡丢失/硬切”）。
         */
        bool WasContinuousBlend{false};
        /**
         * @brief 连续方向层混合后的逐脚支撑权重（1 = 支撑相，0 = 摆动）。
         *
         * 8 向混合显示的是 4 个片段的加权姿态，但 MotionReport 的脚相位过去直接取
         * 主帧：主帧通常是进入连续层时选中的那一条，方向一变就与显示的片段不一致。
         * 下游（内核接地门控、§13.6 滑移分母、播放率对齐）会把摆动相算成支撑相，
         * 非前进方向因此出现脚滑读数与推进门控错误。这里按同一组 Catmull-Rom 权重
         * 混合各片段的 Phase，报告用混合结果。
         */
        std::array<float, MaxFeet> BlendFootSupport{};
        /** 连续方向层是否在本次 Tick 生效；报告据此决定是否覆盖脚相位。 */
        bool BlendFootSupportValid{false};
        std::uint32_t PreviousFrameIndex{0U};
    };
}  // namespace Cbl::Anim
