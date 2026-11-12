// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Scheduler.h
 * @brief 协同层调度：上行报告的 1 tick 闩锁、根运动对账、权威模式迟滞与高度请求。
 *
 * 规范位置见 [Docs/Architecture/Coupling.md](../../../Docs/Architecture/Coupling.md)：
 *
 *   * **闩锁**（§13.7）：本 tick 求解器读到的 \c MotionReport 是**上一 tick** 的产出；
 *     首 tick 交付全零。
 *   * **对账**（§13.4）：\c residual = Rotate(动画位移) - 内核本步位移；
 *     按模式写姿态偏移、裁剪并置事件位。动画位移取 \c MotionReport::DeltaSource：
 *     根运动提取的片段用 \c RootDelta（三维）；原地片段用 \c DistanceDelta 沿前向
 *     （只对账水平，竖直留给地面重基）。
 *   * **高度请求**（§13.3）：支撑平面加权高度 -> 身体代理下包络目标，
 *     夹到 [-maxDrop, +maxStep] 后按每 tick 速率发出。
 *
 * 本类**不写** \c Physics::CanonicalState：它只产出姿态偏移、高度请求与账本状态。
 * 全部算术是整数定点，不使用三角函数（朝向由 Q0.15 单位向量给出）。
 */

#pragma once

#include <Cbl/Core/Coupling/Contract.h>

#include <cstdint>

namespace Cbl::Kernel::Coupling
{
    /** 对账配置；由宿主在装配期写入一次，运行时只读。 */
    struct CouplingConfig
    {
        /** 请求的权威模式；实际模式按 @ref ModeHysteresisTicks 迟滞切换。 */
        AuthorityMode RequestedMode{AuthorityMode::Blended};

        /** 模式切换需要的连续请求 tick 数；≥ 1。 */
        std::uint32_t ModeHysteresisTicks{6U};

        /**
         * @brief 残差低通衰减因子，Q1.15；对应 2^(-dt/halfLife)。
         *
         * 宿主按半衰期换算一次（规范 §2.1 的 0.2 s），逐 tick 只做一次乘法，
         * 内核里不出现超越函数。
         */
        std::uint16_t ResidualDecay{UnitFraction};

        /** 残差到姿态偏移的增益，Q1.15。 */
        std::uint16_t PoseOffsetGain{UnitFraction};

        /** 高度请求的每 tick 施加比例，Q1.15；1.0 = 一 tick 到位。 */
        std::uint16_t HeightRatePerTick{UnitFraction};

        std::uint16_t Reserved0{0U};

        /** 根残差模长上限。 */
        Math::PositionScalar MaxResidual{};

        /** 高度请求的上限（抬升）。 */
        Math::PositionScalar MaxStepHeight{};

        /** 高度请求的下限（下落）。 */
        Math::PositionScalar MaxDropHeight{};

        /** 身体代理半高：bodyBottom = position.z - proxyHalfHeight。 */
        Math::PositionScalar ProxyHalfHeight{};

        /** 包含层代理相对支撑面的偏置。 */
        Math::PositionScalar ProxyOffset{};

        /** 朝向残差上限。 */
        Math::AngleScalar MaxYawResidual{};

        std::uint32_t HeightPriority{1U};
    };

    static_assert(Math::HasSizeAndAlign<CouplingConfig, 64U, 8U>(), "对账配置必须是 64 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<CouplingConfig>(), "对账配置必须可平凡复制且标准布局");

    /** 一次对账的产物；与调度器内部状态是同一份数据的只读视图。 */
    struct ReconcileResult
    {
        PoseAdjustment Pose{};

        HeightRequest Height{};

        /** @ref CouplingEvent 的位组合。 */
        std::uint32_t Events{0U};

        ContractError Error{ContractError::None};
    };

    static_assert(Math::HasSizeAndAlign<ReconcileResult, 56U, 8U>(), "对账结果必须是 56 字节，按 8 字节对齐");
    static_assert(Math::IsPodContract<ReconcileResult>(), "对账结果必须可平凡复制且标准布局");

    /**
     * @brief 协同层调度器：闩锁 + 对账 + 高度请求。
     *
     * 用法（tick N）：
     * @code
     * const MotionReport& served = scheduler.Serve();          // tick N 求解器读 N-1
     * ... kernel step 使用 served ...
     * scheduler.Latch(reportN);                                // 交给 tick N+1
     * const ReconcileResult& result = scheduler.Reconcile(queryN, reportN, config);
     * @endcode
     */
    class CouplingScheduler
    {
    public:
        /** 清空全部状态（含闩锁与模式），等价于"新角色"。 */
        void Reset() noexcept;

        /**
         * @brief 求解层本 tick 应读到的上行量：最近一次 `Latch` 的产出。
         *
         * 规范 FramePipeline 的顺序是求解先于动画：tick N 求解读到 tick N-1 的报告。
         * 首 tick 全零。
         */
        [[nodiscard]] const MotionReport& Serve() const noexcept;

        /**
         * @brief 推进 1 tick 闩锁。
         *
         * @return 本 tick 求解器应读到的上行量（= 上一 tick 的产出）。
         */
        const MotionReport& Latch(const MotionReport& InProduced) noexcept;

        /**
         * @brief 用本 tick 的查询播种位置基准，使首个对账就有合法的内核位移增量。
         *
         * 出生、传送与回滚之后调用；不播种时首个对账把内核位移按 0 处理。
         */
        void Prime(const MotionQuery& InQuery) noexcept;

        /**
         * @brief 对账一个 tick：模式迟滞、根残差、姿态偏移与高度请求。
         *
         * @param InQuery 本 tick 的下行查询（求解层本步结束后的状态）。
         * @param InProduced 本 tick 动画层产出的上行报告（**不**经闩锁）。
         * @param InConfig 对账配置。
         * @return 本 tick 的姿态修正、高度请求与事件位；契约不合法时 @c Error 非 None 且不修改状态。
         */
        ReconcileResult Reconcile(const MotionQuery& InQuery,
                                  const MotionReport& InProduced,
                                  const CouplingConfig& InConfig) noexcept;

        [[nodiscard]] const MotionLedger& GetLedger() const noexcept;

        [[nodiscard]] const HeightRequest& GetHeightRequest() const noexcept;

        [[nodiscard]] const PoseAdjustment& GetPoseAdjustment() const noexcept;

        /** @return 是否已经见过第一个查询；未就绪时内核位移增量按 0 处理。 */
        [[nodiscard]] bool IsPrimed() const noexcept;

    private:
        /** 清空账本、偏移、高度与位置基准；保留闩锁与模式。 */
        void ResetLedger() noexcept;

        MotionReportLatch ReportLatch{};

        MotionLedger Ledger{};

        HeightRequest Height{};

        PoseAdjustment Pose{};

        /** 姿态偏移的定标整数状态：累加只在整数上做，浮点只在出口换算一次。 */
        std::int64_t PoseOffsetX{0};

        std::int64_t PoseOffsetY{0};

        std::int64_t PoseOffsetZ{0};

        std::int32_t PoseYawRaw{0};

        MotionQuery PreviousQuery{};

        std::uint8_t Primed{0U};
    };

    /**
     * @brief 默认对账配置（规范附录 A 的口径）。
     *
     * 残差上限 0.25 m、抬升 0.30 m、下落 1.00 m、代理半高 0.875 m、朝向残差上限 0.5 rad，
     * 衰减因子对应 0.2 s 半衰期在 60 Hz 下的 2^(-1/12)。量化只在装配期做一次。
     */
    [[nodiscard]] CouplingConfig MakeCouplingConfig() noexcept;
}  // namespace Cbl::Kernel::Coupling
