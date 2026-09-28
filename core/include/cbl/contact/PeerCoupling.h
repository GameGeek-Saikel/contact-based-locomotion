// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PeerCoupling.h
 * @brief 对等耦合三档（1 tick 延迟）：M1 延迟不变化 / M2 对称分担 + 位置外推 + 推测性接触 /
 *        M3 同 tick 精确（M0-B / B5；计划 §3 D13 与 N19–N21）。
 *
 * 本层只产出**位置修正**，绝不产出速度修正。
 *
 * **红线 D13 —— 位置可推演，速度不可**：外推只作用于位置；速度只能由授权冲量改变
 * （@ref ImpulseSolve.h 的 @c SolveContacts）。本层没有任何输出速度的字段，也没有任何
 * 「凭预测加动量」的路径，因此开关位置外推不会注入能量（N19）。
 *
 * **三档**（@ref EPeerTier）：
 * | 档 | 语义 | 位置修正 |
 * |---|---|---|
 * | @c M1 | 延迟不变化：摩擦一律用相对速度（@c ContactCold::SurfaceVelocity 是一等字段） | 无（冻结） |
 * | @c M2 | **默认**：两个 actor 读同一份 t−1 快照、各自算出同一对的重叠修正并各承担一半 | 有 |
 * | @c M3 | 同 tick 精确：**仅宿主声明的对**（@ref EPeerEdgeFlag::SameTick 或整档 @c M3），零延迟 | 有 |
 *
 * **M2 对称分担**：修正在「规范化边」上算一次，再把它与它的**逐位相反数**分别给两个 actor。
 * 边的规范化是 @c (min(ActorId), max(ActorId))，法线随之定向，因此 @c swap(A,B) 与任意处理顺序
 * 都给出**逐位相同**的结果（N20）；每对的两条修正恒互为相反数。
 *
 * **位置外推与推测边距**：@c x(t) ≈ x(t−1) + v(t−1)·dt，@c margin = |v_rel|·dt + skin；未重叠
 * (@c Separation ≥ 0) 且推断本步会接近到边距以内时，提前施加非穿透投影。外推对恒定加速度
 * 的误差上界是 @c ½|Δa|dt²，因此 @c |x_pred − x_actual| > FailureThreshold 时判为**失效**：
 * 该对退化为保守模式（只去本帧的真实重叠，不做推测），**不影响其它对**（N21）。
 *
 * **修正上限**：每一对的总修正 clamp(amount, 0, MaxRecoverySpeed·dt)，再对半分摊给两个 actor。
 *
 * **内核侧的「位置外推」**：几何属于宿主（规范 §5.1 A5 内核零几何），因此本层把外推落实为
 * （1）@ref PeerBodyCorrection 里写出的预测位置与失效误差，与（2）以 @c |v_rel|·dt + skin 表达的
 * 推测边距。边自身的 @c Separation 由宿主按档位给出 t−1（M1/M2）或本帧（M3）的量。
 *
 * @note 该类型是纯数据（struct、无不变量），按手册 §2.4.5 允许公开成员；内核只读输入、
 *       写入结果，不持有任何跨 tick 状态。
 */

#pragma once

#include <cbl/time/TickConfig.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 对等耦合档位。 */
    enum class EPeerTier : std::uint8_t
    {
        /** 延迟不变化：摩擦一律用相对速度，不做位置修正。 */
        M1 = 0,

        /** 默认：对称分担 + 位置外推 + 推测性接触。 */
        M2 = 1,

        /** 同 tick 精确：仅宿主声明的对，零延迟。 */
        M3 = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 单个 actor 的外推诊断标志位掩码（@ref PeerBodyCorrection::Flags）。 */
    enum class EPeerBodyFlag : std::uint32_t
    {
        /** 无标志。 */
        None = 0U,

        /** @c |x_pred − x_actual| 超过阈值，该 actor 参与的对退化为保守模式。 */
        ExtrapolationFailed = 1U,
    };

    /** 单条边（actor 对）的诊断标志位掩码（@ref PeerEdgeCorrection::Flags）。 */
    enum class EPeerEdgeFlag : std::uint32_t
    {
        /** 无标志。 */
        None = 0U,

        /** 宿主声明该对走同 tick 精确档。 */
        SameTick = 1U,

        /** 本对做了推测性非穿透投影（未重叠但推断本步会重叠）。 */
        Speculative = 2U,

        /** 本对因外推失效退化为保守模式（只去真实重叠）。 */
        Conservative = 4U,

        /** 本对在 M1 档冻结：不做位置修正。 */
        Frozen = 8U,

        /** 边的某个 actor 不在输入表里，本对跳过。 */
        MissingBody = 16U,
    };

    /** 汇总诊断标志位掩码（@ref PeerCouplingResult::Flags）。 */
    enum class EPeerCouplingFlag : std::uint32_t
    {
        /** 无标志。 */
        None = 0U,

        /** 位置外推被显式关闭（N19 的对照组）。 */
        ExtrapolationDisabled = 1U,

        /** 推测性接触生效。 */
        Speculative = 2U,

        /** 至少一个 actor 的外推失效。 */
        FailureDetected = 4U,

        /** 档位越界，按 M1 处理。 */
        InvalidTier = 8U,

        /** actor 数超出容量，超出部分被确定性丢弃。 */
        BodyOverflow = 16U,

        /** 边数超出容量，超出部分被确定性丢弃。 */
        EdgeOverflow = 32U,
    };

    /** 单个 actor 的 t−1 快照与本帧实际位置；全部位置是 1/2^24 m，速度是 1/2^24 m/s。 */
    struct PeerBodyState
    {
        /** 宿主稳定 id；边的规范化与结果排序都按它升序。 */
        std::uint32_t ActorId{0U};

        /** 显式保留字段。 */
        std::uint32_t Reserved0{0U};

        /** t−1 位置 X，1/2^24 m。 */
        std::int64_t PrevPositionX{0};

        /** t−1 位置 Y，1/2^24 m。 */
        std::int64_t PrevPositionY{0};

        /** t−1 位置 Z，1/2^24 m。 */
        std::int64_t PrevPositionZ{0};

        /** 本帧实际位置 X，1/2^24 m；仅用于失效检测。 */
        std::int64_t ActualPositionX{0};

        /** 本帧实际位置 Y，1/2^24 m。 */
        std::int64_t ActualPositionY{0};

        /** 本帧实际位置 Z，1/2^24 m。 */
        std::int64_t ActualPositionZ{0};

        /** t−1 速度 X，1/2^24 m/s。 */
        std::int32_t PrevVelocityX{0};

        /** t−1 速度 Y，1/2^24 m/s。 */
        std::int32_t PrevVelocityY{0};

        /** t−1 速度 Z，1/2^24 m/s。 */
        std::int32_t PrevVelocityZ{0};

        /** 诊断标志位掩码，取值见 @ref EPeerBodyFlag。 */
        std::uint32_t Flags{0U};
    };

    /** @note 实测 72 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerBodyState) == 72U, "对等 actor 状态必须是 72 字节");
    static_assert(alignof(PeerBodyState) == 8U, "对等 actor 状态按 8 字节对齐");
    static_assert(offsetof(PeerBodyState, PrevPositionX) == 8U, "字段序被冻结：PrevPositionX 位于第 8 字节");
    static_assert(offsetof(PeerBodyState, ActualPositionX) == 32U, "字段序被冻结：ActualPositionX 位于第 32 字节");
    static_assert(offsetof(PeerBodyState, PrevVelocityX) == 56U, "字段序被冻结：PrevVelocityX 位于第 56 字节");
    static_assert(std::is_trivially_copyable_v<PeerBodyState>, "对等 actor 状态必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerBodyState>, "对等 actor 状态必须是标准布局");

    /** 一条对等边（actor 对）；@c Separation > 0 为间隙、< 0 为穿透，单位 1/2^24 m。 */
    struct PeerEdge
    {
        /** 一端 actor id。 */
        std::uint32_t ActorA{0U};

        /** 另一端 actor id。 */
        std::uint32_t ActorB{0U};

        /** 法线 X，Q0.15；指向 @ref ActorA 一侧。 */
        std::int16_t NormalX{0};

        /** 法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 显式保留字段。 */
        std::int16_t Reserved0{0};

        /**
         * 有符号分离量，1/2^24 m。
         *
         * @c M1 / @c M2 下是 t−1 快照的量；@c M3（同 tick 精确）下是宿主本帧算出的量。
         */
        std::int32_t Separation{0};

        /** 诊断 / 声明标志位掩码，取值见 @ref EPeerEdgeFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved1{0U};
    };

    /** @note 实测 28 字节、4 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerEdge) == 28U, "对等边必须是 28 字节");
    static_assert(alignof(PeerEdge) == 4U, "对等边按 4 字节对齐");
    static_assert(offsetof(PeerEdge, NormalX) == 8U, "字段序被冻结：NormalX 位于第 8 字节");
    static_assert(offsetof(PeerEdge, Separation) == 16U, "字段序被冻结：Separation 位于第 16 字节");
    static_assert(std::is_trivially_copyable_v<PeerEdge>, "对等边必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerEdge>, "对等边必须是标准布局");

    /** 单个 actor 的对等耦合容量。 */
    inline constexpr std::uint32_t MaxPeerBodies{16U};

    /** 单批对等边的容量。 */
    inline constexpr std::uint32_t MaxPeerEdges{32U};

    /** @ref SolvePeerCoupling 的输入。 */
    struct PeerCouplingInput
    {
        /** actor 状态数组。 */
        const PeerBodyState* Bodies{nullptr};

        /** actor 数；超过 @ref MaxPeerBodies 的部分被确定性丢弃。 */
        std::uint32_t BodyCount{0U};

        /** 显式保留字段。 */
        std::uint32_t Reserved0{0U};

        /** 边数组。 */
        const PeerEdge* Edges{nullptr};

        /** 边数；超过 @ref MaxPeerEdges 的部分被确定性丢弃。 */
        std::uint32_t EdgeCount{0U};

        /** 全局档位。 */
        EPeerTier Tier{EPeerTier::M2};

        /** 位置外推开关（N19）；0 表示关闭外推（只做真实重叠修正）。 */
        std::uint8_t Extrapolate{1U};

        /** 显式保留字段。 */
        std::uint16_t Reserved1{0U};

        /** 物理步长。 */
        Time::TickDelta Delta{};

        /** 皮肤厚度（推测边距的常数项），1/2^24 m。 */
        std::int32_t SkinWidth{0};

        /** 去穿透速率上限，1/2^24 m/s；每对修正被钳到 @c MaxRecoverySpeed·dt。 */
        std::int32_t MaxRecoverySpeed{0};

        /** 外推失效阈值，1/2^24 m；≤ 0 表示不做失效检测。 */
        std::int32_t FailureThreshold{0};

        /** 显式保留字段。 */
        std::uint32_t Reserved2{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved3{0U};
    };

    /** @note 实测 64 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerCouplingInput) == 64U, "对等耦合输入必须是 64 字节");
    static_assert(alignof(PeerCouplingInput) == 8U, "对等耦合输入按 8 字节对齐");
    static_assert(offsetof(PeerCouplingInput, Edges) == 16U, "字段序被冻结：Edges 位于第 16 字节");
    static_assert(offsetof(PeerCouplingInput, Delta) == 32U, "字段序被冻结：Delta 位于第 32 字节");
    static_assert(offsetof(PeerCouplingInput, SkinWidth) == 44U, "字段序被冻结：SkinWidth 位于第 44 字节");
    static_assert(std::is_trivially_copyable_v<PeerCouplingInput>, "对等耦合输入必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerCouplingInput>, "对等耦合输入必须是标准布局");

    /** 单条边的修正；@c CorrectionB 恒等于 @c −CorrectionA（逐位）。 */
    struct PeerEdgeCorrection
    {
        /** 规范化后的低 id 端。 */
        std::uint32_t ActorA{0U};

        /** 规范化后的高 id 端。 */
        std::uint32_t ActorB{0U};

        /** 施加到 @ref ActorA 的修正 X，1/2^24 m。 */
        std::int64_t CorrectionAX{0};

        /** 施加到 @ref ActorA 的修正 Y，1/2^24 m。 */
        std::int64_t CorrectionAY{0};

        /** 施加到 @ref ActorA 的修正 Z，1/2^24 m。 */
        std::int64_t CorrectionAZ{0};

        /** 施加到 @ref ActorB 的修正 X，1/2^24 m。 */
        std::int64_t CorrectionBX{0};

        /** 施加到 @ref ActorB 的修正 Y，1/2^24 m。 */
        std::int64_t CorrectionBY{0};

        /** 施加到 @ref ActorB 的修正 Z，1/2^24 m。 */
        std::int64_t CorrectionBZ{0};

        /** 诊断标志位掩码，取值见 @ref EPeerEdgeFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved0{0U};
    };

    /** @note 实测 64 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerEdgeCorrection) == 64U, "对等边修正必须是 64 字节");
    static_assert(alignof(PeerEdgeCorrection) == 8U, "对等边修正按 8 字节对齐");
    static_assert(offsetof(PeerEdgeCorrection, CorrectionAX) == 8U, "字段序被冻结：CorrectionAX 位于第 8 字节");
    static_assert(offsetof(PeerEdgeCorrection, CorrectionBX) == 32U, "字段序被冻结：CorrectionBX 位于第 32 字节");
    static_assert(offsetof(PeerEdgeCorrection, Flags) == 56U, "字段序被冻结：Flags 位于第 56 字节");
    static_assert(std::is_trivially_copyable_v<PeerEdgeCorrection>, "对等边修正必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerEdgeCorrection>, "对等边修正必须是标准布局");

    /** 单个 actor 的累积结果：预测位置、失效误差与位置修正。 */
    struct PeerBodyCorrection
    {
        /** 宿主稳定 id；结果按它升序。 */
        std::uint32_t ActorId{0U};

        /** 诊断标志位掩码，取值见 @ref EPeerBodyFlag。 */
        std::uint32_t Flags{0U};

        /** 累积位置修正 X，1/2^24 m。 */
        std::int64_t CorrectionX{0};

        /** 累积位置修正 Y，1/2^24 m。 */
        std::int64_t CorrectionY{0};

        /** 累积位置修正 Z，1/2^24 m。 */
        std::int64_t CorrectionZ{0};

        /** 外推位置 X，1/2^24 m。 */
        std::int64_t PredictedX{0};

        /** 外推位置 Y，1/2^24 m。 */
        std::int64_t PredictedY{0};

        /** 外推位置 Z，1/2^24 m。 */
        std::int64_t PredictedZ{0};

        /** 外推误差 @c max_i |x_pred,i − x_actual,i|，1/2^24 m。 */
        std::int64_t ExtrapolationError{0};

        /** 参与该 actor 的边数。 */
        std::uint32_t EdgeCount{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved0{0U};
    };

    /** @note 实测 72 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerBodyCorrection) == 72U, "对等 actor 结果必须是 72 字节");
    static_assert(alignof(PeerBodyCorrection) == 8U, "对等 actor 结果按 8 字节对齐");
    static_assert(offsetof(PeerBodyCorrection, CorrectionX) == 8U, "字段序被冻结：CorrectionX 位于第 8 字节");
    static_assert(offsetof(PeerBodyCorrection, ExtrapolationError) == 56U,
                  "字段序被冻结：ExtrapolationError 位于第 56 字节");
    static_assert(std::is_trivially_copyable_v<PeerBodyCorrection>, "对等 actor 结果必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerBodyCorrection>, "对等 actor 结果必须是标准布局");

    /** 对等耦合结果；只含位置修正，**没有任何速度字段**（红线 D13）。 */
    struct PeerCouplingResult
    {
        /** 逐 actor 结果，按 @c ActorId 升序；只有前 @ref BodyCount 个有效。 */
        PeerBodyCorrection Bodies[MaxPeerBodies]{};

        /** 逐边修正，按规范化 @c (ActorA, ActorB) 升序；只有前 @ref EdgeCount 个有效。 */
        PeerEdgeCorrection Edges[MaxPeerEdges]{};

        /** 结果中的 actor 数。 */
        std::uint32_t BodyCount{0U};

        /** 结果中的边数。 */
        std::uint32_t EdgeCount{0U};

        /** 汇总诊断标志位掩码，取值见 @ref EPeerCouplingFlag。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved0{0U};
    };

    /** @note 实测 3216 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(PeerCouplingResult) == 3216U, "对等耦合结果必须是 3216 字节");
    static_assert(alignof(PeerCouplingResult) == 8U, "对等耦合结果按 8 字节对齐");
    static_assert(offsetof(PeerCouplingResult, Edges) == 1152U, "字段序被冻结：Edges 位于第 1152 字节");
    static_assert(offsetof(PeerCouplingResult, BodyCount) == 3200U, "字段序被冻结：BodyCount 位于第 3200 字节");
    static_assert(std::is_trivially_copyable_v<PeerCouplingResult>, "对等耦合结果必须可平凡复制");
    static_assert(std::is_standard_layout_v<PeerCouplingResult>, "对等耦合结果必须是标准布局");

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasPeerFlag(std::uint32_t InFlags, EPeerCouplingFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** @return 边标志 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasPeerEdgeFlag(std::uint32_t InFlags, EPeerEdgeFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** @return actor 标志 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasPeerBodyFlag(std::uint32_t InFlags, EPeerBodyFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 求解一批对等边的位置修正（三档，1 tick 延迟；计划 §3 D13 与 N19–N21）。
     *
     * 纯函数、无分配、无异常、无跨 tick 状态：结果与输入顺序、线程划分无关；每个 actor 的结果
     * 按 @c ActorId 升序、每条边按规范化 @c (ActorA, ActorB) 升序；每对修正逐位互为相反数。
     * **绝不输出速度**。
     *
     * @param InInput actor 快照、边、档位、步长与阈值。
     * @return 逐 actor 的位置修正与外推诊断，以及逐边的对称修正。
     */
    [[nodiscard]] PeerCouplingResult SolvePeerCoupling(const PeerCouplingInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Contact
