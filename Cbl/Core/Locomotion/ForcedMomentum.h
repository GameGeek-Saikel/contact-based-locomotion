// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ForcedMomentum.h
 * @brief 强制位移通道与独立账本（规范 §6.1 的 @c J_forced、§10.5 的击飞 / 技能）。
 *
 * 通道纪律：强制冲量**不受**角色功率预算约束（规范 §7.1「功率预算只约束主动发力」），也**不参与**
 * 接触的摩擦锥与支撑分配。本模块把它与主动通道的接触账本分开记账：调用方先用
 * @ref ApplyForcedMomentum 取出本 tick 的强制冲量，把它与接触求解结果相加后交给积分器。
 *
 * 纯函数、无跨 tick 状态：待作用量由调用方持有并逐 tick 传入。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Physics/EnergyDelta.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    /** 强制位移的诊断位掩码。 */
    enum class ForcedFlag : std::uint32_t
    {
        None = 0U,

        /** 本次调用没有可作用的量。 */
        Empty = 1U,

        /** 作用量被衰减后仍留有残余，留给下一步。 */
        Decaying = 2U,

        /** 非有限输入被整条拒绝。 */
        NonFiniteRejected = 4U,
    };

    [[nodiscard]] constexpr bool HasForcedFlag(std::uint32_t InFlags, ForcedFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 待作用的强制位移。
     *
     * @c DecayPerSecond 是**每秒钟衰减掉的比例**（[0, 1]）：每一步按
     * @c factor = 1 − DecayPerSecond·dt 线性衰减，避免引入超越函数（内核禁用 @c exp）。
     */
    struct ForcedMomentum
    {
        /** 瞬时冲量，单位 kg·m/s。 */
        Physics::ImpulseVector Impulse{};

        /** 每秒衰减比例，[0, 1]；0 表示只作用一步（本步用尽后清零）。 */
        double DecayPerSecond{0.0};

        /** 通道标志位掩码。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段。 */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<ForcedMomentum, 40U, 8U>(), "强制位移必须是 40 字节，按 8 字节对齐");
    static_assert(offsetof(ForcedMomentum, Impulse) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ForcedMomentum, DecayPerSecond) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ForcedMomentum, Flags) == 32U, "字段偏移被冻结");
    static_assert(offsetof(ForcedMomentum, Reserved) == 36U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ForcedMomentum>(), "强制位移必须可平凡复制且标准布局");

    /** 强制位移账本：与 @ref Contacts::ContactLedger 并列，绝不混账。 */
    struct ForcedLedger
    {
        /** 本 tick 实际交给积分器的强制冲量，单位 kg·m/s。 */
        Physics::ImpulseVector AppliedImpulse{};

        /** 衰减之后留给下一步的残余量，单位 kg·m/s。 */
        Physics::ImpulseVector PendingImpulse{};

        /** 强制冲量对角色做的功 @c J·v，单位 J；仅作信息，不受能量预算约束。 */
        double ExternalWorkJoules{0.0};

        /** 累积事件数（每次成功作用自增）。 */
        std::uint32_t EventCount{0U};

        /** @ref ForcedFlag 位掩码。 */
        std::uint32_t Flags{0U};

        /** 显式保留字段。 */
        std::uint64_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<ForcedLedger, 72U, 8U>(), "强制位移账本必须是 72 字节，按 8 字节对齐");
    static_assert(offsetof(ForcedLedger, AppliedImpulse) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ForcedLedger, PendingImpulse) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ForcedLedger, ExternalWorkJoules) == 48U, "字段偏移被冻结");
    static_assert(offsetof(ForcedLedger, EventCount) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ForcedLedger, Reserved) == 64U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ForcedLedger>(), "强制位移账本必须可平凡复制且标准布局");

    /**
     * @brief 取出本 tick 应作用的强制冲量，并按衰减率更新待作用量。
     *
     * 规则：
     * 1. 输入任一分量非有限、或 @c DecayPerSecond < 0 ⇒ 整条拒绝（清空待作用量、置
     *    @c NonFiniteRejected，返回全零）。负衰减率意味着待作用量随时间增长，是配置笔误；
     * 2. 待作用量非零 ⇒ 本 tick 全额作用，然后按 @c factor = max(0, 1 − Decay·dt) 衰减；
     * 3. @c DecayPerSecond == 0 视为「只作用一步」：作用后清零。
     *
     * @param InOutPending 待作用量；函数会就地更新为衰减后的残余。
     * @param InState 当前规范化状态；用于计算 @c J·v（只读）。
     * @param InMassKilograms 质量，单位 kg；非正时不产生作用量。
     * @param InDeltaSeconds 物理步长，单位 s；非正时不产生作用量。
     * @return 账本；@c AppliedImpulse 即本 tick 应加入积分器冲量的部分。
     */
    [[nodiscard]] ForcedLedger ApplyForcedMomentum(ForcedMomentum& InOutPending,
                                                   const Physics::CanonicalState& InState,
                                                   double InMassKilograms,
                                                   double InDeltaSeconds) noexcept;

    /** Bits of @ref ExternalImpulseResult::Flags. */
    enum class ExternalImpulseFlag : std::uint32_t
    {
        None = 0U,

        /** The lever arm carried a vertical component that the yaw channel ignores. */
        OffsetIgnored = 1U << 0U,

        /** The yaw impulse was clipped by the angular cap. */
        YawCapClipped = 1U << 1U,

        /** A non-finite input was rejected. */
        NonFiniteRejected = 1U << 2U,
    };

    [[nodiscard]] constexpr bool HasExternalImpulseFlag(std::uint32_t InFlags, ExternalImpulseFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** The linear and angular part of one external impulse. */
    struct ExternalImpulseResult
    {
        /** World-space linear impulse, kg m/s; bypasses all channels. */
        Physics::ImpulseVector Linear{};

        /** Yaw impulse dL = (r x J)_y, kg m^2/s, after the cap. */
        double YawImpulse{0.0};

        /** @ref ExternalImpulseFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<ExternalImpulseResult, 40U, 8U>(), "the external impulse result is 40 bytes");

    /**
     * @brief Split a world external impulse into its linear part and its yaw part.
     *
     * @p InCharacterOffset is in character coordinates (forward, right, up). The forward axis is
     * the unit horizontal facing direction supplied by the caller, so the kernel needs no
     * transcendental function. The vertical lever arm is ignored and reported; the yaw impulse is
     * clipped by @p InYawCap.
     *
     * @return The world linear impulse and the capped yaw impulse.
     */
    [[nodiscard]] ExternalImpulseResult ApplyExternalImpulse(const Physics::ImpulseVector& InWorldImpulse,
                                                             const Physics::ImpulseVector& InCharacterOffset,
                                                             const Physics::VelocityVector& InForwardDirection,
                                                             double InYawCap) noexcept;
}  // namespace Cbl::Kernel::Locomotion
