// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ImpulseProfile.h
 * @brief 冲量档的统一构造（规范 §8）：蓄力曲线、地面加速、设计包络与牵引混合。
 *
 * 本模块只做**设计包络**：把「意图 + 档位 + 地形牵引」折算成允许的主动冲量。分配（按接触点
 * 拆分）与摩擦锥裁剪属求解层（规范 §9.9），不在本模块。
 *
 * 纯函数、无状态：蓄力时长由调用方按 tick 累加后传入，冷却由调用方按 tick 记账。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Medium.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    /** 蓄力曲线族（规范 §8.4）。 */
    enum class HoldMode : std::uint8_t
    {
        /** 单 tick 施加完整冲量。 */
        Instant = 0,

        /** Δv 与按住时长成正比。 */
        Ramp = 1,

        /** 达到阈值即锁定到 @c v_target。 */
        Latch = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 释放后的速度处理（规范 §8.2）。 */
    enum class ReleasePolicy : std::uint8_t
    {
        /** 保持。 */
        Keep = 0,

        /** 按比例削减。 */
        Cut = 1,

        /** 按阻尼衰减。 */
        Decay = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 功率预算归属（规范 §8.1 的 @c budget 字段）。 */
    enum class BudgetKind : std::uint8_t
    {
        /** 从角色共享的空中功率池取用。 */
        SharedAir = 0,

        /** 独占角色功率预算。 */
        Own = 1,

        /** 只施加速率上限，不限功率。 */
        VMaxOnly = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 档位诊断位掩码。 */
    enum class ImpulseProfileFlag : std::uint32_t
    {
        None = 0U,

        /** @c t_max <= 0：按下即满蓄力。 */
        InstantCharge = 1U,

        /** 按住时长不足 @c t_min，本次释放不产生冲量。 */
        BelowMinHold = 2U,

        /** 蓄力/释放量被钳到档位量程。 */
        Clamped = 4U,
    };

    [[nodiscard]] constexpr bool HasImpulseProfileFlag(std::uint32_t InFlags, ImpulseProfileFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 一个冲量档（规范 §8.1）。
     *
     * 字段与规范一一对应；@c GateMask 沿用 @ref Contacts::ContactKind 的位序。
     */
    struct ImpulseProfile
    {
        /** 稳定编号；0 为保留值。 */
        std::uint32_t Id{0U};

        /** 力上限，单位 N。 */
        double FMaxNewtons{0.0};

        /** 蓄满所需时长，单位 s；@c <= 0 表示恒满蓄力。 */
        double TMaxSeconds{0.1};

        /** 触发所需最短按住时长，单位 s。 */
        double TMinSeconds{0.0};

        /** 目标速率，单位 m/s；@c <= 0 表示不设目标（只按力上限）。 */
        double VTargetMps{0.0};

        /** 冷却时长，单位 s；由调用方记账。 */
        double CooldownSeconds{0.0};

        /** 本档的功率预算，单位 W；@ref BudgetKind::VMaxOnly 下必须为 0。 */
        double BudgetWatts{0.0};

        /** 蓄力曲线族。 */
        HoldMode Hold{HoldMode::Ramp};

        /** 释放后的速度处理。 */
        ReleasePolicy Release{ReleasePolicy::Keep};

        /** 预算归属。 */
        BudgetKind Budget{BudgetKind::Own};

        /** 接触门控位掩码；第 i 位对应 @ref Contacts::ContactKind(i)。 */
        std::uint32_t GateMask{0U};

        /** @ref TimelinePhase 位掩码；0 表示不限相位。 */
        std::uint8_t PhaseMask{0U};

        /** @ref ImpulseProfileFlag 位掩码。 */
        std::uint8_t Flags{0U};

        /** 显式保留字段：吸收 double 与较小成员之间的对齐空洞。 */
        std::uint16_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<ImpulseProfile, 72U, 8U>(),
                  "冲量档必须是 72 字节，按 8 字节对齐，便于序列化与整块比较");
    static_assert(offsetof(ImpulseProfile, FMaxNewtons) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, TMaxSeconds) == 16U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, TMinSeconds) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, VTargetMps) == 32U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, CooldownSeconds) == 40U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, BudgetWatts) == 48U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, Hold) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, GateMask) == 60U, "字段偏移被冻结");
    static_assert(offsetof(ImpulseProfile, Flags) == 65U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ImpulseProfile>(), "冲量档必须可平凡复制且标准布局");

    /** 一次释放的求值结果。 */
    struct ImpulseRelease
    {
        Physics::ImpulseVector Impulse{};

        double Charge{0.0};

        /** @ref ImpulseProfileFlag 位掩码。 */
        std::uint32_t Flags{0U};

        std::uint32_t Reserved{0U};
    };

    /**
     * @brief 蓄力曲线（规范 §8.2）：@c clamp01(t_hold / t_max)。
     *
     * @p InHoldSeconds 为按住时长，单位 s；@c t_max <= 0 或非有限时返回 1（恒满蓄力）。
     * @return 蓄力量，[0, 1]。
     */
    [[nodiscard]] double ComputeCharge(const ImpulseProfile& InProfile, double InHoldSeconds) noexcept;

    /**
     * @brief 地面加速的设计包络（规范 §8.3）。
     *
     * §8.3 的力包络是 @c F(v) = clamp(F_max, m·(v_target − v)/dt)；除以质量即
     * @c a(v) = min(F_max/m, (v_target − v)/dt)。@c v_target 项必须**除以步长**：它给出的是
     * 「在 @p InDeltaSeconds 内补齐目标速度差所需的加速度」；不除 dt 得到的是速度差、量纲不符。
     *
     * @param InProfile 档位。
     * @param InVelocity 当前速度，单位 m/s。
     * @param InIntentDir 意图方向（单位向量）。
     * @param InMassKilograms 质量，单位 kg。
     * @param InDeltaSeconds 步长，单位 s；非正或非有限时 @c v_target 项无意义，返回 0。
     * @return 期望加速度，单位 m/s²，方向沿 @p InIntentDir，大小由 @c F_max 与 @c v_target 共同钳制。
     */
    [[nodiscard]] double ComputeGroundAcceleration(const ImpulseProfile& InProfile,
                                                   const Physics::VelocityVector& InVelocity,
                                                   const Physics::VelocityVector& InIntentDir,
                                                   double InMassKilograms,
                                                   double InDeltaSeconds) noexcept;

    /**
     * @brief 把「牵引混合后的可用加速度」折算成主动冲量（规范 §9.6）。
     *
     * @c J = min(a_requested, a_effective) · m · dt，方向沿意图；@c a_effective 由
     * @ref Contacts::MakeTractionBudget 给出。质量非正或步长非正时返回零向量。
     */
    [[nodiscard]] Physics::ImpulseVector ComputeBlendedTractionImpulse(const Contacts::TractionBudget& InBudget,
                                                                       const Physics::VelocityVector& InIntentDir,
                                                                       double InRequestedAcceleration,
                                                                       double InMassKilograms,
                                                                       double InDeltaSeconds) noexcept;

    /**
     * @brief 一次释放求值（规范 §8.2）。
     *
     * @param InCharge 蓄力量，[0, 1]。
     * @return 冲量、实际使用的蓄力量与诊断位。@c t_min 未满足时不产生冲量并置
     *         @ref ImpulseProfileFlag::BelowMinHold。
     */
    [[nodiscard]] ImpulseRelease EvaluateRelease(const ImpulseProfile& InProfile,
                                                 double InCharge,
                                                 double InHoldSeconds,
                                                 const Physics::VelocityVector& InIntentDir,
                                                 const Physics::VelocityVector& InVelocity,
                                                 double InMassKilograms,
                                                 double InDeltaSeconds) noexcept;

    /**
     * @brief 热路径的整数量化视图：把浮点输入一次性换算成预算层用的刻度。
     *
     * 只做换算，不做分配与投影；分配留给 @ref Contacts::BuildContactBudget 与求解层。
     *
     * @return 预算配置；质量非正时 @c MassKilograms 原样写入，由预算层给出全零分配。
     */
    [[nodiscard]] Contacts::ContactBudgetConfig MakeContactBudgetConfig(double InMassKilograms,
                                                                        double InGravity,
                                                                        double InRequestedAcceleration,
                                                                        double InLateralAcceleration) noexcept;

    /** @return 默认重力介质参数（9.81 m/s²、无阻尼）。 */
    [[nodiscard]] inline Physics::MediumResponse MakeGroundMedium(double InGravity = 9.81) noexcept
    {
        Physics::MediumResponse medium{};
        medium.Gravity = InGravity;
        return medium;
    }
}  // namespace Cbl::Kernel::Locomotion
