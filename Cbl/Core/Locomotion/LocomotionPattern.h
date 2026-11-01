// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LocomotionPattern.h
 * @brief 运动模式数据表（规范 §9.10）与地形牵引混合（规范 §9.6）。
 *
 * 模块的定位：**行为由数据选择，求解层不出现物种名**。新增一条模式 = 一行数据 + 一组发力点，
 * 不需要在求解层加分支。
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    /** 模式类型：牵引预算只存在于接触驱动型（规范 §9.5）。 */
    enum class PatternKind : std::uint8_t
    {
        /** 接触驱动：牵引来自地面反力。 */
        ContactDriven = 0,

        /** 无接触：飞行 / 游泳 / 掘进，靠介质。 */
        NonContact = 1,

        /** 枚举上界，仅用于越界校验。 */
        Count = 2,
    };

    /** 平衡约束（规范 §9.12）。 */
    enum class BalanceConstraint : std::uint8_t
    {
        None = 0,

        SupportPolygon = 1,

        CapturePoint = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 姿态自由度（规范 §9.10 的 @c posture）。 */
    enum class PostureFreedom : std::uint8_t
    {
        /** 姿态完全由动画驱动。 */
        Locked = 0,

        /** 允许偏航微调。 */
        YawOnly = 1,

        /** 全姿态参与物理。 */
        Full = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 角动量归属；与 @ref Authority.h 的 @c AngularAuthority 同义（规范 §9.11）。 */
    enum class PatternAngular : std::uint8_t
    {
        None = 0,

        YawOnly = 1,

        Full = 2,

        /** 枚举上界，仅用于越界校验。 */
        Count = 3,
    };

    /** 转向约束（规范 §15.3）：设计曲线 @c a(v) = A0 + A1·v + A2·v²。 */
    struct TurnConstraint
    {
        /** 前向加速度曲线常数项，单位 m/s²。 */
        double ForwardA0{8.0};

        /** 前向加速度曲线一次项，单位 1/s。 */
        double ForwardA1{-0.5};

        /** 前向加速度曲线二次项，单位 s/m。 */
        double ForwardA2{0.0};

        /** 侧向加速度曲线常数项，单位 m/s²。 */
        double LateralA0{8.0};

        /** 侧向加速度曲线一次项，单位 1/s。 */
        double LateralA1{-0.5};

        /** 侧向加速度曲线二次项，单位 s/m。 */
        double LateralA2{0.0};

        /** 原地转向加速度，单位 m/s²（附录 A 默认 20）。 */
        double PivotAccelMps2{20.0};

        /** 原地转向的速度阈值，单位 m/s（附录 A 默认 1.5）。 */
        double PivotSpeedMps{1.5};

        /** 偏航角速度上限，单位 rad/s（附录 A 默认 30）。 */
        double YawRateCapRadPerSec{30.0};
    };

    /** 加载期校验错误码。 */
    enum class PatternError : std::uint32_t
    {
        None = 0,

        /** 接触驱动型没有配置 @c alpha / @c mu_pattern（此处以 @c MuPattern <= 0 表示缺失）。 */
        ContactDrivenMissingAlpha = 1,

        /** 无接触型配置了 @c alpha（此处以 @c MuPattern > 0 表示配置了）。 */
        NonContactHasAlpha = 2,

        /** 能力上限不足：@c ΣF_max < m·a_target，@c a_target = VTargetMps / 1 s。 */
        EnvelopeExceeded = 3,

        /** 数值非法（NaN / 非正目标速度 / 越界枚举）。 */
        InvalidValue = 4,

        Count = 5,
    };

    /**
     * @brief 一条运动模式（规范 §9.10）。
     *
     * 字段顺序刻意与规范一致，@c Reserved 把尺寸钉到 8 的倍数以便整块比较与序列化。
     */
    struct LocomotionPattern
    {
        /** 稳定编号；0 为保留值。 */
        std::uint32_t Id{0U};

        /** @ref PatternKind。 */
        std::uint8_t Kind{static_cast<std::uint8_t>(PatternKind::ContactDriven)};

        /** @ref BalanceConstraint。 */
        std::uint8_t Balance{static_cast<std::uint8_t>(BalanceConstraint::None)};

        /** @ref PostureFreedom。 */
        std::uint8_t Posture{static_cast<std::uint8_t>(PostureFreedom::Locked)};

        /** @ref PatternAngular。 */
        std::uint8_t Angular{static_cast<std::uint8_t>(PatternAngular::None)};

        /** 地形牵引混合系数，[0, 1]；仅接触驱动型有效。 */
        double Alpha{0.0};

        /** 模式声明的设计牵引系数 @c mu_pattern；无接触型必须为 0。 */
        double MuPattern{0.0};

        /** 设计速度上限，单位 m/s。 */
        double VTargetMps{5.0};

        /** 能力上限，单位 N。 */
        double FMaxNewtons{0.0};

        /** 功率上限，单位 W。 */
        double PMaxWatts{0.0};

        /** 介质密度，单位 kg/m³。 */
        double Rho{1.2};

        /** 阻力系数。 */
        double DragCoefficient{0.0};

        /** 迎风面积，单位 m²。 */
        double Area{0.0};

        /** 转向约束。 */
        TurnConstraint Turn{};

        /**
         * 接触门控位掩码。位域划分见 @ref Contacts::ChannelRoleMaskShift：
         * 低 @ref Contacts::ContactKindCount 位按 @ref Contacts::ContactKind 取位；
         * 第 10..13 位按 @ref Contacts::ChannelRole 取位（全 0 = 不限角色）。
         */
        std::uint32_t GateMask{0U};

        /**
         * 本模式**自己的**支撑分类与台阶策略（规范 §9.3 / §9.7 / §9.10）。
         *
         * 它随模式走而不是全局单例，才能让不同形态共存：甲虫的台阶是毫米级、马是 0.4 m 级；
         * 壁虎要吸附、蛇没有"台阶"概念。默认值等于内核默认值 ⇒ 既有行为逐位不变。
         *
         * @note 取非默认值必须按规范 §14.1 记录 A-1 / A-2 实测成本与理由。
         */
        Contacts::SupportPolicy Support{};

        /** 显式保留字段：补齐到 8 的倍数。 */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<LocomotionPattern, 176U, 8U>(),
                  "运动模式必须是 176 字节，按 8 字节对齐，便于序列化与整块比较");
    static_assert(offsetof(LocomotionPattern, Alpha) == 8U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, MuPattern) == 16U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, VTargetMps) == 24U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, FMaxNewtons) == 32U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, PMaxWatts) == 40U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Rho) == 48U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, DragCoefficient) == 56U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Area) == 64U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Turn) == 72U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, GateMask) == 144U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Support) == 148U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Reserved) == 172U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionPattern, Reserved) + sizeof(LocomotionPattern::Reserved) ==
                      sizeof(LocomotionPattern),
                  "尾填充必须被 Reserved 吸收：Reserved 必须结束在对象末尾");
    static_assert(Math::IsPodContract<LocomotionPattern>(), "运动模式必须可平凡复制且标准布局");

    /**
     * @brief 转向约束的偏航角速度（规范 §6.3）。
     *
     * 低速（@c v < PivotSpeedMps）用原地转向加速度 @c PivotAccelMps2 / v；高速用侧向加速度曲线
     * @c a_lat(v) / v；两者都受 @c YawRateCapRadPerSec 上限约束。
     *
     * @param InConstraint 转向约束。
     * @param InSpeedMps 水平速率，单位 m/s；非有限或负值按 0 处理。
     * @return 偏航角速度上限，单位 rad/s，非负。
     */
    [[nodiscard]] double ComputeTurnYawRate(const TurnConstraint& InConstraint, double InSpeedMps) noexcept;

    /**
     * @brief 由模式与当前地形折算可用加速度（规范 §9.6）。
     *
     * @return 可用加速度，单位 m/s²；无接触型直接返回 @p InRequestedAccelMps2。
     */
    [[nodiscard]] double ComputeTractionAcceleration(const Contacts::ContactBudget& InBudget,
                                                     const LocomotionPattern& InPattern,
                                                     double InMassKilograms,
                                                     double InGravity,
                                                     double InRequestedAccelMps2) noexcept;

    /**
     * @brief 加载期校验（规范 §9.6 的四条牵引校验）。
     *
     * @param InThrustSumNewtons 该模式全部发力点的 @c ΣF_max，单位 N。
     * @return 首个不满足的校验项；全部通过返回 @ref PatternError::None。
     */
    [[nodiscard]] PatternError ValidateLocomotionPattern(const LocomotionPattern& InPattern,
                                                         double InMassKilograms,
                                                         double InThrustSumNewtons) noexcept;

    /** @return 人形地面模式（接触驱动、LoadShare、两条发力点）。 */
    [[nodiscard]] LocomotionPattern MakeHumanoidGroundPattern(double InMassKilograms) noexcept;

    /** @return 六足模式（接触驱动、StaticallyDeterminate、六条发力点）。仅数据，行为属 M3。 */
    [[nodiscard]] LocomotionPattern MakeHexapodPattern(double InMassKilograms) noexcept;

    /** @return 飞行模式（无接触、无牵引预算）。 */
    [[nodiscard]] LocomotionPattern MakeFlightPattern(double InMassKilograms) noexcept;
}  // namespace Cbl::Kernel::Locomotion
