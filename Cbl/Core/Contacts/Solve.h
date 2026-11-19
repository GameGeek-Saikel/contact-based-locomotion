// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.h
 * @brief 接触冲量求解与力旋量加总：法向、摩擦锥、执行器上限与能量预算投影。
 *
 * 主动通道来自 grant 的已仲裁冲量并按功率预算投影；被动通道是接触约束反力，**不受功率预算约束**
 * （否则预算耗尽时角色会掉穿地面）。累加顺序恒为 @ref ContactKey 升序，浮点加法的结合律不成立。
 *
 * @note 各结构体的 @c Reserved* 字段是显式保留字段，用来吸收对齐空洞，使「同一内容 ⇒ 逐位相同字节」
 *       不依赖编译器。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Core/Locomotion/Authority.h>
#include <Cbl/Core/Physics/EnergyBudget.h>
#include <Cbl/Core/Physics/Integrator.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    /** 求解诊断标志位掩码（@ref ContactLedger::Flags）。 */
    enum class ContactSolveFlag : std::uint32_t
    {
        None = 0U,

        /** 快照为空、actor 越界或该 actor 没有接触。 */
        NoContacts = 1U,

        /** 没有接触点通过预算参与门控。 */
        NoParticipants = 2U,

        /** 至少一个接触点的切向冲量撞到摩擦锥边界。 */
        FrictionSaturated = 4U,

        /** 至少一个接触点撞到执行器上限。 */
        ActuatorSaturated = 8U,

        /** 总量被能量预算投影按 α < 1 缩放。 */
        EnergyProjected = 16U,

        /** 门控未开启（无授权或接触类别/相位不匹配），未施加接触冲量。 */
        GateClosed = 32U,

        /** 本步使用了静力均衡 QP（BudgetModel::Equilibrium）。 */
        EquilibriumActive = 256U,

        /** 均衡 QP 不可行/未收敛，已回退到旧逐点路径。 */
        EquilibriumFallback = 512U,

        /** 支撑帧没有可牵引接触（@c Frame.Traction.ContactCount == 0）。 */
        NoSupportFrame = 64U,

        /**
         * 求解入口出现非有限（NaN / Inf）输入：速度、主动冲量、质量、步长、预算或执行器
         * 上限的任一分量非有限。该条输入被**拒绝并入账**（主动通道置零、非有限统计归 0），
         * 绝不允许进入工位层。
         */
        NonFiniteRejected = 128U,
    };

    [[nodiscard]] constexpr bool HasContactSolveFlag(std::uint32_t InFlags, ContactSolveFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 一条推力点 / 接触的执行器上限，按 @ref ContactKey::ProbeIndex 匹配。
     */
    struct ThrustLimit
    {
        std::uint32_t ProbeIndex{0U};

        std::uint32_t Reserved0{0U};

        /** 执行器上限，单位 N；≤ 0 表示不限。 */
        double MaxForceNewtons{0.0};
    };

    static_assert(Math::HasSizeAndAlign<ThrustLimit, 16U, 8U>(), "执行器上限必须是 16 字节，按 8 字节对齐");
    static_assert(offsetof(ThrustLimit, ProbeIndex) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ThrustLimit, MaxForceNewtons) == 8U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ThrustLimit>(), "执行器上限必须可平凡复制且标准布局");

    /**
     * @brief 逐通道主动冲量（规范 §4 步骤 5.4b 的锚点驱动）。
     *
     * 每条通道对应一个接触探针；冲量施加在该探针的接触点（锚点）上，而不是质心。
     * 因此主动通道会产生绕质心的力矩 @c Σ r_k × J_k，推腿转向由通道力差涌现（S4）。
     * 线性部分仍汇总为 @c JActive 交给积分器；力矩写入 @c ContactWrench::TActive。
     */
    struct ChannelImpulse
    {
        /** 通道对应的探针下标（@ref ContactKey::ProbeIndex）。 */
        std::uint32_t ProbeIndex{0U};

        std::uint32_t Reserved0{0U};

        /** 该通道的主动冲量，单位 kg·m/s；所有通道之和应等于 @c BaseImpulse。 */
        Physics::ImpulseVector Impulse{};
    };

    static_assert(Math::HasSizeAndAlign<ChannelImpulse, 32U, 8U>(), "通道冲量必须是 32 字节，按 8 字节对齐");
    static_assert(offsetof(ChannelImpulse, Impulse) == 8U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ChannelImpulse>(), "通道冲量必须可平凡复制且标准布局");

    struct ContactSolveConfig
    {
        ContactBudgetConfig Budget{};

        /** 物理步长，单位 s；非正时不做冲量求解。 */
        double DeltaSeconds{0.0};

        /** 本 tick 功率预算，单位 W。 */
        double PowerBudgetWatts{0.0};

        /** 质心 X，单位 m；力矩的参考点。 */
        double ComX{0.0};

        /** 质心 Y，单位 m。 */
        double ComY{0.0};

        /** 质心 Z，单位 m。 */
        double ComZ{0.0};

        /** 无 @ref ThrustLimit 表项时的默认执行器上限，单位 N；≤ 0 表示不限。 */
        double DefaultMaxForceNewtons{0.0};

        /** 门控判定的接触类别。 */
        ContactKind Kind{ContactKind::FootToe};

        /** 门控判定的时间轴相位。 */
        Locomotion::TimelinePhase Phase{Locomotion::TimelinePhase::Impulse};

        std::uint16_t Reserved0{0U};

        std::uint32_t Reserved1{0U};
    };

    static_assert(Math::HasSizeAndAlign<ContactSolveConfig, 112U, 8U>(), "求解配置必须是 112 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveConfig, DeltaSeconds) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveConfig, Kind) == 104U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveConfig, Phase) == 105U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveConfig>(), "求解配置必须可平凡复制且标准布局");

    /**
     * @brief 力旋量：合力 @c J 与绕质心的合力矩 @c T，**并区分主动 / 被动两通道**。
     *
     * @c J / @c T 是两通道之和；@c JActive 是角色授权发力（已投影），@c JPassive 是接触约束反力（未投影）。
     * 有逐通道输入（5.4b）时主动冲量施加在接触锚点，@c TActive = Σ r_k × J_k；否​则主动冲量
     * 在质心施加，@c TActive = 0。@c J 单位 kg·m/s，@c T 单位 N·m。
     */
    struct ContactWrench
    {
        /** 合力 = @ref JActive + @ref JPassive，kg·m/s。 */
        Physics::ImpulseVector J{};

        /** 绕质心的合力矩 = @ref TActive + @ref TPassive，N·m。 */
        Physics::ImpulseVector T{};

        /** 主动通道合力（已投影），kg·m/s。 */
        Physics::ImpulseVector JActive{};

        /** 主动通道力矩；有逐通道输入时为 Σ r_k × J_k（5.4b），否则为 0。 */
        Physics::ImpulseVector TActive{};

        /** 被动通道合力（接触约束反力，未投影），kg·m/s。 */
        Physics::ImpulseVector JPassive{};

        /** 被动通道力矩 @c Σ (r_k × J_k)，N·m。 */
        Physics::ImpulseVector TPassive{};
    };

    static_assert(Math::HasSizeAndAlign<ContactWrench, 144U, 8U>(), "力旋量必须是 144 字节，按 8 字节对齐");
    static_assert(offsetof(ContactWrench, T) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ContactWrench, JActive) == 48U, "字段偏移被冻结");
    static_assert(offsetof(ContactWrench, JPassive) == 96U, "字段偏移被冻结");
    static_assert(offsetof(ContactWrench, TPassive) == 120U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactWrench>(), "力旋量必须可平凡复制且标准布局");

    /** 求解账本：两通道冲量、计数、主动通道能量与投影系数（只含与输入顺序无关的字段）。 */
    struct ContactLedger
    {
        /** 交给积分器的总量 @c JActive + JPassive，kg·m/s。 */
        Physics::ImpulseVector TotalImpulse{};

        /** 主动通道（已投影）冲量，kg·m/s。 */
        Physics::ImpulseVector ActiveImpulse{};

        /** 被动通道（未投影）冲量，kg·m/s。 */
        Physics::ImpulseVector PassiveImpulse{};

        /** 总力矩 @c TActive + TPassive，N·m。 */
        Physics::ImpulseVector TotalTorque{};

        /** 主动通道的能量预算投影系数 α ∈ [0, 1]；门控关闭时置 0（主动通道整体撤销）。 */
        double ProjectedScale{1.0};

        /** 主动通道**投影前**的能量增量 ΔE = J·v + |J|²/(2m)，单位 J；账本只约束它。 */
        double EnergyDeltaJoules{0.0};

        /** 被动通道的能量增量（仅信息；被动反力不受功率预算约束）。 */
        double PassiveEnergyDeltaJoules{0.0};

        /** 接触点数（actor 段内）。 */
        std::uint32_t ContactCount{0U};

        /** 实际产生非零被动冲量的接触点数。 */
        std::uint32_t AppliedCount{0U};

        /** 切向冲量撞到摩擦锥边界的接触点数。 */
        std::uint32_t FrictionSaturatedCount{0U};

        /** 撞到执行器上限的接触点数。 */
        std::uint32_t ActuatorSaturatedCount{0U};

        /** 诊断标志位掩码，取值见 @ref ContactSolveFlag。 */
        std::uint32_t Flags{0U};

        std::uint32_t Reserved0{0U};
    };

    static_assert(Math::HasSizeAndAlign<ContactLedger, 144U, 8U>(), "求解账本必须是 144 字节，按 8 字节对齐");
    static_assert(offsetof(ContactLedger, TotalImpulse) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, ActiveImpulse) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, PassiveImpulse) == 48U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, TotalTorque) == 72U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, ProjectedScale) == 96U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, PassiveEnergyDeltaJoules) == 112U, "字段偏移被冻结");
    static_assert(offsetof(ContactLedger, Flags) == 136U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactLedger>(), "求解账本必须可平凡复制且标准布局");

    /** @ref SolveContacts 的输入：快照、支撑帧、授权列表、介质与角色参数。 */
    struct ContactSolveInput
    {
        /** 本 tick 碰撞快照；为空时不发力。 */
        const CollisionSnapshot* Snapshot{nullptr};

        /** 上一 tick 碰撞快照；用于预算的两帧迟滞，可为空。 */
        const CollisionSnapshot* PreviousSnapshot{nullptr};

        /** 求解的 actor 下标（@ref CollisionSnapshot 的 @c ActorIndex 下标）。 */
        std::uint32_t ActorIndex{0U};

        /** 上一 tick 对应的 actor 下标。 */
        std::uint32_t PreviousActorIndex{0U};

        /** 已仲裁的授权列表；为空表示无授权，接触不发力。 */
        const Locomotion::AuthorityGrant* Grants{nullptr};

        std::uint32_t GrantCount{0U};

        std::uint32_t Reserved0{0U};

        /** 执行器上限表；可为空。 */
        const ThrustLimit* Limits{nullptr};

        /** 执行器上限表条目数。 */
        std::uint32_t LimitCount{0U};

        std::uint8_t Reserved1{0U};

        std::uint8_t Reserved2{0U};

        std::uint16_t Reserved3{0U};

        /** 支撑帧；@c Traction.ContactCount == 0 时接触不发力。 */
        SupportFrame Frame{};

        /** 支撑策略（去抖帧数、皮肤厚度、迟滞深度）。 */
        SupportPolicy Support{};

        /** 支撑上下文（参考 up、角色速度、材质摩擦表）。 */
        SupportContext Context{};

        /** 角色速度，单位 m/s；摩擦的相对速度基准。 */
        Physics::VelocityVector Velocity{};

        /**
         * 主动通道输入：已由仲裁汇总的授权冲量，单位 kg·m/s。
         *
         * @ref SolveContacts 对它按功率预算投影；门控未开时整条主动通道为 0。
         */
        Physics::ImpulseVector BaseImpulse{};

        ContactSolveConfig Config{};
    };

    static_assert(Math::HasSizeAndAlign<ContactSolveInput, 464U, 8U>(), "求解输入必须是 464 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveInput, Frame) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveInput, Velocity) == 304U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveInput, Config) == 352U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveInput>(), "求解输入必须可平凡复制且标准布局");

    struct ContactSolveResult
    {
        /** 本次使用的接触预算（含逐点 N_k 与牵引记账）。 */
        ContactBudget Budget{};

        /** 力旋量（合力 + 两通道分量）。 */
        ContactWrench Wrench{};

        ContactLedger Ledger{};

        /** 主动通道（已投影；门控关闭时为 0），kg·m/s。 */
        Physics::ImpulseVector JActive{};

        /** 被动通道（接触约束反力，未投影），kg·m/s。 */
        Physics::ImpulseVector JPassive{};

        /** 交给积分器的总量 @c JActive + JPassive，kg·m/s。 */
        Physics::ImpulseVector JInt{};
    };

    static_assert(Math::HasSizeAndAlign<ContactSolveResult, 2464U, 8U>(), "求解结果必须是 2464 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveResult, Wrench) == 2104U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, Ledger) == 2248U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JActive) == 2392U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JPassive) == 2416U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JInt) == 2440U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveResult>(), "求解结果必须可平凡复制且标准布局");

    /**
     * @brief 求解接触冲量与力旋量，**分主动 / 被动两条通道**。
     *
     * - **主动通道** @ref ContactSolveResult::JActive：来自 grant 的已仲裁冲量（@c BaseImpulse），
     *   按功率预算投影（含制动优先）；门控未开启时整条通道为 0（无授权不加速）。
     * - **被动通道** @ref ContactSolveResult::JPassive：接触约束反力（法向 + 摩擦），只受物理约束
     *   （@c Jn ≥ 0、@c |Jt| ≤ μ·Jn、执行器上限），**不受功率预算约束**——否则预算耗尽时角色会掉穿地面。
     *   法向与切向**同形**：`J_d = min(J_hold + m·max(0, −v_d), cap_d)`；法向的 `J_hold = N_k·dt`、
     *   容量是执行器上限，切向的 `J_hold = 0`、容量是摩擦锥。**法向也会吸收入射动量**
     *   （`m·max(0, −v_n)` 按静力预算份额分摊），分离时（`v_n ≥ 0`）不吸收。详见
     *   [ImplementationNotes.md](../../../Docs/Reference/KernelArchitecture.md) §2。
     *
     * @ref ContactSolveResult::JInt = 两条通道之和，交给投影无关的 @c Physics::StepAuthorized。
     *
     * 纯函数、无分配、无异常：给定同一输入必然得到逐位相同的输出；累加顺序恒为 @ref ContactKey 升序。
     *
     * @return 预算、力旋量、账本与两通道冲量；任何前置条件不满足时返回零冲量并置诊断位。
     */
    [[nodiscard]] ContactSolveResult SolveContacts(const ContactSolveInput& InInput) noexcept;

    /**
     * @brief 带逐通道锚点驱动的求解（规范 §4 步骤 5.4b）。
     *
     * 每条通道的冲量施加在该探针的接触锚点上，产生 @c TActive = Σ r_k × J_k；所有通道之和
     * 应等于 @c InSolve.BaseImpulse。@p InChannels 为空或计数为 0 时与两参重载逐位相同。
     */
    [[nodiscard]] ContactSolveResult SolveContacts(const ContactSolveInput& InInput,
                                                   const ChannelImpulse* InChannels,
                                                   std::uint32_t InChannelCount) noexcept;

    /**
     * @brief 带接触的物理步：两通道冲量按**来源**分给积分器的两条通道，再交给不投影的 @c StepAuthorized。
     *
     * **空接触回归锁**：当快照为空或该 actor 没有接触时，**直接返回 @c Physics::Step(InStep)**，逐位相同。
     * 有接触时走 @ref SolveContacts，然后按来源分一次：
     * - @c JActive → @c StepInput::Impulse（**瞬时**冲量，位置拿全量 `(J/m)·dt`）；
     * - @c JPassive → @c StepInput::SustainedImpulse（**持续**冲量，位置只拿半量 `½·(J/m)·dt`）。
     *
     * 被动约束反力是**力**，混进瞬时通道会每步多算 `½·(J/m)·dt`——静止支撑下正好是 `½·g·dt²`
     * （1/60 s 下 1.36 mm/步），角色会浮起来。详见 [ImplementationNotes.md](../../../Docs/Reference/KernelArchitecture.md) §2.1。
     *
     * @param InSolve 其 @c Config.Budget.MassKilograms、@c Config.DeltaSeconds 与 @c Velocity 会被
     *                @p InStep 覆盖，保证与积分器读到的是同一份速度与质量。
     */
    [[nodiscard]] Physics::StepResult StepWithContacts(const Physics::StepInput& InStep,
                                                       const ContactSolveInput& InSolve) noexcept;

    /** @brief 带逐通道锚点驱动的物理步；通道冲量只影响主动力矩，线性合冲量与两参重载相同。 */
    [[nodiscard]] Physics::StepResult StepWithContacts(const Physics::StepInput& InStep,
                                                       const ContactSolveInput& InSolve,
                                                       const ChannelImpulse* InChannels,
                                                       std::uint32_t InChannelCount) noexcept;
}  // namespace Cbl::Kernel::Contacts
