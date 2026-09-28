// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.h
 * @brief 接触冲量求解与力旋量加总：法向 + 摩擦锥、执行器上限、能量预算投影
 *        （规范 §9.9、§7.1、§4 步骤 5.3–5.5、§15.2；M0-B / B5）。
 *
 * **求解顺序**（@ref SolveContacts）：
 * @code
 *   5.3  ContactBudget：逐点法向力 N_k 与牵引预算 F_traction = Σ μ_k·N_k
 *   5.4  J_k = Jn_k·n_k + Jt_k        逐接触点，受执行器上限与摩擦锥
 *        Jn_k ≤ min(N_k·dt, F_max,k·dt)
 *        |Jt_k| ≤ μ_k·Jn_k            （切向按相对速度：v_actor − v_surface）
 *        |J_k|  ≤ F_max,k·dt          总幅值上限
 *   5.5  J' = α·J                    ProjectEnergy：ΔE = J·v + |J|²/(2m) ≤ P·dt
 *   加总 J_int = Σ J_k，T = Σ (r_k × J_k)
 * @endcode
 * **累加顺序恒为 @ref ContactKey 升序**：浮点加法不满足结合律，加总顺序必须显式固定，因此输入段内的
 * 物理顺序与线程划分都不改变结果。
 *
 * **摩擦锥的量纲（本层定义）**：规范 §9.4 的 @c N_k 是力，而摩擦锥约束作用在冲量上；本层固定为
 * @c Jn_k ≤ N_k·dt 且 @c |Jt_k| ≤ μ_k·Jn_k（@c Jn_k 饱和时即 @c |Jt| ≤ μ·N_k·dt），已记入规范 §16.6 待补。
 * **执行器上限**（规范 §9.2 @c SubBody::F_max）：按探针号查 @ref ThrustLimit，无表项时用
 * @c Config.DefaultMaxForceNewtons；**上限 ≤ 0 表示不限**。
 *
 * **两条通道（§7.1 只约束主动发力）**：@c JActive 来自 grant 的已仲裁冲量，按 §7.1 经
 * @ref Cbl::Kernel::Physics::ProjectEnergy 投影，门控未开启时整条通道为 0（无授权不加速）；
 * @c JPassive 是法向支撑与摩擦约束反力，**不受功率预算约束**——把约束反力按 α 缩放甚至归零会让角色
 * 掉穿地面。二者相加后交给**不投影**的 @ref Cbl::Kernel::Physics::StepAuthorized。
 *
 * **非有限输入**：速度 / 主动冲量 / 质量 / 步长 / 预算 / 执行器上限出现 NaN 或 Inf 时置
 * @ref EContactSolveFlag::NonFiniteRejected，主动通道置零、能量统计归 0，**绝不放行到工位层**。
 * 接触池本身是定标整数，宿主侧的 NaN / Inf 在量化入口已饱和，不可能非有限地到这里。
 *
 * **依赖说明（规范 §16.3 的修订）**：本文件是接触冲量与权威/积分的组合层；除规范写的
 * @c authority → @c contact 外，本层新增 @c contact → @c authority / @c impulse 两条边，
 * 已在 Docs/KernelArchitecture.md 记录并列入 §16.6 待补。
 * @note 本文件各结构体里的 @c Reserved* 字段都是显式保留字段，用来吸收对齐空洞，使「同一内容 ⇒
 *       逐位相同字节」不依赖编译器。注释里标出具体空洞（字节区间或相邻字段）的，说明它吸收的是哪一处；
 *       其余不再逐字段重复同一句话。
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
    enum class EContactSolveFlag : std::uint32_t
    {
        /** 无标志。 */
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

        /** 支撑帧没有可牵引接触（@c Frame.Traction.ContactCount == 0）。 */
        NoSupportFrame = 64U,

        /**
         * 求解入口出现非有限（NaN / Inf）输入：速度、主动冲量、质量、步长、预算或执行器
         * 上限的任一分量非有限。该条输入被**拒绝并入账**（主动通道置零、非有限统计归 0），
         * 绝不允许进入工位层。
         */
        NonFiniteRejected = 128U,
    };

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasContactSolveFlag(std::uint32_t InFlags, EContactSolveFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 一条推力点 / 接触的执行器上限（规范 §9.2 的 @c SubBody::F_max）。
     *
     * 按 @ref ContactKey::ProbeIndex 匹配；@c MaxForceNewtons ≤ 0 表示**不限**。
     */
    struct ThrustLimit
    {
        /** 探针序号，与 @ref ContactKey::ProbeIndex 对应。 */
        std::uint32_t ProbeIndex{0U};

        std::uint32_t Reserved0{0U};

        /** 执行器上限，单位 N；≤ 0 表示不限。 */
        double MaxForceNewtons{0.0};
    };

    /** @note 实测 16 字节、8 字节对齐、无隐式填充。 */
    static_assert(Math::HasSizeAndAlign<ThrustLimit, 16U, 8U>(), "执行器上限必须是 16 字节，按 8 字节对齐");
    static_assert(offsetof(ThrustLimit, ProbeIndex) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ThrustLimit, MaxForceNewtons) == 8U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ThrustLimit>(), "执行器上限必须可平凡复制且标准布局");

    /** 求解配置：预算模型、能量预算、质心与执行器默认上限。 */
    struct ContactSolveConfig
    {
        /** 接触预算配置（模型、质量、重力、牵引消耗源）。 */
        ContactBudgetConfig Budget{};

        /** 物理步长，单位 s；非正时不做冲量求解。 */
        double DeltaSeconds{0.0};

        /** 本 tick 功率预算，单位 W（规范 §7.1 的 @c P_budget）。 */
        double PowerBudgetWatts{0.0};

        /** 质心 X，单位 m；力矩的参考点。 */
        double ComX{0.0};

        /** 质心 Y，单位 m。 */
        double ComY{0.0};

        /** 质心 Z，单位 m。 */
        double ComZ{0.0};

        /** 无 @ref ThrustLimit 表项时的默认执行器上限，单位 N；≤ 0 表示不限。 */
        double DefaultMaxForceNewtons{0.0};

        /** 门控判定的接触类别（规范 §9.2 @c SubBody::contactKind）。 */
        EContactKind ContactKind{EContactKind::FootToe};

        /** 门控判定的时间轴相位（规范 §15.1）。 */
        Locomotion::ETimelinePhase Phase{Locomotion::ETimelinePhase::Impulse};

        std::uint16_t Reserved0{0U};

        std::uint32_t Reserved1{0U};
    };

    /** @note 实测 112 字节、8 字节对齐、无隐式填充。 */
    static_assert(Math::HasSizeAndAlign<ContactSolveConfig, 112U, 8U>(), "求解配置必须是 112 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveConfig, DeltaSeconds) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveConfig, ContactKind) == 104U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveConfig, Phase) == 105U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveConfig>(), "求解配置必须可平凡复制且标准布局");

    /**
     * @brief 力旋量（规范 §15.2）：合力 @c J 与绕质心的合力矩 @c T，**并区分主动 / 被动两通道**。
     *
     * @c J / @c T 是两通道之和；@c JActive 是角色授权发力（已按 §7.1 投影），@c JPassive 是
     * 接触约束反力（未投影）。主动冲量施加在质心，故 @c TActive 恒为 0。
     * @c J 单位 kg·m/s，@c T 单位 N·m；全部复用同一个三分量结构（均为 3 个 double）。
     */
    struct ContactWrench
    {
        /** 合力 = @ref JActive + @ref JPassive，kg·m/s。 */
        Physics::ImpulseVector J{};

        /** 绕质心的合力矩 = @ref TActive + @ref TPassive，N·m。 */
        Physics::ImpulseVector T{};

        /** 主动通道合力（已按 §7.1 投影），kg·m/s。 */
        Physics::ImpulseVector JActive{};

        /** 主动通道力矩；主动冲量施加在质心，恒为 0。 */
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

        /** 被动通道的能量增量（仅信息；被动反力不受 §7.1 约束）。 */
        double PassiveEnergyDeltaJoules{0.0};

        /** 接触点数（actor 段内）。 */
        std::uint32_t ContactCount{0U};

        /** 实际产生非零被动冲量的接触点数。 */
        std::uint32_t AppliedCount{0U};

        /** 切向冲量撞到摩擦锥边界的接触点数。 */
        std::uint32_t FrictionSaturatedCount{0U};

        /** 撞到执行器上限的接触点数。 */
        std::uint32_t ActuatorSaturatedCount{0U};

        /** 诊断标志位掩码，取值见 @ref EContactSolveFlag。 */
        std::uint32_t Flags{0U};

        std::uint32_t Reserved0{0U};
    };

    /** @note 实测 144 字节、8 字节对齐、无隐式填充。 */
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

        /** 支撑帧（规范 §9.4 / §9.14）；@c Traction.ContactCount == 0 时接触不发力。 */
        SupportFrame Frame{};

        /** 支撑策略（去抖帧数、皮肤厚度、迟滞深度）。 */
        SupportPolicy Support{};

        /** 支撑上下文（参考 up、角色速度、材质摩擦表）。 */
        SupportContext Context{};

        /** 角色速度，单位 m/s；摩擦的相对速度基准。 */
        Physics::VelocityVector Velocity{};

        /**
         * 主动通道输入：已由仲裁汇总的授权冲量（规范 §4 步骤 5.2），单位 kg·m/s。
         *
         * @ref SolveContacts 对它按 §7.1 投影；门控未开时整条主动通道为 0。
         */
        Physics::ImpulseVector BaseImpulse{};

        ContactSolveConfig Config{};
    };

    /** @note 实测 440 字节、8 字节对齐、无隐式填充。 */
    static_assert(Math::HasSizeAndAlign<ContactSolveInput, 440U, 8U>(), "求解输入必须是 440 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveInput, Frame) == 56U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveInput, Velocity) == 280U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveInput, Config) == 328U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveInput>(), "求解输入必须可平凡复制且标准布局");

    /** 求解结果。 */
    struct ContactSolveResult
    {
        /** 本次使用的接触预算（含逐点 N_k 与牵引记账）。 */
        ContactBudget Budget{};

        /** 力旋量（合力 + 两通道分量）。 */
        ContactWrench Wrench{};

        ContactLedger Ledger{};

        /** 主动通道（已按 §7.1 投影；门控关闭时为 0），kg·m/s。 */
        Physics::ImpulseVector JActive{};

        /** 被动通道（接触约束反力，未投影），kg·m/s。 */
        Physics::ImpulseVector JPassive{};

        /** 交给积分器的总量 @c JActive + JPassive，kg·m/s。 */
        Physics::ImpulseVector JInt{};
    };

    /** @note 实测 2208 字节、8 字节对齐、无隐式填充。 */
    static_assert(Math::HasSizeAndAlign<ContactSolveResult, 2208U, 8U>(), "求解结果必须是 2208 字节，按 8 字节对齐");
    static_assert(offsetof(ContactSolveResult, Wrench) == 1848U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, Ledger) == 1992U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JActive) == 2136U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JPassive) == 2160U, "字段偏移被冻结");
    static_assert(offsetof(ContactSolveResult, JInt) == 2184U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactSolveResult>(), "求解结果必须可平凡复制且标准布局");

    /**
     * @brief 求解接触冲量与力旋量（规范 §4 步骤 5.3–5.5、§9.9），**分主动 / 被动两条通道**。
     *
     * - **主动通道** @ref ContactSolveResult::JActive：来自 grant 的已仲裁冲量（@c BaseImpulse），
     *   按 §7.1 投影（含制动优先）；门控未开启时整条通道为 0（无授权不加速）。
     * - **被动通道** @ref ContactSolveResult::JPassive：接触约束反力（法向 + 摩擦），只受物理约束
     *   （@c Jn ≥ 0、@c |Jt| ≤ μ·Jn、执行器上限），**不受 §7.1 功率预算约束**——否则预算耗尽时
     *   角色会掉穿地面。
     *
     * @ref ContactSolveResult::JInt = 两条通道之和，交给投影无关的 @c Physics::StepAuthorized。
     *
     * 纯函数、无分配、无异常：给定同一输入必然得到逐位相同的输出；累加顺序恒为
     * @ref ContactKey 升序，因此与接触段内的物理顺序、线程划分无关。
     *
     * @param InInput 快照、支撑帧、授权、介质与角色参数。
     * @return 预算、力旋量、账本与两通道冲量；任何前置条件不满足时返回零冲量并置诊断位。
     */
    [[nodiscard]] ContactSolveResult SolveContacts(const ContactSolveInput& InInput) noexcept;

    /**
     * @brief 带接触的物理步：两通道冲量交给投影无关的 @c Physics::StepAuthorized。
     *
     * **空接触回归锁**：当快照为空或该 actor 没有接触时，**直接返回 @c Physics::Step(InStep)**，
     * 逐位相同。有接触时走 @ref SolveContacts：主动通道已在求解内按 §7.1 投影，被动约束反力
     * 不再二次投影（@c StepAuthorized 与 @c Step 除投影外逐位相同）。
     *
     * @param InStep 原物理步输入（状态、工位层、步长、基冲量、介质、预算）。
     * @param InSolve 接触求解输入；@c Config.Budget.MassKilograms、@c Config.DeltaSeconds 与
     *                @c Velocity 会被 @p InStep 覆盖，保证与积分器读到的是同一份速度与质量。
     * @return 新的规范化状态与工位层。
     */
    [[nodiscard]] Physics::StepResult StepWithContacts(const Physics::StepInput& InStep,
                                                       const ContactSolveInput& InSolve) noexcept;
}  // namespace Cbl::Kernel::Contacts
