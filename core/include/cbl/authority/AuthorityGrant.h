// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AuthorityGrant.h
 * @brief 位移权威授权、仲裁四条规则与确定性仲裁（规范 §4 步骤 4、§10、§15.1）。
 *
 * 规范把「每帧的线动量归属、角动量归属、发力权、预算归属」集中到 @ref AuthorityGrant：
 * 状态层产出候选 grant，仲裁层按 §10.3 的**四条规则**裁决，冲量层只读**已排序**的输出列表
 * （本层不接 @c Impulse::Step，规范 §16.2 authority/）。
 *
 * **裁决语义 = 规范 §10.3 的四条规则**，实现对应如下：
 *   ① 排序键 **(priority 降序, actId 升序)**、单次遍历 —— @ref Arbitrate；
 *   ② @c Override / @c Additive / @c Set / @c Ignore 四种合成模式，每个 act **显式声明** ——
 *      由 @ref AuthorityGrant::Accumulate 承载（结构体字段，不可缺省），@ref ValidateGrant 拒绝
 *      越界模式并原样写入输出；真正的合成由冲量层按该字段执行（规范 §4 步骤 5）；
 *   ③ 地面用 @c vMax + 设计曲线、空中角色内 act 共享 P_air、外部力独立账本 ——
 *      由 @ref EOwnerBudget（@c Own / @c SharedAir / @c VMaxOnly / @c None）加
 *      @ref AuthorityGrant::BudgetPRaw 与 @ref AuthorityGrant::VMaxRaw 表达；
 *      唯一性只作用于 @c Own；@c External 归属走独立账本，不参与角色预算唯一性；
 *   ④ 高优先级 act 取消低优先级的**发力授权**，速度由物理演化 —— 仲裁输出中**至多保留一个**
 *      @c Own 发力授权（规范序最前者）；其余 @c Own 项从输出列表**撤销**（不计入
 *      @ref ArbitrationReport::AcceptedCount），计入 @ref ArbitrationReport::RejectedCount 并置
 *      @ref EAuthorityConflict::ThrustCancelled。act 自身状态与动画不受影响，只是本帧不再驱动冲量。
 *
 * **输入一致性校验**（规范 §10.2「解析语义四个问题」的可判定形式，独立于上面的裁决）：
 *   ① @ref ValidateLinearOwnership —— 线动量归属唯一性；
 *   ② @ref ValidateAngularOwnership —— 角动量归属唯一性；
 *   ③ @ref ValidateGate / @ref EvaluateGate —— 门控匹配；
 *   ④ @ref ValidateBudgetOwnership —— 预算归属唯一性（只看 @c Own）。
 *
 * **单次遍历口径**（规范 §10.3 ①）：@ref Arbitrate 对**输入数组只读一遍**（逐候选校验后前向
 * 追加到输出缓冲）；排序是**输出缓冲上**的显式插入排序（n ≤ @ref MaxArbitrationCandidates）；
 * 随后对**已排序输出**再做一遍冲突规范化与规则 ④ 撤销。全程不用 @c std::sort，因为它不稳定，
 * 无法给出「同键按规范字节序」的显式全序。
 *
 * **确定性**（规范 §5.2 D4）：排序键完全由 (priority, actId, 规范字节序) 决定；重复 @c actId
 * 或同一 owner 的多个声明一律保留规范序最前的一个，其余计入 @ref ArbitrationReport::RejectedCount
 * 并置 @ref EAuthorityConflict 标志——不静默丢弃，且结果与输入顺序逐位无关。
 *
 * **量化**：功率复用 @c Fixed::PowerQuantum（1/1024 W）、速率复用 @c Fixed::SpeedQuantum
 * （1/65536 m/s）；时间轴为 1/2^20 s 刻度（规范 §15.1 未给 @c LocomotionTimeline 的刻度，
 * 取与规范 §7.2 的步内分数 τ 同刻度；**该取值已获批准**）。
 *
 * @note 该类型是纯数据（struct、无不变量），按手册 §2.4.5 允许公开成员；内核只读授权，
 *       写入由状态层（宿主或 Intent 系统）完成。
 * @warning **对规范 §15.1 的两点显式扩展**（已获批准，待规范 §16.6 补写）：
 *          1. @ref EOwnerKind::None 同时用于线动量与角动量，表示「本 grant 不声明该项」；
 *             §15.1 只为角动量写了 @c None，但纯旋转 act 与纯速度帽 act 同样需要该表示；
 *          2. @ref EOwnerBudget 是本层新增字段 @ref AuthorityGrant::BudgetScope，用来表达
 *             §8.1 的 @c budget: shared(P_air) | own(P) | v_max_only；其中 @c Own 与
 *             @c VMaxOnly 互斥（枚举二选一），@c Own 要求 @c budgetP > 0、@c VMaxOnly 与
 *             @c None 要求 @c budgetP == 0，@c SharedAir 允许 @c budgetP >= 0。
 */

#pragma once

#include <cbl/contact/ContactTypes.h>
#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace Cbl::Kernel::Authority
{
    using Contact::EContactKind;

    /** 线/角动量与预算的归属类别（规范 §15.1：ActId | Player | AI | External，另有 None）。 */
    enum class EOwnerKind : std::uint8_t
    {
        /** 不声明该自由度的归属；None 不参与归属唯一性冲突（规范 §15.1 的显式扩展）。 */
        None = 0,

        /** 归属于某个 act，身份是 grant 自己的 ActId。 */
        ActId = 1,

        /** 归属于玩家整体（全角色唯一）。 */
        Player = 2,

        /** 归属于 AI 整体（全角色唯一）。 */
        AI = 3,

        /** 归属于外部通道（技能、脚本、网络、爆炸、击飞）；走独立账本（规范 §7.4）。 */
        External = 4,

        /** 枚举上界，仅用于越界校验。 */
        Count = 5,
    };

    /** 动量合成模式（规范 §10.3 ②：Override | Additive | Set | Ignore；每个 act 必须显式声明）。 */
    enum class EAccumulateMode : std::uint8_t
    {
        /** 覆盖已有贡献。 */
        Override = 0,

        /** 叠加到已有贡献。 */
        Additive = 1,

        /** 直接置位目标值。 */
        Set = 2,

        /** 不参与合成（强制位移、击飞的忽略通道）。 */
        Ignore = 3,

        /** 枚举上界，仅用于越界校验。 */
        Count = 4,
    };

    /**
     * 预算归属（规范 §8.1 @c budget: shared(P_air) | own(P) | v_max_only，规范 §15.1 的缺口）。
     *
     * @c Own 与 @c VMaxOnly 互斥（同一枚举二选一，不可能同时成立）。唯一性规则只作用于
     * @c Own；@c SharedAir 从角色共享的 P_air 池取用，可存在多个。
     */
    enum class EOwnerBudget : std::uint8_t
    {
        /** 独占角色功率预算：要求 @c budgetP > 0；参与预算归属唯一性与规则 ④ 的发力撤销。 */
        Own = 0,

        /** 从空中共享池 P_air 取用（规范 §10.3 ③）：不参与唯一性，也不被规则 ④ 撤销。 */
        SharedAir = 1,

        /** 只施加 @c vMax、不限功率：要求 @c budgetP == 0。 */
        VMaxOnly = 2,

        /** 两者都不施加：要求 @c budgetP == 0。 */
        None = 3,

        /** 枚举上界，仅用于越界校验。 */
        Count = 4,
    };

    /**
     * 门控模式（规范 §8.1 @c gate: contact: ContactKind[] | always, phase: PhaseMask）。
     *
     * 接触域取值复用 @ref EContactKind：@ref EGateKind::Respect 时 @c GateMask 的第 i 位对应
     * EContactKind(i)，不另立一套接触语义。
     */
    enum class EGateKind : std::uint8_t
    {
        /** 默认：@c GateMask 与 @c PhaseMask 的交集都满足才开启（@c PhaseMask 为 0 表示不限相位）。 */
        Respect = 0,

        /** 旁路两个掩码，恒开（规范 §8.1 的 always）。 */
        Always = 1,

        /** 枚举上界，仅用于越界校验。 */
        Count = 2,
    };

    /** 前后摇时间轴相位（规范 §15.1 LocomotionTimeline: tWindup / tImpulse / tSustain / tRecovery）。 */
    enum class ETimelinePhase : std::uint8_t
    {
        /** 前摇：发力起始之前。 */
        Windup = 0,

        /** 冲量：发力窗口。 */
        Impulse = 1,

        /** 持续：保持段。 */
        Sustain = 2,

        /** 后摇：收尾段。 */
        Recovery = 3,

        /** 枚举上界，仅用于越界校验。 */
        Count = 4,
    };

    /** 授权标志位（@ref AuthorityGrant::Flags）。 */
    enum class EAuthorityFlag : std::uint16_t
    {
        /** 无标志。 */
        None = 0U,

        /** @c Timeline 有效；未置位时忽略整个时间轴（规范 §15.1 的 null 分支）。 */
        HasTimeline = 1U,
    };

    /** 仲裁与单条校验的错误码；不抛异常（手册 5.1）。 */
    enum class EAuthorityError : std::uint8_t
    {
        /** 通过。 */
        None = 0U,

        /** 指针为空而计数非零。 */
        NullInput = 1U,

        /** 候选数超过 @ref MaxArbitrationCandidates。 */
        CountOverflow = 2U,

        /** 输出缓冲容量不足。 */
        BufferTooSmall = 3U,

        /** @c ActId 为 0（保留值）。 */
        InvalidActId = 4U,

        /** 归属类别越界。 */
        InvalidOwnerKind = 5U,

        /** 合成模式越界（规范 §10.3 ②：必须显式声明四种模式之一）。 */
        InvalidAccumulateMode = 6U,

        /** 门控模式越界。 */
        InvalidGateKind = 7U,

        /** @c Respect 门控的接触掩码为空或引用了不存在的接触类别。 */
        InvalidContactGate = 8U,

        /** 相位掩码引用了不存在的相位。 */
        InvalidPhaseMask = 9U,

        /** 预算与 @ref EOwnerBudget 不匹配（@c Own 非正；@c VMaxOnly / @c None 非零；@c SharedAir 为负）。 */
        InvalidBudget = 10U,

        /** 限速为负。 */
        InvalidSpeedLimit = 11U,

        /** 置了 @c HasTimeline 但四个相位全为 0。 */
        InvalidTimeline = 12U,

        /** 查询门控时给出的接触类别越界。 */
        InvalidContactKind = 13U,

        /** 查询门控时给出的相位越界。 */
        InvalidTimelinePhase = 14U,

        /** 预算归属类别越界。 */
        InvalidBudgetScope = 15U,

        /** 同一 @c actId 出现多次。 */
        DuplicateActId = 16U,

        /** 同一线动量归属出现多次。 */
        DuplicateLinearOwner = 17U,

        /** 同一角动量归属出现多次。 */
        DuplicateAngularOwner = 18U,

        /** 同一预算归属（@c Own）出现多次。 */
        DuplicateBudgetOwner = 19U,

        /** 枚举上界，仅用于越界校验。 */
        Count = 20U,
    };

    /** 仲裁冲突位掩码；与错误码分离，因为一次仲裁可能同时发生多类冲突。 */
    enum class EAuthorityConflict : std::uint32_t
    {
        /** 无冲突。 */
        None = 0U,

        /** 同一 @c actId 出现多次。 */
        DuplicateActId = 1U,

        /** 同一线动量归属出现多次。 */
        DuplicateLinearOwner = 2U,

        /** 同一角动量归属出现多次。 */
        DuplicateAngularOwner = 4U,

        /** 同一 @c Own 预算归属出现多次。 */
        DuplicateBudgetOwner = 8U,

        /** 存在非法候选被确定性剔除。 */
        RejectedInvalid = 16U,

        /** 规则 ④：低优先级 @c Own 发力授权被高优先级 act 取消。 */
        ThrustCancelled = 32U,
    };

    /** 仲裁诊断位掩码；只做提示，不影响裁决与输出顺序。 */
    enum class EAuthorityDiagnostic : std::uint32_t
    {
        /** 无诊断。 */
        None = 0U,

        /** 存在落在推荐档位区间外的 priority；照常按完整 int32 参与排序。 */
        PriorityOutOfBand = 1U,
    };

    /** 接触类别数；@ref EContactKind 没有 @c Count，用 @ref EContactKind::OneWay 钉住上界。 */
    inline constexpr std::uint16_t ContactKindCount{10U};

    /** 相位掩码的位数（@ref ETimelinePhase::Recovery 之上即为非法位）。 */
    inline constexpr std::uint32_t PhaseBitCount{static_cast<std::uint32_t>(ETimelinePhase::Count)};

    /**
     * 一批候选 grant 的容量上限（定容数组 + 计数，无堆分配）。
     *
     * 依据：规范 §14.2 的 P0 档「每角色 ≤ 0.15 ms」覆盖「多形状扫掠 + 8 探针 + 仲裁 + 力加总」，
     * 单角色每 tick 的 act 数远小于 32；32 足以容纳 §10.1 的 9 种 @c LayeredAct 加玩家 / AI /
     * 外部通道并留出余量。
     */
    inline constexpr std::size_t MaxArbitrationCandidates{32U};

    /** 推荐优先级档位（规范 §11.6 的 LOW / NORMAL / HIGH；规范未给具体数值，本层给出推荐值）。 */
    inline constexpr std::int32_t PriorityLow{-1};    // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用
    inline constexpr std::int32_t PriorityNormal{0};  // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用
    inline constexpr std::int32_t PriorityHigh{1};    // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用

    /**
     * 推荐档位区间；区间外只置 @ref EAuthorityDiagnostic::PriorityOutOfBand 诊断位，
     * **照常按完整 int32 参与排序**（引擎的优先级刻度可以是 0..2^31，内核不拒绝合法整数）。
     */
    inline constexpr std::int32_t PriorityBandLowest{-32768};
    inline constexpr std::int32_t PriorityBandHighest{32767};

    /** 时间轴：1/2^20 s（已批准；规范 §15.1 未给刻度）。 */
    inline constexpr int TimelineFractionBits{20};  // CBL-ALLOW: 时间轴分数量子契约常量
    inline constexpr double TimelineScale{1048576.0};
    inline constexpr double TimelineQuantum{1.0 / 1048576.0};

    /** 一条 @ref AuthorityGrant 的规范字节数（显式字段序，不含尾部显式保留字段）。 */
    inline constexpr std::size_t GrantSerializedSize{42U};

    /** @return 接触类别对应的门控位。 */
    [[nodiscard]] constexpr std::uint16_t ToContactGateBit(EContactKind InKind) noexcept
    {
        return static_cast<std::uint16_t>(static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(InKind));
    }

    /** @return 时间轴相位对应的相位位。 */
    [[nodiscard]] constexpr std::uint8_t ToPhaseBit(ETimelinePhase InPhase) noexcept
    {
        return static_cast<std::uint8_t>(static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(InPhase));
    }

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasAuthorityFlag(std::uint16_t InFlags, EAuthorityFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /** @return 置位 @p InFlag 后的标志位。 */
    [[nodiscard]] constexpr std::uint16_t WithAuthorityFlag(std::uint16_t InFlags, EAuthorityFlag InFlag) noexcept
    {
        return static_cast<std::uint16_t>(InFlags | static_cast<std::uint16_t>(InFlag));
    }

    /** @return 冲突位 @p InConflict 是否置位。 */
    [[nodiscard]] constexpr bool HasConflict(std::uint32_t InFlags, EAuthorityConflict InConflict) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InConflict)) != 0U;
    }

    /** @return 置位 @p InConflict 后的冲突位。 */
    [[nodiscard]] constexpr std::uint32_t WithConflict(std::uint32_t InFlags, EAuthorityConflict InConflict) noexcept
    {
        return InFlags | static_cast<std::uint32_t>(InConflict);
    }

    /** @return 诊断位 @p InDiagnostic 是否置位。 */
    [[nodiscard]] constexpr bool HasDiagnostic(std::uint32_t InFlags, EAuthorityDiagnostic InDiagnostic) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InDiagnostic)) != 0U;
    }

    /** @return 置位 @p InDiagnostic 后的诊断位。 */
    [[nodiscard]] constexpr std::uint32_t WithDiagnostic(std::uint32_t InFlags,
                                                         EAuthorityDiagnostic InDiagnostic) noexcept
    {
        return InFlags | static_cast<std::uint32_t>(InDiagnostic);
    }

    /** 前后摇时间轴（规范 §15.1）；四个相位都是 1/2^20 s 的定标整数。 */
    struct LocomotionTimeline
    {
        /** 前摇时长，1/2^20 s。 */
        std::uint32_t WindupRaw{0U};

        /** 冲量时长，1/2^20 s。 */
        std::uint32_t ImpulseRaw{0U};

        /** 持续时长，1/2^20 s。 */
        std::uint32_t SustainRaw{0U};

        /** 后摇时长，1/2^20 s。 */
        std::uint32_t RecoveryRaw{0U};
    };

    /** @note 实测 16 字节、4 字节对齐、无隐式填充。 */
    static_assert(sizeof(LocomotionTimeline) == 16U, "前后摇时间轴必须是 16 字节");
    static_assert(alignof(LocomotionTimeline) == 4U, "前后摇时间轴按 4 字节对齐");
    static_assert(offsetof(LocomotionTimeline, WindupRaw) == 0U, "字段序被冻结：WindupRaw 位于第 0 字节");
    static_assert(offsetof(LocomotionTimeline, ImpulseRaw) == 4U, "字段序被冻结：ImpulseRaw 位于第 4 字节");
    static_assert(offsetof(LocomotionTimeline, SustainRaw) == 8U, "字段序被冻结：SustainRaw 位于第 8 字节");
    static_assert(offsetof(LocomotionTimeline, RecoveryRaw) == 12U, "字段序被冻结：RecoveryRaw 位于第 12 字节");
    static_assert(std::is_trivially_copyable_v<LocomotionTimeline>, "前后摇时间轴必须可平凡复制");
    static_assert(std::is_standard_layout_v<LocomotionTimeline>, "前后摇时间轴必须是标准布局");

    /** 位移权威授权（规范 §15.1，含本层显式扩展 @ref AuthorityGrant::BudgetScope）。 */
    struct AuthorityGrant
    {
        /** act 编号；0 是保留值（@ref EAuthorityError::InvalidActId），也是排序的第二键。 */
        std::uint32_t ActId{0U};

        /** 优先级，越高越先；排序的第一键（降序），全 int32 有效。 */
        std::int32_t Priority{0};

        /** 本授权声明的功率预算，1/1024 W；取值要求由 @ref BudgetScope 决定。 */
        std::int32_t BudgetPRaw{0};

        /** 速率上限 vMax，1/65536 m/s；必须非负。 */
        std::int32_t VMaxRaw{0};

        /** 前后摇时间轴；仅当 @c Flags 置 @ref EAuthorityFlag::HasTimeline 时有效。 */
        LocomotionTimeline Timeline{};

        /** 接触门控位掩码；第 i 位对应 EContactKind(i)，仅在 @ref EGateKind::Respect 下使用。 */
        std::uint16_t GateMask{0U};

        /** 标志位，取值见 @ref EAuthorityFlag。 */
        std::uint16_t Flags{0U};

        /** 线动量归属类别，取值见 @ref EOwnerKind。 */
        EOwnerKind LinearOwner{EOwnerKind::None};

        /** 角动量归属类别，取值见 @ref EOwnerKind。 */
        EOwnerKind AngularOwner{EOwnerKind::None};

        /** 门控模式，取值见 @ref EGateKind。 */
        EGateKind GateKind{EGateKind::Respect};

        /** 合成模式（规范 §10.3 ②），取值见 @ref EAccumulateMode。 */
        EAccumulateMode Accumulate{EAccumulateMode::Override};

        /** 预算归属（本层扩展），取值见 @ref EOwnerBudget。 */
        EOwnerBudget BudgetScope{EOwnerBudget::SharedAir};

        /** 相位门控位掩码；第 i 位对应 ETimelinePhase(i)；0 表示不限相位。 */
        std::uint8_t PhaseMask{0U};

        /** 显式保留字段：避免隐式尾填充，保证 44 字节布局可被静态检查。 */
        std::uint16_t Reserved{0U};
    };

    /** @note 实测 44 字节、4 字节对齐、无隐式填充；规范字节数为 @ref GrantSerializedSize（不含 Reserved）。 */
    static_assert(sizeof(AuthorityGrant) == 44U, "授权必须是 44 字节，保证固定长度的仲裁缓冲");
    static_assert(alignof(AuthorityGrant) == 4U, "授权按 4 字节对齐");
    static_assert(offsetof(AuthorityGrant, ActId) == 0U, "字段序被冻结：ActId 位于第 0 字节");
    static_assert(offsetof(AuthorityGrant, Priority) == 4U, "字段序被冻结：Priority 位于第 4 字节");
    static_assert(offsetof(AuthorityGrant, BudgetPRaw) == 8U, "字段序被冻结：BudgetPRaw 位于第 8 字节");
    static_assert(offsetof(AuthorityGrant, VMaxRaw) == 12U, "字段序被冻结：VMaxRaw 位于第 12 字节");
    static_assert(offsetof(AuthorityGrant, Timeline) == 16U, "字段序被冻结：Timeline 位于第 16 字节");
    static_assert(offsetof(AuthorityGrant, GateMask) == 32U, "字段序被冻结：GateMask 位于第 32 字节");
    static_assert(offsetof(AuthorityGrant, Flags) == 34U, "字段序被冻结：Flags 位于第 34 字节");
    static_assert(offsetof(AuthorityGrant, LinearOwner) == 36U, "字段序被冻结：LinearOwner 位于第 36 字节");
    static_assert(offsetof(AuthorityGrant, AngularOwner) == 37U, "字段序被冻结：AngularOwner 位于第 37 字节");
    static_assert(offsetof(AuthorityGrant, GateKind) == 38U, "字段序被冻结：GateKind 位于第 38 字节");
    static_assert(offsetof(AuthorityGrant, Accumulate) == 39U, "字段序被冻结：Accumulate 位于第 39 字节");
    static_assert(offsetof(AuthorityGrant, BudgetScope) == 40U, "字段序被冻结：BudgetScope 位于第 40 字节");
    static_assert(offsetof(AuthorityGrant, PhaseMask) == 41U, "字段序被冻结：PhaseMask 位于第 41 字节");
    static_assert(offsetof(AuthorityGrant, Reserved) == 42U, "字段序被冻结：Reserved 位于第 42 字节");
    static_assert(GrantSerializedSize == offsetof(AuthorityGrant, Reserved),
                  "规范字节数必须等于保留字段之前的有效字段宽度（无隐式填充）");
    static_assert(std::is_trivially_copyable_v<AuthorityGrant>, "授权必须可平凡复制");
    static_assert(std::is_standard_layout_v<AuthorityGrant>, "授权必须是标准布局，才能按字段序序列化");
    static_assert(static_cast<std::uint16_t>(EContactKind::OneWay) + 1U == ContactKindCount,
                  "接触类别数必须与 EContactKind 的实际枚举项一致");

    /** 仲裁报告；只含与输入顺序无关的字段（可逐位比较）。 */
    struct ArbitrationReport
    {
        /** 输入候选数。 */
        std::size_t CandidateCount{0U};

        /** 通过校验、未被冲突剔除、且未被规则 ④ 撤销的授权数，也就是输出列表长度。 */
        std::size_t AcceptedCount{0U};

        /** 被剔除的候选数（非法项 + 冲突项 + 规则 ④ 撤销项之和）。 */
        std::size_t RejectedCount{0U};

        /**
         * 单次遍历探针：候选数组被读取的次数。
         *
         * 实现只在「逐候选校验并前向追加」的那一个循环里自增，因此恒等于
         * @ref CandidateCount；任何多趟排序都会让它超过输入规模。
         */
        std::size_t InputTouches{0U};

        /** 冲突位掩码，取值见 @ref EAuthorityConflict。 */
        std::uint32_t ConflictFlags{0U};

        /** 诊断位掩码，取值见 @ref EAuthorityDiagnostic。 */
        std::uint32_t DiagnosticFlags{0U};

        /**
         * 规范序最前的被**校验**剔除项的错误码；全部通过时为 @c EAuthorityError::None。
         *
         * 冲突剔除与规则 ④ 撤销只计入 @ref ConflictFlags 与 @ref RejectedCount，不影响该字段。
         */
        EAuthorityError FirstError{EAuthorityError::None};
    };

    /** @note 报告是纯 POD，可整块比较与复制。 */
    static_assert(std::is_trivially_copyable_v<ArbitrationReport>, "仲裁报告必须可平凡复制");
    static_assert(std::is_standard_layout_v<ArbitrationReport>, "仲裁报告必须是标准布局");

    /** @return 功率（1/1024 W）量化；复用 @c Fixed 的既有刻度。 */
    [[nodiscard]] inline std::int32_t QuantizePowerRaw(double InWatts) noexcept
    {
        return static_cast<std::int32_t>(Fixed::QuantizeToRawBits(InWatts,
                                                                  Fixed::PowerScale,
                                                                  std::numeric_limits<std::int32_t>::lowest(),
                                                                  std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 功率（1/1024 W）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizePowerRaw(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * Fixed::PowerQuantum;
    }

    /** @return 速率上限（1/65536 m/s）量化；复用 @c Fixed 的既有刻度。 */
    [[nodiscard]] inline std::int32_t QuantizeVMaxRaw(double InMetersPerSecond) noexcept
    {
        return static_cast<std::int32_t>(Fixed::QuantizeToRawBits(InMetersPerSecond,
                                                                  Fixed::SpeedScale,
                                                                  std::numeric_limits<std::int32_t>::lowest(),
                                                                  std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 速率上限（1/65536 m/s）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeVMaxRaw(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * Fixed::SpeedQuantum;
    }

    /** @return 时长（1/2^20 s）量化；负值与非有限值钳到 0，超上界饱和。 */
    [[nodiscard]] inline std::uint32_t QuantizeTimelineRaw(double InSeconds) noexcept
    {
        if (!(InSeconds > 0.0))
        {
            // 负值与 NaN 都落到这里（NaN 与任何值比较均为 false）。
            return 0U;
        }
        return static_cast<std::uint32_t>(
            Fixed::QuantizeToRawBits(InSeconds, TimelineScale, 0, std::numeric_limits<std::uint32_t>::max()));
    }

    /** @return 时长（1/2^20 s）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeTimelineRaw(std::uint32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * TimelineQuantum;
    }

    /**
     * @brief 两个归属是否指向**同一个 owner 身份**。
     *
     * @c ActId 类归属的身份是 grant 自己的 @c ActId；@c Player / @c AI / @c External 是
     * 全角色唯一的整体，与 @c ActId 无关。@c None 表示不声明，永不冲突。
     *
     * @param InLeftKind 左归属类别。
     * @param InLeftActId 左 @c ActId。
     * @param InRightKind 右归属类别。
     * @param InRightActId 右 @c ActId。
     * @return 存在同属一个 owner 的冲突时返回 true。
     */
    [[nodiscard]] constexpr bool IsSameOwner(EOwnerKind InLeftKind,
                                             std::uint32_t InLeftActId,
                                             EOwnerKind InRightKind,
                                             std::uint32_t InRightActId) noexcept
    {
        if ((InLeftKind == EOwnerKind::None) || (InRightKind == EOwnerKind::None))
        {
            return false;
        }
        if (InLeftKind != InRightKind)
        {
            return false;
        }
        if (InLeftKind != EOwnerKind::ActId)
        {
            return true;
        }
        return InLeftActId == InRightActId;
    }

    /** @return 该优先级是否落在推荐档位区间内；区间外只提示，不拒绝。 */
    [[nodiscard]] constexpr bool IsPriorityInBand(std::int32_t InPriority) noexcept
    {
        return (InPriority >= PriorityBandLowest) && (InPriority <= PriorityBandHighest);
    }

    /** 把低 @p InWidth 字节以小端写入 @p OutBytes 的 @p InOutOffset 处。 */
    inline void WriteGrantLittleEndian(std::uint64_t InValue,
                                       std::uint32_t InWidth,
                                       std::uint8_t* OutBytes,
                                       std::size_t& InOutOffset) noexcept
    {
        for (std::uint32_t index = 0U; index < InWidth; ++index)
        {
            OutBytes[InOutOffset] = static_cast<std::uint8_t>((InValue >> (8U * index)) & 0xFFU);
            ++InOutOffset;
        }
    }

    /**
     * @brief 把一条授权按显式字段序 + 小端写入 @ref GrantSerializedSize 字节缓冲区。
     *
     * 序列化不依赖内存布局与主机字节序，也不含 @c Reserved 与任何对齐填充；因此同一条授权
     * 在任何平台给出同一字节序列。仲裁的重放哈希与「同键内容全序」都以它为准。
     *
     * @param InGrant 待序列化的授权。
     * @param OutBytes 输出缓冲区；至少 @ref GrantSerializedSize 字节。
     */
    inline void SerializeGrant(const AuthorityGrant& InGrant, std::uint8_t* OutBytes) noexcept
    {
        std::size_t offset{0U};
        WriteGrantLittleEndian(InGrant.ActId, 4U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint32_t>(InGrant.Priority), 4U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint32_t>(InGrant.BudgetPRaw), 4U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint32_t>(InGrant.VMaxRaw), 4U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.Timeline.WindupRaw, 4U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.Timeline.ImpulseRaw, 4U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.Timeline.SustainRaw, 4U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.Timeline.RecoveryRaw, 4U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.GateMask, 2U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.Flags, 2U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint8_t>(InGrant.LinearOwner), 1U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint8_t>(InGrant.AngularOwner), 1U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint8_t>(InGrant.GateKind), 1U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint8_t>(InGrant.Accumulate), 1U, OutBytes, offset);
        WriteGrantLittleEndian(static_cast<std::uint8_t>(InGrant.BudgetScope), 1U, OutBytes, offset);
        WriteGrantLittleEndian(InGrant.PhaseMask, 1U, OutBytes, offset);
    }

    /**
     * @brief 仲裁键的全序比较：**(priority 降序, actId 升序, 规范字节序升序)**。
     *
     * 前两键就是规范 §10.3 ① 的排序键；第三键只在两者完全同键（重复 @c actId）时生效，
     * 用来把「保留哪一个」也变成与输入顺序无关的显式规则。
     *
     * @param InLeft 左授权。
     * @param InRight 右授权。
     * @return 当 @p InLeft 应排在 @p InRight 之前时返回 true。
     */
    [[nodiscard]] inline bool IsGrantBefore(const AuthorityGrant& InLeft, const AuthorityGrant& InRight) noexcept
    {
        if (InLeft.Priority != InRight.Priority)
        {
            return InLeft.Priority > InRight.Priority;
        }
        if (InLeft.ActId != InRight.ActId)
        {
            return InLeft.ActId < InRight.ActId;
        }
        std::uint8_t left[GrantSerializedSize]{};
        std::uint8_t right[GrantSerializedSize]{};
        SerializeGrant(InLeft, left);
        SerializeGrant(InRight, right);
        for (std::size_t index = 0U; index < GrantSerializedSize; ++index)
        {
            if (left[index] != right[index])
            {
                return left[index] < right[index];
            }
        }
        return false;
    }

    /**
     * @brief 校验一条授权引用的所有字段（含规范 §10.3 ② 的合成模式与 ③ 的预算归属）。
     *
     * @param InGrant 待校验授权。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     */
    [[nodiscard]] EAuthorityError ValidateGrant(const AuthorityGrant& InGrant) noexcept;

    /**
     * @brief 输入一致性 ①：线动量归属唯一性（规范 §10.2 的「求解顺序」问题）。
     *
     * 先检查所有归属类别与 @c ActId，再检查两两归属；两趟结构保证返回码与输入顺序无关。
     *
     * @param InGrants 授权数组首地址。
     * @param InCount 授权数量；至多 @ref MaxArbitrationCandidates。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读（@p InCount 为 0 时可为空）。
     */
    [[nodiscard]] EAuthorityError ValidateLinearOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept;

    /**
     * @brief 输入一致性 ②：角动量归属唯一性；@c EOwnerKind::None 不参与冲突。
     *
     * @param InGrants 授权数组首地址。
     * @param InCount 授权数量。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读。
     */
    [[nodiscard]] EAuthorityError ValidateAngularOwnership(const AuthorityGrant* InGrants,
                                                           std::size_t InCount) noexcept;

    /**
     * @brief 输入一致性 ③ 的结构部分：门控模式、接触掩码与相位掩码是否合法。
     *
     * @param InGrant 待校验授权。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     */
    [[nodiscard]] EAuthorityError ValidateGate(const AuthorityGrant& InGrant) noexcept;

    /**
     * @brief 输入一致性 ③ 的判定部分：按接触类别与相位判定门控是否开启。
     *
     * @c Respect 下两侧都满足才开（@c PhaseMask 为 0 表示不限相位）；@c Always 旁路两个掩码。
     *
     * @param InGrant 待判定授权。
     * @param InContactKind 当前接触类别。
     * @param InPhase 当前时间轴相位。
     * @param OutOpen 门控是否开启；出错时置为 false。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     */
    [[nodiscard]] EAuthorityError EvaluateGate(const AuthorityGrant& InGrant,
                                               EContactKind InContactKind,
                                               ETimelinePhase InPhase,
                                               bool& OutOpen) noexcept;

    /**
     * @brief 输入一致性 ④：预算归属唯一性（规范 §10.2 的「预算归属」问题）。
     *
     * 先按 @ref EOwnerBudget 校验每条预算（@c Own 必须为正、@c VMaxOnly 与 @c None 必须为 0、
     * @c SharedAir 必须非负），再对两两 @c Own 归属做唯一性判定；@c SharedAir 共享 P_air、
     * @c External 走独立账本，都不参与冲突。
     *
     * @param InGrants 授权数组首地址。
     * @param InCount 授权数量。
     * @return 首个不满足的规则；全部满足时返回 @c EAuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读。
     */
    [[nodiscard]] EAuthorityError ValidateBudgetOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept;

    /**
     * @brief 按规范 §10.3 的四条规则仲裁一批候选授权（规范 §4 步骤 4）。
     *
     * **单次遍历**（§10.3 ①）：输入数组只被读一遍——每个候选读出后立即校验并前向追加到
     * @p OutSorted；随后只在**输出缓冲**上做显式插入排序（n ≤ @ref MaxArbitrationCandidates）；
     * 最后在**已排序输出**上做一遍冲突规范化与规则 ④ 撤销。输出因此与输入顺序逐位无关（§5.2 D4）。
     *
     * **规则 ②**：每条候选的 @ref AuthorityGrant::Accumulate 必须显式声明且合法，否则被
     * @ref ValidateGrant 剔除（@c InvalidAccumulateMode）；合法模式原样写入输出，由冲量层执行合成。
     *
     * **规则 ③**：@ref EOwnerBudget 决定预算与 @c vMax 的施加方式；唯一性只作用于 @c Own。
     *
     * **规则 ④**：输出中至多保留一个 @c Own 发力授权（规范序最前者）；其余 @c Own 项被撤销，
     * 计入 @ref ArbitrationReport::RejectedCount 并置 @ref EAuthorityConflict::ThrustCancelled。
     *
     * **确定性冲突处理**：重复 @c actId、同一线/角归属、同一 @c Own 预算归属一律保留
     * @ref IsGrantBefore 意义下最前的一个，其余计入 @ref ArbitrationReport::RejectedCount 并置
     * 对应 @ref EAuthorityConflict 位——不静默丢弃。priority 落在推荐档位区间外只置
     * @ref EAuthorityDiagnostic::PriorityOutOfBand，仍按完整 int32 正常参与排序。
     *
     * @param InCandidates 候选数组首地址；@p InCount 为 0 时可为空指针。
     * @param InCount 候选数量；超过 @ref MaxArbitrationCandidates 报 @c CountOverflow。
     * @param OutSorted 输出缓冲；需要至少 @p InCount 个元素的容量。
     * @param InCapacity @p OutSorted 的容量（元素个数）。
     * @param OutReport 仲裁报告；函数开始即清零。
     * @return 致命错误（@c NullInput / @c CountOverflow / @c BufferTooSmall）或规范序最前的
     *         **校验**剔除项的错误码；校验全部通过时返回 @c EAuthorityError::None
     *         （此时仍可能有冲突或规则 ④ 撤销，见报告标志位）。
     * @pre @p OutSorted 自首地址起至少 @p InCapacity 个元素可写。
     */
    [[nodiscard]] EAuthorityError Arbitrate(const AuthorityGrant* InCandidates,
                                            std::size_t InCount,
                                            AuthorityGrant* OutSorted,
                                            std::size_t InCapacity,
                                            ArbitrationReport& OutReport) noexcept;
}  // namespace Cbl::Kernel::Authority
