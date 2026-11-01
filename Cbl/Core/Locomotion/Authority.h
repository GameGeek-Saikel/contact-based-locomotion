// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Authority.h
 * @brief 位移权威授权、四项输入一致性校验与确定性仲裁。
 *
 * 量化：功率 1/1024 W、速率 1/65536 m/s、时间轴 1/2^20 s（与步内分数 τ 同刻度）。
 * @ref Arbitrate 对输入只读一遍，只在输出缓冲上插入排序：@c std::sort 不稳定，会破坏
 * (priority, actId, 序列化字节序) 的显式全序，使「保留哪一个」重新依赖输入顺序。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Detail/ByteOrder.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Locomotion
{
    using Contacts::ContactKind;

    enum class OwnerKind : std::uint8_t
    {
        /** 不声明该自由度的归属，且不参与归属唯一性冲突。 */
        None = 0,

        /** 归属于某个 act，身份是 grant 自己的 ActId。 */
        ActId = 1,

        /** 归属于玩家整体（全角色唯一）。 */
        Player = 2,

        /** 归属于 AI 整体（全角色唯一）。 */
        AI = 3,

        /** 归属于外部通道（技能、脚本、网络、爆炸、击飞）；走独立账本。 */
        External = 4,

        /** 枚举上界，仅用于越界校验。 */
        Count = 5,
    };

    /** 每个 act 必须显式声明合成模式。 */
    enum class AccumulateMode : std::uint8_t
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
     * 唯一性规则只作用于 @c Own；@c SharedAir 从角色共享的 P_air 池取用，可存在多个。
     */
    enum class OwnerBudget : std::uint8_t
    {
        /** 独占角色功率预算：要求 @c budgetP > 0；参与预算归属唯一性与规则 ④ 的发力撤销。 */
        Own = 0,

        /** 从空中共享池 P_air 取用：不参与唯一性，也不被规则 ④ 撤销。 */
        SharedAir = 1,

        /** 只施加 @c vMax、不限功率：要求 @c budgetP == 0。 */
        VMaxOnly = 2,

        /** 两者都不施加：要求 @c budgetP == 0。 */
        None = 3,

        /** 枚举上界，仅用于越界校验。 */
        Count = 4,
    };

    /**
     * @c Respect 时 @c GateMask 的第 i 位对应 @ref ContactKind 的第 i 项，不另立一套接触语义。
     */
    enum class GateKind : std::uint8_t
    {
        /** 默认：@c GateMask 与 @c PhaseMask 的交集都满足才开启（@c PhaseMask 为 0 表示不限相位）。 */
        Respect = 0,

        /** 旁路两个掩码，恒开。 */
        Always = 1,

        /** 枚举上界，仅用于越界校验。 */
        Count = 2,
    };

    enum class TimelinePhase : std::uint8_t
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

    enum class AuthorityFlag : std::uint16_t
    {
        None = 0U,

        /** @c Timeline 有效；未置位时忽略整个时间轴。 */
        HasTimeline = 1U,
    };

    /** 仲裁与单条校验的错误码；不抛异常。 */
    enum class AuthorityError : std::uint8_t
    {
        None = 0U,

        /** 指针为空而计数非零。 */
        NullInput = 1U,

        /** 候选数超过 @ref MaxArbitrationCandidates。 */
        CountOverflow = 2U,

        BufferTooSmall = 3U,

        /** @c ActId 为 0（保留值）。 */
        InvalidActId = 4U,

        InvalidOwnerKind = 5U,

        /** 合成模式越界（必须显式声明四种模式之一）。 */
        InvalidAccumulateMode = 6U,

        InvalidGateKind = 7U,

        /** @c Respect 门控的接触掩码为空或引用了不存在的接触类别。 */
        InvalidContactGate = 8U,

        /** 相位掩码引用了不存在的相位。 */
        InvalidPhaseMask = 9U,

        /** 预算与 @ref OwnerBudget 不匹配（@c Own 非正；@c VMaxOnly / @c None 非零；@c SharedAir 为负）。 */
        InvalidBudget = 10U,

        InvalidSpeedLimit = 11U,

        /** 置了 @c HasTimeline 但四个相位全为 0。 */
        InvalidTimeline = 12U,

        /** 查询门控时给出的接触类别越界。 */
        InvalidContactKind = 13U,

        /** 查询门控时给出的相位越界。 */
        InvalidTimelinePhase = 14U,

        InvalidBudgetScope = 15U,

        /** 同一 @c actId 出现多次。 */
        DuplicateActId = 16U,

        DuplicateLinearOwner = 17U,

        DuplicateAngularOwner = 18U,

        /** 同一预算归属（@c Own）出现多次。 */
        DuplicateBudgetOwner = 19U,

        /** 枚举上界，仅用于越界校验。 */
        Count = 20U,
    };

    /** 仲裁冲突位掩码；与错误码分离，因为一次仲裁可能同时发生多类冲突。 */
    enum class AuthorityConflict : std::uint32_t
    {
        None = 0U,

        DuplicateActId = 1U,

        DuplicateLinearOwner = 2U,

        DuplicateAngularOwner = 4U,

        /** 同一 @c Own 预算归属出现多次。 */
        DuplicateBudgetOwner = 8U,

        /** 存在非法候选被确定性剔除。 */
        RejectedInvalid = 16U,

        /** 规则 ④：低优先级 @c Own 发力授权被高优先级 act 取消。 */
        ThrustCancelled = 32U,
    };

    /** 仲裁诊断位掩码；只做提示，不影响裁决与输出顺序。 */
    enum class AuthorityDiagnostic : std::uint32_t
    {
        None = 0U,

        /** 存在落在推荐档位区间外的 priority；照常按完整 int32 参与排序。 */
        PriorityOutOfBand = 1U,
    };

    /**
     * @ref ContactKind 没有 @c Count，用 @ref ContactKind::OneWay 钉住上界。
     *
     * 唯一定义在 @c Contacts::ContactKindCount——门控位掩码的**位域划分**与 @c ChannelRole 同属
     * @c Contacts（见 `Contacts/Types.h`）。此处用 using 声明引入本命名空间，保持既有调用点源码兼容。
     */
    using Contacts::ContactKindCount;

    inline constexpr std::uint32_t PhaseBitCount{static_cast<std::uint32_t>(TimelinePhase::Count)};

    /** 定容仲裁缓冲上限；32 足以容纳 9 种 @c LayeredAct 加玩家 / AI / 外部通道并留余量。 */
    inline constexpr std::size_t MaxArbitrationCandidates{32U};

    /** 推荐优先级档位（LOW / NORMAL / HIGH）。 */
    inline constexpr std::int32_t PriorityLow{-1};    // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用
    inline constexpr std::int32_t PriorityNormal{0};  // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用
    inline constexpr std::int32_t PriorityHigh{1};    // CBL-ALLOW: 仲裁优先级档位契约常量，宿主/仲裁层引用

    /**
     * 推荐档位区间；区间外只置 @ref AuthorityDiagnostic::PriorityOutOfBand 诊断位，
     * **照常按完整 int32 参与排序**（引擎的优先级刻度可以是 0..2^31，内核不拒绝合法整数）。
     */
    inline constexpr std::int32_t PriorityBandLowest{-32768};
    inline constexpr std::int32_t PriorityBandHighest{32767};

    /** 时间轴刻度：1/2^20 s。 */
    inline constexpr int TimelineFractionBits{20};  // CBL-ALLOW: 时间轴分数量子契约常量
    inline constexpr double TimelineScale{1048576.0};
    inline constexpr double TimelineQuantum{1.0 / 1048576.0};

    /** 序列化字节数：显式字段序，不含尾部显式保留字段。 */
    inline constexpr std::size_t GrantSerializedSize{42U};

    [[nodiscard]] constexpr std::uint16_t ToContactGateBit(ContactKind InKind) noexcept
    {
        return static_cast<std::uint16_t>(static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(InKind));
    }

    /**
     * @brief 一个授权对本通道是否开放：**kind 域 ∧ 角色域**（规范 §9.2）。
     *
     * - kind 域 = `GateMask` 的低 @c ContactKindCount 位，按 @c ContactKind 取位（既有语义）；
     * - 角色域 = `GateMask` 的第 10..13 位，按 @c ChannelRole 取位；
     *   **角色域全 0 表示"不限角色"** ⇒ 结果等价于只看 kind 域，即引入 @c ChannelRole 之前的行为。
     *
     * @param InRoleMask 本通道的**角色位掩码**（默认映射见 @c ContactKindToChannelRole，宿主可显式覆盖）。
     */
    [[nodiscard]] constexpr bool IsChannelGatedOpen(std::uint16_t InGateMask,
                                                    ContactKind InKind,
                                                    std::uint8_t InRoleMask) noexcept
    {
        const std::uint16_t kindOpen{
            static_cast<std::uint16_t>(Contacts::KindMaskOf(InGateMask) & ToContactGateBit(InKind))};
        const std::uint8_t roleField{Contacts::ChannelRoleMaskOf(InGateMask)};
        const bool roleOpen{(roleField == 0U) || ((roleField & InRoleMask) != 0U)};
        return (kindOpen != 0U) && roleOpen;
    }

    [[nodiscard]] constexpr std::uint8_t ToPhaseBit(TimelinePhase InPhase) noexcept
    {
        return static_cast<std::uint8_t>(static_cast<std::uint32_t>(1U) << static_cast<std::uint32_t>(InPhase));
    }

    [[nodiscard]] constexpr bool HasAuthorityFlag(std::uint16_t InFlags, AuthorityFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    [[nodiscard]] constexpr std::uint16_t WithAuthorityFlag(std::uint16_t InFlags, AuthorityFlag InFlag) noexcept
    {
        return static_cast<std::uint16_t>(InFlags | static_cast<std::uint16_t>(InFlag));
    }

    [[nodiscard]] constexpr bool HasConflict(std::uint32_t InFlags, AuthorityConflict InConflict) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InConflict)) != 0U;
    }

    [[nodiscard]] constexpr std::uint32_t WithConflict(std::uint32_t InFlags, AuthorityConflict InConflict) noexcept
    {
        return InFlags | static_cast<std::uint32_t>(InConflict);
    }

    [[nodiscard]] constexpr bool HasDiagnostic(std::uint32_t InFlags, AuthorityDiagnostic InDiagnostic) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InDiagnostic)) != 0U;
    }

    [[nodiscard]] constexpr std::uint32_t WithDiagnostic(std::uint32_t InFlags,
                                                         AuthorityDiagnostic InDiagnostic) noexcept
    {
        return InFlags | static_cast<std::uint32_t>(InDiagnostic);
    }

    /** 四个相位都是 1/2^20 s 的定标整数。 */
    struct LocomotionTimeline
    {
        std::uint32_t WindupRaw{0U};

        std::uint32_t ImpulseRaw{0U};

        std::uint32_t SustainRaw{0U};

        std::uint32_t RecoveryRaw{0U};
    };

    static_assert(Math::HasSizeAndAlign<LocomotionTimeline, 16U, 4U>(), "前后摇时间轴必须是 16 字节，按 4 字节对齐");
    static_assert(offsetof(LocomotionTimeline, WindupRaw) == 0U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionTimeline, ImpulseRaw) == 4U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionTimeline, SustainRaw) == 8U, "字段偏移被冻结");
    static_assert(offsetof(LocomotionTimeline, RecoveryRaw) == 12U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<LocomotionTimeline>(), "前后摇时间轴必须可平凡复制且标准布局");

    struct AuthorityGrant
    {
        /** act 编号；0 是保留值（@ref AuthorityError::InvalidActId），也是排序的第二键。 */
        std::uint32_t ActId{0U};

        /** 优先级，越高越先；排序的第一键（降序），全 int32 有效。 */
        std::int32_t Priority{0};

        /** 本授权声明的功率预算，1/1024 W；取值要求由 @ref BudgetScope 决定。 */
        std::int32_t BudgetPRaw{0};

        /** 速率上限 vMax，1/65536 m/s；必须非负。 */
        std::int32_t VMaxRaw{0};

        /** 前后摇时间轴；仅当 @c Flags 置 @ref AuthorityFlag::HasTimeline 时有效。 */
        LocomotionTimeline Timeline{};

        /** 接触门控位掩码；第 i 位对应 ContactKind(i)，仅在 @ref GateKind::Respect 下使用。 */
        std::uint16_t GateMask{0U};

        /** @ref AuthorityFlag 位掩码。 */
        std::uint16_t Flags{0U};

        OwnerKind LinearOwner{OwnerKind::None};

        OwnerKind AngularOwner{OwnerKind::None};

        GateKind Gate{GateKind::Respect};

        AccumulateMode Accumulate{AccumulateMode::Override};

        OwnerBudget BudgetScope{OwnerBudget::SharedAir};

        /** 第 i 位对应 TimelinePhase(i)；0 表示不限相位。 */
        std::uint8_t PhaseMask{0U};

        /** 避免隐式尾填充，保证 44 字节布局可被静态检查。 */
        std::uint16_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<AuthorityGrant, 44U, 4U>(),
                  "授权必须是 44 字节，保证固定长度的仲裁缓冲，按 4 字节对齐");
    static_assert(offsetof(AuthorityGrant, ActId) == 0U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Priority) == 4U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, BudgetPRaw) == 8U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, VMaxRaw) == 12U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Timeline) == 16U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, GateMask) == 32U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Flags) == 34U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, LinearOwner) == 36U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, AngularOwner) == 37U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Gate) == 38U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Accumulate) == 39U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, BudgetScope) == 40U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, PhaseMask) == 41U, "字段偏移被冻结");
    static_assert(offsetof(AuthorityGrant, Reserved) == 42U, "字段偏移被冻结");
    static_assert(GrantSerializedSize == offsetof(AuthorityGrant, Reserved),
                  "规范字节数必须等于保留字段之前的有效字段宽度（无隐式填充）");
    static_assert(Math::IsPodContract<AuthorityGrant>(), "授权必须可平凡复制且标准布局");
    static_assert(static_cast<std::uint16_t>(ContactKind::OneWay) + 1U == ContactKindCount,
                  "接触类别数必须与 ContactKind 的实际枚举项一致");

    /** 仲裁报告；只含与输入顺序无关的字段（可逐位比较）。 */
    struct ArbitrationReport
    {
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

        std::uint32_t ConflictFlags{0U};

        std::uint32_t DiagnosticFlags{0U};

        /**
         * 全序最前的被**校验**剔除项的错误码；全部通过时为 @c AuthorityError::None。
         *
         * 冲突剔除与规则 ④ 撤销只计入 @ref ConflictFlags 与 @ref RejectedCount，不影响该字段。
         */
        AuthorityError FirstError{AuthorityError::None};
    };

    static_assert(Math::IsPodContract<ArbitrationReport>(), "仲裁报告必须可平凡复制且标准布局");

    /**
     * @brief 功率（1/1024 W）量化的裸 @c int32 视图。
     *
     * 唯一实现是 @ref Math::QuantizePower；这里只把定标类型摊平成授权结构里的裸整数，
     * 避免同一套舍入/饱和规则出现第二份拷贝。
     *
     * @return 1/1024 W 刻度的原始值；NaN 返回 0，越界饱和。
     */
    [[nodiscard]] inline std::int32_t QuantizePowerRaw(double InWatts) noexcept
    {
        return cnl::to_rep<Math::PowerScalar>{}(Math::QuantizePower(InWatts));
    }

    /**
     * @brief 功率（1/1024 W）反量化的裸 @c int32 视图。
     *
     * @return 功率，单位 W；逐位无损。
     */
    [[nodiscard]] inline double DequantizePowerRaw(std::int32_t InRaw) noexcept
    {
        return Math::DequantizePower(cnl::from_rep<Math::PowerScalar, std::int32_t>{}(InRaw));
    }

    /** @return 速率上限（1/65536 m/s）量化；复用 @c Fixed 的既有刻度。 */
    [[nodiscard]] inline std::int32_t QuantizeVMaxRaw(double InMetersPerSecond) noexcept
    {
        return static_cast<std::int32_t>(Math::QuantizeToRawBits(InMetersPerSecond,
                                                                 Math::SpeedScale,
                                                                 std::numeric_limits<std::int32_t>::lowest(),
                                                                 std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 速率上限（1/65536 m/s）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeVMaxRaw(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * Math::SpeedQuantum;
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
            Math::QuantizeToRawBits(InSeconds, TimelineScale, 0, std::numeric_limits<std::uint32_t>::max()));
    }

    /** @return 时长（1/2^20 s）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeTimelineRaw(std::uint32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * TimelineQuantum;
    }

    /**
     * @c ActId 类归属的身份是 grant 自己的 @c ActId；@c Player / @c AI / @c External 是全角色
     * 唯一的整体，与 @c ActId 无关；@c None 表示不声明，永不冲突。
     */
    [[nodiscard]] constexpr bool IsSameOwner(OwnerKind InLeftKind,
                                             std::uint32_t InLeftActId,
                                             OwnerKind InRightKind,
                                             std::uint32_t InRightActId) noexcept
    {
        if ((InLeftKind == OwnerKind::None) || (InRightKind == OwnerKind::None))
        {
            return false;
        }
        if (InLeftKind != InRightKind)
        {
            return false;
        }
        if (InLeftKind != OwnerKind::ActId)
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

    /**
     * @brief 把一条授权按显式字段序 + 小端写入 @ref GrantSerializedSize 字节。
     *
     * 不依赖内存布局与主机字节序，也不含 @c Reserved 与对齐填充；@ref IsGrantBefore 的同键全序
     * 与重放哈希都以它为准。
     */
    inline void SerializeGrant(const AuthorityGrant& InGrant, std::uint8_t* OutBytes) noexcept
    {
        std::size_t offset{0U};
        Math::Detail::WriteLittleEndian(InGrant.ActId, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InGrant.Priority), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InGrant.BudgetPRaw), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint32_t>(InGrant.VMaxRaw), 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.Timeline.WindupRaw, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.Timeline.ImpulseRaw, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.Timeline.SustainRaw, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.Timeline.RecoveryRaw, 4U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.GateMask, 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.Flags, 2U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint8_t>(InGrant.LinearOwner), 1U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint8_t>(InGrant.AngularOwner), 1U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint8_t>(InGrant.Gate), 1U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint8_t>(InGrant.Accumulate), 1U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(static_cast<std::uint8_t>(InGrant.BudgetScope), 1U, OutBytes, offset);
        Math::Detail::WriteLittleEndian(InGrant.PhaseMask, 1U, OutBytes, offset);
    }

    /**
     * @brief 仲裁键的全序：**(priority 降序, actId 升序, 序列化字节序升序)**。
     *
     * 第三键只在两者完全同键（重复 @c actId）时生效，把「保留哪一个」也变成与输入顺序无关的显式规则。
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

    /** @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。 */
    [[nodiscard]] AuthorityError ValidateGrant(const AuthorityGrant& InGrant) noexcept;

    /**
     * @brief 输入一致性 ①：线动量归属唯一性。
     *
     * 两趟结构（先逐条查类别与 @c ActId，再两两查归属）保证返回码与输入顺序无关。
     *
     * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读（@p InCount 为 0 时可为空）。
     */
    [[nodiscard]] AuthorityError ValidateLinearOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept;

    /**
     * @brief 输入一致性 ②：角动量归属唯一性；@c OwnerKind::None 不参与冲突。
     *
     * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读。
     */
    [[nodiscard]] AuthorityError ValidateAngularOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept;

    /**
     * @brief 输入一致性 ③ 的结构部分：门控模式、接触掩码与相位掩码是否合法。
     *
     * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
     */
    [[nodiscard]] AuthorityError ValidateGate(const AuthorityGrant& InGrant) noexcept;

    /**
     * @brief 输入一致性 ③ 的判定部分：按**接触类别 ∧ 通道角色**与相位判定门控是否开启。
     *
     * @c Respect 下三者都满足才开（@c PhaseMask 为 0 表示不限相位；@c GateMask 的**角色域**为 0
     * 表示不限角色）；@c Always 旁路两个掩码。
     *
     * @param OutOpen   门控是否开启；出错时置为 false。
     * @param InRoleMask 本通道的**角色位掩码**。取 0 表示"宿主未声明角色"，此时按
     *                   @c ContactKindToChannelRole(InContactKind) 的**默认映射**折算——
     *                   这保证既有配置（角色域为 0）的门控结论与引入 @c ChannelRole 之前**逐位相同**。
     * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
     */
    [[nodiscard]] AuthorityError EvaluateGate(const AuthorityGrant& InGrant,
                                              ContactKind InContactKind,
                                              TimelinePhase InPhase,
                                              bool& OutOpen,
                                              std::uint8_t InRoleMask = 0U) noexcept;

    /**
     * @brief 输入一致性 ④：预算归属唯一性。
     *
     * 先逐条校验预算（@c Own 必须为正、@c VMaxOnly 与 @c None 必须为 0、@c SharedAir 必须非负），
     * 再对两两 @c Own 归属判唯一性；@c SharedAir 共享 P_air、@c External 走独立账本，都不参与冲突。
     *
     * @return 首个不满足的规则；全部满足时返回 @c AuthorityError::None。
     * @pre @p InGrants 自首地址起至少 @p InCount 个元素可读。
     */
    [[nodiscard]] AuthorityError ValidateBudgetOwnership(const AuthorityGrant* InGrants, std::size_t InCount) noexcept;

    /**
     * @brief 按四条规则仲裁一批候选授权。
     *
     * **单次遍历**：输入数组只被读一遍——逐候选校验后前向追加到 @p OutSorted；随后只在
     * **输出缓冲**上做显式插入排序（n ≤ @ref MaxArbitrationCandidates），最后在**已排序输出**上
     * 做一遍冲突规范化与规则 ④ 撤销。故输出与输入顺序逐位无关。
     *
     * **规则 ④**：输出中至多保留一个 @c Own 发力授权（全序最前者），其余撤销并计入
     * @ref ArbitrationReport::RejectedCount、置 @ref AuthorityConflict::ThrustCancelled。
     *
     * **冲突处理**：重复 @c actId、同一线/角归属、同一 @c Own 预算归属一律保留 @ref IsGrantBefore
     * 意义下最前的一个，其余计入 @ref ArbitrationReport::RejectedCount 并置对应冲突位；
     * priority 落在推荐档位区间外只置 @ref AuthorityDiagnostic::PriorityOutOfBand，照常参与排序。
     *
     * @param InCandidates 候选数组首地址；@p InCount 为 0 时可为空指针。
     * @param InCount 超过 @ref MaxArbitrationCandidates 报 @c CountOverflow。
     * @param OutSorted 容量不足 @p InCount 时返回 @c BufferTooSmall；实际写入数不超过 @p InCount。
     * @param OutReport 函数开始即清零。
     * @return 致命错误（@c NullInput / @c CountOverflow / @c BufferTooSmall）或全序最前的
     *         **校验**剔除项的错误码；全部通过时返回 @c AuthorityError::None（此时仍可能有冲突
     *         或规则 ④ 撤销，见报告标志位）。
     * @pre @p OutSorted 自首地址起至少 @p InCapacity 个元素可写，且 @p InCapacity >= @p InCount。
     */
    [[nodiscard]] AuthorityError Arbitrate(const AuthorityGrant* InCandidates,
                                           std::size_t InCount,
                                           AuthorityGrant* OutSorted,
                                           std::size_t InCapacity,
                                           ArbitrationReport& OutReport) noexcept;
}  // namespace Cbl::Kernel::Locomotion
