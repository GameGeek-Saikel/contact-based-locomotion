// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Budget.h
 * @brief 接触预算 @c ContactBudget：逐接触点的法向力分配、摩擦牵引预算与牵引消耗记账。
 *
 * @c N_k 是「每点承担体重」的静态配重，只由朝向参考 up 的接触法线承担（@c up 全零回退到内核 +Z）；
 * 参与集的增减需两帧确认，以免单帧抖动让参与点数在 k 与 k±1 之间翻转。
 *
 * @note 各结构体的 @c Reserved* 字段是显式保留字段，用来吸收对齐空洞，使「同一内容 ⇒ 逐位相同字节」
 *       不依赖编译器。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include <Cbl/Core/Contacts/Support.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    /** 力量子：1/2^10 N。 */
    inline constexpr int ForceFractionBits{10};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double ForceScale{1024.0};
    inline constexpr double ForceQuantum{1.0 / 1024.0};

    inline constexpr std::uint32_t MaxBudgetPoints{MaxContactsPerActor};

    /** @return 力按 1/2^10 N 量化；非有限输入按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int32_t QuantizeForceRaw(double InNewtons) noexcept
    {
        return static_cast<std::int32_t>(Math::QuantizeToRawBits(InNewtons,
                                                                 ForceScale,
                                                                 std::numeric_limits<std::int32_t>::lowest(),
                                                                 std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 反量化到 N；int32 → double 逐位无损。 */
    [[nodiscard]] inline double DequantizeForceRaw(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * ForceQuantum;
    }

    enum class BudgetModel : std::uint8_t
    {
        /** 静定：每点承担全重，@c N_k = m·g。 */
        StaticallyDeterminate = 0,

        /** 分摊：每点 @c N_k = m·g / C。 */
        LoadShare = 1,

        /** 枚举上界，仅用于越界校验。 */
        Count = 2,
    };

    /** 预算诊断标志位掩码（@ref ContactBudget::Flags）。 */
    enum class BudgetFlag : std::uint32_t
    {
        None = 0U,

        /** 材质摩擦表缺失或索引越界，@c mu 取中性占位 1.0（与 @ref AggregateSupport 同口径）。 */
        IdentityFriction = 1U,

        /** 存在 @c OneWay 接触但未提供角色速度，已保守剔除。 */
        MissingActorVelocity = 2U,

        /** 至少一条 @c OneWay 接触被相对速度门控放行（不参与发力）。 */
        OneWayGated = 4U,

        /** 至少一条接触因两帧去抖迟滞在本帧未参与。 */
        HysteresisDeferred = 8U,

        /** 牵引消耗超过可用预算。 */
        TractionOverBudget = 16U,

        /** @c Model 越界，未做任何分配。 */
        InvalidModel = 32U,

        /** 没有任何接触点通过门控。 */
        NoParticipants = 64U,

        /** 至少一条接触不具 @c SupportCapable，被剔除。 */
        NotSupportCapable = 128U,

        /** 至少一条接触的法线背向参考 up（@c dot(n, up) <= 0），被剔除出配重集。 */
        NormalRejected = 256U,
    };

    [[nodiscard]] constexpr bool HasBudgetFlag(std::uint32_t InFlags, BudgetFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 逐接触点预算条目。
     *
     * @c GateOpen = 0 的点仍列在 @ref ContactBudget::Points 里（供宿主诊断），但 @c N_k = 0。
     */
    struct BudgetPoint
    {
        /** 接触键；条目按它升序排列。 */
        ContactKey Key{};

        /** 世界坐标接触点 X，1/2^24 m。 */
        std::int64_t PointX{0};

        /** 世界坐标接触点 Y，1/2^24 m。 */
        std::int64_t PointY{0};

        /** 世界坐标接触点 Z，1/2^24 m。 */
        std::int64_t PointZ{0};

        /** 接触法线 X，Q0.15（由宿主给出，指向角色一侧）。 */
        std::int16_t NormalX{0};

        /** 接触法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 接触法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 摩擦系数 μ_k，Q0.15。 */
        std::uint16_t FrictionRaw{IdentityFrictionRaw};

        /** 已通过支撑、单向与两帧迟滞全部门控。 */
        std::uint8_t GateOpen{0U};

        /** 该点是否来自上一帧的迟滞保留（本层恒为 0：保留点无本帧位置，不参与推力）。 */
        std::uint8_t Retained{0U};

        std::uint16_t Reserved0{0U};

        /** 法向力 N_k，1/2^10 N。 */
        std::int32_t NormalForceRaw{0};

        /** 摩擦牵引 μ_k·N_k，1/2^10 N。 */
        std::int32_t FrictionForceRaw{0};

        std::int32_t Reserved1{0};
    };

    static_assert(Math::HasSizeAndAlign<BudgetPoint, 56U, 8U>(), "预算条目必须是 56 字节，按 8 字节对齐");
    static_assert(offsetof(BudgetPoint, Key) == 0U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, PointX) == 8U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, NormalX) == 32U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, FrictionRaw) == 38U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, GateOpen) == 40U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, NormalForceRaw) == 44U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, FrictionForceRaw) == 48U, "字段偏移被冻结");
    static_assert(offsetof(BudgetPoint, Reserved1) == 52U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<BudgetPoint>(), "预算条目必须可平凡复制且标准布局");

    /** 牵引消耗记账；全部是 1/2^10 N。 */
    struct TractionAccount
    {
        /** 可用牵引 @c F_traction = Σ μ_k·N_k。 */
        std::int32_t AvailableRaw{0};

        /** 主动加速消耗 @c m·a_requested。 */
        std::int32_t ConsumedAccelerationRaw{0};

        /** 顺坡重力分量消耗 @c m·g·sin(theta)。 */
        std::int32_t ConsumedSlopeRaw{0};

        /** 转向侧向力消耗 @c m·a_lat。 */
        std::int32_t ConsumedLateralRaw{0};

        /** 介质阻力消耗 @c R_medium。 */
        std::int32_t ConsumedMediumRaw{0};

        /** 四项消耗之和。 */
        std::int32_t ConsumedTotalRaw{0};

        /** 可用 − 已消耗；可为负（超预算）。 */
        std::int32_t RemainingRaw{0};

        /** 诊断标志位掩码，取值见 @ref BudgetFlag。 */
        std::uint32_t Flags{0U};
    };

    static_assert(Math::HasSizeAndAlign<TractionAccount, 32U, 4U>(), "牵引记账必须是 32 字节，按 4 字节对齐");
    static_assert(offsetof(TractionAccount, AvailableRaw) == 0U, "字段偏移被冻结");
    static_assert(offsetof(TractionAccount, ConsumedMediumRaw) == 16U, "字段偏移被冻结");
    static_assert(offsetof(TractionAccount, RemainingRaw) == 24U, "字段偏移被冻结");
    static_assert(offsetof(TractionAccount, Flags) == 28U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<TractionAccount>(), "牵引记账必须可平凡复制且标准布局");

    /** 接触预算：逐点分配、总量与牵引记账。 */
    struct ContactBudget
    {
        /** 列出的预算条目数（本帧接触点数，含未参与门控者）。 */
        std::uint32_t PointCount{0U};

        /** 参与发力的接触点数 C（@c GateOpen ≠ 0 的条目数）。 */
        std::uint32_t ParticipantCount{0U};

        /** @c N_total = Σ N_k，1/2^10 N。 */
        std::int32_t TotalForceRaw{0};

        /** @c F_traction = Σ μ_k·N_k，1/2^10 N。 */
        std::int32_t TractionForceRaw{0};

        BudgetModel Model{BudgetModel::LoadShare};

        /** 是否提供了上一帧接触段（迟滞的输入）。 */
        std::uint8_t HasPrevious{0U};

        std::uint16_t Reserved0{0U};

        /** 诊断标志位掩码，取值见 @ref BudgetFlag。 */
        std::uint32_t Flags{0U};

        TractionAccount Traction{};

        /** 逐接触点预算条目，按 @ref ContactKey 升序排列；只有前 @ref PointCount 个有效。 */
        BudgetPoint Points[MaxBudgetPoints]{};
    };

    static_assert(Math::HasSizeAndAlign<ContactBudget, 1848U, 8U>(),
                  "接触预算必须是 1848 字节，按 8 字节对齐（含 int64 成员）");
    static_assert(offsetof(ContactBudget, PointCount) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, ParticipantCount) == 4U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, TotalForceRaw) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, TractionForceRaw) == 12U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, Model) == 16U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, Flags) == 20U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, Traction) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudget, Points) == 56U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactBudget>(), "接触预算必须可平凡复制且标准布局");

    /** 预算配置：单位入口为浮点，分配全程整数。 */
    struct ContactBudgetConfig
    {
        BudgetModel Model{BudgetModel::LoadShare};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        std::uint32_t Reserved2{0U};

        /** 角色质量，单位 kg；非正时全部分配为 0。 */
        double MassKilograms{0.0};

        /** 重力加速度，单位 m/s²。 */
        double Gravity{9.81};

        /** 请求加速度 @c a_requested，单位 m/s²。 */
        double RequestedAcceleration{0.0};

        /** 顺坡角正弦 @c sin(theta)；@c F_slope = m·g·sin(theta)。 */
        double SlopeSinTheta{0.0};

        /** 侧向加速度 @c a_lat，单位 m/s²。 */
        double LateralAcceleration{0.0};

        /** 介质阻力 @c R_medium，单位 N。 */
        double MediumDragNewtons{0.0};
    };

    static_assert(Math::HasSizeAndAlign<ContactBudgetConfig, 56U, 8U>(), "预算配置必须是 56 字节，按 8 字节对齐");
    static_assert(offsetof(ContactBudgetConfig, MassKilograms) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ContactBudgetConfig, MediumDragNewtons) == 48U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactBudgetConfig>(), "预算配置必须可平凡复制且标准布局");

    /** @ref BuildContactBudget 的输入。 */
    struct ContactBudgetInput
    {
        /** 本 tick 某 actor 的接触段。 */
        ActorContacts Current{nullptr, nullptr, 0U};

        /** 上一 tick 同一 actor 的接触段；用于两帧去抖迟滞，可为空段。 */
        ActorContacts Previous{nullptr, nullptr, 0U};

        /** 支撑判定策略（去抖帧数、皮肤厚度、迟滞深度）。 */
        SupportPolicy Policy{};

        /** 参考 up、角色速度与材质摩擦表。 */
        SupportContext Context{};

        ContactBudgetConfig Config{};
    };

    /**
     * @brief 构造接触预算。
     *
     * 纯函数、无分配；条目录入顺序恒为 @ref ContactKey 升序，因此结果与输入段内的接触顺序无关。
     *
     * @param OutBudget 输出预算；函数总会完整写入（空输入写全零预算）。
     * @return @c OutBudget.ParticipantCount > 0。
     */
    [[nodiscard]] bool BuildContactBudget(const ContactBudgetInput& InInput, ContactBudget& OutBudget) noexcept;

    /**
     * @brief 把预算重置为全零；@c Model 保持 @ref BudgetModel::LoadShare。
     */
    void ResetContactBudget(ContactBudget& OutBudget) noexcept;

    /**
     * @brief 牵引预算的只读视图（规范 §9.6）：把 `ContactBudget` 的整数记账折算成设计域的量。
     *
     * @c ActualTractionNewtons 是当前地形的地面反力预算；@c EffectiveAccelMps2 是经过
     * @c alpha 混合与 @c mu_pattern 设计牵引之后、这一个 tick 真正可用的加速度上限。
     * 本层只回答「允许多大加速度」，不分配也不投影。
     */
    struct TractionBudget
    {
        /** @c B_actual = Σ μ_k·N_k，单位 N。 */
        double ActualTractionNewtons{0.0};

        /** @c B_design = mu_pattern·m·g 与 @c B_actual 的较大者，单位 N。 */
        double DesignTractionNewtons{0.0};

        /** 混合后的可用加速度，单位 m/s²；非正表示本 tick 无法牵引。 */
        double EffectiveAccelMps2{0.0};

        /** 是否可能改变结果（诊断用，不参与计算）。 */
        std::uint8_t Mutable{0U};

        std::uint8_t Reserved0{0U};

        std::uint16_t Reserved1{0U};

        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::HasSizeAndAlign<TractionBudget, 32U, 8U>(),
                  "牵引预算视图必须是 32 字节，按 8 字节对齐");

    /**
     * @brief 由接触预算与模式参数计算牵引预算视图。
     *
     * 公式（规范 §9.6）：@c B_eff = B_actual + α·(B_design − B_actual)、@c a_eff = B_eff / m；
     * @c B_design 取 @c max(B_actual, mu_pattern·m·g)，这样 @c α = 1 时结果与地形无关。
     *
     * @param InBudget 已构造的接触预算。
     * @param InMassKilograms 角色质量，单位 kg；非正时全部输出 0。
     * @param InGravity 重力加速度，单位 m/s²。
     * @param InAlpha 地形牵引混合系数，[0, 1]；越界按端点钳制。
     * @param InPatternFriction 模式声明牵引系数 @c mu_pattern（非负）。
     * @return 牵引预算视图；纯函数，同输入必然逐位相同。
     */
    [[nodiscard]] TractionBudget MakeTractionBudget(const ContactBudget& InBudget,
                                                    double InMassKilograms,
                                                    double InGravity,
                                                    double InAlpha,
                                                    double InPatternFriction) noexcept;
}  // namespace Cbl::Kernel::Contacts
