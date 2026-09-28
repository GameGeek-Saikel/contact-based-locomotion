// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactBudget.h
 * @brief 接触预算 @c ContactBudget：逐接触点的法向力分配、摩擦牵引预算与牵引消耗记账
 *        （规范 §9.4、§9.5、§4 步骤 5.3；M0-B / B5）。
 *
 * **职责**：把一份接触列表 + 上一帧接触列表聚合为「每个接触点承担多少法向力 @c N_k」，并给出
 * 可用牵引预算 @c F_traction = Σ μ_k·N_k 与 §9.4 的四类牵引消耗源。本层**只分配力**，不求解冲量、
 * 不施加反作用（冲量属 @ref ImpulseSolve.h 的 @c SolveContacts）。
 *
 * **方向感知门控（本层定义）**：@c N_k 是「每点承担体重」的静态配重，因此只有朝向参考 up 的
 * 接触法线（@c dot(n, up) > 0，@c up 全零回退到内核 +Z）才参与分配；背向 up（天花板 / 缝隙朝下）
 * 的法线被剔除并置 @ref EBudgetFlag::NormalRejected。门控只看方向符号，不影响任何正向场景的分配。
 *
 * **两种法向力模型**（规范 §9.4 表，语义已写清）：
 * - @ref EBudgetModel::StaticallyDeterminate（六足 / 四足 / 蛇形）：**每点承担全重**
 *   @c N_k = m·g，因此 @c N_total = C·m·g（C 为参与发力的接触点数）；
 * - @ref EBudgetModel::LoadShare（人形两足 / 飞行 / 水生）：**按份额分摊**
 *   @c N_k = m·g / C，因此 @c N_total = m·g；余数按 @ref ContactKey 升序分给前若干个点，
 *   使 @c Σ N_k 恒等（不是近似）于 @c m·g。
 *
 * **迟滞（本层定义，已记入规范 §16.6 待补）**：参与集的变化需要**两帧确认**，与规范 §9.7 的
 * 「去抖 2 帧」同口径。一个本帧新出现、上一帧未按 @ref ContactKey 匹配到的接触点，
 * 在 @c HysteresisSteps ≥ 2 时本帧**不参与**分配（置 @ref EBudgetFlag::HysteresisDeferred），
 * 而 @c HysteresisSteps ≤ 1 时立即参与。这样 @c C 不会因单帧抖动在 k 与 k±1 之间翻转，
 * @c N_k 也随之稳定。迟滞只影响**参与集**；给定参与集后 @c N_k 每帧精确重算，@c Σ N_k 的
 * 语义因此保持严格。
 *
 * **无量纲化的「迟滞」不引入持久状态**：与 @ref AggregateSupport 一样，本层是纯函数，
 * 「上一帧」来自调用方传入的接触段，不在内核里保留任何跨 tick 状态。
 *
 * **力刻度（本层新增，规范未给；已记入 §16.6 待补）**：@c m·g 是力（N），而规范附录 A 没有力量子。
 * 本层取 @ref ForceFractionBits = 10（1/1024 N），int32 量程约 ±2.1e6 N，覆盖 0.1–10^5 kg 的角色；
 * 换算只发生在每 tick 的配置入口，分配本身全程整数、与平台无关。
 *
 * **牵引消耗记账**（规范 §9.4 表）：
 * @code
 *   F_acc   = m · a_requested      主动加速
 *   F_slope = m · g · sin(theta)   顺坡重力分量
 *   F_lat   = m · a_lat            转向侧向力
 *   R_medium                       介质阻力
 * @endcode
 * @c Available = F_traction，@c Consumed = 四者之和，@c Remaining = Available − Consumed（可为负）。
 *
 * @note 该类型是纯数据（struct、无不变量），按手册 §2.4.5 允许公开成员；内核只读预算，
 *       写入由求解层完成。
 */

#pragma once

#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/SupportFrame.h>
#include <cbl/contact/SupportPolicy.h>
#include <cbl/fixed/Quantization.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 力：1/2^10 N（规范附录 A 未给力量子，本层定义；见文件头）。 */
    inline constexpr int ForceFractionBits{10};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double ForceScale{1024.0};
    inline constexpr double ForceQuantum{1.0 / 1024.0};

    /** 单个角色参与预算的接触点上限，等于 @ref MaxContactsPerActor。 */
    inline constexpr std::uint32_t MaxBudgetPoints{MaxContactsPerActor};

    /** @return 力（1/2^10 N）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int32_t QuantizeForceRaw(double InNewtons) noexcept
    {
        return static_cast<std::int32_t>(Fixed::QuantizeToRawBits(InNewtons,
                                                                  ForceScale,
                                                                  std::numeric_limits<std::int32_t>::lowest(),
                                                                  std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 力（1/2^10 N）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeForceRaw(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * ForceQuantum;
    }

    /** 法向力分配模型（规范 §9.4）。 */
    enum class EBudgetModel : std::uint8_t
    {
        /** 静定：每点承担全重，@c N_k = m·g。 */
        StaticallyDeterminate = 0,

        /** 分摊：每点 @c N_k = m·g / C。 */
        LoadShare = 1,

        /** 枚举上界，仅用于越界校验。 */
        Count = 2,
    };

    /** 预算诊断标志位掩码（@ref ContactBudget::Flags）。 */
    enum class EBudgetFlag : std::uint32_t
    {
        /** 无标志。 */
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

        /**
         * 至少一条接触的法线**背向参考 up**（@c dot(n, up) <= 0，例如天花板/缝隙朝下的法线），
         * 被剔除出配重集：@c N_k 是「每点承担体重」的静态配重，朝下的法线不可能承担体重。
         * 该门控只看方向，不改变任何正向（@c dot(n, up) > 0）场景的分配。
         */
        NormalRejected = 256U,
    };

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasBudgetFlag(std::uint32_t InFlags, EBudgetFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 逐接触点预算条目（规范 §9.4 的 @c perPoint）。
     *
     * @c GateOpen = 0 的点仍列在 @ref ContactBudget::Points 里（供宿主诊断），但 @c N_k = 0。
     */
    struct BudgetPoint
    {
        /** 接触键；预算按它升序排列。 */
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

        /** 该点是否参与本次分配（通过支撑 / 单向门控与两帧迟滞）。 */
        std::uint8_t GateOpen{0U};

        /** 该点是否来自上一帧的迟滞保留（本层恒为 0：保留点无本帧位置，不参与推力）。 */
        std::uint8_t Retained{0U};

        /** 显式保留字段：占据对齐空洞，避免隐式填充。 */
        std::uint16_t Reserved0{0U};

        /** 法向力 N_k，1/2^10 N。 */
        std::int32_t NormalForceRaw{0};

        /** 摩擦牵引 μ_k·N_k，1/2^10 N。 */
        std::int32_t FrictionForceRaw{0};

        /** 显式保留字段：避免隐式尾填充。 */
        std::int32_t Reserved1{0};
    };

    /** @note 实测 56 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(BudgetPoint) == 56U, "预算条目必须是 56 字节");
    static_assert(alignof(BudgetPoint) == 8U, "预算条目按 8 字节对齐");
    static_assert(offsetof(BudgetPoint, Key) == 0U, "字段序被冻结：Key 位于第 0 字节");
    static_assert(offsetof(BudgetPoint, PointX) == 8U, "字段序被冻结：PointX 位于第 8 字节");
    static_assert(offsetof(BudgetPoint, NormalX) == 32U, "字段序被冻结：NormalX 位于第 32 字节");
    static_assert(offsetof(BudgetPoint, FrictionRaw) == 38U, "字段序被冻结：FrictionRaw 位于第 38 字节");
    static_assert(offsetof(BudgetPoint, GateOpen) == 40U, "字段序被冻结：GateOpen 位于第 40 字节");
    static_assert(offsetof(BudgetPoint, NormalForceRaw) == 44U, "字段序被冻结：NormalForceRaw 位于第 44 字节");
    static_assert(offsetof(BudgetPoint, FrictionForceRaw) == 48U, "字段序被冻结：FrictionForceRaw 位于第 48 字节");
    static_assert(offsetof(BudgetPoint, Reserved1) == 52U, "字段序被冻结：Reserved1 位于第 52 字节");
    static_assert(std::is_trivially_copyable_v<BudgetPoint>, "预算条目必须可平凡复制");
    static_assert(std::is_standard_layout_v<BudgetPoint>, "预算条目必须是标准布局");

    /** 牵引消耗记账（规范 §9.4 表）；全部是 1/2^10 N。 */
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

        /** 诊断标志位掩码，取值见 @ref EBudgetFlag。 */
        std::uint32_t Flags{0U};
    };

    /** @note 实测 32 字节、4 字节对齐、无隐式填充。 */
    static_assert(sizeof(TractionAccount) == 32U, "牵引记账必须是 32 字节");
    static_assert(alignof(TractionAccount) == 4U, "牵引记账按 4 字节对齐");
    static_assert(offsetof(TractionAccount, AvailableRaw) == 0U, "字段序被冻结：AvailableRaw 位于第 0 字节");
    static_assert(offsetof(TractionAccount, ConsumedMediumRaw) == 16U,
                  "字段序被冻结：ConsumedMediumRaw 位于第 16 字节");
    static_assert(offsetof(TractionAccount, RemainingRaw) == 24U, "字段序被冻结：RemainingRaw 位于第 24 字节");
    static_assert(offsetof(TractionAccount, Flags) == 28U, "字段序被冻结：Flags 位于第 28 字节");
    static_assert(std::is_trivially_copyable_v<TractionAccount>, "牵引记账必须可平凡复制");
    static_assert(std::is_standard_layout_v<TractionAccount>, "牵引记账必须是标准布局");

    /** 接触预算（规范 §9.4）：逐点分配 + 总量 + 牵引记账。 */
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

        /** 法向力分配模型。 */
        EBudgetModel Model{EBudgetModel::LoadShare};

        /** 是否提供了上一帧接触段（迟滞的输入）。 */
        std::uint8_t HasPrevious{0U};

        /** 显式保留字段：占据对齐空洞。 */
        std::uint16_t Reserved0{0U};

        /** 诊断标志位掩码，取值见 @ref EBudgetFlag。 */
        std::uint32_t Flags{0U};

        /** 牵引消耗记账。 */
        TractionAccount Traction{};

        /** 逐接触点预算条目，按 @ref ContactKey 升序排列；只有前 @ref PointCount 个有效。 */
        BudgetPoint Points[MaxBudgetPoints]{};
    };

    /** @note 实测 1848 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(ContactBudget) == 1848U, "接触预算必须是 1848 字节");
    static_assert(alignof(ContactBudget) == 8U, "接触预算按 8 字节对齐（含 int64 成员）");
    static_assert(offsetof(ContactBudget, PointCount) == 0U, "字段序被冻结：PointCount 位于第 0 字节");
    static_assert(offsetof(ContactBudget, ParticipantCount) == 4U, "字段序被冻结：ParticipantCount 位于第 4 字节");
    static_assert(offsetof(ContactBudget, TotalForceRaw) == 8U, "字段序被冻结：TotalForceRaw 位于第 8 字节");
    static_assert(offsetof(ContactBudget, TractionForceRaw) == 12U, "字段序被冻结：TractionForceRaw 位于第 12 字节");
    static_assert(offsetof(ContactBudget, Model) == 16U, "字段序被冻结：Model 位于第 16 字节");
    static_assert(offsetof(ContactBudget, Flags) == 20U, "字段序被冻结：Flags 位于第 20 字节");
    static_assert(offsetof(ContactBudget, Traction) == 24U, "字段序被冻结：Traction 位于第 24 字节");
    static_assert(offsetof(ContactBudget, Points) == 56U, "字段序被冻结：Points 位于第 56 字节");
    static_assert(std::is_trivially_copyable_v<ContactBudget>, "接触预算必须可平凡复制");
    static_assert(std::is_standard_layout_v<ContactBudget>, "接触预算必须是标准布局");

    /** 预算配置（规范 §9.4 的分配模型与牵引消耗源；单位入口为浮点，分配全程整数）。 */
    struct ContactBudgetConfig
    {
        /** 法向力分配模型。 */
        EBudgetModel Model{EBudgetModel::LoadShare};

        /** 显式保留字段。 */
        std::uint8_t Reserved0{0U};

        /** 显式保留字段。 */
        std::uint16_t Reserved1{0U};

        /** 显式保留字段。 */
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

    /** @note 实测 56 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(ContactBudgetConfig) == 56U, "预算配置必须是 56 字节");
    static_assert(alignof(ContactBudgetConfig) == 8U, "预算配置按 8 字节对齐");
    static_assert(offsetof(ContactBudgetConfig, MassKilograms) == 8U, "字段序被冻结：MassKilograms 位于第 8 字节");
    static_assert(offsetof(ContactBudgetConfig, MediumDragNewtons) == 48U,
                  "字段序被冻结：MediumDragNewtons 位于第 48 字节");
    static_assert(std::is_trivially_copyable_v<ContactBudgetConfig>, "预算配置必须可平凡复制");
    static_assert(std::is_standard_layout_v<ContactBudgetConfig>, "预算配置必须是标准布局");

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

        /** 分配模型与牵引消耗源。 */
        ContactBudgetConfig Config{};
    };

    /**
     * @brief 构造接触预算（规范 §9.4 / §4 步骤 5.3）。
     *
     * 纯函数、无分配：参与集按两帧迟滞确定，@c N_k 按 @c Config.Model 分配，
     * 条目录入顺序恒为 @ref ContactKey 升序，因此结果与输入段内的接触顺序无关。
     *
     * @param InInput 接触段、策略、上下文与配置。
     * @param OutBudget 输出预算；函数总会完整写入（空输入写全零预算）。
     * @return @c OutBudget.ParticipantCount > 0，便于调用方直接分支。
     */
    [[nodiscard]] bool BuildContactBudget(const ContactBudgetInput& InInput, ContactBudget& OutBudget) noexcept;

    /** @brief 把预算重置为全零（@c Model 保持 @ref EBudgetModel::LoadShare）。 */
    void ResetContactBudget(ContactBudget& OutBudget) noexcept;
}  // namespace Cbl::Kernel::Contact
