// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SupportFrame.h
 * @brief 接触聚合与支撑判定：把一份接触列表聚合成可回放、可判定的 @ref SupportFrame（规范 §9.4、§9.7、
 *        §9.14、§15.2；M0-B / B3）。
 *
 * **职责边界**：本层只做「几何聚合 + 支撑判定的判定量」，给出聚合法线、参与接触数、坡度余弦、牵引基与
 * 支撑多边形。**不做** @c ContactBudget 的法向力分配 @c N_k（规范 §9.4，属 B5）；本层只给出 B5 分配
 * 所需的归一化法向份额。也不施加任何反作用——@c SupportPolicy::Reaction 只被**原样透传**到
 * @ref SupportFrame::Reaction，本层不产生冲量。
 *
 * **无状态聚合（关键设计）**：@ref AggregateSupport 是纯函数。迟滞与去抖所需的「上一 tick」信息
 * **从双缓冲的上一份碰撞快照里取**（按 @ref ContactKey 匹配），因此本层**不引入任何新的持久状态**：
 * 同一 (current, previous, policy, context) 必然给出逐位相同的 @ref SupportFrame，确定性与回放
 * 自动成立。反过来，要支持 @c HysteresisSteps > 2 的真实 N 帧去抖就必须引入多帧历史（新的持久状态），
 * 那会污染回放确定性；因此本层把 @c HysteresisSteps 钳到 2 并置 @c ESupportFlag::HysteresisStepsClamped
 * ——规范附录 A 的默认值恰为 2，够用。
 *
 * **N11 法线不越锥**：聚合法线只由真实接触法线做**严格凸组合**得出，绝不掺入世界上方向或任何预设法线。
 * 权重公式（本层定义，已记入规范 §16.6 待补）：
 * @code
 *   cap   = max(policy.SkinWidth, 0)
 *   d_k   = clamp(Penetration_k, 0, cap)              // 穿透深度钳制，单位 1/2^24 m
 *   raw_k = d_k + 1                                   // 严格为正：保证是凸组合而不是外插
 *   Normal = MulDivRound(sum raw_k * n_k, 1, sum raw_k)   // 累加按 ContactKey 升序
 * @endcode
 * 因为 @c raw_k > 0，@c Normal 必是接触法线的正组合，数学上必然落在接触法线张成的凸锥内（N11 的
 * 数学保证）；全部法线相同时该式退化为逐位精确等于输入法线。定点舍入越界的情形由内部的锥兜底处理
 * （回退到最贴近的接触法线，并置 @c ESupportFlag::ConeClamped）。
 *
 * **量级上界（64 位内闭合）**：每 actor 参与接触数 ≤ @ref MaxSupportContacts = 32 = 2^5；
 * @c raw_k ≤ 2^31（@c SkinWidth 为 int32）；@c |n_k| ≤ 2^15。于是
 * @c |sum raw_k * n_k| ≤ 2^5 * 2^31 * 2^15 = 2^51 < 2^63，@c sum raw_k ≤ 2^36 > 0，中间量全在 int64 内。
 *
 * **N12 可解释可回放**：@ref SupportFrame::Grounded 与 @ref SupportFrame::SupportQuality 都由
 * 明确的谓词给出（见下），同输入逐位相同。
 *
 * **N13 动态支撑语义**：@ref ContactCold::SurfaceVelocity 与 @ref ContactCold::Flags（@c Dynamic /
 * @c OneWay / @c Slippery / @c SupportCapable）影响支撑质量与牵引基。
 *
 * **N14 微法线噪声**：权重是穿透深度的连续函数，聚合法线对 ±ε 法线扰动是 Lipschitz 稳定的；迟滞把
 * @c Grounded 的变化限制在有界范围内（本层不把单帧噪声放大成净加速）。
 *
 * **N15 不稳定支撑可滑落**：@ref SupportFrame::MaxSlopeCosRaw 与 @c policy.MaxSlopeCosRaw 比较；
 * 超出阈值时置 @c ESupportFlag::SlopeRejected 且 @c SupportQuality 退到 @c Marginal（「应滑落」）。
 * @c OneWay 接触按**相对速度**门控：@c dot(ActorVelocity - SurfaceVelocity, n) < 0 视为阻挡
 * （接触生效），否则视为穿透放行（接触从聚合中剔除）。
 *
 * **支撑多边形（近似）**：参与接触数 ≥ 3 时，先按「穿透降序、同深度 @ref ContactKey 升序」取前
 * @ref MaxSupportPolygonVertices = 8 个参与接触，再投影到切平面做**单调链凸包**（Andrew，O(n log n)，
 * n ≤ 8）。这是**近似**：更外侧的较浅接触会被 8 点上限裁掉，但选取顺序完全确定。顶点以质心为原点、
 * 钳到 ±2^28（±16 m，1/2^24 m 刻度）以避免 int64 叉积溢出。
 *
 * **SupportQuality 谓词（优先级：Unsupported -> Dynamic -> Stable -> Marginal）**：
 * - @c Unsupported：通过门控的支撑接触数 == 0；
 * - @c Dynamic：有支撑接触，且**全部**支撑接触都带动态语义（@c Dynamic 标志或非零 @c SurfaceVelocity）；
 * - @c Stable：非动态的支撑接触数 ≥ 3，且 @c MaxSlopeCosRaw ≥ @c policy.MaxSlopeCosRaw；
 * - @c Marginal：其余（1-2 个接触，或坡度超限但仍有接触）。
 *
 * **Grounded 谓词**：@c Grounded = 去抖后仍有参与接触（Confirmed ∪ Retained，见下）。是否需要
 * 「滑落」由 @c SlopeRejected / @c SupportQuality 决定，而不是由 @c Grounded 决定。
 *
 * **迟滞 / 去抖的无状态语义**：
 * - @c Confirmed：本帧存在，且（上一帧按 @ref ContactKey 匹配到 或 @c HysteresisSteps ≤ 1）；
 * - @c Retained：仅上一帧存在（本帧消失），且 @c HysteresisSteps ≥ 2，且上一帧穿透 ≥ @c HysteresisDepth
 *   ——最多保留 1 帧（只有一份历史快照）；
 * - 上一 tick 无接触（首次调用）⇒ 没有任何 @c Confirmed，符合 §9.7 的「去抖 2 帧」。
 *
 * **@ref TractionBasis 与材质摩擦**：@c ContactCold 只带材质**索引** @c ContactCold::Material；摩擦系数
 * 属规范 §6.1 的 @c MediumResponse / @c MaterialResponse，内核侧尚无材质表。因此 @ref SupportContext 带
 * 一个**可选**的 Q0.15 材质摩擦表（@c MaterialFrictionRaw / @c MaterialFrictionCount）。表为空（或索引
 * 越界）时 @c mu = 1.0（Q0.15 = 32767）并置 @c ESupportFlag::IdentityFriction——这是**中性占位**，不是
 * 物理摩擦系数，宿主必须用真实材质表覆盖。
 *
 * **单向门控的宿主义务**：任一参与接触带 @c OneWay 而 @ref SupportContext::HasActorVelocity 为 0 时，
 * 置 @c ESupportFlag::MissingActorVelocity，并把该接触当作**不支撑**（保守剔除）。不要用
 * @c dot(SurfaceVelocity, n) ≤ 0 近似——它会把「角色自己撞上去」误判为放行。
 */

#pragma once

#include <cbl/contact/CollisionSnapshot.h>
#include <cbl/contact/ContactTypes.h>
#include <cbl/contact/SupportPolicy.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 支撑多边形顶点上限（规范 §9.12 的 @c SupportPolygon 由本层给出几何）。 */
    inline constexpr std::uint32_t MaxSupportPolygonVertices{8U};

    /** 单个 actor 参与聚合的接触上限，等于 @ref MaxContactsPerActor。 */
    inline constexpr std::uint32_t MaxSupportContacts{MaxContactsPerActor};

    /** 本层支持的最大去抖帧数；更大值需要多帧历史（新的持久状态）。 */
    inline constexpr std::uint32_t MaxSupportedHysteresisSteps{2U};

    /** 中性摩擦系数：Q0.15 的 1.0（int16 无法表示 32768，取最大可表示值）。 */
    inline constexpr std::uint16_t IdentityFrictionRaw{32767U};

    /** 支撑质量；判定谓词见文件头注释，优先级 Unsupported -> Dynamic -> Stable -> Marginal。 */
    enum class ESupportQuality : std::uint8_t
    {
        /** 无通过门控的支撑接触。 */
        Unsupported = 0U,

        /** 有支撑接触，但全部支撑来自动态表面。 */
        Dynamic = 1U,

        /** ≥ 3 个非动态支撑接触，且坡度在策略允许范围内。 */
        Stable = 2U,

        /** 其余：1-2 个接触，或坡度超限但仍有接触。 */
        Marginal = 3U,
    };

    /** 支撑帧诊断标志位掩码。 */
    enum class ESupportFlag : std::uint32_t
    {
        /** 无标志。 */
        None = 0U,

        /** 聚合法线被兜底钳回接触锥（定点舍入越界）。 */
        ConeClamped = 1U,

        /** 聚合中包含了由 @c HysteresisDepth 保留的上一帧接触。 */
        Retained = 2U,

        /** 至少一条 @c OneWay 接触被速度方向门控放行（不支撑）。 */
        OneWayGated = 4U,

        /** 坡度余弦低于 @c policy.MaxSlopeCosRaw（应滑落）。 */
        SlopeRejected = 8U,

        /** 至少一条参与接触带动态语义。 */
        DynamicSurface = 16U,

        /** 至少一条参与接触带 @c Slippery。 */
        Slippery = 32U,

        /** 至少一条参与接触不具 @c SupportCapable。 */
        NotSupportCapable = 64U,

        /** 支撑多边形退化为点或线（少于 3 顶点）。 */
        PolygonDegenerate = 128U,

        /** @c HysteresisSteps 超出本层上限并被钳到 @ref MaxSupportedHysteresisSteps。 */
        HysteresisStepsClamped = 256U,

        /** 材质摩擦表缺失或索引越界，@c mu 取中性占位 1.0。 */
        IdentityFriction = 512U,

        /** 存在 @c OneWay 接触但未提供角色速度，已保守剔除。 */
        MissingActorVelocity = 1024U,
    };

    /** @return 标志位 @p InFlag 是否置位。 */
    [[nodiscard]] constexpr bool HasSupportFlag(std::uint32_t InFlags, ESupportFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 牵引基：B5 做 @c ContactBudget 法向力分配所需的量（规范 §9.4）。
     *
     * @c sum(mu_k * N_k) 在 B5 由本结构重建：@c N_k = N_total * w_k / sum(w_k)，因此
     * @c sum(mu_k * N_k) = N_total * sum(mu_k * w_k) / sum(w_k)。本层不分配 @c N_k。
     */
    struct TractionBasis
    {
        /** sum(w_k)，Q0.15：可牵引接触的归一化法向份额之和（约 32767）。 */
        std::int32_t SumWeightRaw{0};

        /** sum(mu_k * w_k)，Q0.30：摩擦加权的牵引份额（1.0 = 2^30）。 */
        std::int32_t SumFrictionWeightRaw{0};

        /** 可牵引（@c SupportCapable 且通过门控）的接触数。 */
        std::uint32_t ContactCount{0U};

        /** 参与聚合的接触数（含不可牵引者），便于 B5 交叉校验。 */
        std::uint32_t ParticipantCount{0U};
    };

    /** @note 实测 16 字节、4 字节对齐。 */
    static_assert(sizeof(TractionBasis) == 16U, "牵引基必须是 16 字节");
    static_assert(alignof(TractionBasis) == 4U, "牵引基按 4 字节对齐");
    static_assert(offsetof(TractionBasis, SumWeightRaw) == 0U, "字段序被冻结：SumWeightRaw 位于第 0 字节");
    static_assert(offsetof(TractionBasis, SumFrictionWeightRaw) == 4U,
                  "字段序被冻结：SumFrictionWeightRaw 位于第 4 字节");
    static_assert(offsetof(TractionBasis, ContactCount) == 8U, "字段序被冻结：ContactCount 位于第 8 字节");
    static_assert(offsetof(TractionBasis, ParticipantCount) == 12U, "字段序被冻结：ParticipantCount 位于第 12 字节");
    static_assert(std::is_trivially_copyable_v<TractionBasis>, "牵引基必须可平凡复制");
    static_assert(std::is_standard_layout_v<TractionBasis>, "牵引基必须是标准布局");

    /**
     * @brief 支撑帧：一份接触列表的聚合结果（POD，布局被 static_assert 冻结）。
     *
     * 字段全部是定标整数：法线与切基 Q0.15，法向份额 Q0.15，摩擦份额 Q0.30，位置 1/2^24 m，
     * 多边形顶点是切平面内、相对 @ref OriginX/Y/Z 的 1/2^24 m 坐标。
     */
    struct SupportFrame
    {
        /** 聚合法线 X，Q0.15。 */
        std::int16_t NormalX{0};

        /** 聚合法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 聚合法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 聚合坡度余弦：@c clamp(dot(Normal, Up), 0, 32767)，Q0.15；供与 @c policy.MaxSlopeCosRaw 比较。 */
        std::int16_t MaxSlopeCosRaw{0};

        /** 参与聚合的接触的原始权重之和 @c sum(raw_k)（@c raw_k = clamp(Penetration,0,SkinWidth)+1）。 */
        std::int32_t SumWeightRaw{0};

        /** 参与聚合的接触数（Confirmed ∪ Retained，已剔除门控放行的 @c OneWay）。 */
        std::uint32_t ContactCount{0U};

        /** 通过门控的 @c SupportCapable 接触数。 */
        std::uint32_t SupportContactCount{0U};

        /** 诊断标志位掩码，取值见 @ref ESupportFlag。 */
        std::uint32_t Flags{0U};

        /** 切平面基向量 U，Q0.15。 */
        std::int16_t TangentUX{0};

        /** 切平面基向量 U，Q0.15。 */
        std::int16_t TangentUY{0};

        /** 切平面基向量 U，Q0.15。 */
        std::int16_t TangentUZ{0};

        /** 显式保留字段：占据对齐空洞，避免隐式填充。 */
        std::int16_t Reserved0{0};

        /** 切平面基向量 V，Q0.15（V = Normal x U）。 */
        std::int16_t TangentVX{0};

        /** 切平面基向量 V，Q0.15。 */
        std::int16_t TangentVY{0};

        /** 切平面基向量 V，Q0.15。 */
        std::int16_t TangentVZ{0};

        /** 显式保留字段：占据对齐空洞，避免隐式填充。 */
        std::int16_t Reserved1{0};

        /** 支撑多边形原点（投影质心）X，1/2^24 m。 */
        std::int64_t OriginX{0};

        /** 支撑多边形原点（投影质心）Y，1/2^24 m。 */
        std::int64_t OriginY{0};

        /** 支撑多边形原点（投影质心）Z，1/2^24 m。 */
        std::int64_t OriginZ{0};

        /** 牵引基。 */
        TractionBasis Traction{};

        /** 支撑多边形顶点 U 坐标（相对 @ref OriginX/Y/Z 的切平面坐标），1/2^24 m，钳到 ±2^28。 */
        std::int32_t PolygonU[MaxSupportPolygonVertices]{};

        /** 支撑多边形顶点 V 坐标，1/2^24 m，钳到 ±2^28。 */
        std::int32_t PolygonV[MaxSupportPolygonVertices]{};

        /** 支撑多边形面积，1/2^48 m^2（唯一定标：面积乘 2^48）。 */
        std::int64_t PolygonAreaRaw{0};

        /** 是否着地：去抖后仍有参与接触则为 1。 */
        std::uint8_t Grounded{0U};

        /** 支撑质量，取值见 @ref ESupportQuality。 */
        std::uint8_t SupportQuality{static_cast<std::uint8_t>(ESupportQuality::Unsupported)};

        /** 支撑多边形顶点数，取值 [0, @ref MaxSupportPolygonVertices]。 */
        std::uint8_t PolygonVertexCount{0U};

        /** @c policy.Reaction 的原样透传；本层不施加任何反作用。 */
        std::uint8_t Reaction{0U};

        /** 显式保留字段：避免隐式尾填充。 */
        std::uint32_t Reserved3{0U};
    };

    /** @note 实测 160 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(SupportFrame) == 160U, "支撑帧必须是 160 字节");
    static_assert(alignof(SupportFrame) == 8U, "支撑帧按 8 字节对齐（含 int64 与 8 字节成员）");
    static_assert(offsetof(SupportFrame, NormalX) == 0U, "字段序被冻结：NormalX 位于第 0 字节");
    static_assert(offsetof(SupportFrame, NormalZ) == 4U, "字段序被冻结：NormalZ 位于第 4 字节");
    static_assert(offsetof(SupportFrame, MaxSlopeCosRaw) == 6U, "字段序被冻结：MaxSlopeCosRaw 位于第 6 字节");
    static_assert(offsetof(SupportFrame, SumWeightRaw) == 8U, "字段序被冻结：SumWeightRaw 位于第 8 字节");
    static_assert(offsetof(SupportFrame, ContactCount) == 12U, "字段序被冻结：ContactCount 位于第 12 字节");
    static_assert(offsetof(SupportFrame, SupportContactCount) == 16U,
                  "字段序被冻结：SupportContactCount 位于第 16 字节");
    static_assert(offsetof(SupportFrame, Flags) == 20U, "字段序被冻结：Flags 位于第 20 字节");
    static_assert(offsetof(SupportFrame, TangentUX) == 24U, "字段序被冻结：TangentUX 位于第 24 字节");
    static_assert(offsetof(SupportFrame, TangentVX) == 32U, "字段序被冻结：TangentVX 位于第 32 字节");
    static_assert(offsetof(SupportFrame, OriginX) == 40U, "字段序被冻结：OriginX 位于第 40 字节");
    static_assert(offsetof(SupportFrame, OriginY) == 48U, "字段序被冻结：OriginY 位于第 48 字节");
    static_assert(offsetof(SupportFrame, OriginZ) == 56U, "字段序被冻结：OriginZ 位于第 56 字节");
    static_assert(offsetof(SupportFrame, Traction) == 64U, "字段序被冻结：Traction 位于第 64 字节");
    static_assert(offsetof(SupportFrame, PolygonU) == 80U, "字段序被冻结：PolygonU 位于第 80 字节");
    static_assert(offsetof(SupportFrame, PolygonV) == 112U, "字段序被冻结：PolygonV 位于第 112 字节");
    static_assert(offsetof(SupportFrame, PolygonAreaRaw) == 144U, "字段序被冻结：PolygonAreaRaw 位于第 144 字节");
    static_assert(offsetof(SupportFrame, Grounded) == 152U, "字段序被冻结：Grounded 位于第 152 字节");
    static_assert(offsetof(SupportFrame, SupportQuality) == 153U, "字段序被冻结：SupportQuality 位于第 153 字节");
    static_assert(offsetof(SupportFrame, PolygonVertexCount) == 154U,
                  "字段序被冻结：PolygonVertexCount 位于第 154 字节");
    static_assert(offsetof(SupportFrame, Reaction) == 155U, "字段序被冻结：Reaction 位于第 155 字节");
    static_assert(offsetof(SupportFrame, Reserved3) == 156U, "字段序被冻结：Reserved3 位于第 156 字节");
    static_assert(std::is_trivially_copyable_v<SupportFrame>, "支撑帧必须可平凡复制");
    static_assert(std::is_standard_layout_v<SupportFrame>, "支撑帧必须是标准布局");

    /**
     * @brief 聚合的输入上下文：参考 up 轴、角色速度与可选材质摩擦表。
     *
     * 全部字段都有中性默认：@c Up 全 0 时回退到**内核坐标约定**的 +Z（HostConvention.h 明写内核恒为
     * 右手系、Z 向上，这是约定而不是「发明法线」）；没有角色速度时 @c OneWay 门控保守剔除。
     */
    struct SupportContext
    {
        /** 参考 up 轴 X，Q0.15；UpX/UpY/UpZ 全 0 时回退到内核 +Z。 */
        std::int16_t UpX{0};

        /** 参考 up 轴 Y，Q0.15。 */
        std::int16_t UpY{0};

        /** 参考 up 轴 Z，Q0.15。 */
        std::int16_t UpZ{0};

        /** 显式保留字段：占据对齐空洞。 */
        std::int16_t Reserved{0};

        /** 角色速度 X，1/2^16 m/s；@c OneWay 相对速度门控用。 */
        std::int32_t ActorVelocityX{0};

        /** 角色速度 Y，1/2^16 m/s。 */
        std::int32_t ActorVelocityY{0};

        /** 角色速度 Z，1/2^16 m/s。 */
        std::int32_t ActorVelocityZ{0};

        /** 材质摩擦表条目数。 */
        std::uint32_t MaterialFrictionCount{0U};

        /** 材质摩擦表（索引 = @ref ContactCold::Material，值 Q0.15）；空表示 mu = 1.0（中性占位）。 */
        const std::uint16_t* MaterialFrictionRaw{nullptr};

        /** 是否提供了角色速度；@c OneWay 门控必需，为 0 时保守剔除 @c OneWay 接触。 */
        std::uint8_t HasActorVelocity{0U};

        /** 显式保留字段。 */
        std::uint8_t Reserved2{0U};

        /** 显式保留字段。 */
        std::uint16_t Reserved3{0U};

        /**
         * 显式保留字段：占据尾对齐空洞（结构含指针，按 8 字节对齐 ⇒ 尾 4 字节原为隐式填充）。
         *
         * 该空洞使 @c SupportContext 在垃圾背景下不逐位确定；由 B5 的 @c PodPadding 守卫发现。
         * 补上显式字段后**布局与尺寸完全不变**（仍 40 字节、偏移不变）。
         */
        std::uint32_t Reserved4{0U};
    };

    /** @note 实测 40 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(SupportContext) == 40U, "支撑上下文必须是 40 字节");
    static_assert(offsetof(SupportContext, MaterialFrictionCount) == 20U,
                  "字段序被冻结：MaterialFrictionCount 位于第 20 字节");
    static_assert(offsetof(SupportContext, HasActorVelocity) == 32U, "字段序被冻结：HasActorVelocity 位于第 32 字节");
    static_assert(offsetof(SupportContext, Reserved4) == 36U, "字段序被冻结：Reserved4 位于第 36 字节");
    static_assert(std::is_trivially_copyable_v<SupportContext>, "支撑上下文必须可平凡复制");
    static_assert(std::is_standard_layout_v<SupportContext>, "支撑上下文必须是标准布局");

    /**
     * @brief 把一份接触列表（含上一 tick 的列表）聚合为支撑帧；纯函数、无持久状态。
     *
     * @param InCurrent 本 tick 某 actor 的接触段（热/冷配对）。
     * @param InPrevious 上一 tick 同一 actor 的接触段；用于迟滞与去抖，可为空段。
     * @param InPolicy 支撑判定策略（坡度余弦、去抖帧数、迟滞深度、皮肤厚度、反作用）。
     * @param OutFrame 输出支撑帧；函数总会完整写入（空输入写全零帧）。
     * @param InContext 参考 up 轴、角色速度与材质摩擦表；默认中性上下文。
     * @return @c OutFrame.Grounded != 0，便于调用方直接分支。
     * @pre @c InCurrent / @c InPrevious 的 @c Count 不超过 @ref MaxSupportContacts（超出部分被确定性丢弃）。
     * @note 结果与 @c InCurrent / @c InPrevious 内的接触顺序无关（内部按 @ref ContactKey 排序）。
     */
    [[nodiscard]] bool AggregateSupport(const ActorContacts& InCurrent,
                                        const ActorContacts& InPrevious,
                                        const SupportPolicy& InPolicy,
                                        SupportFrame& OutFrame,
                                        const SupportContext& InContext = SupportContext{}) noexcept;

    /**
     * @brief 把支撑帧重置为全零帧（@c SupportQuality = Unsupported）。
     *
     * @param OutFrame 目标帧。
     */
    void ResetSupportFrame(SupportFrame& OutFrame) noexcept;
}  // namespace Cbl::Kernel::Contact
