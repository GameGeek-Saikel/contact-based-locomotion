// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Support.h
 * @brief 支撑判定与接触聚合：策略（@ref SupportPolicy）与聚合结果（@ref SupportFrame）。
 *
 * 内核不做三角：可站立坡度以设计期给定的余弦 @c MaxSlopeCosRaw（Q0.15）表达。
 * 聚合是纯函数：同一 (current, previous, policy, context) 必然给出逐位相同的 @ref SupportFrame。
 * 本层只给出 @c ContactBudget 分配所需的归一化法向份额，不分配法向力，也不施加反作用。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Contacts/Snapshot.h>
#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    // 设计期默认值：长度 1/2^24 m、速率 1/2^24 m/s、坡度余弦 Q0.15；逐个物理量只保留一份字面量。

    /** 名义探针半径，1/2^24 m；0.3 m。默认皮肤厚度由它派生。 */
    inline constexpr std::int32_t DefaultProbeRadiusRaw{5033165};

    /** 可站立坡度 45° 的余弦，Q0.15，即 0.7071 × 2^15 的舍入值。 */
    inline constexpr std::int16_t DefaultMaxSlopeCosRaw{23170};

    /** 最大台阶高，1/2^24 m；0.3 m。 */
    inline constexpr std::uint32_t DefaultMaxStepHeightRaw{5033165U};

    /** 皮肤厚度，1/2^24 m；名义半径的 10%，约 3 cm。 */
    inline constexpr std::int32_t DefaultSkinWidthRaw{503316};

    inline constexpr std::uint32_t DefaultHysteresisSteps{2U};

    /** 迟滞深度，1/2^24 m；2 cm。 */
    inline constexpr std::int32_t DefaultHysteresisDepthRaw{335544};

    /** 去穿透速率上限，1/2^24 m/s；4 m/s。 */
    inline constexpr std::int32_t DefaultMaxRecoverySpeedRaw{67108864};

    inline constexpr std::uint32_t DefaultMaxSlides{4U};

    /** 逐角色配置。 */
    struct SupportPolicy
    {
        SupportReaction Reaction{SupportReaction::Impulse};

        /**
         * **法向力由运动学需求给出**（规范 §9.4 统一接触法则）：
         *
         * @c 0（默认）= 旧口径：法向托底 = 预算份额 @c m·g·cosθ，竖直账靠摩擦的竖直分量偶然闭合
         * （静止成立、移动即破）。
         * @c 1 = 新口径：法向由竖直恒等式 @c λ·n_z + β_z = m_k·(g·dt − v_z) 反解，移动时也自洽。
         *
         * 语义变更（契约级）：@c NormalForceRaw 从"力"降级为"分配权重 + 预算上限"。
         * 原为 @c Reserved0（占 @c Reaction 与 @c MaxSlopeCosRaw 之间的 1 字节对齐空洞），布局不变。
         */
        std::uint8_t NormalFromKinematics{0U};

        /**
         * 可站立坡度的最大余弦，Q0.15（设计期给定）。
         * 0.7071（45°）⇒ raw = 23170；1.0 无法精确表示，实际最大 32767（≈0.99997）。
         */
        std::int16_t MaxSlopeCosRaw{DefaultMaxSlopeCosRaw};

        /** 最大台阶高，1/2^24 m。 */
        std::uint32_t MaxStepHeight{DefaultMaxStepHeightRaw};

        /** 皮肤厚度，1/2^24 m；默认取探针半径的 10%（见 @ref MakeSkinWidthForRadius）。 */
        std::int32_t SkinWidth{DefaultSkinWidthRaw};

        /** 接触去抖帧数；本层上限为 @ref MaxSupportedHysteresisSteps。 */
        std::uint32_t HysteresisSteps{DefaultHysteresisSteps};

        /** 迟滞深度，1/2^24 m；2 cm。 */
        std::int32_t HysteresisDepth{DefaultHysteresisDepthRaw};

        /** 去穿透速率上限，1/2^24 m/s；4 m/s。 */
        std::int32_t MaxRecoverySpeed{DefaultMaxRecoverySpeedRaw};
    };

    static_assert(Math::HasSizeAndAlign<SupportPolicy, 24U, 4U>(), "支撑策略必须是 24 字节，按 4 字节对齐");
    static_assert(offsetof(SupportPolicy, Reaction) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, NormalFromKinematics) == 1U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxSlopeCosRaw) == 2U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxStepHeight) == 4U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, SkinWidth) == 8U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, HysteresisSteps) == 12U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, HysteresisDepth) == 16U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxRecoverySpeed) == 20U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SupportPolicy>(), "支撑策略必须可平凡复制且标准布局");
    // 不能写成 static_assert 的范围比较：0.3 m 与 1.0 m 的 raw 都远超 uint16 上限，这类「因类型范围恒真」
    // 的比较会被 GCC 的 -Werror=type-limits 直接拒绝编译（MSVC 不报），因此类型守卫改用类型断言。
    static_assert(std::is_same_v<decltype(SupportPolicy::MaxStepHeight), std::uint32_t>,
                  "MaxStepHeight 必须是 uint32：uint16 在 1/2^24 m 刻度下量程只有 ≈3.9 mm");

    /**
     * @brief 探针半径对应的皮肤厚度（半径的 10%，整数除法）。
     *
     * @return 皮肤厚度，1/2^24 m。
     */
    [[nodiscard]] constexpr std::int32_t MakeSkinWidthForRadius(std::int32_t InRadiusRaw) noexcept
    {
        return InRadiusRaw / 10;
    }

    /**
     * @brief 默认支撑策略。
     *
     * 皮肤厚度取名义探针半径的 10%；实际使用时应用 @ref MakeSkinWidthForRadius 按真实半径覆盖。
     */
    [[nodiscard]] constexpr SupportPolicy MakeDefaultSupportPolicy() noexcept
    {
        SupportPolicy policy{};
        policy.Reaction = SupportReaction::Impulse;
        policy.MaxSlopeCosRaw = DefaultMaxSlopeCosRaw;
        policy.MaxStepHeight = DefaultMaxStepHeightRaw;
        policy.SkinWidth = MakeSkinWidthForRadius(DefaultProbeRadiusRaw);
        policy.HysteresisSteps = DefaultHysteresisSteps;
        policy.HysteresisDepth = DefaultHysteresisDepthRaw;
        policy.MaxRecoverySpeed = DefaultMaxRecoverySpeedRaw;
        return policy;
    }

    inline constexpr std::uint32_t MaxSupportPolygonVertices{8U};

    inline constexpr std::uint32_t MaxSupportContacts{MaxContactsPerActor};

    /** 本层支持的最大去抖帧数；更大值需要多帧历史（新的持久状态）。 */
    inline constexpr std::uint32_t MaxSupportedHysteresisSteps{2U};

    /**
     * 支撑质量；判定谓词优先级 Unsupported -> Dynamic -> Stable -> Marginal：
     *   - @c Unsupported：通过门控的支撑接触数 == 0；
     *   - @c Dynamic：有支撑接触，且**全部**支撑接触都带动态语义（@c Dynamic 标志或非零 @c SurfaceVelocity）；
     *   - @c Stable：非动态的支撑接触数 ≥ 3，且 @c MaxSlopeCosRaw ≥ @c policy.MaxSlopeCosRaw；
     *   - @c Marginal：其余（1-2 个接触，或坡度超限但仍有接触）。
     */
    enum class SupportQuality : std::uint8_t
    {
        Unsupported = 0U,

        Dynamic = 1U,

        Stable = 2U,

        Marginal = 3U,
    };

    enum class SupportFlag : std::uint32_t
    {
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

    [[nodiscard]] constexpr bool HasSupportFlag(std::uint32_t InFlags, SupportFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /**
     * @brief 牵引基：@c ContactBudget 做法向力分配所需的量。
     *
     * @c sum(mu_k * N_k) 由本结构重建：@c N_k = N_total * w_k / sum(w_k)，因此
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

        /** 参与聚合的接触数（含不可牵引者），便于交叉校验。 */
        std::uint32_t ParticipantCount{0U};
    };

    static_assert(Math::HasSizeAndAlign<TractionBasis, 16U, 4U>(), "牵引基必须是 16 字节，按 4 字节对齐");
    static_assert(offsetof(TractionBasis, SumWeightRaw) == 0U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, SumFrictionWeightRaw) == 4U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, ContactCount) == 8U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, ParticipantCount) == 12U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<TractionBasis>(), "牵引基必须可平凡复制且标准布局");

    /**
     * @brief 支撑帧：一份接触列表的聚合结果。
     *
     * 多边形顶点是切平面内、相对 @ref OriginX/Y/Z 的 1/2^24 m 坐标。
     *
     * @note 每个 @c Reserved 字段都占据一处真实的隐式对齐空洞，因此「同一内容 ⇒ 逐位相同字节」
     *       不依赖具体编译器。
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

        /** 诊断标志位掩码，取值见 @ref SupportFlag。 */
        std::uint32_t Flags{0U};

        /** 切平面基向量 U 的 X 分量，Q0.15。 */
        std::int16_t TangentUX{0};

        /** 切平面基向量 U 的 Y 分量，Q0.15。 */
        std::int16_t TangentUY{0};

        /** 切平面基向量 U 的 Z 分量，Q0.15。 */
        std::int16_t TangentUZ{0};

        /** 显式保留字段：占据 30-31 字节，吸收把 @c OriginX 对齐到偏移 40 所需的隐式填充。 */
        std::int16_t Reserved0{0};

        /** 切平面基向量 V 的 X 分量，Q0.15（@c V = Normal × U）。 */
        std::int16_t TangentVX{0};

        /** 切平面基向量 V 的 Y 分量，Q0.15。 */
        std::int16_t TangentVY{0};

        /** 切平面基向量 V 的 Z 分量，Q0.15。 */
        std::int16_t TangentVZ{0};

        /** 显式保留字段：占据 38-39 字节，吸收把 @c OriginX 对齐到偏移 40 所需的隐式填充。 */
        std::int16_t Reserved1{0};

        /** 支撑多边形原点（投影质心）X，1/2^24 m。 */
        std::int64_t OriginX{0};

        /** 支撑多边形原点（投影质心）Y，1/2^24 m。 */
        std::int64_t OriginY{0};

        /** 支撑多边形原点（投影质心）Z，1/2^24 m。 */
        std::int64_t OriginZ{0};

        TractionBasis Traction{};

        /** 支撑多边形顶点 U 坐标（相对 @ref OriginX/Y/Z 的切平面坐标），1/2^24 m，钳到 ±2^28。 */
        std::int32_t PolygonU[MaxSupportPolygonVertices]{};

        /** 支撑多边形顶点 V 坐标，1/2^24 m，钳到 ±2^28。 */
        std::int32_t PolygonV[MaxSupportPolygonVertices]{};

        /** 支撑多边形面积，1/2^48 m^2（唯一定标：面积乘 2^48）。 */
        std::int64_t PolygonAreaRaw{0};

        /** 是否着地：去抖后仍有参与接触则为 1。 */
        std::uint8_t Grounded{0U};

        /** 支撑质量，取值见 @ref SupportQuality。 */
        std::uint8_t SupportQuality{static_cast<std::uint8_t>(SupportQuality::Unsupported)};

        /** 支撑多边形顶点数，取值 [0, @ref MaxSupportPolygonVertices]。 */
        std::uint8_t PolygonVertexCount{0U};

        /** @c policy.Reaction 的原样透传；本层不施加任何反作用。 */
        std::uint8_t Reaction{0U};

        /** 显式保留字段：占据 156-159 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved3{0U};
    };

    static_assert(Math::HasSizeAndAlign<SupportFrame, 160U, 8U>(),
                  "支撑帧必须是 160 字节，按 8 字节对齐（含 int64 与 8 字节成员）");
    static_assert(offsetof(SupportFrame, NormalX) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, NormalZ) == 4U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, MaxSlopeCosRaw) == 6U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, SumWeightRaw) == 8U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, ContactCount) == 12U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, SupportContactCount) == 16U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, Flags) == 20U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, TangentUX) == 24U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, TangentVX) == 32U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, OriginX) == 40U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, OriginY) == 48U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, OriginZ) == 56U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, Traction) == 64U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, PolygonU) == 80U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, PolygonV) == 112U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, PolygonAreaRaw) == 144U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, Grounded) == 152U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, SupportQuality) == 153U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, PolygonVertexCount) == 154U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, Reaction) == 155U, "字段偏移被冻结");
    static_assert(offsetof(SupportFrame, Reserved3) == 156U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SupportFrame>(), "支撑帧必须可平凡复制且标准布局");

    /**
     * @brief 聚合的输入上下文：参考 up 轴、角色速度与可选材质摩擦表。
     *
     * @c Up 全 0 时回退到内核约定的 +Z；没有角色速度时 @c OneWay 门控保守剔除。
     */
    struct SupportContext
    {
        /** 参考 up 轴 X，Q0.15；UpX/UpY/UpZ 全 0 时回退到内核 +Z。 */
        std::int16_t UpX{0};

        /** 参考 up 轴 Y，Q0.15。 */
        std::int16_t UpY{0};

        /** 参考 up 轴 Z，Q0.15。 */
        std::int16_t UpZ{0};

        /** 显式保留字段：占据 6-7 字节，吸收把 @c ActorVelocityX 对齐到偏移 8 所需的隐式填充。 */
        std::int16_t Reserved{0};

        /** 角色速度 X，1/2^16 m/s；@c OneWay 相对速度门控用。 */
        std::int32_t ActorVelocityX{0};

        /** 角色速度 Y，1/2^16 m/s。 */
        std::int32_t ActorVelocityY{0};

        /** 角色速度 Z，1/2^16 m/s。 */
        std::int32_t ActorVelocityZ{0};

        std::uint32_t MaterialFrictionCount{0U};

        /** 材质摩擦表（索引 = @ref ContactCold::Material，值 Q0.15）；空表示 mu = 1.0（中性占位）。 */
        const std::uint16_t* MaterialFrictionRaw{nullptr};

        /** 是否提供了角色速度；@c OneWay 门控必需，为 0 时保守剔除 @c OneWay 接触。 */
        std::uint8_t HasActorVelocity{0U};

        /** 显式保留字段：占据 33 字节。 */
        std::uint8_t Reserved2{0U};

        /** 显式保留字段：占据 34-35 字节，吸收把指针成员对齐到偏移 32 之后遗留的填充。 */
        std::uint16_t Reserved3{0U};

        /** 显式保留字段：占据 40 字节处的尾对齐空洞（结构含指针，按 8 字节对齐 ⇒ 尾 4 字节原为隐式填充）。 */
        std::uint32_t Reserved4{0U};

        /** **C2**：逐材质第二摩擦系数 μ₂（Q0.15）的元素个数；与 @ref MaterialFrictionRaw 同索引域。 */
        std::uint32_t MaterialFrictionSecondaryCount{0U};

        /** **C2**：逐材质摩擦主轴的元素个数（= 材质数 × 3，行主序 X/Y/Z）。 */
        std::uint32_t MaterialGrainAxisCount{0U};

        /** **C2**：逐材质 μ₂ 表；空 = 全部各向同性（默认，行为与旧版逐位相同）。 */
        const std::uint16_t* MaterialFrictionSecondaryRaw{nullptr};

        /** **C2**：逐材质主轴表（Q0.15 ×3 行主序）；空 = 未给出。 */
        const std::int16_t* MaterialGrainAxisRaw{nullptr};
    };

    static_assert(sizeof(SupportContext) == 64U, "支撑上下文必须是 64 字节");
    static_assert(offsetof(SupportContext, MaterialFrictionCount) == 20U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, HasActorVelocity) == 32U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, Reserved4) == 36U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, MaterialFrictionSecondaryCount) == 40U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, MaterialGrainAxisCount) == 44U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, MaterialFrictionSecondaryRaw) == 48U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, MaterialGrainAxisRaw) == 56U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SupportContext>(), "支撑上下文必须可平凡复制且标准布局");

    /**
     * @brief 把一份接触列表（含上一 tick 的列表）聚合为支撑帧；纯函数、无持久状态。
     *
     * @param InPrevious 上一 tick 同一 actor 的接触段；可为空段。
     * @param OutFrame 输出支撑帧；函数总会完整写入（空输入写全零帧）。
     * @note 结果与两侧接触在数组内的顺序无关（内部按 @ref ContactKey 排序）。
     * @note 迟滞 / 去抖的无状态语义：@c Confirmed 表示本帧存在且（上一帧按 @ref ContactKey 匹配到，
     *       或 @c HysteresisSteps ≤ 1）；@c Retained 表示仅上一帧存在且上一帧穿透 ≥ @c HysteresisDepth，
     *       最多保留 1 帧。首次调用（无上一 tick）⇒ 没有任何 @c Confirmed。
     * @note 两侧的 @c Count 都按 @ref MaxSupportContacts 截断，多出的接触被确定性丢弃。
     */
    [[nodiscard]] bool AggregateSupport(const ActorContacts& InCurrent,
                                        const ActorContacts& InPrevious,
                                        const SupportPolicy& InPolicy,
                                        SupportFrame& OutFrame,
                                        const SupportContext& InContext = SupportContext{}) noexcept;

    /**
     * @brief 把支撑帧重置为全零帧（@c SupportQuality = Unsupported）。
     */
    void ResetSupportFrame(SupportFrame& OutFrame) noexcept;
}  // namespace Cbl::Kernel::Contacts
