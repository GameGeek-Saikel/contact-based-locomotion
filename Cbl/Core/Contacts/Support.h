// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Support.h
 * @brief 支撑判定与接触聚合：策略（@ref SupportPolicy）与聚合结果（@ref SupportFrame）。
 *
 * **策略**：反作用形式、坡度余弦、台阶高、皮肤厚度、去抖与去穿透（规范附录 A）。内核不做三角：
 * 坡度阈值以设计期给定的余弦 @c MaxSlopeCosRaw（Q0.15）表达，宿主或离线烘焙工具负责把角度换成
 * 余弦。所有长度都是 1/2^24 m 的定标整数，与接触契约同刻度；速率是 1/2^24 m/s。
 *
 * **聚合**：@ref AggregateSupport 把一份接触列表（含上一 tick 的列表）聚合成支撑帧，是纯函数、
 * 无持久状态。迟滞与去抖所需的「上一 tick」信息从双缓冲的上一份碰撞快照里按 @ref ContactKey 取，
 * 因此同一 (current, previous, policy, context) 必然给出逐位相同的 @ref SupportFrame。本层只给
 * 出 @c ContactBudget 分配所需的归一化法向份额，**不做**法向力分配，也不施加任何反作用。
 *
 * 关键判定（详见 @ref SupportFrame 与 @ref ESupportQuality 的成员注释）：
 *   - 聚合法线只由真实接触法线做严格凸组合，绝不掺入世界上方向（N11）；定点舍入越界时回退到
 *     最贴近的接触法线并置 @c ConeClamped；
 *   - 去抖帧数钳到 2（更大值需要多帧历史，会引入新的持久状态并污染回放确定性）；
 *   - @c OneWay 接触按**相对速度**门控，未提供角色速度时保守剔除（不要用 @c dot(SurfaceVelocity, n)
 *     近似，它会把「角色自己撞上去」误判为放行）；
 *   - 材质摩擦表缺失时 @c mu 取中性占位 1.0 并置 @c IdentityFriction，宿主必须用真实材质表覆盖。
 *
 * @warning **与原始说明的偏离（已获批准）**：@c SupportPolicy::MaxStepHeight 由 @c std::uint16_t 改为
 *          @c std::uint32_t。uint16 在 1/2^24 m 刻度下量程只有 65535/2^24 ≈ 3.9 mm，连一个脚趾台阶
 *          都表达不了（0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216）；改为 uint32 后量程 256 m。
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
    /** 支撑判定策略；逐角色配置。 */
    struct SupportPolicy
    {
        /** 支撑反作用形式。 */
        ESupportReaction Reaction{ESupportReaction::Impulse};

        /** 显式保留字段：占据 @c Reaction（1 字节）与 @c MaxSlopeCosRaw（2 字节对齐）之间的 1 字节对齐空洞。 */
        std::uint8_t Reserved0{0U};

        /**
         * 可站立坡度的最大余弦，Q0.15（设计期给定）。
         * 0.7071（45°）⇒ raw = 23170；1.0 无法精确表示，实际最大 32767（≈0.99997）。
         */
        std::int16_t MaxSlopeCosRaw{23170};

        /**
         * 最大台阶高，1/2^24 m。
         *
         * 样例：0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216。
         */
        std::uint32_t MaxStepHeight{5033165U};

        /** 皮肤厚度，1/2^24 m；默认取探针半径的 10%（见 @ref MakeSkinWidthForRadius）。 */
        std::int32_t SkinWidth{503316};

        /** 接触去抖帧数；默认 2（规范附录 A）。 */
        std::uint32_t HysteresisSteps{2U};

        /** 迟滞深度，1/2^24 m；默认 2 cm（规范附录 A）。 */
        std::int32_t HysteresisDepth{335544};

        /** 去穿透速率上限，1/2^24 m/s；默认 4 m/s（工程默认，规范未给）。 */
        std::int32_t MaxRecoverySpeed{67108864};
    };

    /** @note 实测 24 字节、4 字节对齐；带 @c Reserved 的显式字段吸收了全部隐式填充。 */
    static_assert(Math::HasSizeAndAlign<SupportPolicy, 24U, 4U>(), "支撑策略必须是 24 字节，按 4 字节对齐");
    static_assert(offsetof(SupportPolicy, Reaction) == 0U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, Reserved0) == 1U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxSlopeCosRaw) == 2U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxStepHeight) == 4U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, SkinWidth) == 8U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, HysteresisSteps) == 12U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, HysteresisDepth) == 16U, "字段偏移被冻结");
    static_assert(offsetof(SupportPolicy, MaxRecoverySpeed) == 20U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SupportPolicy>(), "支撑策略必须可平凡复制且标准布局");
    // 量程说明（**不要**写成 static_assert 比较）：0.3 m ⇒ raw = 5,033,165；1.0 m ⇒ raw = 16,777,216，
    // 二者都远超 uint16 上限 65,535。这类"因类型范围恒真"的比较会被 GCC 的 -Werror=type-limits 直接
    // 拒绝编译（MSVC 不报，属于"本地过、CI 炸"），因此类型守卫改成 sizeof 断言 + 运行期读回：
    static_assert(sizeof(SupportPolicy::MaxStepHeight) == sizeof(std::uint32_t),
                  "MaxStepHeight 必须是 uint32：uint16 在 1/2^24 m 刻度下量程只有 ≈3.9 mm");
    // 运行期回归守卫见 ContactContract.SupportPolicyStepHeightRejectsUint16（量化 0.3/1.0 m → 写入 → 读回）。

    /**
     * @brief 探针半径对应的皮肤厚度（半径的 10%，整数除法）。
     *
     * @param InRadiusRaw 探针半径，1/2^24 m。
     * @return 皮肤厚度，1/2^24 m。
     */
    [[nodiscard]] constexpr std::int32_t MakeSkinWidthForRadius(std::int32_t InRadiusRaw) noexcept
    {
        return InRadiusRaw / 10;
    }

    /**
     * @brief 默认支撑策略：反作用冲量、2 帧去抖、2 cm 迟滞。
     *
     * 皮肤厚度按名义探针半径 0.3 m（raw = 5,033,165）取 10% ⇒ 503,316（≈3 cm）；
     * 实际使用时请用 @ref MakeSkinWidthForRadius 按真实半径覆盖。
     *
     * @return 默认策略。
     */
    [[nodiscard]] constexpr SupportPolicy MakeDefaultSupportPolicy() noexcept
    {
        SupportPolicy policy{};
        policy.Reaction = ESupportReaction::Impulse;
        policy.MaxSlopeCosRaw = 23170;
        policy.MaxStepHeight = 5033165U;
        policy.SkinWidth = MakeSkinWidthForRadius(5033165);
        policy.HysteresisSteps = 2U;
        policy.HysteresisDepth = 335544;
        policy.MaxRecoverySpeed = 67108864;
        return policy;
    }

    /** 支撑多边形顶点上限（规范 §9.12 的 @c SupportPolygon 由本层给出几何）。 */
    inline constexpr std::uint32_t MaxSupportPolygonVertices{8U};

    /** 单个 actor 参与聚合的接触上限，等于 @ref MaxContactsPerActor。 */
    inline constexpr std::uint32_t MaxSupportContacts{MaxContactsPerActor};

    /** 本层支持的最大去抖帧数；更大值需要多帧历史（新的持久状态）。 */
    inline constexpr std::uint32_t MaxSupportedHysteresisSteps{2U};

    /** 中性摩擦系数：Q0.15 的 1.0（int16 无法表示 32768，取最大可表示值）。 */
    inline constexpr std::uint16_t IdentityFrictionRaw{32767U};

    /**
     * 支撑质量；判定谓词优先级 Unsupported -> Dynamic -> Stable -> Marginal：
     *   - @c Unsupported：通过门控的支撑接触数 == 0；
     *   - @c Dynamic：有支撑接触，且**全部**支撑接触都带动态语义（@c Dynamic 标志或非零 @c SurfaceVelocity）；
     *   - @c Stable：非动态的支撑接触数 ≥ 3，且 @c MaxSlopeCosRaw ≥ @c policy.MaxSlopeCosRaw；
     *   - @c Marginal：其余（1-2 个接触，或坡度超限但仍有接触）。
     */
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
    static_assert(Math::HasSizeAndAlign<TractionBasis, 16U, 4U>(), "牵引基必须是 16 字节，按 4 字节对齐");
    static_assert(offsetof(TractionBasis, SumWeightRaw) == 0U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, SumFrictionWeightRaw) == 4U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, ContactCount) == 8U, "字段偏移被冻结");
    static_assert(offsetof(TractionBasis, ParticipantCount) == 12U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<TractionBasis>(), "牵引基必须可平凡复制且标准布局");

    /**
     * @brief 支撑帧：一份接触列表的聚合结果（POD，布局被 static_assert 冻结）。
     *
     * 字段全部是定标整数：法线与切基 Q0.15，法向份额 Q0.15，摩擦份额 Q0.30，位置 1/2^24 m，
     * 多边形顶点是切平面内、相对 @ref OriginX/Y/Z 的 1/2^24 m 坐标。
     *
     * @note 每个 @c Reserved 字段都占据一处真实的隐式对齐空洞，因此「同一内容 ⇒ 逐位相同字节」
     *       不依赖具体编译器；字段注释里各自标明了它吸收的是哪一处空洞。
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

        /** 支撑质量，取值见 @ref ESupportQuality。 */
        std::uint8_t SupportQuality{static_cast<std::uint8_t>(ESupportQuality::Unsupported)};

        /** 支撑多边形顶点数，取值 [0, @ref MaxSupportPolygonVertices]。 */
        std::uint8_t PolygonVertexCount{0U};

        /** @c policy.Reaction 的原样透传；本层不施加任何反作用。 */
        std::uint8_t Reaction{0U};

        /** 显式保留字段：占据 156-159 字节，吸收 8 字节对齐所需的隐式尾填充。 */
        std::uint32_t Reserved3{0U};
    };

    /** @note 实测 160 字节、8 字节对齐、无隐式填充。 */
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

        /** 显式保留字段：占据 6-7 字节，吸收把 @c ActorVelocityX 对齐到偏移 8 所需的隐式填充。 */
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

        /** 显式保留字段：占据 33 字节。 */
        std::uint8_t Reserved2{0U};

        /** 显式保留字段：占据 34-35 字节，吸收把指针成员对齐到偏移 32 之后遗留的填充。 */
        std::uint16_t Reserved3{0U};

        /** 显式保留字段：占据 40 字节处的尾对齐空洞（结构含指针，按 8 字节对齐 ⇒ 尾 4 字节原为隐式填充）。 */
        std::uint32_t Reserved4{0U};
    };

    /** @note 实测 40 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(SupportContext) == 40U, "支撑上下文必须是 40 字节");
    static_assert(offsetof(SupportContext, MaterialFrictionCount) == 20U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, HasActorVelocity) == 32U, "字段偏移被冻结");
    static_assert(offsetof(SupportContext, Reserved4) == 36U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<SupportContext>(), "支撑上下文必须可平凡复制且标准布局");

    /**
     * @brief 把一份接触列表（含上一 tick 的列表）聚合为支撑帧；纯函数、无持久状态。
     *
     * @param InCurrent 本 tick 某 actor 的接触段（热/冷配对）。
     * @param InPrevious 上一 tick 同一 actor 的接触段；用于迟滞与去抖，可为空段。
     * @param InPolicy 支撑判定策略（坡度余弦、去抖帧数、迟滞深度、皮肤厚度、反作用）。
     * @param OutFrame 输出支撑帧；函数总会完整写入（空输入写全零帧）。
     * @param InContext 参考 up 轴、角色速度与材质摩擦表；默认中性上下文。
     * @return @c OutFrame.Grounded != 0，便于调用方直接分支。
     * @note 结果与 @c InCurrent / @c InPrevious 内的接触顺序无关（内部按 @ref ContactKey 排序）。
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
     *
     * @param OutFrame 目标帧。
     */
    void ResetSupportFrame(SupportFrame& OutFrame) noexcept;
}  // namespace Cbl::Kernel::Contacts
