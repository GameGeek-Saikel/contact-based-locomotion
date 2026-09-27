// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactTypes.h
 * @brief 接触契约的枚举、热/冷分区与量化量子（规范 §5.1 A5、§16.2 contact/）。
 *
 * 接触被切成两块：
 *   - **热区** @ref ContactHot：聚合阶段只碰它——键、法线、穿透深度、步内分数 τ；
 *   - **冷区** @ref ContactCold：世界坐标接触点、表面速度、材质与法线冲量。
 * 求解层逐 tick 遍历热区做加总与排序，冷区只在需要接触点/材质时按同一索引取出，
 * 因此缓存行上的热数据密度与冷数据体积互不牵制。
 *
 * 热区与冷区都只承载**定标整数**，量子集中在本文件（穿透 1/2^24 m、法线 Q0.15、
 * τ 1/2^20、表面速度 1/2^16 m/s），其中法线与表面速度直接复用 @c Fixed 的既有刻度，
 * 避免同一物理量出现两套量子。位置/穿透在 1/2^24 m 刻度下与工位层位置同刻度。
 *
 * 布局被 static_assert 冻结，实测尺寸见各断言：hot 24 字节、cold 48 字节。
 *
 * @note 该类型是纯数据（struct、无不变量），按手册 §2.4.5 允许公开成员；
 *       内核只读快照（规范 §5.1 A5），写入由宿主查询层完成。

 */

#pragma once

#include <cbl/fixed/Quanta.h>
#include <cbl/fixed/Quantization.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace Cbl::Kernel::Contact
{
    /** 探针角色。 */
    enum class EProbeRole : std::uint8_t
    {
        /** 包含代理：只用于把角色包进宿主宽相，不产生接触。 */
        Containment = 0,

        /** 接触探针：脚掌、手等真正产生接触的探针。 */
        ContactProbe = 1,

        /** 两者兼用。 */
        Both = 2,
    };

    /** 接触点语义分类；宿主用它决定后续的去抖、预算与力加总。 */
    enum class EContactKind : std::uint8_t
    {
        /** 脚尖。 */
        FootToe = 0,

        /** 脚跟。 */
        FootHeel = 1,

        /** 手。 */
        Hand = 2,

        /** 膝。 */
        Knee = 3,

        /** 髋。 */
        Hip = 4,

        /** 尾。 */
        Tail = 5,

        /** 锚点（攀爬）。 */
        Anchor = 6,

        /** 水体表面。 */
        Water = 7,

        /** 墙面。 */
        Wall = 8,

        /** 单向平台。 */
        OneWay = 9,
    };

    /** 表面标志位掩码，写入 @ref ContactCold::Flags。 */
    enum class ESurfaceFlag : std::uint16_t
    {
        /** 无标志。 */
        None = 0U,

        /** 单向面：只从一侧产生接触。 */
        OneWay = 1U,

        /** 动态表面（移动平台等）：表面速度非零。 */
        Dynamic = 2U,

        /** 低摩擦表面。 */
        Slippery = 4U,

        /** 可承载：可参与支撑多边形与站立判定。 */
        SupportCapable = 8U,
    };

    /** 支撑反作用形式。 */
    enum class ESupportReaction : std::uint8_t
    {
        /** 只记录支撑，不施加冲量。 */
        None = 0,

        /** 施加法线冲量。 */
        Impulse = 1,
    };

    /** 穿透深度：1/2^24 m，与工位层位置同刻度。 */
    inline constexpr int PenetrationFractionBits{24};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double PenetrationScale{16777216.0};
    inline constexpr double PenetrationQuantum{1.0 / 16777216.0};

    /** 步内分数 τ：1/2^20（无量纲，定义域 [0, 1]）。 */
    inline constexpr int TauFractionBits{20};
    inline constexpr double TauScale{1048576.0};
    inline constexpr double TauQuantum{1.0 / 1048576.0};

    /** 法线单轴：Q0.15，复用方向刻度 @c Fixed::DirectionFractionBits。 */
    inline constexpr int NormalFractionBits{Fixed::DirectionFractionBits};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double NormalScale{Fixed::DirectionScale};
    inline constexpr double NormalQuantum{Fixed::DirectionQuantum};

    /** 表面速度：1/2^16 m/s，复用速率刻度 @c Fixed::SpeedFractionBits。 */
    inline constexpr int SurfaceVelocityFractionBits{Fixed::SpeedFractionBits};  // CBL-ALLOW: 量子契约常量
    inline constexpr double SurfaceVelocityScale{Fixed::SpeedScale};
    inline constexpr double SurfaceVelocityQuantum{Fixed::SpeedQuantum};

    /**
     * @brief 接触键：宿主稳定 id，或量化位置的确定性回退。
     *
     * @c ProbeIndex 是角色内探针序号；@c PrimitiveId 是宿主几何体的稳定编号。
     * 宿主给不出稳定编号时（快照未置 @c ESnapshotFlag::HasStableIds），
     * 用 @ref MakeFallbackPrimitiveId 对接触点的量化位置折叠出一个 32 位回退编号，
     * 使同一接触在重放/回滚中保持同一键。
     */
    struct ContactKey
    {
        /** 角色内探针序号。 */
        std::uint32_t ProbeIndex{0U};

        /** 宿主几何体编号；无稳定编号时为量化位置的折叠值。 */
        std::uint32_t PrimitiveId{0U};
    };

    static_assert(sizeof(ContactKey) == 8U, "接触键必须是 8 字节");
    static_assert(alignof(ContactKey) == 4U, "接触键按 32 位对齐");
    static_assert(offsetof(ContactKey, ProbeIndex) == 0U, "字段序被冻结：ProbeIndex 位于第 0 字节");
    static_assert(offsetof(ContactKey, PrimitiveId) == 4U, "字段序被冻结：PrimitiveId 位于第 4 字节");
    static_assert(std::is_trivially_copyable_v<ContactKey>, "接触键必须可平凡复制");
    static_assert(std::is_standard_layout_v<ContactKey>, "接触键必须是标准布局");

    /**
     * @brief 由量化位置（1/2^24 m，三个 int64 小端）折叠出确定性回退编号。
     *
     * 用 FNV-1a 32 位而不是 @c std::hash：内核禁止依赖标准库实现定义的哈希，
     * 且同一位置必须在任何平台得到同一编号。不保证无冲突——回退编号只用于
     * 「同一接触跨帧稳定」的判定，冲突由接触点位置本身进一步区分。
     *
     * @param InPointX 量化位置 X，1/2^24 m。
     * @param InPointY 量化位置 Y，1/2^24 m。
     * @param InPointZ 量化位置 Z，1/2^24 m。
     * @return 回退的 @c ContactKey::PrimitiveId。
     */
    [[nodiscard]] constexpr std::uint32_t MakeFallbackPrimitiveId(std::int64_t InPointX,
                                                                  std::int64_t InPointY,
                                                                  std::int64_t InPointZ) noexcept
    {
        const std::int64_t components[3]{InPointX, InPointY, InPointZ};
        std::uint32_t hash{2166136261U};
        for (int component = 0; component < 3; ++component)
        {
            std::uint64_t bits{static_cast<std::uint64_t>(components[component])};
            for (int byte = 0; byte < 8; ++byte)
            {
                hash ^= static_cast<std::uint32_t>(bits & 0xFFU);
                hash *= 16777619U;
                bits >>= 8U;
            }
        }
        return hash;
    }

    /** @return 方向单轴（Q0.15）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int16_t QuantizeNormalAxis(double InUnitComponent) noexcept
    {
        return static_cast<std::int16_t>(Fixed::QuantizeToRawBits(InUnitComponent,
                                                                  NormalScale,
                                                                  std::numeric_limits<std::int16_t>::lowest(),
                                                                  std::numeric_limits<std::int16_t>::max()));
    }

    /** @return 方向单轴（Q0.15）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeNormalAxis(std::int16_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * NormalQuantum;
    }

    /** @return 穿透深度（1/2^24 m）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int32_t QuantizePenetration(double InMeters) noexcept
    {
        return static_cast<std::int32_t>(Fixed::QuantizeToRawBits(InMeters,
                                                                  PenetrationScale,
                                                                  std::numeric_limits<std::int32_t>::lowest(),
                                                                  std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 穿透深度（1/2^24 m）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizePenetration(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * PenetrationQuantum;
    }

    /** @return 接触点位置（1/2^24 m）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int64_t QuantizeContactPosition(double InMeters) noexcept
    {
        return Fixed::QuantizeToRawBits(InMeters,
                                        PenetrationScale,
                                        std::numeric_limits<std::int64_t>::lowest(),
                                        std::numeric_limits<std::int64_t>::max());
    }

    /** @return 接触点位置（1/2^24 m）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeContactPosition(std::int64_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * PenetrationQuantum;
    }

    /**
     * @brief τ（步内分数 1/2^20）量化。
     *
     * τ 的定义域是 [0, 1]；负值与非有限值一律钳到 0，超出上界饱和。
     *
     * @param InFraction 步内分数。
     * @return [0, 2^32−1] 的定标整数。
     */
    [[nodiscard]] inline std::uint32_t QuantizeTau(double InFraction) noexcept
    {
        if (!(InFraction > 0.0))
        {
            // 负值与 NaN 都落到这里（NaN 与任何值比较均为 false）。
            return 0U;
        }
        return static_cast<std::uint32_t>(
            Fixed::QuantizeToRawBits(InFraction, TauScale, 0, std::numeric_limits<std::uint32_t>::max()));
    }

    /** @return τ（1/2^20）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeTau(std::uint32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * TauQuantum;
    }

    /** @return 表面速度（1/2^16 m/s）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int32_t QuantizeSurfaceVelocity(double InMetersPerSecond) noexcept
    {
        return static_cast<std::int32_t>(Fixed::QuantizeToRawBits(InMetersPerSecond,
                                                                  SurfaceVelocityScale,
                                                                  std::numeric_limits<std::int32_t>::lowest(),
                                                                  std::numeric_limits<std::int32_t>::max()));
    }

    /** @return 表面速度（1/2^16 m/s）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeSurfaceVelocity(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * SurfaceVelocityQuantum;
    }

    /** 热区接触：聚合阶段只遍历本结构。 */
    struct ContactHot
    {
        /** 接触键。 */
        ContactKey Key{};

        /** 法线 X，Q0.15。 */
        std::int16_t NormalX{0};

        /** 法线 Y，Q0.15。 */
        std::int16_t NormalY{0};

        /** 法线 Z，Q0.15。 */
        std::int16_t NormalZ{0};

        /** 显式保留字段：占据 NormalZ 与 Penetration 之间的对齐空洞，避免隐式填充。 */
        std::int16_t Reserved{0};

        /** 穿透深度，1/2^24 m；越大越深，溢出策略按它排序。 */
        std::int32_t Penetration{0};

        /** 步内事件分数 τ，1/2^20；0 表示步首。 */
        std::uint32_t Tau{0U};
    };

    /** @note 实测 24 字节、4 字节对齐、无隐式填充（对齐空洞由显式 @c Reserved 占据）。 */
    static_assert(sizeof(ContactHot) == 24U, "热区接触必须是 24 字节，保证热数组的缓存密度");
    static_assert(alignof(ContactHot) == 4U, "热区接触按 4 字节对齐");
    static_assert(offsetof(ContactHot, Key) == 0U, "字段序被冻结：Key 位于第 0 字节");
    static_assert(offsetof(ContactHot, NormalX) == 8U, "字段序被冻结：NormalX 位于第 8 字节");
    static_assert(offsetof(ContactHot, Reserved) == 14U, "字段序被冻结：Reserved 位于第 14 字节");
    static_assert(offsetof(ContactHot, Penetration) == 16U, "字段序被冻结：Penetration 位于第 16 字节");
    static_assert(offsetof(ContactHot, Tau) == 20U, "字段序被冻结：Tau 位于第 20 字节");
    static_assert(std::is_trivially_copyable_v<ContactHot>, "热区接触必须可平凡复制");
    static_assert(std::is_standard_layout_v<ContactHot>, "热区接触必须是标准布局");

    /** 冷区接触：与 @ref ContactHot 按同一索引配对。 */
    struct ContactCold
    {
        /** 世界坐标接触点 X，1/2^24 m。 */
        std::int64_t PointX{0};

        /** 世界坐标接触点 Y，1/2^24 m。 */
        std::int64_t PointY{0};

        /** 世界坐标接触点 Z，1/2^24 m。 */
        std::int64_t PointZ{0};

        /** 表面速度 X，1/2^16 m/s（动态平台用）。 */
        std::int32_t SurfaceVelocityX{0};

        /** 表面速度 Y，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityY{0};

        /** 表面速度 Z，1/2^16 m/s。 */
        std::int32_t SurfaceVelocityZ{0};

        /** 材质编号，由宿主材质表定义。 */
        std::uint16_t Material{0U};

        /** 表面标志位掩码，取值见 @ref ESurfaceFlag。 */
        std::uint16_t Flags{0U};

        /** 法线冲量，1/65536 kg·m/s；由求解层写回，宿主查询层恒置 0。 */
        std::int32_t NormalImpulse{0};

        /** 显式保留字段：避免隐式尾填充，保证 48 字节布局可被静态检查与整块比较。 */
        std::int32_t Reserved{0};
    };

    /** @note 实测 48 字节、8 字节对齐、无隐式填充。 */
    static_assert(sizeof(ContactCold) == 48U, "冷区接触必须是 48 字节，保证冷数组步长可静态检查");
    static_assert(alignof(ContactCold) == 8U, "冷区接触按 8 字节对齐");
    static_assert(offsetof(ContactCold, PointX) == 0U, "字段序被冻结：PointX 位于第 0 字节");
    static_assert(offsetof(ContactCold, PointY) == 8U, "字段序被冻结：PointY 位于第 8 字节");
    static_assert(offsetof(ContactCold, PointZ) == 16U, "字段序被冻结：PointZ 位于第 16 字节");
    static_assert(offsetof(ContactCold, SurfaceVelocityX) == 24U, "字段序被冻结：SurfaceVelocityX 位于第 24 字节");
    static_assert(offsetof(ContactCold, Material) == 36U, "字段序被冻结：Material 位于第 36 字节");
    static_assert(offsetof(ContactCold, Flags) == 38U, "字段序被冻结：Flags 位于第 38 字节");
    static_assert(offsetof(ContactCold, NormalImpulse) == 40U, "字段序被冻结：NormalImpulse 位于第 40 字节");
    static_assert(offsetof(ContactCold, Reserved) == 44U, "字段序被冻结：Reserved 位于第 44 字节");
    static_assert(std::is_trivially_copyable_v<ContactCold>, "冷区接触必须可平凡复制");
    static_assert(std::is_standard_layout_v<ContactCold>, "冷区接触必须是标准布局");
}  // namespace Cbl::Kernel::Contact
