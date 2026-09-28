// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Types.h
 * @brief 接触契约的枚举、热/冷分区与量化量子。
 *
 * 热/冷拆分的理由：求解逐 tick 遍历热区做加总与排序，冷区只在需要接触点或材质时按同一索引取用。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Contacts
{
    enum class ProbeRole : std::uint8_t
    {
        /** 只用于把角色包进宿主宽相，不产生接触。 */
        Containment = 0,

        /** 真正产生接触的探针。 */
        ContactProbe = 1,

        Both = 2,
    };

    /** 宿主据此决定去抖、预算与力加总。 */
    enum class ContactKind : std::uint8_t
    {
        FootToe = 0,

        FootHeel = 1,

        Hand = 2,

        Knee = 3,

        Hip = 4,

        Tail = 5,

        Anchor = 6,

        Water = 7,

        Wall = 8,

        OneWay = 9,
    };

    /** 表面标志位掩码，写入 @ref ContactCold::Flags。 */
    enum class SurfaceFlag : std::uint16_t
    {
        None = 0U,

        OneWay = 1U,

        /** 动态表面（移动平台等）：表面速度非零。 */
        Dynamic = 2U,

        Slippery = 4U,

        /** 可承载：可参与支撑多边形与站立判定。 */
        SupportCapable = 8U,
    };

    enum class SupportReaction : std::uint8_t
    {
        /** 只记录支撑，不施加冲量。 */
        None = 0,

        /** 施加法线冲量。 */
        Impulse = 1,
    };

    /** 穿透深度：1/2^24 m，与工位层位置同刻度。 */
    inline constexpr int PenetrationFractionBits{24};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double PenetrationScale{static_cast<double>(std::uint64_t{1} << PenetrationFractionBits)};
    inline constexpr double PenetrationQuantum{1.0 / PenetrationScale};

    /** 步内分数 τ：1/2^20（无量纲，定义域 [0, 1]）。 */
    inline constexpr int TauFractionBits{20};
    inline constexpr double TauScale{static_cast<double>(std::uint64_t{1} << TauFractionBits)};
    inline constexpr double TauQuantum{1.0 / TauScale};

    /** 中性摩擦系数：Q0.15 的 1.0；int16 无法表示 32768，取最大可表示值。 */
    inline constexpr std::uint16_t IdentityFrictionRaw{32767U};

    /** 法线单轴：Q0.15，复用方向刻度 @c Math::DirectionFractionBits。 */
    inline constexpr int NormalFractionBits{Math::DirectionFractionBits};  // CBL-ALLOW: 量子契约常量，宿主换算引用
    inline constexpr double NormalScale{Math::DirectionScale};
    inline constexpr double NormalQuantum{Math::DirectionQuantum};

    /** 表面速度：1/2^16 m/s，复用速率刻度 @c Math::SpeedFractionBits。 */
    inline constexpr int SurfaceVelocityFractionBits{Math::SpeedFractionBits};  // CBL-ALLOW: 量子契约常量
    inline constexpr double SurfaceVelocityScale{Math::SpeedScale};
    inline constexpr double SurfaceVelocityQuantum{Math::SpeedQuantum};

    /**
     * @brief 接触键：宿主稳定 id，或量化位置的确定性回退。
     *
     * 宿主给不出稳定编号时（快照未置 @c SnapshotFlag::HasStableIds），用 @ref MakeFallbackPrimitiveId
     * 对接触点的量化位置折叠出 32 位回退编号，使同一接触在重放/回滚中保持同一键。
     */
    struct ContactKey
    {
        /** 角色内探针序号。 */
        std::uint32_t ProbeIndex{0U};

        /** 宿主几何体编号；无稳定编号时为量化位置的折叠值。 */
        std::uint32_t PrimitiveId{0U};
    };

    static_assert(Math::HasSizeAndAlign<ContactKey, 8U, 4U>(), "接触键必须是 8 字节，按 32 位对齐");
    static_assert(offsetof(ContactKey, ProbeIndex) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ContactKey, PrimitiveId) == 4U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactKey>(), "接触键必须可平凡复制且标准布局");

    /**
     * @brief 由量化位置（1/2^24 m，三个 int64 小端）折叠出确定性回退编号。
     *
     * 用 FNV-1a 32 位而不是 @c std::hash：内核禁止依赖标准库实现定义的哈希，
     * 且同一位置必须在任何平台得到同一编号。不保证无冲突——回退编号只用于
     * 「同一接触跨帧稳定」的判定，冲突由接触点位置本身进一步区分。
     *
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
        return static_cast<std::int16_t>(Math::QuantizeToRawBits(InUnitComponent,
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
        return static_cast<std::int32_t>(Math::QuantizeToRawBits(InMeters,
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
        return Math::QuantizeToRawBits(InMeters,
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
     * @return [0, 2^32−1] 的定标整数。
     */
    [[nodiscard]] inline std::uint32_t QuantizeTau(double InFraction) noexcept
    {
        if (!(InFraction > 0.0))
        {
            // 负值与 NaN 都落到这里。
            return 0U;
        }
        return static_cast<std::uint32_t>(
            Math::QuantizeToRawBits(InFraction, TauScale, 0, std::numeric_limits<std::uint32_t>::max()));
    }

    /** @return τ（1/2^20）反量化；逐位无损。 */
    [[nodiscard]] inline double DequantizeTau(std::uint32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * TauQuantum;
    }

    /** @return 表面速度（1/2^16 m/s）量化；非有限值按 0 / 极值饱和。 */
    [[nodiscard]] inline std::int32_t QuantizeSurfaceVelocity(double InMetersPerSecond) noexcept
    {
        return static_cast<std::int32_t>(Math::QuantizeToRawBits(InMetersPerSecond,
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

    static_assert(Math::HasSizeAndAlign<ContactHot, 24U, 4U>(),
                  "热区接触必须是 24 字节，保证热数组的缓存密度，按 4 字节对齐");
    static_assert(offsetof(ContactHot, Key) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ContactHot, NormalX) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ContactHot, Reserved) == 14U, "字段偏移被冻结");
    static_assert(offsetof(ContactHot, Penetration) == 16U, "字段偏移被冻结");
    static_assert(offsetof(ContactHot, Tau) == 20U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactHot>(), "热区接触必须可平凡复制且标准布局");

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

        /** 表面标志位掩码，取值见 @ref SurfaceFlag。 */
        std::uint16_t Flags{0U};

        /** 法线冲量，1/65536 kg·m/s；由求解层写回，宿主查询层恒置 0。 */
        std::int32_t NormalImpulse{0};

        /** 显式保留字段：避免隐式尾填充，保证 48 字节布局可被静态检查与整块比较。 */
        std::int32_t Reserved{0};
    };

    static_assert(Math::HasSizeAndAlign<ContactCold, 48U, 8U>(),
                  "冷区接触必须是 48 字节，保证冷数组步长可静态检查，按 8 字节对齐");
    static_assert(offsetof(ContactCold, PointX) == 0U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, PointY) == 8U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, PointZ) == 16U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, SurfaceVelocityX) == 24U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, Material) == 36U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, Flags) == 38U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, NormalImpulse) == 40U, "字段偏移被冻结");
    static_assert(offsetof(ContactCold, Reserved) == 44U, "字段偏移被冻结");
    static_assert(Math::IsPodContract<ContactCold>(), "冷区接触必须可平凡复制且标准布局");
}  // namespace Cbl::Kernel::Contacts
