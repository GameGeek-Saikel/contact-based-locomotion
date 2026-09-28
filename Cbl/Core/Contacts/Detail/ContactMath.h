// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactMath.h
 * @brief 接触层内部共用的判定与算术。
 *
 * 只依赖 @c Types.h：@c Support.h 与 @c Snapshot.h 反过来要包含本文件做键序比较，反向包含会成环。
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include <Cbl/Core/Contacts/Types.h>
#include <Cbl/Math/Detail/Algorithm.h>
#include <Cbl/Math/FixedMath.h>

namespace Cbl::Kernel::Contacts::Detail
{
    /**
     * @brief 键的全序：ProbeIndex 优先，其次 PrimitiveId。
     */
    [[nodiscard]] constexpr bool ContactKeyBefore(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        if (InLeft.ProbeIndex != InRight.ProbeIndex)
        {
            return InLeft.ProbeIndex < InRight.ProbeIndex;
        }
        return InLeft.PrimitiveId < InRight.PrimitiveId;
    }

    /**
     * @brief 两个键是否指同一条接触。
     */
    [[nodiscard]] constexpr bool ContactKeyEqual(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        return (InLeft.ProbeIndex == InRight.ProbeIndex) && (InLeft.PrimitiveId == InRight.PrimitiveId);
    }

    /**
     * @brief 键是否出现在一段热区接触里。
     *
     * @param InHot 热区接触数组首地址；可为空（此时 @p InCount 必须为 0）。
     */
    [[nodiscard]] constexpr bool KeyPresentIn(const ContactHot* InHot,
                                              std::uint32_t InCount,
                                              const ContactKey& InKey) noexcept
    {
        for (std::uint32_t index = 0U; index < InCount; ++index)
        {
            if (ContactKeyEqual(InHot[index].Key, InKey))
            {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief 冷区接触是否带某一表面标志位。
     */
    [[nodiscard]] constexpr bool HasSurfaceFlag(const ContactCold& InCold, SurfaceFlag InFlag) noexcept
    {
        return (InCold.Flags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /**
     * @brief 把 Q0.15 向量归一化为单位方向（整数平方根 + 舍入乘除，全程无浮点）。
     *
     * 用 @c x * 2^15 / floor(|v|) 而不是先算 @c |v|^2 << 30：后者的中间量在大矢量上会超出
     * uint64，前者对任意量级都闭合，代价只是分母向下取整带来至多一个量子的偏差。
     *
     * @return 非退化时为 true；零向量返回 false 且不写输出。
     * @note 分量先钳到 ±2^31 再取绝对值平方：直接平方带符号 64 位量在 |分量| > 2^31 时溢出
     *       （有符号溢出是未定义行为）。真实调用点的分量都不超过 2^20，钳制不改变既有结果。
     */
    [[nodiscard]] inline bool NormalizeUnitQ15(std::int64_t InX,
                                               std::int64_t InY,
                                               std::int64_t InZ,
                                               std::int64_t& OutX,
                                               std::int64_t& OutY,
                                               std::int64_t& OutZ) noexcept
    {
        constexpr std::int64_t componentLimit{1LL << 31};
        const std::int64_t x{std::clamp(InX, -componentLimit, componentLimit)};
        const std::int64_t y{std::clamp(InY, -componentLimit, componentLimit)};
        const std::int64_t z{std::clamp(InZ, -componentLimit, componentLimit)};

        const std::uint64_t ax{Cbl::Kernel::Math::Magnitude(x)};
        const std::uint64_t ay{Cbl::Kernel::Math::Magnitude(y)};
        const std::uint64_t az{Cbl::Kernel::Math::Magnitude(z)};
        const std::uint64_t lengthSquared{(ax * ax) + (ay * ay) + (az * az)};
        if (lengthSquared == 0U)
        {
            return false;
        }
        const std::uint64_t magnitude{Cbl::Kernel::Math::IntegerSqrt(lengthSquared)};
        if (magnitude == 0U)
        {
            return false;
        }
        const std::int64_t divisor{static_cast<std::int64_t>(magnitude)};
        OutX = Cbl::Kernel::Math::MulDivRound(x, Cbl::Kernel::Math::DirectionUnitRaw, divisor);
        OutY = Cbl::Kernel::Math::MulDivRound(y, Cbl::Kernel::Math::DirectionUnitRaw, divisor);
        OutZ = Cbl::Kernel::Math::MulDivRound(z, Cbl::Kernel::Math::DirectionUnitRaw, divisor);
        return true;
    }

    /**
     * @brief 解析一条接触的 Q0.15 摩擦系数。
     *
     * 表缺失、表为空或材质索引越界时取中性占位 1.0 并置诊断位；表内取值超过中性占位时也钳到它
     * （Q0.15 表示不了 1.0 以上的摩擦）。
     *
     * @param InIdentityFlag 表缺失 / 越界时要置的诊断位。
     * @param InOutFlags 诊断位累加器。
     */
    [[nodiscard]] inline std::uint16_t ResolveMaterialFriction(const std::uint16_t* InTable,
                                                               std::uint32_t InCount,
                                                               std::uint8_t InMaterial,
                                                               std::uint32_t InIdentityFlag,
                                                               std::uint32_t& InOutFlags) noexcept
    {
        if ((InTable == nullptr) || (InCount == 0U) || (static_cast<std::uint32_t>(InMaterial) >= InCount))
        {
            InOutFlags |= InIdentityFlag;
            return IdentityFrictionRaw;
        }
        const std::uint16_t raw{InTable[InMaterial]};
        return raw > IdentityFrictionRaw ? IdentityFrictionRaw : raw;
    }

    /** OneWay 相对速度门控所需的角色速度；从 @c SupportContext 取，用来避免本文件依赖 Support.h。 */
    struct OneWayGateInput
    {
        /** 角色速度 X，1/2^16 m/s。 */
        std::int32_t VelocityX{0};

        /** 角色速度 Y，1/2^16 m/s。 */
        std::int32_t VelocityY{0};

        /** 角色速度 Z，1/2^16 m/s。 */
        std::int32_t VelocityZ{0};

        /** 是否提供了角色速度；为 0 时门控保守剔除。 */
        std::uint8_t HasVelocity{0U};
    };

    /** 单向门控结论；调用方各自映射到自己的标志位枚举。 */
    enum class OneWayGate : std::uint8_t
    {
        /** 接触生效：非 @c OneWay，或相对速度正在接近接触面。 */
        Open = 0U,

        /** 放行：相对速度沿法线的分量 ≥ 0（远离 / 平行），接触不参与支撑。 */
        Gated = 1U,

        /** 存在 @c OneWay 接触但未提供角色速度，保守剔除。 */
        MissingActorVelocity = 2U,
    };

    /**
     * @brief 判定一条接触是否通过 @c OneWay 相对速度门控。
     *
     * 不要用 @c dot(SurfaceVelocity, n) ≤ 0 近似：它会把「角色自己撞上去」误判为放行。
     */
    [[nodiscard]] inline OneWayGate EvaluateOneWayGate(const ContactHot& InHot,
                                                       const ContactCold& InCold,
                                                       const OneWayGateInput& InVelocity) noexcept
    {
        if (!HasSurfaceFlag(InCold, SurfaceFlag::OneWay))
        {
            return OneWayGate::Open;
        }
        if (InVelocity.HasVelocity == 0U)
        {
            return OneWayGate::MissingActorVelocity;
        }
        const std::int64_t relativeX{static_cast<std::int64_t>(InVelocity.VelocityX) - InCold.SurfaceVelocityX};
        const std::int64_t relativeY{static_cast<std::int64_t>(InVelocity.VelocityY) - InCold.SurfaceVelocityY};
        const std::int64_t relativeZ{static_cast<std::int64_t>(InVelocity.VelocityZ) - InCold.SurfaceVelocityZ};
        const std::int64_t approach{(relativeX * InHot.NormalX) + (relativeY * InHot.NormalY) +
                                    (relativeZ * InHot.NormalZ)};
        return approach >= 0 ? OneWayGate::Gated : OneWayGate::Open;
    }

}  // namespace Cbl::Kernel::Contacts::Detail
