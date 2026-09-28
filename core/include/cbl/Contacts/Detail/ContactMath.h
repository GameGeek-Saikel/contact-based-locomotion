// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactMath.h
 * @brief 接触层内部共用的判定与算术：键序、夹取、Q0.15 归一化、摩擦解析、单向门控与稳定排序。
 *
 * **内部头文件**：只供 @c core/src 的实现使用，不进入公开契约；因此可以自由改签名而不影响宿主。
 * 放在这里的原因是这些判定原本在多个 .cpp 的匿名命名空间里各写一份，改一处漏一处。
 *
 * 本文件只依赖 @c Contacts/Types.h，不依赖 @c Support.h 或 @c Snapshot.h：后者反过来要包含本文件
 * （键序比较），互相包含会形成循环。
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include <cbl/Contacts/Types.h>
#include <cbl/Math/FixedMath.h>

namespace Cbl::Kernel::Contacts::Detail
{
    /**
     * @brief 键的全序：ProbeIndex 优先，其次 PrimitiveId。
     *
     * @param InLeft 左键。
     * @param InRight 右键。
     * @return 当 @p InLeft 严格排在 @p InRight 之前时返回 true。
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
     *
     * @param InLeft 左键。
     * @param InRight 右键。
     * @return 相等返回 true。
     */
    [[nodiscard]] constexpr bool ContactKeyEqual(const ContactKey& InLeft, const ContactKey& InRight) noexcept
    {
        return (InLeft.ProbeIndex == InRight.ProbeIndex) && (InLeft.PrimitiveId == InRight.PrimitiveId);
    }

    /**
     * @brief 键是否出现在一段热区接触里。
     *
     * @param InHot 热区接触数组首地址；可为空（此时 @p InCount 必须为 0）。
     * @param InCount 参与比较的条数。
     * @param InKey 待查找的键。
     * @return 出现返回 true。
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
     *
     * @param InCold 冷区接触。
     * @param InFlag 待检查的标志位。
     * @return 置位返回 true。
     */
    [[nodiscard]] constexpr bool HasSurfaceFlag(const ContactCold& InCold, ESurfaceFlag InFlag) noexcept
    {
        return (InCold.Flags & static_cast<std::uint16_t>(InFlag)) != 0U;
    }

    /**
     * @brief 把 64 位中间量夹到 32 位区间（饱和，不回绕）。
     *
     * @param InValue 待夹取的量。
     * @return 落在 [INT32_MIN, INT32_MAX] 内的结果。
     */
    [[nodiscard]] constexpr std::int32_t ClampToInt32(std::int64_t InValue) noexcept
    {
        constexpr std::int64_t lowest{-2147483647LL - 1LL};
        constexpr std::int64_t highest{2147483647LL};
        return static_cast<std::int32_t>(std::clamp(InValue, lowest, highest));
    }

    /**
     * @brief 把 Q0.15 向量归一化为单位方向（整数平方根 + 舍入乘除，全程无浮点）。
     *
     * 用 @c x * 2^15 / floor(|v|) 而不是先算 @c |v|^2 << 30：后者的中间量在大矢量上会超出
     * uint64，前者对任意量级都闭合，代价只是分母向下取整带来至多一个量子的偏差。
     *
     * @param InX 输入向量 X。
     * @param InY 输入向量 Y。
     * @param InZ 输入向量 Z。
     * @param OutX 单位向量 X；退化时不写入。
     * @param OutY 单位向量 Y；退化时不写入。
     * @param OutZ 单位向量 Z；退化时不写入。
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
     * @param InTable 材质摩擦表首地址；可为空。
     * @param InCount 表内条目数。
     * @param InMaterial 材质索引。
     * @param InIdentityFlag 表缺失 / 越界时要置的诊断位。
     * @param InOutFlags 诊断位累加器。
     * @return Q0.15 摩擦系数。
     */
    [[nodiscard]] inline std::uint16_t ResolveMaterialFriction(const std::uint16_t* InTable,
                                                               std::uint32_t InCount,
                                                               std::uint8_t InMaterial,
                                                               std::uint32_t InIdentityFlag,
                                                               std::uint32_t& InOutFlags) noexcept
    {
        constexpr std::uint16_t identity{32767U};
        if ((InTable == nullptr) || (InCount == 0U) || (static_cast<std::uint32_t>(InMaterial) >= InCount))
        {
            InOutFlags |= InIdentityFlag;
            return identity;
        }
        const std::uint16_t raw{InTable[InMaterial]};
        return raw > identity ? identity : raw;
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
    enum class EOneWayGate : std::uint8_t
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
     *
     * @param InHot 热区接触（提供法线）。
     * @param InCold 冷区接触（提供 @c OneWay 标志与表面速度）。
     * @param InVelocity 角色速度与「是否提供」标志。
     * @return 门控结论。
     */
    [[nodiscard]] inline EOneWayGate EvaluateOneWayGate(const ContactHot& InHot,
                                                        const ContactCold& InCold,
                                                        const OneWayGateInput& InVelocity) noexcept
    {
        if (!HasSurfaceFlag(InCold, ESurfaceFlag::OneWay))
        {
            return EOneWayGate::Open;
        }
        if (InVelocity.HasVelocity == 0U)
        {
            return EOneWayGate::MissingActorVelocity;
        }
        const std::int64_t relativeX{static_cast<std::int64_t>(InVelocity.VelocityX) - InCold.SurfaceVelocityX};
        const std::int64_t relativeY{static_cast<std::int64_t>(InVelocity.VelocityY) - InCold.SurfaceVelocityY};
        const std::int64_t relativeZ{static_cast<std::int64_t>(InVelocity.VelocityZ) - InCold.SurfaceVelocityZ};
        const std::int64_t approach{(relativeX * InHot.NormalX) + (relativeY * InHot.NormalY) +
                                    (relativeZ * InHot.NormalZ)};
        return approach >= 0 ? EOneWayGate::Gated : EOneWayGate::Open;
    }

    /**
     * @brief 用显式谓词做的稳定插入排序：无分配、无递归、就地、O(n²)。
     *
     * **刻意不用 @c std::sort**：它不稳定，无法表达各调用点的显式全序——本内核到处依赖
     * 「同键元素保持原有相对次序」这一性质（例如同深度接触按 @ref ContactKey 升序、同优先级
     * 授权按规范字节序升序）。插入排序天然稳定，只移动谓词判定为「必须排在前面」的元素，
     * 因此调用点原有的确定性保证被原样保留。
     *
     * @tparam T 元素类型；必须可平凡复制（内核的排序对象都是 POD）。
     * @tparam TBefore 谓词类型。
     * @param InOutValues 待排序数组首地址；可为空（此时 @p InCount 必须为 0）。
     * @param InCount 元素数量。
     * @param InBefore 谓词：@c InBefore(a, b) 为 true 表示 a 必须排在 b 之前，且必须是严格弱序。
     */
    template<class T, class TBefore>
    inline void InsertionSort(T* InOutValues, std::size_t InCount, TBefore InBefore) noexcept
    {
        for (std::size_t index = 1U; index < InCount; ++index)
        {
            const T value{InOutValues[index]};
            std::size_t slot{index};
            while ((slot > 0U) && InBefore(value, InOutValues[slot - 1U]))
            {
                InOutValues[slot] = InOutValues[slot - 1U];
                --slot;
            }
            InOutValues[slot] = value;
        }
    }
}  // namespace Cbl::Kernel::Contacts::Detail
