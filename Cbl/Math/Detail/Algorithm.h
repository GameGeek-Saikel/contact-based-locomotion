// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Algorithm.h
 * @brief 内核通用的小算法：稳定插入排序、整数饱和与方向分量夹取。
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include <Cbl/Math/Quanta.h>

namespace Cbl::Kernel::Math::Detail
{
    /** @brief 64 位到 32 位的饱和夹取，不回绕。 */
    [[nodiscard]] constexpr std::int32_t ClampToInt32(std::int64_t InValue) noexcept
    {
        constexpr std::int64_t lowest{-2147483647LL - 1LL};
        constexpr std::int64_t highest{2147483647LL};
        return static_cast<std::int32_t>(std::clamp(InValue, lowest, highest));
    }

    /** @brief 夹到 Q0.15 的合法区间 [@ref DirectionMinRaw, @ref DirectionMaxRaw]。 */
    [[nodiscard]] constexpr std::int16_t ClampDirectionRaw(std::int64_t InValue) noexcept
    {
        return static_cast<std::int16_t>(std::clamp(InValue, DirectionMinRaw, DirectionMaxRaw));
    }

    /**
     * @brief 按显式谓词就地稳定排序；无分配、无递归。
     *
     * 刻意不用 @c std::sort：它不稳定，无法表达调用点的显式全序，而内核多处依赖「同键元素保持原有相对次序」。
     *
     * @param InOutValues 待排序数组首地址；可为空（此时 @p InCount 必须为 0）。
     * @param InBefore @c InBefore(a, b) 为 true 表示 a 必须排在 b 之前，且必须是严格弱序。
     */
    template<class T, class Before>
    inline void InsertionSort(T* InOutValues, std::size_t InCount, Before InBefore) noexcept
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
}  // namespace Cbl::Kernel::Math::Detail
