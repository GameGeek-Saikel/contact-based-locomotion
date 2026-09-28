// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PodTraits.h
 * @brief 跨平台字节契约的编译期守卫：可平凡复制 + 标准布局。
 *
 * 可平凡复制是快照、回放与整块搬运的前提，标准布局是按字段序序列化的前提。
 */

#pragma once

#include <cstddef>
#include <type_traits>

namespace Cbl::Kernel::Math
{
    /** @brief 编译期守卫：@p T 必须同时可平凡复制且为标准布局。 */
    template<class T> [[nodiscard]] consteval bool IsPodContract() noexcept
    {
        static_assert(std::is_trivially_copyable_v<T>, "POD 契约：类型必须可平凡复制");
        static_assert(std::is_standard_layout_v<T>, "POD 契约：类型必须是标准布局");
        return true;
    }

    /** @brief 编译期守卫：@p T 的尺寸与对齐必须等于冻结值。 */
    template<class T, std::size_t Size, std::size_t Align> [[nodiscard]] consteval bool HasSizeAndAlign() noexcept
    {
        static_assert(sizeof(T) == Size, "尺寸契约：类型尺寸与冻结值不一致");
        static_assert(alignof(T) == Align, "对齐契约：类型对齐与冻结值不一致");
        return true;
    }
}  // namespace Cbl::Kernel::Math
