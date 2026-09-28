// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file PodTraits.h
 * @brief 跨平台字节契约的编译期守卫：可平凡复制 + 标准布局。
 *
 * 内核里每个对外结构体都要同时满足这两条：可平凡复制是快照、回放与整块搬运的前提，标准布局是
 * 按字段序序列化的前提。两条断言原本在每个结构体后面各写一遍（约 30 处），漏写一条不会有任何
 * 提示；收敛成一个 @c consteval 守卫后，「这两条一起检查」本身无法被漏掉。
 *
 * 本文件不依赖任何内核类型，可以被任意模块包含。
 */

#pragma once

#include <cstddef>
#include <type_traits>

namespace Cbl::Kernel::Math
{
    /**
     * @brief 编译期断言 @p T 同时满足可平凡复制与标准布局。
     *
     * @tparam T 待检查的类型。
     * @return 恒为 true；失败时由内部 @c static_assert 在编译期报错。
     * @note 断言本身没有放宽：两条判据与逐条写 @c static_assert 完全相同，只是不再各写一行。
     */
    template<class T> [[nodiscard]] consteval bool IsPodContract() noexcept
    {
        static_assert(std::is_trivially_copyable_v<T>, "POD 契约：类型必须可平凡复制");
        static_assert(std::is_standard_layout_v<T>, "POD 契约：类型必须是标准布局");
        return true;
    }

    /**
     * @brief 编译期断言 @p T 的尺寸与对齐恰好是冻结值。
     *
     * @tparam T 待检查的类型。
     * @tparam Size 冻结的字节数。
     * @tparam Align 冻结的对齐字节数。
     * @return 恒为 true；不一致时由内部 @c static_assert 在编译期报错。
     */
    template<class T, std::size_t Size, std::size_t Align> [[nodiscard]] consteval bool HasSizeAndAlign() noexcept
    {
        static_assert(sizeof(T) == Size, "尺寸契约：类型尺寸与冻结值不一致");
        static_assert(alignof(T) == Align, "对齐契约：类型对齐与冻结值不一致");
        return true;
    }
}  // namespace Cbl::Kernel::Math
