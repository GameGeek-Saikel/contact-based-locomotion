// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file BitEquality.h
 * @brief 逐位相等的公共判据：封装 @c memcmp 的「整块字节比较」语义。
 *
 * 仓库里「同一内容 ⇒ 逐位相同的字节」是契约（N10 可回放、M1 接触日志、黄金哈希），
 * 因此大量用例要比整块字节而不是逐字段。若每个测试文件各写一遍包装，比较口径就会漂移
 * （有的只比已用范围、有的比整个对象），断言强度随之不同。
 */

#pragma once

#include <cstring>

namespace Cbl::Tests
{
    /**
     * @brief 两个同类型对象是否逐位相同。
     *
     * 不变式：比较覆盖对象的**全部字节**，包含显式保留字段与编译器插入的对齐空洞。
     * 前置条件：两个对象的空洞字节都被写过（测试里统一「先 @c {} 初始化、再逐字段赋值」），
     * 否则空洞里的垃圾会让两个内容相同的对象比较不等——这正是 @c PodPaddingTest 要拦的形态。
     *
     * @tparam T 可平凡复制的类型。
     * @param InLeft 左操作数。
     * @param InRight 右操作数。
     * @return 两者字节完全相同则为 @c true。
     */
    template<typename T> [[nodiscard]] inline bool AreBitIdentical(const T& InLeft, const T& InRight) noexcept
    {
        static_assert(sizeof(T) > 0U, "空类型没有可比较的字节");
        return std::memcmp(&InLeft, &InRight, sizeof(T)) == 0;
    }
}  // namespace Cbl::Tests
