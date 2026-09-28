// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file BitEquality.h
 * @brief 逐位相等的公共判据：封装 @c memcmp 的整块字节比较语义。
 */

#pragma once

#include <cstring>

namespace Cbl::Tests
{
    /**
     * @brief 两个同类型对象是否逐位相同（比较全部字节，含对齐空洞）。
     *
     * 前置条件：空洞字节也必须被写过（测试统一「先 @c {} 初始化、再逐字段赋值」），
     * 否则内容相同的两个对象会因空洞里的垃圾比较不等。
     */
    template<typename T> [[nodiscard]] inline bool AreBitIdentical(const T& InLeft, const T& InRight) noexcept
    {
        static_assert(sizeof(T) > 0U, "空类型没有可比较的字节");
        return std::memcmp(&InLeft, &InRight, sizeof(T)) == 0;
    }
}  // namespace Cbl::Tests
