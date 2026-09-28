// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file HashBytes.h
 * @brief 字节序列的稳定哈希（xxHash XXH64）。
 *
 * 不以 @c std::hash 为准：其算法与结果随标准库实现与版本变化，跨平台不保证一致。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Replay
{
    /**
     * @param InData 数据首地址；InSize 为零时允许为空指针。
     * @pre InData 自首地址起至少 InSize 字节可读。
     * @note 同一输入在任何平台产出同一位模式。
     */
    [[nodiscard]] std::uint64_t HashBytes(const void* InData, std::size_t InSize, std::uint64_t InSeed) noexcept;
}  // namespace Cbl::Kernel::Replay
