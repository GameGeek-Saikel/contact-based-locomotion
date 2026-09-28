// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateHash.h
 * @brief 规范化状态的稳定序列化与哈希。
 *
 * 按显式字段序 + 小端写出：不依赖结构体内存布局与主机字节序，跨平台字节序列与哈希一致。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>

namespace Cbl::Kernel::Replay
{
    inline constexpr std::size_t StateSerializedSize{48U};

    /**
     * @note 把两个各自独立的常量绑在一起：布局改动而序列化没跟上会直接编译失败。
     */
    static_assert(StateSerializedSize == sizeof(Physics::CanonicalState),
                  "序列化字节数必须等于规范化状态的尺寸，否则会静默漏字段");

    /**
     * @param InCapacity 必须不小于 @ref StateSerializedSize；容量不足或 @p OutBytes 为空时返回 false。
     */
    [[nodiscard]] bool SerializeState(const Physics::CanonicalState& InState,
                                      std::uint8_t* OutBytes,
                                      std::size_t InCapacity) noexcept;

    /**
     * @param InSeed 折叠种子：传上一帧哈希可把整段序列折叠成一个值；独立比较快照时传 0。
     */
    [[nodiscard]] std::uint64_t HashState(const Physics::CanonicalState& InState, std::uint64_t InSeed) noexcept;
}  // namespace Cbl::Kernel::Replay
