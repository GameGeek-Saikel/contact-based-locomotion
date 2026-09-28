// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file StateHash.h
 * @brief 规范化状态的稳定序列化与哈希。
 *
 * 序列化按**显式字段序 + 小端**写出 48 字节，不依赖结构体内存布局与主机字节序；
 * 因此同一状态在任何平台上得到同一字节序列，同一哈希（XXH64）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include <Cbl/Core/Physics/CanonicalState.h>

namespace Cbl::Kernel::Replay
{
    /** 规范化状态的序列化字节数。 */
    inline constexpr std::size_t StateSerializedSize{48U};

    /**
     * @note 序列化按字段逐一写出，因此它的字节数必须与状态的内存尺寸相等；
     *       这条断言把两个各自独立的常量绑在一起，布局改动而序列化没跟上会直接编译失败。
     */
    static_assert(StateSerializedSize == sizeof(Physics::CanonicalState),
                  "序列化字节数必须等于规范化状态的尺寸，否则会静默漏字段");

    /**
     * @brief 把规范化状态按显式字段序写成小端字节。
     *
     * @param InState 规范化状态。
     * @param OutBytes 输出缓冲区；所有权归调用方，容量由 InCapacity 给出（至少 StateSerializedSize 字节）。
     * @param InCapacity 输出缓冲区容量，必须不小于 StateSerializedSize。
     * @return 容量足够时返回 true。
     */
    [[nodiscard]] bool SerializeState(const Physics::CanonicalState& InState,
                                      std::uint8_t* OutBytes,
                                      std::size_t InCapacity) noexcept;

    /**
     * @brief 计算规范化状态的稳定哈希。
     *
     * @param InState 规范化状态。
     * @param InSeed 折叠种子：传上一帧哈希可把整段序列折叠成一个值；独立比较快照时传 0。
     * @return 64 位哈希。
     */
    [[nodiscard]] std::uint64_t HashState(const Physics::CanonicalState& InState, std::uint64_t InSeed) noexcept;
}  // namespace Cbl::Kernel::Replay
