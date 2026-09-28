// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CanonicalState.h
 * @brief 规范化位移状态：内核唯一的位移真值来源（规范 §6.2）。
 *
 * 字段全部是定标整数，量子取自规范附录 A。速率与方向分开存储（v = speed × dir），
 * 这样方向可以被量化、重归一化与单独插值，而速率保留全域分辨率。
 *
 * 布局被 static_assert 冻结：48 字节、8 字节对齐、无隐式填充、可平凡复制。
 * 交换与快照仍走显式字段序（见 ReplayLog），不依赖结构体内存布局。
 *
 * @note 该类型是纯数据（struct、无不变量），按手册 §2.4.5 允许公开成员；
 *       变更只能经由 state/StateOps.h 的值语义函数。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <cbl/Math/Scalars.h>
#include <cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Physics
{
    /** 规范化位移状态。 */
    struct CanonicalState
    {
        /** 位置 X，量子 1/4096 m。 */
        Math::PositionScalar PositionX{};

        /** 位置 Y，量子 1/4096 m。 */
        Math::PositionScalar PositionY{};

        /** 位置 Z，量子 1/4096 m。 */
        Math::PositionScalar PositionZ{};

        /** 速率，量子 1/65536 m/s；恒为非负。 */
        Math::SpeedScalar Speed{};

        /** 角速度，量子 1/65536 rad/s。 */
        Math::YawRateScalar YawRate{};

        /** 质量，量子 1 g。 */
        Math::MassScalar MassGram{};

        /** 预留标志位（接触标志、状态标签等；本轮恒为 0）。 */
        std::uint32_t Flags{0};

        /** 方向 X，Q0.15。 */
        Math::DirectionAxisScalar DirectionX{};

        /** 方向 Y，Q0.15。 */
        Math::DirectionAxisScalar DirectionY{};

        /** 方向 Z，Q0.15。 */
        Math::DirectionAxisScalar DirectionZ{};

        /** 显式保留字段：避免隐式尾填充，保证 48 字节布局可被静态检查。 */
        std::int16_t Reserved{0};
    };

    static_assert(Math::HasSizeAndAlign<CanonicalState, 48U, 8U>(),
                  "规范化状态必须是 48 字节，以便固定长度的快照与报文，必须 8 字节对齐，才能整块搬运");
    static_assert(Math::IsPodContract<CanonicalState>(), "规范化状态必须可平凡复制且标准布局，才能按字段序序列化");
    static_assert(std::is_trivially_destructible_v<CanonicalState>, "规范化状态必须可平凡析构");
    static_assert(offsetof(CanonicalState, Speed) == 24U, "字段偏移被冻结");
    static_assert(offsetof(CanonicalState, DirectionX) == 40U, "字段偏移被冻结");
}  // namespace Cbl::Kernel::Physics
