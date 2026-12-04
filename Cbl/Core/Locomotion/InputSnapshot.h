// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputSnapshot.h
 * @brief 每 tick 一个不可变的量化输入快照。
 *
 * 8 字节定长，便于直接写入回放文件与网络报文。
 */

#pragma once

#include <cstdint>

#include <Cbl/Math/Detail/PodTraits.h>
#include <type_traits>

namespace Cbl::Kernel::Locomotion
{
    struct InputSnapshot
    {
        /** 量化为 [-127, 127]，对应 [-1, 1]。 */
        std::int8_t MoveX{0};

        /** 量化为 [-127, 127]，对应 [-1, 1]。 */
        std::int8_t MoveY{0};

        /** 视角偏航增量，量化单位由宿主定义。 */
        std::int16_t LookYaw{0};

        /** 显式保留字节：移动保持由 @ref MotionIntent::MovementHeld 承载。 */
        std::uint8_t Reserved0{0};

        /** 把 Buttons 顶到 2 字节对齐位置，同时保证 8 字节定长。 */
        std::uint8_t Reserved1{0};

        std::uint16_t Buttons{0};
    };

    static_assert(Math::HasSizeAndAlign<InputSnapshot, 8U, 2U>(),
                  "输入快照必须是 8 字节，方便回放与报文，按 int16 对齐");
    static_assert(Math::IsPodContract<InputSnapshot>(), "输入快照必须可平凡复制且标准布局");
}  // namespace Cbl::Kernel::Locomotion
