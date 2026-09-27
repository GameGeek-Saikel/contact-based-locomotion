// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file InputSnapshot.h
 * @brief 每 tick 一个不可变的量化输入快照（规范 §11.7）。
 *
 * 快照在归并阶段生成后不再改变，供求解器与回放读取。8 字节定长布局，方便直接
 * 写入回放文件与网络报文；显式保留字段避免隐式填充。
 */

#pragma once

#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Input
{
    /** 量化输入快照。 */
    struct InputSnapshot
    {
        /** 移动轴 X，量化为 [-127, 127]，对应 [-1, 1]。 */
        std::int8_t MoveX{0};

        /** 移动轴 Y，量化为 [-127, 127]，对应 [-1, 1]。 */
        std::int8_t MoveY{0};

        /** 视角偏航增量，量化单位由宿主定义（规范 §11.7 为 int16）。 */
        std::int16_t LookYaw{0};

        /** 蓄力量，0–255 映射到 [0, 1]。 */
        std::uint8_t Charge{0};

        /** 显式保留字段：把 Buttons 顶到 2 字节对齐位置，同时保证 8 字节定长。 */
        std::uint8_t Reserved{0};

        /** 按键位掩码。 */
        std::uint16_t Buttons{0};
    };

    static_assert(sizeof(InputSnapshot) == 8U, "输入快照必须是 8 字节，方便回放与报文");
    static_assert(alignof(InputSnapshot) == 2U, "输入快照按 int16 对齐");
    static_assert(std::is_trivially_copyable_v<InputSnapshot>, "输入快照必须可平凡复制");
    static_assert(std::is_standard_layout_v<InputSnapshot>, "输入快照必须是标准布局");
}  // namespace Cbl::Kernel::Input
