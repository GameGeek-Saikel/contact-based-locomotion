// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ComponentId.h
 * @brief 组件标识与访问位掩码。
 *
 * 内核不实现 ECS：实体、原型、查询与调度都由各引擎自己的 ECS 实现。这里只定义
 * **跨引擎稳定的契约**：组件编号、字节布局、系统访问集合。
 *
 * 编号只能追加，不能改写或重排：编号是回放文件与宿主映射表的版本依据。
 */

#pragma once

#include <cstdint>

namespace Cbl::Kernel::Ecs
{
    /** 内核组件编号。 */
    enum class EComponentId : std::uint16_t
    {
        /** 空值。 */
        None = 0,

        /** 规范化位移状态（state/CanonicalState.h）。 */
        CanonicalState = 1,

        /** 量化输入快照（input/InputSnapshot.h）。 */
        InputSnapshot = 2,

        /** 哨兵：合法编号必须小于它。 */
        Count = 3,
    };

    /** 组件访问位掩码类型。 */
    using TAccessMask = std::uint64_t;

    /** @return 组件编号对应的位。 */
    [[nodiscard]] constexpr TAccessMask ToAccessBit(EComponentId InComponent) noexcept
    {
        return static_cast<TAccessMask>(1) << static_cast<std::uint16_t>(InComponent);
    }

    /** @return 两个访问掩码的并集。 */
    [[nodiscard]] constexpr TAccessMask CombineAccess(TAccessMask InLhs, TAccessMask InRhs) noexcept
    {
        return InLhs | InRhs;
    }
}  // namespace Cbl::Kernel::Ecs
