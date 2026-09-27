// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ComponentSchema.h
 * @brief 组件契约表：编号 → 名字、字节布局、属性、单位。
 *
 * 宿主 ECS 用这张表做映射与校验：Unity DOTS 的 IComponentData、Unreal Mass 的
 * FMassFragment、Godot 的自研组件都要满足同样的字节布局与可平凡复制要求。
 */

#pragma once

#include <cbl/ecs/ComponentId.h>
#include <cbl/input/InputSnapshot.h>
#include <cbl/state/CanonicalState.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Cbl::Kernel::Ecs
{
    /** 单个组件的契约。 */
    struct ComponentSchema
    {
        /** 组件编号。 */
        EComponentId Id{EComponentId::None};

        /** 组件名（与类型名一致，供宿主注册与调试使用）。 */
        const char* Name{""};

        /** 字节大小。 */
        std::uint32_t SizeBytes{0U};

        /** 对齐字节数。 */
        std::uint32_t AlignBytes{0U};

        /** 是否可平凡复制（快照、回放与整块搬运的前提）。 */
        bool bTriviallyCopyable{false};

        /** 是否标准布局（按字段序序列化的前提）。 */
        bool bStandardLayout{false};

        /** 是否可作为规范化序列化载荷（跨平台逐位一致）。 */
        bool bCanonicalSerializable{false};

        /** 量子或单位说明。 */
        const char* Unit{""};
    };

    /** 组件契约表；顺序与 EComponentId 一致。 */
    inline constexpr std::array<ComponentSchema, 2U> ComponentSchemas{{
        ComponentSchema{EComponentId::CanonicalState,
                        "CanonicalState",
                        static_cast<std::uint32_t>(sizeof(State::CanonicalState)),
                        static_cast<std::uint32_t>(alignof(State::CanonicalState)),
                        std::is_trivially_copyable_v<State::CanonicalState>,
                        std::is_standard_layout_v<State::CanonicalState>,
                        true,
                        "位置 1/4096 m，速率 1/65536 m/s，方向 Q0.15，角速度 1/65536 rad/s，质量 1 g"},
        ComponentSchema{EComponentId::InputSnapshot,
                        "InputSnapshot",
                        static_cast<std::uint32_t>(sizeof(Input::InputSnapshot)),
                        static_cast<std::uint32_t>(alignof(Input::InputSnapshot)),
                        std::is_trivially_copyable_v<Input::InputSnapshot>,
                        std::is_standard_layout_v<Input::InputSnapshot>,
                        true,
                        "归一化轴 [-1,1]，蓄力 [0,1]，按键位掩码"},
    }};

    /** 组件契约校验结果。 */
    enum class EComponentSchemaError : std::uint32_t
    {
        /** 通过。 */
        None = 0,

        /** 编号越界或为哨兵值。 */
        InvalidId = 1,

        /** 编号重复。 */
        DuplicateId = 2,

        /** 组件不可平凡复制。 */
        NotTriviallyCopyable = 3,

        /** 组件不是标准布局。 */
        NotStandardLayout = 4,

        /** 大小为 0。 */
        EmptyLayout = 5,
    };

    /** @return 按编号查找组件契约；不存在时返回空指针。 */
    [[nodiscard]] const ComponentSchema* FindComponentSchema(EComponentId InId) noexcept;

    /** @return 组件契约表是否自洽。 */
    [[nodiscard]] EComponentSchemaError ValidateComponentSchemas() noexcept;
}  // namespace Cbl::Kernel::Ecs
