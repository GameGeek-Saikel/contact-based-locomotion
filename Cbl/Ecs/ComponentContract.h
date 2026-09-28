// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ComponentContract.h
 * @brief 组件契约：编号、访问位掩码与契约表（编号 → 名字、字节布局、属性、单位）。
 *
 * 内核不实现 ECS：实体、原型、查询与调度都由各引擎自己的 ECS 实现。这里只定义
 * **跨引擎稳定的契约**：组件编号、字节布局、系统访问集合。
 *
 * 编号只能追加，不能改写或重排：编号是回放文件与宿主映射表的版本依据。编号与契约表
 * 必须同步增长——只加编号不加条目，校验函数会静默放行一个没有布局声明的组件（下面的
 * @c static_assert 把这条约束钉在编译期）。
 *
 * 宿主 ECS 用这张表做映射与校验：Unity DOTS 的 IComponentData、Unreal Mass 的
 * FMassFragment、Godot 的自研组件都要满足同样的字节布局与可平凡复制要求。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <Cbl/Core/Locomotion/Input.h>
#include <Cbl/Core/Physics/CanonicalState.h>

namespace Cbl::Kernel::Ecs
{
    /** 内核组件编号。 */
    enum class EComponentId : std::uint16_t
    {
        /** 空值。 */
        None = 0,

        /** 规范化位移状态（<Cbl/Core/Physics/CanonicalState.h>）。 */
        CanonicalState = 1,

        /** 量化输入快照（<Cbl/Core/Locomotion/Input.h>）。 */
        InputSnapshot = 2,

        /** 哨兵：合法编号必须小于它。 */
        Count = 3,
    };

    /** 组件访问位掩码类型。 */
    using TAccessMask = std::uint64_t;

    /** 访问掩码的位宽；组件编号必须落在它之内，否则无法表达访问集合。 */
    inline constexpr std::uint16_t AccessMaskBits{64U};

    static_assert(static_cast<std::uint16_t>(EComponentId::Count) <= AccessMaskBits,
                  "组件编号数超过访问掩码位宽：新增编号前必须先加宽 TAccessMask");

    /**
     * @brief 取组件编号对应的访问位。
     *
     * @param InComponent 组件编号。
     * @return 该编号对应的位；编号越出掩码宽度时返回 0（移动这么多位是未定义行为）。
     */
    [[nodiscard]] constexpr TAccessMask ToAccessBit(EComponentId InComponent) noexcept
    {
        const auto index{static_cast<std::uint16_t>(InComponent)};
        if (index >= AccessMaskBits)
        {
            return 0U;
        }
        return static_cast<TAccessMask>(1) << index;
    }

    /** @return 两个访问掩码的并集。 */
    [[nodiscard]] constexpr TAccessMask CombineAccess(TAccessMask InLhs, TAccessMask InRhs) noexcept
    {
        return InLhs | InRhs;
    }

    /** 单个组件的契约。 */
    struct ComponentSchema
    {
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
                        static_cast<std::uint32_t>(sizeof(Physics::CanonicalState)),
                        static_cast<std::uint32_t>(alignof(Physics::CanonicalState)),
                        std::is_trivially_copyable_v<Physics::CanonicalState>,
                        std::is_standard_layout_v<Physics::CanonicalState>,
                        true,
                        "位置 1/4096 m，速率 1/65536 m/s，方向 Q0.15，角速度 1/65536 rad/s，质量 1 g"},
        ComponentSchema{EComponentId::InputSnapshot,
                        "InputSnapshot",
                        static_cast<std::uint32_t>(sizeof(Locomotion::InputSnapshot)),
                        static_cast<std::uint32_t>(alignof(Locomotion::InputSnapshot)),
                        std::is_trivially_copyable_v<Locomotion::InputSnapshot>,
                        std::is_standard_layout_v<Locomotion::InputSnapshot>,
                        true,
                        "归一化轴 [-1,1]，蓄力 [0,1]，按键位掩码"},
    }};

    /**
     * @note 契约表必须覆盖每一个非 None 的编号：只加编号不加条目，校验函数会静默放行一个
     *       没有布局声明的组件。None 是空值、Count 是哨兵，因此条目数应为 Count − 1。
     */
    static_assert(ComponentSchemas.size() == static_cast<std::size_t>(EComponentId::Count) - 1U,
                  "组件契约表必须为每个非 None 的组件编号登记一条");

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

    /**
     * @brief 按编号查找组件契约。
     *
     * @param InId 组件编号。
     * @return 组件契约；不存在（含 0 与哨兵）时返回空指针。
     */
    [[nodiscard]] const ComponentSchema* FindComponentSchema(EComponentId InId) noexcept;

    /** @return 组件契约表是否自洽。 */
    [[nodiscard]] EComponentSchemaError ValidateComponentSchemas() noexcept;
}  // namespace Cbl::Kernel::Ecs
