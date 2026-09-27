// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemTable.h
 * @brief 系统契约表与校验。
 *
 * 表是宿主接线的唯一依据：按 (Stage, OrderKey) 排序后执行，结果与注册顺序无关。
 * 表内同阶段 OrderKey 唯一；读写集合冲突需宿主校验（内核不拒绝）。
 */

#pragma once

#include <cbl/ecs/SystemDescriptor.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace Cbl::Kernel::Ecs
{
    /** 系统契约表；顺序只用于阅读，执行顺序由 (Stage, OrderKey) 决定。 */
    inline constexpr std::array<SystemDescriptor, 4U> SystemTable{{
        SystemDescriptor{ESystemId::MergeInputSnapshot,
                         "MergeInputSnapshot",
                         EStage::Input,
                         10U,
                         0U,
                         ToAccessBit(EComponentId::InputSnapshot),
                         true},
        SystemDescriptor{ESystemId::ProjectEnergyBudget,
                         "ProjectEnergyBudget",
                         EStage::Impulse,
                         10U,
                         ToAccessBit(EComponentId::CanonicalState),
                         0U,
                         true},
        SystemDescriptor{
            ESystemId::IntegrateMomentum,
            "IntegrateMomentum",
            EStage::Impulse,
            20U,
            CombineAccess(ToAccessBit(EComponentId::CanonicalState), ToAccessBit(EComponentId::InputSnapshot)),
            ToAccessBit(EComponentId::CanonicalState),
            true},
        SystemDescriptor{ESystemId::RelockQuantizedState,
                         "RelockQuantizedState",
                         EStage::Impulse,
                         30U,
                         ToAccessBit(EComponentId::CanonicalState),
                         ToAccessBit(EComponentId::CanonicalState),
                         true},
    }};

    /** 系统契约表校验结果。 */
    enum class ESystemTableError : std::uint32_t
    {
        /** 通过。 */
        None = 0,

        /** 同一阶段内出现重复的顺序键。 */
        DuplicateOrderKey = 1,

        /** 系统编号越界。 */
        InvalidId = 2,

        /** 阶段越界。 */
        InvalidStage = 3,

        /** 访问掩码引用了不存在的组件。 */
        UnknownComponent = 4,

        /** 系统未标记为确定性。 */
        NonDeterministic = 5,

        /** 系统不读也不写任何组件。 */
        EmptyAccess = 6,
    };

    /** @return 系统契约表是否自洽。 */
    [[nodiscard]] ESystemTableError ValidateSystemTable() noexcept;

    /**
     * @brief 校验任意一组系统契约；宿主可以用它校验自己扩展的表。
     *
     * @param InEntries 契约数组首地址。
     * @param InCount 契约数量。
     * @return 首个不满足的规则；全部满足时返回 None。
     * @pre InEntries 自首地址起至少 InCount 个元素可读。
     */
    [[nodiscard]] ESystemTableError ValidateSystemTableEntries(const SystemDescriptor* InEntries,
                                                               std::size_t InCount) noexcept;

    /** @return 按编号查找系统契约；不存在时返回空指针。 */
    [[nodiscard]] const SystemDescriptor* FindSystemDescriptor(ESystemId InId) noexcept;

    /**
     * @brief 按 (Stage, OrderKey) 升序排列契约。
     *
     * 用插入排序而不是 std::sort：契约数量极少，且这里需要显式的确定性实现。
     *
     * @param InOutEntries 契约数组首地址。
     * @param InCount 契约数量。
     */
    void SortBySchedule(SystemDescriptor* InOutEntries, std::size_t InCount) noexcept;

    /** @return 访问掩码是否只引用已登记的组件。 */
    [[nodiscard]] bool IsAccessMaskKnown(TAccessMask InMask) noexcept;
}  // namespace Cbl::Kernel::Ecs
