// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemContract.h
 * @brief 系统契约：阶段、显式顺序键、读写集合、确定性标记与契约表校验。
 *
 * 执行顺序由 (Stage, OrderKey) 决定，**与注册顺序无关**（规范 §5.2 D4）。
 * 宿主 ECS 用这张表接线：Unity DOTS 映射到 UpdateAfter / job 依赖，Unreal Mass
 * 映射到 processor 顺序与查询读写，Godot 直接按表调用。
 *
 * 表是宿主接线的唯一依据：按 (Stage, OrderKey) 排序后执行。表内同阶段 OrderKey 唯一，
 * 读写集合冲突需宿主校验（内核不拒绝）。编号只能追加，契约表必须覆盖每个编号。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <cbl/Ecs/ComponentContract.h>

namespace Cbl::Kernel::Ecs
{
    /** 单帧执行阶段，对应规范 §4 的执行顺序。 */
    enum class EStage : std::uint8_t
    {
        /** 采集与归并：规范化输入快照。 */
        Input = 0,

        /** 意图归并（M0-B）。 */
        Intent = 1,

        /** 权威仲裁（M0-B）。 */
        Authority = 2,

        /** 冲量、预算与积分。 */
        Impulse = 3,

        /** 接触探针与力加总（M0-B）。 */
        Contact = 4,

        /** 动画耦合（M2）。 */
        Animation = 5,

        /** 哨兵。 */
        Count = 6,
    };

    /** 内核系统编号。只允许追加。 */
    enum class ESystemId : std::uint16_t
    {
        /** 空值。 */
        None = 0,

        /** 把一帧的原始输入归并成规范化快照。 */
        MergeInputSnapshot = 1,

        /** 能量预算投影。 */
        ProjectEnergyBudget = 2,

        /** 冲量、介质项与积分推进一个 tick。 */
        IntegrateMomentum = 3,

        /** 周期性的向下重锁（速率与角速度）。 */
        RelockQuantizedState = 4,

        /** 哨兵。 */
        Count = 5,
    };

    /** 单个系统的契约。 */
    struct SystemDescriptor
    {
        ESystemId Id{ESystemId::None};

        /** 系统名（供宿主注册与调试）。 */
        const char* Name{""};

        EStage Stage{EStage::Input};

        /** 阶段内的显式顺序键；同一阶段内必须唯一。 */
        std::uint32_t OrderKey{0U};

        /** 读取的组件集合。 */
        TAccessMask Reads{0U};

        /** 写入的组件集合。 */
        TAccessMask Writes{0U};

        /** 是否确定性：内核系统必须为 true。 */
        bool bDeterministic{false};
    };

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

    /** @return 表里是否登记了每一个非 None 的系统编号。 */
    [[nodiscard]] constexpr bool ContainsEverySystemId() noexcept
    {
        for (std::uint16_t id = 1U; id < static_cast<std::uint16_t>(ESystemId::Count); ++id)
        {
            bool found{false};
            for (const SystemDescriptor& entry : SystemTable)
            {
                if (static_cast<std::uint16_t>(entry.Id) == id)
                {
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                return false;
            }
        }
        return true;
    }

    /** @note 编号枚举与契约表必须同步：只加编号不加条目，宿主接线时会找不到这条系统。 */
    static_assert(ContainsEverySystemId(), "系统契约表必须为每个 ESystemId 登记一条契约");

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

    /**
     * @brief 按编号查找系统契约。
     *
     * @param InId 系统编号。
     * @return 系统契约；不存在（含 0 与哨兵）时返回空指针。
     */
    [[nodiscard]] const SystemDescriptor* FindSystemDescriptor(ESystemId InId) noexcept;

    /**
     * @brief 按 (Stage, OrderKey) 升序排列契约。
     *
     * 用插入排序而不是 std::sort：契约数量极少，且这里需要显式的确定性实现。
     *
     * @param InOutEntries 契约数组首地址。
     * @param InCount 契约数量。
     * @pre InOutEntries 自首地址起至少 InCount 个元素可写。
     */
    void SortBySchedule(SystemDescriptor* InOutEntries, std::size_t InCount) noexcept;
}  // namespace Cbl::Kernel::Ecs
