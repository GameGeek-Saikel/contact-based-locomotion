// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemContract.h
 * @brief 系统契约：阶段、显式顺序键、读写集合、确定性标记与契约表校验。
 *
 * 执行顺序由 (Stage, OrderKey) 决定，与注册顺序无关；同阶段内 OrderKey 必须唯一。
 * 编号只能追加，契约表必须覆盖每个编号；读写集合冲突不在此拒绝，由宿主接线时自行校验。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include <Cbl/Ecs/ComponentContract.h>

namespace Cbl::Kernel::Ecs
{
    enum class Stage : std::uint8_t
    {
        /** 采集与归并：规范化输入快照。 */
        Input = 0,

        Intent = 1,

        Authority = 2,

        /** 冲量、预算与积分。 */
        Impulse = 3,

        /** 接触探针与力加总。 */
        Contact = 4,

        Animation = 5,

        Count = 6,
    };

    enum class SystemId : std::uint16_t
    {
        None = 0,

        MergeInputSnapshot = 1,

        ResolveIntent = 2,

        /** 冲量、介质项与积分推进一个 tick。 */
        IntegrateMomentum = 3,

        /** 周期性的向下重锁（速率与角速度）。 */
        RelockQuantizedState = 4,

        /** 提交本 tick 的 active animation、权重、contact index 与 release tick。 */
        CommitDirective = 5,

        /** 逐肢体植物推进（开、推进、关闭、计数）。 */
        AdvancePlants = 6,

        /** 逐肢体驱动解析：锥、重力、刹车与账本。 */
        ResolveDrive = 7,

        /** 计入账的朝向通道与角动量账本。 */
        AdvanceFacing = 8,

        Count = 9,
    };

    struct SystemDescriptor
    {
        SystemId Id{SystemId::None};

        const char* Name{""};

        Stage Phase{Stage::Input};

        /** 阶段内的显式顺序键；同一阶段内必须唯一。 */
        std::uint32_t OrderKey{0U};

        AccessMask Reads{0U};

        AccessMask Writes{0U};

        /** 内核系统必须为 true。 */
        bool Deterministic{false};
    };

    /** 顺序只用于阅读，执行顺序由 (Stage, OrderKey) 决定。 */
    inline constexpr std::array<SystemDescriptor, 8U> SystemTable{{
        SystemDescriptor{SystemId::MergeInputSnapshot,
                         "MergeInputSnapshot",
                         Stage::Input,
                         10U,
                         0U,
                         ToAccessBit(ComponentId::InputSnapshot),
                         true},
        SystemDescriptor{SystemId::ResolveIntent,
                         "ResolveIntent",
                         Stage::Intent,
                         10U,
                         ToAccessBit(ComponentId::InputSnapshot),
                         ToAccessBit(ComponentId::Intent),
                         true},
        SystemDescriptor{SystemId::CommitDirective,
                         "CommitDirective",
                         Stage::Intent,
                         20U,
                         ToAccessBit(ComponentId::Intent),
                         ToAccessBit(ComponentId::DriveDirective),
                         true},
        SystemDescriptor{SystemId::AdvancePlants,
                         "AdvancePlants",
                         Stage::Impulse,
                         10U,
                         CombineAccess(ToAccessBit(ComponentId::Intent), ToAccessBit(ComponentId::DriveDirective)),
                         ToAccessBit(ComponentId::DrivePlantSet),
                         true},
        SystemDescriptor{
            SystemId::ResolveDrive,
            "ResolveDrive",
            Stage::Impulse,
            20U,
            CombineAccess(
                ToAccessBit(ComponentId::CanonicalState),
                CombineAccess(ToAccessBit(ComponentId::DrivePlantSet), ToAccessBit(ComponentId::DriveDirective))),
            CombineAccess(ToAccessBit(ComponentId::DriveStepResult), ToAccessBit(ComponentId::DriveEnergyLedger)),
            true},
        SystemDescriptor{
            SystemId::AdvanceFacing,
            "AdvanceFacing",
            Stage::Impulse,
            30U,
            CombineAccess(ToAccessBit(ComponentId::CanonicalState), ToAccessBit(ComponentId::DriveStepResult)),
            ToAccessBit(ComponentId::FacingState),
            true},
        SystemDescriptor{SystemId::IntegrateMomentum,
                         "IntegrateMomentum",
                         Stage::Impulse,
                         40U,
                         CombineAccess(ToAccessBit(ComponentId::CanonicalState),
                                       CombineAccess(ToAccessBit(ComponentId::DriveStepResult),
                                                     ToAccessBit(ComponentId::InputSnapshot))),
                         ToAccessBit(ComponentId::CanonicalState),
                         true},
        SystemDescriptor{SystemId::RelockQuantizedState,
                         "RelockQuantizedState",
                         Stage::Impulse,
                         50U,
                         ToAccessBit(ComponentId::CanonicalState),
                         ToAccessBit(ComponentId::CanonicalState),
                         true},
    }};

    [[nodiscard]] constexpr bool ContainsEverySystemId() noexcept
    {
        for (std::uint16_t id = 1U; id < static_cast<std::uint16_t>(SystemId::Count); ++id)
        {
            bool Found{false};
            for (const SystemDescriptor& entry : SystemTable)
            {
                if (static_cast<std::uint16_t>(entry.Id) == id)
                {
                    Found = true;
                    break;
                }
            }
            if (!Found)
            {
                return false;
            }
        }
        return true;
    }

    static_assert(ContainsEverySystemId(), "系统契约表必须为每个 SystemId 登记一条契约");

    enum class SystemTableError : std::uint32_t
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

    /** @return 首个不满足的规则；全部满足时返回 None。 */
    [[nodiscard]] SystemTableError ValidateSystemTable() noexcept;

    /**
     * @brief 校验任意一组系统契约；宿主可用它校验自己扩展的表。
     *
     * @return 首个不满足的规则；全部满足时返回 None。
     * @pre @p InEntries 自首地址起至少 @p InCount 个元素可读。
     */
    [[nodiscard]] SystemTableError ValidateSystemTableEntries(const SystemDescriptor* InEntries,
                                                              std::size_t InCount) noexcept;

    /** @return 不存在（含 0 与哨兵）时返回空指针。 */
    [[nodiscard]] const SystemDescriptor* FindSystemDescriptor(SystemId InId) noexcept;

    /**
     * @brief 按 (Stage, OrderKey) 升序排列契约。
     *
     * 用插入排序而非 @c std::sort：契约数量极少，且需要显式的确定性实现。
     *
     * @pre @p InOutEntries 自首地址起至少 @p InCount 个元素可写。
     */
    void SortBySchedule(SystemDescriptor* InOutEntries, std::size_t InCount) noexcept;
}  // namespace Cbl::Kernel::Ecs
