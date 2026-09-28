// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemContract.cpp
 * @brief 组件契约与系统契约的校验实现。
 */

#include <Cbl/Ecs/ComponentContract.h>

#include <cstdint>

#include <Cbl/Ecs/SystemContract.h>
#include <Cbl/Math/Detail/Algorithm.h>

namespace
{
    using Cbl::Kernel::Ecs::AccessMask;
    using Cbl::Kernel::Ecs::ComponentSchema;
    using Cbl::Kernel::Ecs::ComponentSchemas;
    using Cbl::Kernel::Ecs::ToAccessBit;

    [[nodiscard]] bool IsAccessMaskKnown(AccessMask InMask) noexcept
    {
        AccessMask known{0U};
        for (const ComponentSchema& schema : ComponentSchemas)
        {
            known |= ToAccessBit(schema.Id);
        }
        return (InMask & static_cast<AccessMask>(~known)) == 0U;
    }
}  // namespace

namespace Cbl::Kernel::Ecs
{
    const ComponentSchema* FindComponentSchema(ComponentId InId) noexcept
    {
        for (const ComponentSchema& schema : ComponentSchemas)
        {
            if (schema.Id == InId)
            {
                return &schema;
            }
        }
        return nullptr;
    }

    ComponentSchemaError ValidateComponentSchemas() noexcept
    {
        constexpr std::uint16_t component_count{static_cast<std::uint16_t>(ComponentId::Count)};
        for (std::uint16_t index = 0U; index < ComponentSchemas.size(); ++index)
        {
            const ComponentSchema& schema{ComponentSchemas[index]};
            const std::uint16_t id{static_cast<std::uint16_t>(schema.Id)};
            if ((id == 0U) || (id >= component_count))
            {
                return ComponentSchemaError::InvalidId;
            }
            if (schema.SizeBytes == 0U)
            {
                return ComponentSchemaError::EmptyLayout;
            }
            if (!schema.TriviallyCopyable)
            {
                return ComponentSchemaError::NotTriviallyCopyable;
            }
            if (!schema.StandardLayout)
            {
                return ComponentSchemaError::NotStandardLayout;
            }
            for (std::uint16_t other = 0U; other < index; ++other)
            {
                if (ComponentSchemas[other].Id == schema.Id)
                {
                    return ComponentSchemaError::DuplicateId;
                }
            }
        }
        return ComponentSchemaError::None;
    }

    const SystemDescriptor* FindSystemDescriptor(SystemId InId) noexcept
    {
        for (const SystemDescriptor& descriptor : SystemTable)
        {
            if (descriptor.Id == InId)
            {
                return &descriptor;
            }
        }
        return nullptr;
    }

    void SortBySchedule(SystemDescriptor* InOutEntries, std::size_t InCount) noexcept
    {
        Math::Detail::InsertionSort(InOutEntries,
                                    InCount,
                                    [](const SystemDescriptor& InLeft, const SystemDescriptor& InRight) noexcept
                                    {
                                        if (InLeft.Phase != InRight.Phase)
                                        {
                                            return InLeft.Phase < InRight.Phase;
                                        }
                                        return InLeft.OrderKey < InRight.OrderKey;
                                    });
    }

    SystemTableError ValidateSystemTable() noexcept
    {
        return ValidateSystemTableEntries(SystemTable.data(), SystemTable.size());
    }

    SystemTableError ValidateSystemTableEntries(const SystemDescriptor* InEntries, std::size_t InCount) noexcept
    {
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            const SystemDescriptor& descriptor{InEntries[index]};
            if ((descriptor.Id == SystemId::None) || (descriptor.Id >= SystemId::Count))
            {
                return SystemTableError::InvalidId;
            }
            if (descriptor.Phase >= Stage::Count)
            {
                return SystemTableError::InvalidStage;
            }
            if (!descriptor.Deterministic)
            {
                return SystemTableError::NonDeterministic;
            }
            if ((descriptor.Reads == 0U) && (descriptor.Writes == 0U))
            {
                return SystemTableError::EmptyAccess;
            }
            if (descriptor.Reads != 0U)
            {
                if (!IsAccessMaskKnown(descriptor.Reads))
                {
                    return SystemTableError::UnknownComponent;
                }
            }
            if (descriptor.Writes != 0U)
            {
                if (!IsAccessMaskKnown(descriptor.Writes))
                {
                    return SystemTableError::UnknownComponent;
                }
            }

            for (std::size_t other = 0U; other < InCount; ++other)
            {
                if (other == index)
                {
                    continue;
                }
                const SystemDescriptor& neighbor{InEntries[other]};
                if ((neighbor.Phase == descriptor.Phase) && (neighbor.OrderKey == descriptor.OrderKey))
                {
                    return SystemTableError::DuplicateOrderKey;
                }
            }
        }

        static_assert(static_cast<std::uint8_t>(Stage::Count) > 0U, "阶段枚举必须至少含有一个阶段");
        return SystemTableError::None;
    }
}  // namespace Cbl::Kernel::Ecs
