// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file SystemTable.cpp
 * @brief 组件契约与系统契约的校验实现。
 */

#include <cbl/Ecs/ComponentContract.h>

#include <cstdint>

#include <cbl/Ecs/SystemContract.h>

namespace
{
    using Cbl::Kernel::Ecs::ComponentSchema;
    using Cbl::Kernel::Ecs::ComponentSchemas;
    using Cbl::Kernel::Ecs::TAccessMask;
    using Cbl::Kernel::Ecs::ToAccessBit;

    /** @return 访问掩码是否只引用已登记的组件；只在本文件内使用。 */
    [[nodiscard]] bool IsAccessMaskKnown(TAccessMask InMask) noexcept
    {
        TAccessMask known{0U};
        for (const ComponentSchema& schema : ComponentSchemas)
        {
            known |= ToAccessBit(schema.Id);
        }
        return (InMask & static_cast<TAccessMask>(~known)) == 0U;
    }
}  // namespace

namespace Cbl::Kernel::Ecs
{
    const ComponentSchema* FindComponentSchema(EComponentId InId) noexcept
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

    EComponentSchemaError ValidateComponentSchemas() noexcept
    {
        constexpr std::uint16_t component_count{static_cast<std::uint16_t>(EComponentId::Count)};
        for (std::uint16_t index = 0U; index < ComponentSchemas.size(); ++index)
        {
            const ComponentSchema& schema{ComponentSchemas[index]};
            const std::uint16_t id{static_cast<std::uint16_t>(schema.Id)};
            if ((id == 0U) || (id >= component_count))
            {
                return EComponentSchemaError::InvalidId;
            }
            if (schema.SizeBytes == 0U)
            {
                return EComponentSchemaError::EmptyLayout;
            }
            if (!schema.bTriviallyCopyable)
            {
                return EComponentSchemaError::NotTriviallyCopyable;
            }
            if (!schema.bStandardLayout)
            {
                return EComponentSchemaError::NotStandardLayout;
            }
            for (std::uint16_t other = 0U; other < index; ++other)
            {
                if (ComponentSchemas[other].Id == schema.Id)
                {
                    return EComponentSchemaError::DuplicateId;
                }
            }
        }
        return EComponentSchemaError::None;
    }

    const SystemDescriptor* FindSystemDescriptor(ESystemId InId) noexcept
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
        for (std::size_t index = 1U; index < InCount; ++index)
        {
            const SystemDescriptor key{InOutEntries[index]};
            std::size_t position{index};
            while (position > 0U)
            {
                const SystemDescriptor& previous{InOutEntries[position - 1U]};
                const bool bInOrder{(previous.Stage < key.Stage) ||
                                    ((previous.Stage == key.Stage) && (previous.OrderKey <= key.OrderKey))};
                if (bInOrder)
                {
                    break;
                }
                InOutEntries[position] = previous;
                --position;
            }
            InOutEntries[position] = key;
        }
    }

    ESystemTableError ValidateSystemTable() noexcept
    {
        return ValidateSystemTableEntries(SystemTable.data(), SystemTable.size());
    }

    ESystemTableError ValidateSystemTableEntries(const SystemDescriptor* InEntries, std::size_t InCount) noexcept
    {
        for (std::size_t index = 0U; index < InCount; ++index)
        {
            const SystemDescriptor& descriptor{InEntries[index]};
            if ((descriptor.Id == ESystemId::None) || (descriptor.Id >= ESystemId::Count))
            {
                return ESystemTableError::InvalidId;
            }
            if (descriptor.Stage >= EStage::Count)
            {
                return ESystemTableError::InvalidStage;
            }
            if (!descriptor.bDeterministic)
            {
                return ESystemTableError::NonDeterministic;
            }
            if ((descriptor.Reads == 0U) && (descriptor.Writes == 0U))
            {
                return ESystemTableError::EmptyAccess;
            }
            if (descriptor.Reads != 0U)
            {
                if (!IsAccessMaskKnown(descriptor.Reads))
                {
                    return ESystemTableError::UnknownComponent;
                }
            }
            if (descriptor.Writes != 0U)
            {
                if (!IsAccessMaskKnown(descriptor.Writes))
                {
                    return ESystemTableError::UnknownComponent;
                }
            }

            for (std::size_t other = 0U; other < InCount; ++other)
            {
                if (other == index)
                {
                    continue;
                }
                const SystemDescriptor& neighbor{InEntries[other]};
                if ((neighbor.Stage == descriptor.Stage) && (neighbor.OrderKey == descriptor.OrderKey))
                {
                    return ESystemTableError::DuplicateOrderKey;
                }
            }
        }

        static_assert(static_cast<std::uint8_t>(EStage::Count) > 0U, "阶段枚举必须至少含有一个阶段");
        return ESystemTableError::None;
    }
}  // namespace Cbl::Kernel::Ecs
