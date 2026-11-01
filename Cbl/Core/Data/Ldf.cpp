// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Ldf.cpp
 * @brief LDF 的加载期校验与二进制烘焙实现。
 */

#include <Cbl/Core/Data/Ldf.h>

#include <Cbl/Core/Replay/HashBytes.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

namespace
{
    using Cbl::Kernel::Data::LdfDocument;
    using Cbl::Kernel::Data::LdfFlag;
    using Cbl::Kernel::Data::LdfHeaderBytes;
    using Cbl::Kernel::Data::LdfSchemaVersion;
    using Cbl::Kernel::Data::LdfValidation;
    using Cbl::Kernel::Data::MaxLdfMedia;
    using Cbl::Kernel::Data::MaxLdfPatterns;
    using Cbl::Kernel::Data::MaxLdfProfiles;
    using Cbl::Kernel::Data::MaxLdfTurns;

    /** 魔数："CBLDF1" + 两个 0。 */
    constexpr std::uint8_t Magic[8]{0x43U, 0x42U, 0x4CU, 0x44U, 0x46U, 0x31U, 0x00U, 0x00U};

    void WriteU16(std::uint8_t* Out, std::uint16_t InValue) noexcept
    {
        Out[0] = static_cast<std::uint8_t>(InValue & 0xFFU);
        Out[1] = static_cast<std::uint8_t>((InValue >> 8U) & 0xFFU);
    }

    void WriteU32(std::uint8_t* Out, std::uint32_t InValue) noexcept
    {
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            Out[index] = static_cast<std::uint8_t>((InValue >> (8U * index)) & 0xFFU);
        }
    }

    void WriteU64(std::uint8_t* Out, std::uint64_t InValue) noexcept
    {
        for (std::uint32_t index = 0U; index < 8U; ++index)
        {
            Out[index] = static_cast<std::uint8_t>((InValue >> (8U * index)) & 0xFFU);
        }
    }

    [[nodiscard]] std::uint16_t ReadU16(const std::uint8_t* In) noexcept
    {
        return static_cast<std::uint16_t>(static_cast<std::uint16_t>(In[0]) |
                                          (static_cast<std::uint16_t>(In[1]) << 8U));
    }

    [[nodiscard]] std::uint32_t ReadU32(const std::uint8_t* In) noexcept
    {
        std::uint32_t value{0U};
        for (std::uint32_t index = 0U; index < 4U; ++index)
        {
            value |= static_cast<std::uint32_t>(In[index]) << (8U * index);
        }
        return value;
    }

    [[nodiscard]] std::uint64_t ReadU64(const std::uint8_t* In) noexcept
    {
        std::uint64_t value{0U};
        for (std::uint32_t index = 0U; index < 8U; ++index)
        {
            value |= static_cast<std::uint64_t>(In[index]) << (8U * index);
        }
        return value;
    }

    [[nodiscard]] bool IsFinite(double InValue) noexcept
    {
        return std::isfinite(InValue);
    }
}  // namespace

namespace Cbl::Kernel::Data
{
    LdfValidation ValidateLdfDocument(const LdfDocument& InDocument) noexcept
    {
        LdfValidation result{};
        if (InDocument.SchemaVersion != LdfSchemaVersion)
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::VersionMismatch);
            return result;
        }
        if (InDocument.PatternCount > MaxLdfPatterns)
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::PatternCountOutOfRange);
            result.Index = MaxLdfPatterns;
            return result;
        }
        if (InDocument.TurnCount > MaxLdfTurns)
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::TurnCountOutOfRange);
            result.Index = MaxLdfTurns;
            return result;
        }
        if (InDocument.ProfileCount > MaxLdfProfiles)
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::ProfileCountOutOfRange);
            result.Index = MaxLdfProfiles;
            return result;
        }
        if (InDocument.MediumCount > MaxLdfMedia)
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::MediumCountOutOfRange);
            result.Index = MaxLdfMedia;
            return result;
        }
        if (!IsFinite(InDocument.MassKilograms) || !(InDocument.MassKilograms > 0.0) ||
            !IsFinite(InDocument.ThrustSumNewtons))
        {
            result.Flags = static_cast<std::uint32_t>(LdfFlag::PatternInvalid);
            return result;
        }

        // §9.6 的四条牵引校验：@c ΣF_max 未显式给出时由各模式的 @c FMaxNewtons 求和推出。
        double thrustSum{InDocument.ThrustSumNewtons};
        if (!(thrustSum > 0.0))
        {
            thrustSum = 0.0;
            for (std::uint32_t index = 0U; index < InDocument.PatternCount; ++index)
            {
                thrustSum += InDocument.Patterns[index].FMaxNewtons;
            }
        }
        for (std::uint32_t index = 0U; index < InDocument.PatternCount; ++index)
        {
            if (Locomotion::ValidateLocomotionPattern(
                    InDocument.Patterns[index], InDocument.MassKilograms, thrustSum) != Locomotion::PatternError::None)
            {
                result.Flags = static_cast<std::uint32_t>(LdfFlag::PatternInvalid);
                result.Index = index;
                return result;
            }
        }

        for (std::uint32_t index = 0U; index < InDocument.MediumCount; ++index)
        {
            const Physics::MediumResponse& medium{InDocument.Media[index]};
            const bool valid{IsFinite(medium.Gravity) && IsFinite(medium.LinearDamping) &&
                             (medium.LinearDamping >= 0.0) && IsFinite(medium.Density) && (medium.Density >= 0.0) &&
                             IsFinite(medium.DisplacedVolumeCubicMeters) &&
                             (medium.DisplacedVolumeCubicMeters >= 0.0) && IsFinite(medium.LiftCoefficient) &&
                             IsFinite(medium.DragCoefficient) && IsFinite(medium.Area) && (medium.Area >= 0.0)};
            if (!valid)
            {
                result.Flags = static_cast<std::uint32_t>(LdfFlag::MediumInvalid);
                result.Index = index;
                return result;
            }
        }

        for (std::uint32_t index = 0U; index < InDocument.ProfileCount; ++index)
        {
            const Locomotion::ImpulseProfile& profile{InDocument.Profiles[index]};
            const bool valid{
                IsFinite(profile.FMaxNewtons) && (profile.FMaxNewtons >= 0.0) && IsFinite(profile.TMaxSeconds) &&
                IsFinite(profile.TMinSeconds) && (profile.TMinSeconds >= 0.0) && IsFinite(profile.VTargetMps) &&
                IsFinite(profile.CooldownSeconds) && (profile.CooldownSeconds >= 0.0) && IsFinite(profile.BudgetWatts)};
            if (!valid)
            {
                result.Flags = static_cast<std::uint32_t>(LdfFlag::ProfileInvalid);
                result.Index = index;
                return result;
            }
        }
        return result;
    }

    std::size_t MeasureLdfDocument(const LdfDocument& /*InDocument*/) noexcept
    {
        return LdfHeaderBytes + sizeof(LdfDocument);
    }

    bool WriteLdfDocument(const LdfDocument& InDocument, std::uint8_t* OutBytes, std::size_t InCapacity) noexcept
    {
        if (OutBytes == nullptr)
        {
            return false;
        }
        if (ValidateLdfDocument(InDocument).Flags != 0U)
        {
            return false;
        }
        const std::size_t total{LdfHeaderBytes + sizeof(LdfDocument)};
        if (InCapacity < total)
        {
            return false;
        }

        // 只按成员构造规范化副本：局部对象先值初始化，再逐成员复制，避免把调用方结构体里的
        // padding 垃圾写进哈希与烘焙块。哈希与载荷必须使用同一份副本。
        LdfDocument normalized{};
        normalized.SchemaVersion = InDocument.SchemaVersion;
        normalized.Reserved0 = InDocument.Reserved0;
        normalized.PatternCount = InDocument.PatternCount;
        normalized.TurnCount = InDocument.TurnCount;
        normalized.ProfileCount = InDocument.ProfileCount;
        normalized.MediumCount = InDocument.MediumCount;
        normalized.MassKilograms = InDocument.MassKilograms;
        normalized.ThrustSumNewtons = InDocument.ThrustSumNewtons;
        std::copy(std::begin(InDocument.Turns), std::end(InDocument.Turns), std::begin(normalized.Turns));
        std::copy(std::begin(InDocument.Profiles), std::end(InDocument.Profiles), std::begin(normalized.Profiles));
        std::copy(std::begin(InDocument.Patterns), std::end(InDocument.Patterns), std::begin(normalized.Patterns));
        std::copy(std::begin(InDocument.Media), std::end(InDocument.Media), std::begin(normalized.Media));
        normalized.Reserved1 = InDocument.Reserved1;

        const std::uint64_t payloadHash{Replay::HashBytes(&normalized, sizeof(LdfDocument), 0U)};
        std::memset(OutBytes, 0, LdfHeaderBytes);
        std::memcpy(OutBytes, Magic, sizeof(Magic));
        WriteU16(OutBytes + 8U, normalized.SchemaVersion);
        WriteU32(OutBytes + 12U, static_cast<std::uint32_t>(sizeof(LdfDocument)));
        WriteU64(OutBytes + 16U, payloadHash);
        std::memcpy(OutBytes + LdfHeaderBytes, &normalized, sizeof(LdfDocument));
        return true;
    }

    bool ReadLdfDocument(const std::uint8_t* InBytes, std::size_t InSize, LdfDocument& OutDocument) noexcept
    {
        if ((InBytes == nullptr) || (InSize < LdfHeaderBytes))
        {
            return false;
        }
        if (std::memcmp(InBytes, Magic, sizeof(Magic)) != 0)
        {
            return false;
        }
        if (ReadU16(InBytes + 8U) != LdfSchemaVersion)
        {
            return false;
        }
        if (ReadU32(InBytes + 12U) != static_cast<std::uint32_t>(sizeof(LdfDocument)))
        {
            return false;
        }
        if (InSize < (LdfHeaderBytes + sizeof(LdfDocument)))
        {
            return false;
        }
        const std::uint64_t expected{ReadU64(InBytes + 16U)};
        const std::uint64_t actual{Replay::HashBytes(InBytes + LdfHeaderBytes, sizeof(LdfDocument), 0U)};
        if (expected != actual)
        {
            return false;
        }
        std::memcpy(&OutDocument, InBytes + LdfHeaderBytes, sizeof(LdfDocument));
        return ValidateLdfDocument(OutDocument).Flags == 0U;
    }
}  // namespace Cbl::Kernel::Data
