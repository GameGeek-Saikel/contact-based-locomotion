// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Bank.cpp
 * @brief Bank validation and row lookup.
 */

#include <Cbl/Core/Drive/Bank.h>

#include <cmath>
#include <cstdint>

#include <Cbl/Math/Quantization.h>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] bool IsFinite(double InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        [[nodiscard]] bool IsCurveValid(const std::int32_t (&InSamples)[CurveSampleCount],
                                        bool InAllowNegative) noexcept
        {
            if (InSamples[0] != 0)
            {
                return false;
            }
            for (std::uint32_t index{0U}; index < CurveSampleCount; ++index)
            {
                if (InSamples[index] < (InAllowNegative ? -65536 : 0))
                {
                    return false;
                }
                if (InSamples[index] > 65536)
                {
                    return false;
                }
            }
            return InSamples[CurveSampleCount - 1U] >= 0;
        }
    }  // namespace

    BankValidation ValidateBank(const Bank& InBank) noexcept
    {
        BankValidation result{};
        if (InBank.Magic != BankMagic)
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::Magic);
            return result;
        }
        if (InBank.Format != BankFormat)
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::Format);
            return result;
        }
        if (InBank.RowCount > MaxRows)
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::RowCount);
            result.Index = InBank.RowCount;
            return result;
        }
        if ((InBank.MediaCount == 0U) || (InBank.MediaCount > MaxMedia))
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::MediaCount);
            result.Index = InBank.MediaCount;
            return result;
        }
        if (InBank.ExternalCount > MaxExternals)
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::ExternalCount);
            result.Index = InBank.ExternalCount;
            return result;
        }

        if (!(Math::DequantizeMass(InBank.Character.Mass) > 0.0) || (InBank.Character.TurnLatAccelRaw < 0) ||
            (cnl::to_rep<Math::YawRateScalar>{}(InBank.Character.PivotYawRate) < 0) ||
            !std::isfinite(InBank.Character.MaxForceBodyWeights) || !(InBank.Character.MaxForceBodyWeights >= 0.0) ||
            !std::isfinite(InBank.Character.ForceRiseSeconds) || !(InBank.Character.ForceRiseSeconds >= 0.0))
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::Character);
            return result;
        }

        for (std::uint32_t index{0U}; index < InBank.RowCount; ++index)
        {
            const Row& row{InBank.Rows[index]};
            if ((row.AnimId == 0U) || (row.PartId == 0U) || (row.LimbChannel >= MaxLimbs) ||
                (row.ContactIndex >= MaxContactIndices) || (row.StanceTicks == 0U) ||
                (row.OnsetTicks >= row.StanceTicks) || (row.ImpulseZ != 0) || (row.FrictionQ16 == 0U) ||
                !IsCurveValid(row.CurveSamples, true))
            {
                result.Flags |= static_cast<std::uint32_t>(BankFlag::Row);
                result.Index = index;
                return result;
            }
            for (std::uint32_t other{0U}; other < index; ++other)
            {
                const Row& previous{InBank.Rows[other]};
                if ((previous.AnimId == row.AnimId) && (previous.LimbChannel == row.LimbChannel) &&
                    (previous.ContactIndex == row.ContactIndex))
                {
                    result.Flags |= static_cast<std::uint32_t>(BankFlag::DuplicateKey);
                    result.Index = index;
                    return result;
                }
            }
        }

        for (std::uint32_t index{0U}; index < InBank.MediaCount; ++index)
        {
            const Media& media{InBank.Media[index]};
            if (!IsFinite(media.GravityMps2) || !(media.GravityMps2 > 0.0) || !IsFinite(media.Buoyancy) ||
                (media.Buoyancy < 0.0) || (media.Buoyancy > 1.0) || !IsFinite(media.LinearDragPerSecond) ||
                (media.LinearDragPerSecond < 0.0) || !IsFinite(media.QuadraticDragPerMeter) ||
                (media.QuadraticDragPerMeter < 0.0) || !IsFinite(media.MuStatic) || (media.MuStatic < 0.0) ||
                !IsFinite(media.MuKinetic) || (media.MuKinetic < 0.0))
            {
                result.Flags |= static_cast<std::uint32_t>(BankFlag::Media);
                result.Index = index;
                return result;
            }
        }

        for (std::uint32_t index{0U}; index < InBank.ExternalCount; ++index)
        {
            const External& external{InBank.Externals[index]};
            if (!IsCurveValid(external.CurveSamples, false))
            {
                result.Flags |= static_cast<std::uint32_t>(BankFlag::External);
                result.Index = index;
                return result;
            }
        }

        const Policy& policy{InBank.Policy};
        if (!IsFinite(policy.StopSpeedMps) || !(policy.StopSpeedMps > 0.0) || !IsFinite(policy.SlipLimitM) ||
            (policy.SlipLimitM < 0.0) || !IsFinite(policy.MaxStepHeightM) || (policy.MaxStepHeightM < 0.0) ||
            !IsFinite(policy.MaxSlopeCos) || !(policy.MaxSlopeCos > 0.0) || (policy.MaxSlopeCos > 1.0) ||
            (policy.TickRate == 0U) || (policy.StepsPerSecond == 0U))
        {
            result.Flags |= static_cast<std::uint32_t>(BankFlag::Policy);
            return result;
        }
        return result;
    }

    const Row* FindRow(const Bank& InBank,
                       std::uint32_t InAnimId,
                       std::uint8_t InLimbChannel,
                       std::uint8_t InContactIndex) noexcept
    {
        for (std::uint32_t index{0U}; index < InBank.RowCount; ++index)
        {
            const Row& row{InBank.Rows[index]};
            if ((row.AnimId == InAnimId) && (row.LimbChannel == InLimbChannel) && (row.ContactIndex == InContactIndex))
            {
                return &row;
            }
        }
        return nullptr;
    }
}  // namespace Cbl::Kernel::Drive
