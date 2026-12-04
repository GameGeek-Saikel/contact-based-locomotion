// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ResolvedRow.cpp
 * @brief Active-row blending.
 */

#include <Cbl/Core/Drive/ResolvedRow.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <Cbl/Core/Drive/Curve.h>

namespace Cbl::Kernel::Drive
{
    void ResolveRows(const Bank& InBank, const Directive& InDirective, ResolvedRow (&OutRows)[MaxLimbs]) noexcept
    {
        for (std::uint32_t limb{0U}; limb < MaxLimbs; ++limb)
        {
            ResolvedRow& out{OutRows[limb]};
            out = ResolvedRow{};
            out.LimbChannel = static_cast<std::uint8_t>(limb);
        }

        const std::uint32_t limbCount{std::min<std::uint32_t>(InDirective.LimbCount, MaxLimbs)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            ResolvedRow& out{OutRows[limb]};
            const std::uint32_t bit{1U << limb};
            if ((InDirective.ContactValidMask & bit) == 0U)
            {
                continue;
            }
            out.ContactIndex = InDirective.ContactIndex[limb];

            std::uint32_t weightSum{0U};
            std::uint32_t rowCount{0U};
            std::int64_t onsetSum{0};
            std::int64_t windowSum{0};
            std::int64_t curveSum[CurveSampleCount]{};
            double netX{0.0};
            double netY{0.0};
            double netZ{0.0};
            std::uint32_t friction{0U};

            for (std::uint32_t active{0U}; active < InDirective.ActiveCount; ++active)
            {
                const std::uint16_t weight{InDirective.ActiveWeightQ16[active]};
                if (weight == 0U)
                {
                    continue;
                }
                const Row* row{FindRow(InBank, InDirective.ActiveAnimId[active], static_cast<std::uint8_t>(limb),
                                       out.ContactIndex)};
                if (row == nullptr)
                {
                    out.Flags |= static_cast<std::uint16_t>(ResolvedFlag::MissingRow);
                    continue;
                }
                if (rowCount >= MaxActiveAnims)
                {
                    break;
                }
                const std::uint16_t rowIndex{
                    static_cast<std::uint16_t>(static_cast<std::size_t>(row - InBank.Rows))};
                out.RowIndex[rowCount] = rowIndex;
                out.RowWeightQ16[rowCount] = weight;
                ++rowCount;
                weightSum += weight;

                const double weightFraction{static_cast<double>(weight) / 65536.0};
                const double netFraction{static_cast<double>(RowNetShareQ16(row->CurveSamples)) / 65536.0};
                netX += static_cast<double>(row->ImpulseX) * netFraction * weightFraction;
                netY += static_cast<double>(row->ImpulseY) * netFraction * weightFraction;
                netZ += static_cast<double>(row->ImpulseZ) * netFraction * weightFraction;

                onsetSum += static_cast<std::int64_t>(row->OnsetTicks) * weight;
                windowSum += static_cast<std::int64_t>(row->StanceTicks) * weight;
                for (std::uint32_t sample{0U}; sample < CurveSampleCount; ++sample)
                {
                    curveSum[sample] += static_cast<std::int64_t>(row->CurveSamples[sample]) * weight;
                }
                friction = std::max(friction, row->FrictionQ16);
            }

            if ((rowCount == 0U) || (weightSum == 0U))
            {
                continue;
            }
            out.Valid = 1U;
            out.RowCount = static_cast<std::uint8_t>(rowCount);
            out.WeightSumQ16 = static_cast<std::uint16_t>(std::min<std::uint32_t>(weightSum, 65536U));
            out.NetImpulseX = static_cast<std::int32_t>(std::llround(std::clamp(netX, -2147483648.0, 2147483647.0)));
            out.NetImpulseY = static_cast<std::int32_t>(std::llround(std::clamp(netY, -2147483648.0, 2147483647.0)));
            out.NetImpulseZ = static_cast<std::int32_t>(std::llround(std::clamp(netZ, -2147483648.0, 2147483647.0)));
            out.OnsetTicks = static_cast<std::uint16_t>(
                std::clamp<std::int64_t>((onsetSum + (weightSum / 2U)) / weightSum, 0, 65535));
            out.WindowTicks = static_cast<std::uint16_t>(
                std::clamp<std::int64_t>((windowSum + (weightSum / 2U)) / weightSum, 0, 65535));
            for (std::uint32_t sample{0U}; sample < CurveSampleCount; ++sample)
            {
                out.CurveSamples[sample] =
                    static_cast<std::int32_t>(curveSum[sample] / static_cast<std::int64_t>(65536U));
            }
            const std::int32_t endShare{out.CurveSamples[MaxCurveIntervals]};
            if (endShare > 0)
            {
                const double grossScale{65536.0 / static_cast<double>(endShare)};
                out.GrossImpulseX = static_cast<std::int32_t>(
                    std::llround(std::clamp(netX * grossScale, -2147483648.0, 2147483647.0)));
                out.GrossImpulseY = static_cast<std::int32_t>(
                    std::llround(std::clamp(netY * grossScale, -2147483648.0, 2147483647.0)));
                out.GrossImpulseZ = static_cast<std::int32_t>(
                    std::llround(std::clamp(netZ * grossScale, -2147483648.0, 2147483647.0)));
            }
            out.FrictionQ16 = friction;
            if (weightSum < 65536U)
            {
                out.Flags |= static_cast<std::uint16_t>(ResolvedFlag::PartialWeight);
            }
        }
    }
}  // namespace Cbl::Kernel::Drive
