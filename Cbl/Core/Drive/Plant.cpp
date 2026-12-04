// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Plant.cpp
 * @brief Plant lifecycle and the signed curve share.
 */

#include <Cbl/Core/Drive/Plant.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <Cbl/Core/Drive/Curve.h>

namespace Cbl::Kernel::Drive
{
    namespace
    {
        [[nodiscard]] std::int32_t ScaleQ16(std::int32_t InValue, std::int32_t InShareQ16) noexcept
        {
            const std::int64_t numerator{static_cast<std::int64_t>(InValue) * InShareQ16};
            const std::int64_t rounded{(numerator >= 0) ? ((numerator + 32768) / 65536)
                                                        : ((numerator - 32768) / 65536)};
            return static_cast<std::int32_t>(
                std::clamp<std::int64_t>(rounded, -2147483647LL, 2147483647LL));
        }

        [[nodiscard]] std::uint16_t TransmissionQ16(const PlantState& InPlant) noexcept
        {
            const double authoredX{static_cast<double>(InPlant.AuthoredX)};
            const double authoredY{static_cast<double>(InPlant.AuthoredY)};
            const double authoredZ{static_cast<double>(InPlant.AuthoredZ)};
            const double norm{authoredX * authoredX + authoredY * authoredY + authoredZ * authoredZ};
            if (!(norm > 0.0))
            {
                return 0U;
            }
            const double dot{static_cast<double>(InPlant.DeliveredX) * authoredX +
                             static_cast<double>(InPlant.DeliveredY) * authoredY +
                             static_cast<double>(InPlant.DeliveredZ) * authoredZ};
            const double ratio{std::clamp(dot / norm, 0.0, 1.0)};
            return static_cast<std::uint16_t>(std::llround(ratio * 65536.0));
        }

        void ClosePlant(PlantSet& InOutSet,
                        std::uint32_t InLimb,
                        PlantTickResult& OutResult,
                        std::uint16_t InExtraFlags) noexcept
        {
            PlantState& plant{InOutSet.Limbs[InLimb]};
            if (plant.PlantId == 0U)
            {
                return;
            }
            std::uint16_t flags{InExtraFlags};
            if (plant.Enabled == 0U)
            {
                flags = static_cast<std::uint16_t>(flags | static_cast<std::uint16_t>(PlantFlag::WindupMiss));
            }
            if ((plant.RemainingX != 0) || (plant.RemainingY != 0) || (plant.RemainingZ != 0))
            {
                flags = static_cast<std::uint16_t>(flags | static_cast<std::uint16_t>(PlantFlag::ImpulseShort));
            }
            if (OutResult.CloseCount < MaxLimbs)
            {
                PlantCloseRecord& record{OutResult.Closes[OutResult.CloseCount++]};
                record = PlantCloseRecord{};
                record.Limb = static_cast<std::uint8_t>(InLimb);
                record.Flags = flags;
                record.PlantId = plant.PlantId;
                record.ShortfallX = plant.RemainingX;
                record.ShortfallY = plant.RemainingY;
                record.ShortfallZ = plant.RemainingZ;
                record.TransmissionQ16 = TransmissionQ16(plant);
            }
            OutResult.Flags |= flags;
            plant = PlantState{};
        }

        void OpenPlant(PlantSet& InOutSet,
                       std::uint32_t InLimb,
                       std::uint32_t InTick,
                       const ResolvedRow& InRow,
                       const PlantTickInput& InInput) noexcept
        {
            PlantState& plant{InOutSet.Limbs[InLimb]};
            plant = PlantState{};
            plant.PlantId = InOutSet.NextPlantId++;
            if (plant.PlantId == 0U)
            {
                plant.PlantId = InOutSet.NextPlantId++;
            }
            plant.LimbChannel = static_cast<std::uint8_t>(InLimb);
            plant.ContactIndex = InRow.ContactIndex;
            plant.OnsetTicks = InRow.OnsetTicks;
            plant.StartShareQ16 = InInput.StartShareQ16[InLimb];
            plant.Loaded = 1U;
            plant.LimbClock = 0U;
            const std::uint32_t bit{1U << InLimb};
            if ((InInput.ReleaseValidMask & bit) != 0U)
            {
                plant.ReleaseTick = InInput.ReleaseTick[InLimb];
            }
            else
            {
                const std::uint32_t window{InRow.WindowTicks > 0U ? InRow.WindowTicks : 1U};
                plant.ReleaseTick = InTick + window;
            }
            if (plant.ReleaseTick <= InTick)
            {
                plant.ReleaseTick = InTick + 1U;
            }
            plant.Flags |= static_cast<std::uint32_t>(PlantFlag::Loaded);
        }
    }  // namespace

    PlantSet MakePlantSet(std::uint32_t InLimbCount) noexcept
    {
        PlantSet set{};
        set.Count = std::min(InLimbCount, MaxLimbs);
        set.NextPlantId = 1U;
        return set;
    }

    PlantTickResult AdvancePlants(const PlantSet& InPlants, const PlantTickInput& InInput) noexcept
    {
        PlantTickResult result{};
        result.Set = InPlants;
        result.Set.Count = std::min(InPlants.Count, MaxLimbs);

        for (std::uint32_t limb{0U}; limb < result.Set.Count; ++limb)
        {
            PlantState& plant{result.Set.Limbs[limb]};
            const ResolvedRow& row{InInput.Rows[limb]};
            const bool loaded{((InInput.LoadedMask >> limb) & 1U) != 0U};

            if (!loaded)
            {
                if (plant.PlantId != 0U)
                {
                    ClosePlant(result.Set, limb, result, 0U);
                }
                continue;
            }

            if ((plant.PlantId == 0U) || (plant.ContactIndex != row.ContactIndex))
            {
                if (plant.PlantId != 0U)
                {
                    ClosePlant(result.Set, limb, result,
                               static_cast<std::uint16_t>(PlantFlag::ContactIndexChanged));
                }
                OpenPlant(result.Set, limb, InInput.Tick, row, InInput);
            }
            else
            {
                ++plant.LimbClock;
            }

            plant.Loaded = 1U;
            plant.Sliding = ((InInput.SlidingMask >> limb) & 1U) != 0U ? 1U : 0U;
            if (plant.Sliding != 0U)
            {
                plant.Flags |= static_cast<std::uint32_t>(PlantFlag::Sliding);
            }

            if ((plant.Enabled == 0U) && (plant.LimbClock >= plant.OnsetTicks))
            {
                plant.Enabled = 1U;
                plant.EnableTick = InInput.Tick;
                plant.AuthoredX = row.NetImpulseX;
                plant.AuthoredY = row.NetImpulseY;
                plant.AuthoredZ = row.NetImpulseZ;
                plant.GrossX = row.GrossImpulseX;
                plant.GrossY = row.GrossImpulseY;
                plant.GrossZ = row.GrossImpulseZ;
                // A host may seed a plant that was already loaded before the visible cycle. The
                // seeded window starts at the current tick and spreads the rest of the curve to
                // the release tick; the delivered share is the part before the seed.
                const std::uint32_t startShare{std::min<std::uint32_t>(plant.StartShareQ16, 65535U)};
                const std::int32_t deliveredShare{EvaluateCurve(row.CurveSamples, startShare)};
                plant.DeliveredX = ScaleQ16(row.GrossImpulseX, deliveredShare);
                plant.DeliveredY = ScaleQ16(row.GrossImpulseY, deliveredShare);
                plant.DeliveredZ = ScaleQ16(row.GrossImpulseZ, deliveredShare);
                plant.RemainingX = row.NetImpulseX - plant.DeliveredX;
                plant.RemainingY = row.NetImpulseY - plant.DeliveredY;
                plant.RemainingZ = row.NetImpulseZ - plant.DeliveredZ;
                plant.RowCount = row.RowCount;
                plant.WeightSumQ16 = row.WeightSumQ16;
                for (std::uint32_t index{0U}; index < MaxActiveAnims; ++index)
                {
                    plant.RowIndex[index] = row.RowIndex[index];
                    plant.RowWeightQ16[index] = row.RowWeightQ16[index];
                }
                for (std::uint32_t sample{0U}; sample < CurveSampleCount; ++sample)
                {
                    plant.CurveSamples[sample] = row.CurveSamples[sample];
                }
                plant.Flags |= static_cast<std::uint32_t>(PlantFlag::Enabled);
            }

            if (plant.Enabled != 0U)
            {
                std::int32_t driveX{0};
                std::int32_t driveY{0};
                std::int32_t driveZ{0};
                if ((InInput.Tick + 1U) >= plant.ReleaseTick)
                {
                    driveX = plant.RemainingX;
                    driveY = plant.RemainingY;
                    driveZ = plant.RemainingZ;
                }
                else
                {
                    const std::uint32_t s0{CurveTimeSeededQ16(InInput.Tick, plant.EnableTick,
                                                              plant.ReleaseTick, plant.StartShareQ16)};
                    const std::uint32_t s1{CurveTimeSeededQ16(InInput.Tick + 1U, plant.EnableTick,
                                                              plant.ReleaseTick, plant.StartShareQ16)};
                    // The gross lobe follows the signed curve delta, so a negative tail is a real
                    // reverse impulse. The net counter only reports the remaining total; a curve
                    // that returns to the net mid-window keeps delivering its tail.
                    const std::int32_t delta{CurveDelta(plant.CurveSamples, s0, s1)};
                    driveX = ScaleQ16(plant.GrossX, delta);
                    driveY = ScaleQ16(plant.GrossY, delta);
                    driveZ = ScaleQ16(plant.GrossZ, delta);
                }
                plant.RemainingX -= driveX;
                plant.RemainingY -= driveY;
                plant.RemainingZ -= driveZ;
                plant.DeliveredX += driveX;
                plant.DeliveredY += driveY;
                plant.DeliveredZ += driveZ;
                result.DriveX[limb] = driveX;
                result.DriveY[limb] = driveY;
                result.DriveZ[limb] = driveZ;
            }
            result.Flags |= plant.Flags;
        }
        return result;
    }
}  // namespace Cbl::Kernel::Drive
