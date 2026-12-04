// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Plant.h
 * @brief Per-limb plants: limb clock, enable switch, signed impulse counter, and curve window.
 */

#pragma once

#include <cstdint>

#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/ResolvedRow.h>
#include <Cbl/Math/Detail/PodTraits.h>

namespace Cbl::Kernel::Drive
{
    /** Plant flag bits. */
    enum class PlantFlag : std::uint32_t
    {
        None = 0U,
        Loaded = 1U << 0U,
        Enabled = 1U << 1U,
        Sliding = 1U << 2U,
        WindupMiss = 1U << 3U,
        ImpulseShort = 1U << 4U,
        FrictionClip = 1U << 5U,
        GripDemand = 1U << 7U,
        ContactIndexChanged = 1U << 8U,
    };

    [[nodiscard]] constexpr bool HasPlantFlag(std::uint32_t InFlags, PlantFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** One limb plant. */
    struct PlantState
    {
        /** Monotonic plant id; zero means no plant. */
        std::uint32_t PlantId{0U};

        /** Limb channel. */
        std::uint8_t LimbChannel{0U};

        /** Active contact index. */
        std::uint8_t ContactIndex{0U};

        /** One after the enable tick. */
        std::uint8_t Enabled{0U};

        /** One while the limb is loaded. */
        std::uint8_t Loaded{0U};

        /** One while the plant slides. */
        std::uint8_t Sliding{0U};

        /** Explicit padding. */
        std::uint8_t Reserved0{0U};

        /** @ref PlantFlag bit mask. */
        std::uint32_t Flags{0U};

        /** Ticks since the first loaded tick. */
        std::uint16_t LimbClock{0U};

        /** Onset sampled at the first loaded tick. */
        std::uint16_t OnsetTicks{0U};

        /** First tick with the enable switch open. */
        std::uint32_t EnableTick{0U};

        /** Exclusive end of the delivery window. */
        std::uint32_t ReleaseTick{0U};

        /** Undelivered net impulse, 1/65536 kg m/s per axis. */
        std::int32_t RemainingX{0};
        std::int32_t RemainingY{0};
        std::int32_t RemainingZ{0};

        /** Net impulse sampled at the enable tick. */
        std::int32_t AuthoredX{0};
        std::int32_t AuthoredY{0};
        std::int32_t AuthoredZ{0};

        /** Gross forward impulse sampled at the enable tick; delivered as the curve delta. */
        std::int32_t GrossX{0};
        std::int32_t GrossY{0};
        std::int32_t GrossZ{0};

        /** Signed delivered impulse. */
        std::int32_t DeliveredX{0};
        std::int32_t DeliveredY{0};
        std::int32_t DeliveredZ{0};

        /** Blended cumulative curve sampled at the enable tick. */
        std::int32_t CurveSamples[CurveSampleCount]{};

        /** Captured bank row indices. */
        std::uint16_t RowIndex[MaxActiveAnims]{};

        /** Captured row weights, Q16. */
        std::uint16_t RowWeightQ16[MaxActiveAnims]{};

        /** Captured weight sum, Q16. */
        std::uint16_t WeightSumQ16{0U};

        /** Number of captured rows. */
        std::uint8_t RowCount{0U};

        /** Explicit padding. */
        std::uint8_t Reserved1{0U};

        /** Q16 curve share already delivered when the host seeded the plant at its open tick. */
        std::uint16_t StartShareQ16{0U};
    };

    static_assert(Math::IsPodContract<PlantState>(), "the plant must be trivially copyable");

    /** The per-limb plant set. */
    struct PlantSet
    {
        /** Active limb count. */
        std::uint32_t Count{MaxLimbs};

        /** Next plant id; the first plant is 1. */
        std::uint32_t NextPlantId{1U};

        /** Per-limb plants. */
        PlantState Limbs[MaxLimbs]{};
    };

    static_assert(Math::IsPodContract<PlantSet>(), "the plant set must be trivially copyable");

    /** One close record. */
    struct PlantCloseRecord
    {
        /** Limb channel. */
        std::uint8_t Limb{0U};

        /** Explicit padding. */
        std::uint8_t Reserved0{0U};

        /** @ref PlantFlag close bits. */
        std::uint16_t Flags{0U};

        /** Plant id that closed. */
        std::uint32_t PlantId{0U};

        /** Undelivered impulse per axis. */
        std::int32_t ShortfallX{0};
        std::int32_t ShortfallY{0};
        std::int32_t ShortfallZ{0};

        /** Delivered net over authored net, Q16. */
        std::uint16_t TransmissionQ16{0U};

        /** Explicit padding. */
        std::uint16_t Reserved1{0U};
    };

    static_assert(Math::IsPodContract<PlantCloseRecord>(), "the close record must be trivially copyable");

    /** One plant tick input. */
    struct PlantTickInput
    {
        /** Current physics tick. */
        std::uint32_t Tick{0U};

        /** Bit per limb: a confirmed loaded contact. */
        std::uint8_t LoadedMask{0U};

        /** Bit per limb: the plant slides. */
        std::uint8_t SlidingMask{0U};

        /** Explicit padding. */
        std::uint16_t Reserved0{0U};

        /** Resolved rows. */
        ResolvedRow Rows[MaxLimbs]{};

        /** Exclusive release tick per limb. */
        std::uint32_t ReleaseTick[MaxLimbs]{};

        /** Bit per limb: ReleaseTick is valid. */
        std::uint8_t ReleaseValidMask{0U};

        /** Explicit padding. */
        std::uint8_t Reserved1[3]{};

        /** Q16 curve share already delivered at the open tick, per limb. */
        std::uint16_t StartShareQ16[MaxLimbs]{};

        /** Achieved horizontal speed at the tick start, m/s. */
        double SpeedMps{0.0};

        /** Body mass, kg. */
        double MassKilograms{0.0};
    };

    static_assert(Math::IsPodContract<PlantTickInput>(), "the plant input must be trivially copyable");

    /** One plant tick result. */
    struct PlantTickResult
    {
        /** Next plant set. */
        PlantSet Set{};

        /** Signed drive impulse per limb, 1/65536 kg m/s per axis. */
        std::int32_t DriveX[MaxLimbs]{};
        std::int32_t DriveY[MaxLimbs]{};
        std::int32_t DriveZ[MaxLimbs]{};

        /** Close records. */
        PlantCloseRecord Closes[MaxLimbs]{};

        /** Number of close records. */
        std::uint32_t CloseCount{0U};

        /** @ref PlantFlag bits of the set. */
        std::uint32_t Flags{0U};
    };

    static_assert(Math::IsPodContract<PlantTickResult>(), "the plant result must be trivially copyable");

    /** @return A plant set with @p InLimbCount channels. */
    [[nodiscard]] PlantSet MakePlantSet(std::uint32_t InLimbCount = MaxLimbs) noexcept;

    /** @brief Advance every plant by one tick. */
    [[nodiscard]] PlantTickResult AdvancePlants(const PlantSet& InPlants, const PlantTickInput& InInput) noexcept;
}  // namespace Cbl::Kernel::Drive
