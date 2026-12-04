// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Bank.h
 * @brief The baked per-animation drive bank: character limits, rows, media, externals, and policy.
 *
 * A row is keyed by (animation, limb channel, contact index). The bank has no names and no text; the
 * bake maps authoring names to numeric ids. The kernel reads the bank once at assembly and never
 * parses an authoring file.
 */

#pragma once

#include <cstdint>

#include <Cbl/Math/Detail/PodTraits.h>
#include <Cbl/Math/Quanta.h>
#include <Cbl/Math/Scalars.h>

namespace Cbl::Kernel::Drive
{
    /** Maximum drive limbs. */
    inline constexpr std::uint32_t MaxLimbs{8U};

    /** Maximum active animations in one directive. */
    inline constexpr std::uint32_t MaxActiveAnims{4U};

    /** Maximum per-part contact indices. */
    inline constexpr std::uint32_t MaxContactIndices{4U};

    /** Maximum authored rows in one bank. */
    inline constexpr std::uint32_t MaxRows{256U};

    /** Maximum media rows. */
    inline constexpr std::uint32_t MaxMedia{8U};

    /** Maximum external presets. */
    inline constexpr std::uint32_t MaxExternals{8U};

    /** Curve intervals; a sampled curve has MaxCurveIntervals + 1 values. */
    inline constexpr std::uint32_t MaxCurveIntervals{16U};

    /** Curve sample count. */
    inline constexpr std::uint32_t CurveSampleCount{MaxCurveIntervals + 1U};

    /** Bank magic; the low 64 bits of the ASCII tag "CBLDRIVE". */
    inline constexpr std::uint64_t BankMagic{0x45564952444C4243ULL};

    /** Bank format tag. */
    inline constexpr std::uint32_t BankFormat{2U};

    /** Character properties; the only source of inertia, turn limits, and ground strength. */
    struct Character
    {
        /** Mass, quantum 1 g. */
        Math::MassScalar Mass{};

        /** Turn lateral acceleration, 1/1024 m/s^2. */
        std::int32_t TurnLatAccelRaw{0};

        /** Turn-in-place yaw rate, 1/65536 rad/s. */
        Math::YawRateScalar PivotYawRate{};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};

        /** Maximum support force against gravity, body-weight multiples; zero disables it. */
        double MaxForceBodyWeights{0.0};

        /** First-order loading time of the support force, seconds; zero applies it in one tick. */
        double ForceRiseSeconds{0.0};
    };

    static_assert(Math::HasSizeAndAlign<Character, 32U, 8U>(), "the character block is 32 bytes");
    static_assert(Math::IsPodContract<Character>(), "the character block must be trivially copyable");

    /** One baked drive row. */
    struct Row
    {
        /** Numeric animation id; nonzero. */
        std::uint32_t AnimId{0U};

        /** Numeric part id; nonzero. */
        std::uint16_t PartId{0U};

        /** Limb channel, 0..MaxLimbs-1. */
        std::uint8_t LimbChannel{0U};

        /** Contact index, 0..MaxContactIndices-1. */
        std::uint8_t ContactIndex{0U};

        /** Stance window in physics ticks; positive. */
        std::uint16_t StanceTicks{0U};

        /** Onset delay in physics ticks; strictly below the stance window. */
        std::uint16_t OnsetTicks{0U};

        /** Forward lobe X, 1/65536 kg m/s. */
        std::int32_t ImpulseX{0};

        /** Forward lobe Y, 1/65536 kg m/s. */
        std::int32_t ImpulseY{0};

        /** Forward lobe Z, 1/65536 kg m/s; zero on a contact row. */
        std::int32_t ImpulseZ{0};

        /** Cumulative curve samples, Q16 signed; sample i at s = i / MaxCurveIntervals. */
        std::int32_t CurveSamples[CurveSampleCount]{};

        /** Minimum static friction demand, Q16.16. */
        std::uint32_t FrictionQ16{0U};

        /** Row flag bits; reserved zero. */
        std::uint16_t Flags{0U};

        /** Explicit padding. */
        std::uint16_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<Row, 100U, 4U>(), "the drive row is 100 bytes");
    static_assert(Math::IsPodContract<Row>(), "the drive row must be trivially copyable");

    /** One medium row. */
    struct Media
    {
        /** Gravity magnitude, m/s^2. */
        double GravityMps2{9.81};

        /** Buoyant share of weight, [0, 1]. */
        double Buoyancy{0.0};

        /** Linear damping, 1/s. */
        double LinearDragPerSecond{0.0};

        /** Quadratic drag, 1/m; carried as data. */
        double QuadraticDragPerMeter{0.0};

        /** Static friction coefficient. */
        double MuStatic{1.0};

        /** Kinetic friction coefficient. */
        double MuKinetic{1.0};

        /** Explicit padding. */
        std::uint64_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<Media, 56U, 8U>(), "the media row is 56 bytes");
    static_assert(Math::IsPodContract<Media>(), "the media row must be trivially copyable");

    /** One external preset. */
    struct External
    {
        /** World-space impulse, 1/65536 kg m/s per axis. */
        std::int32_t ImpulseX{0};
        std::int32_t ImpulseY{0};
        std::int32_t ImpulseZ{0};

        /** Character-space lever arm, 1/65536 m per axis. */
        std::int32_t OffsetX{0};
        std::int32_t OffsetY{0};
        std::int32_t OffsetZ{0};

        /** Onset delay in physics ticks. */
        std::uint16_t OnsetTicks{0U};

        /** Delivery window in physics ticks; zero means one tick. */
        std::uint16_t DurationTicks{0U};

        /** Cumulative curve samples, Q16 signed. */
        std::int32_t CurveSamples[CurveSampleCount]{};

        /** Preset flag bits; reserved zero. */
        std::uint16_t Flags{0U};

        /** Explicit padding. */
        std::uint16_t Reserved{0U};

        /** Explicit padding. */
        std::uint32_t Reserved2{0U};
    };

    static_assert(Math::HasSizeAndAlign<External, 104U, 4U>(), "the external preset is 104 bytes");
    static_assert(Math::IsPodContract<External>(), "the external preset must be trivially copyable");

    /** Project policy copied into the bank. */
    struct Policy
    {
        /** Rest-state handoff speed, m/s. */
        double StopSpeedMps{0.05};

        /** Anchor release distance, m. */
        double SlipLimitM{0.08};

        /** Walkable step height, m. */
        double MaxStepHeightM{0.22};

        /** Walkable slope cosine, (0, 1]. */
        double MaxSlopeCos{0.7071067811865476};

        /** Submission tick rate. */
        std::uint32_t TickRate{60U};

        /** Physics steps per second. */
        std::uint32_t StepsPerSecond{60U};

        /** Explicit padding. */
        std::uint32_t Reserved{0U};
    };

    static_assert(Math::HasSizeAndAlign<Policy, 48U, 8U>(), "the policy block is 48 bytes");
    static_assert(Math::IsPodContract<Policy>(), "the policy block must be trivially copyable");

    /** The complete baked bank. */
    struct Bank
    {
        /** Magic; must equal BankMagic. */
        std::uint64_t Magic{BankMagic};

        /** Format tag; must equal BankFormat. */
        std::uint32_t Format{BankFormat};

        /** Authored row count, 0..MaxRows. */
        std::uint16_t RowCount{0U};

        /** Media count, 1..MaxMedia. */
        std::uint16_t MediaCount{0U};

        /** External count, 0..MaxExternals. */
        std::uint16_t ExternalCount{0U};

        /** Explicit padding. */
        std::uint16_t Reserved0{0U};

        /** Content hash; zero during authoring, set by the bake. */
        std::uint32_t ContentHash{0U};

        /** Character properties. */
        Character Character{};

        /** Drive rows. */
        Row Rows[MaxRows]{};

        /** Media rows. */
        Media Media[MaxMedia]{};

        /** External presets. */
        External Externals[MaxExternals]{};

        /** Project policy. */
        Policy Policy{};

        /** Explicit padding. */
        std::uint64_t Reserved1{0U};
    };

    static_assert(Math::IsPodContract<Bank>(), "the bank must be trivially copyable");

    /** Bank validation bits. */
    enum class BankFlag : std::uint32_t
    {
        None = 0U,
        Magic = 1U << 0U,
        Format = 1U << 1U,
        RowCount = 1U << 2U,
        MediaCount = 1U << 3U,
        ExternalCount = 1U << 4U,
        Character = 1U << 5U,
        Row = 1U << 6U,
        Media = 1U << 7U,
        External = 1U << 8U,
        Policy = 1U << 9U,
        DuplicateKey = 1U << 10U,
    };

    /** Bank validation result. */
    struct BankValidation
    {
        /** Bitwise OR of BankFlag. */
        std::uint32_t Flags{0U};

        /** Row or block index of the first failure. */
        std::uint32_t Index{0U};
    };

    /** @return The validation result; zero flags means the bank is usable. */
    [[nodiscard]] BankValidation ValidateBank(const Bank& InBank) noexcept;

    /**
     * @brief Find one row by (animation, limb channel, contact index).
     *
     * @return The row pointer, or nullptr when the key is absent.
     */
    [[nodiscard]] const Row* FindRow(const Bank& InBank,
                                     std::uint32_t InAnimId,
                                     std::uint8_t InLimbChannel,
                                     std::uint8_t InContactIndex) noexcept;

    /** @return The impulse of one row in N s. */
    [[nodiscard]] inline double DequantizeImpulse(std::int32_t InRaw) noexcept
    {
        return static_cast<double>(InRaw) * Math::ImpulseQuantum;
    }
}  // namespace Cbl::Kernel::Drive
