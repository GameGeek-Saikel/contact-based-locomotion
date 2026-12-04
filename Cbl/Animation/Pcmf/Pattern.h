// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pattern.h
 * @brief Discrete contact-pattern composition and selection.
 *
 * A pattern is the tuple (contact regime, gait direction, terrain class). Each axis is
 * selected with a counter-based hysteresis, then asserted against a compatibility table.
 * An incompatible tuple falls back in the documented axis order: terrain, then
 * direction, then regime. The pattern is the single producer of the per-limb contact
 * windows; pose weights never turn support into a fractional value.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Binding.h>
#include <Cbl/Coupling/Contract.h>
#include <Cbl/Coupling/MotionData.h>

#include <cstdint>

namespace Cbl::Pcmf
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /** Pattern flag bits exposed through observability and plan flags. */
    enum class PatternFlag : std::uint32_t
    {
        None = 0U,

        /** The terrain axis was changed to find a compatible tuple. */
        FallbackTerrain = 1U,

        /** The direction axis was changed to find a compatible tuple. */
        FallbackDirection = 2U,

        /** The regime axis was changed to find a compatible tuple. */
        FallbackRegime = 4U,

        /** No compatible tuple existed; the default walk/forward/flat tuple was used. */
        Incompatible = 8U,

        /** The pattern id changed this tick. */
        Changed = 16U,
    };

    [[nodiscard]] constexpr bool HasPatternFlag(std::uint32_t InFlags, PatternFlag InFlag) noexcept
    {
        return (InFlags & static_cast<std::uint32_t>(InFlag)) != 0U;
    }

    /** One contact window in body-phase units; \c End may exceed one and wraps. */
    struct ContactWindow
    {
        float Start{0.0F};

        float End{1.0F};

        float Duty{1.0F};
    };

    /** Selected compatible contact pattern. */
    struct PatternSelection
    {
        Coupling::ContactRegime Regime{Coupling::ContactRegime::Walk};

        Coupling::GaitDirection Direction{Coupling::GaitDirection::Forward};

        Coupling::TerrainClass Terrain{Coupling::TerrainClass::Flat};

        std::uint32_t PatternId{0U};

        std::uint32_t Flags{0U};

        std::uint32_t LimbCount{2U};

        float Stride{1.4F};

        float Duty{0.62F};

        float SwingClearance{0.10F};

        float SupportTilt{0.0F};

        float StepHeight{0.0F};

        float PhaseOffsets[Coupling::MaxMotionLimbs]{};

        ContactWindow Windows[Coupling::MaxMotionLimbs]{};

        /** Binding state that presents the selected regime; \c 0xFFFFFFFF when no binding applies. */
        std::uint32_t BindingStateId{0xFFFFFFFFU};

        /** One when the binding supplied the stride, cadence, and stance window. */
        std::uint8_t BindingStateValid{0U};

        /** Explicit padding: keeps the resolved view free of implicit holes. */
        std::uint8_t BindingReserved[3]{};

        /** Binding maximum cadence, hertz; zero when no binding state presents the regime. */
        float CadenceMaxHz{0.0F};

        /** Binding stance window, seconds; zero when no binding state presents the regime. */
        float StanceWindowS{0.0F};

        /** @return Whether \p InLimb is inside its contact window at \p InPhase. */
        [[nodiscard]] bool IsSupport(std::uint32_t InLimb, float InPhase) const noexcept;

        /** @return Support bit mask at \p InPhase; bits are 0 or 1 by construction. */
        [[nodiscard]] std::uint32_t SupportMask(float InPhase) const noexcept;

        /** @return Swing progress in [0,1]; zero inside the contact window. */
        [[nodiscard]] float SwingProgress(std::uint32_t InLimb, float InPhase) const noexcept;

        /** @return The contact window of \p InLimb; zero-width when out of range. */
        [[nodiscard]] ContactWindow GetWindow(std::uint32_t InLimb) const noexcept;
    };

    /** Per-axis hysteresis state. */
    struct PatternAxisState
    {
        std::uint32_t Selected{0U};

        std::uint32_t Pending{0U};

        std::uint32_t Counter{0U};

        std::uint8_t Initialized{0U};
    };

    /** Persistent pattern-selection state. */
    struct PatternState
    {
        PatternSelection Selection{};

        PatternAxisState Regime{};

        PatternAxisState Direction{};

        PatternAxisState Terrain{};

        std::uint8_t Primed{0U};

        std::uint32_t LastPatternId{0U};
    };

    /** Selection thresholds; written once from the PCMF configuration. */
    struct PatternSettings
    {
        /** Consecutive ticks a regime candidate must hold before it is selected. */
        std::uint32_t RegimeTicks{4U};

        /** Consecutive ticks a direction candidate must hold before it is selected. */
        std::uint32_t DirectionTicks{4U};

        /** Consecutive ticks a terrain candidate must hold before it is selected. */
        std::uint32_t TerrainTicks{6U};

        /** Support tilt in radians that selects the slope terrain class. */
        float SlopeTilt{0.105F};

        /** Step height in metres that selects the stair terrain class. */
        float StairHeight{0.08F};

        /** Speed boundary between stop and walk, metres per second. */
        float StopSpeed{0.25F};

        /** Speed boundary between walk and jog, metres per second. */
        float WalkSpeed{1.0F};

        /** Speed boundary between jog and run, metres per second. */
        float JogSpeed{2.6F};

        /** Yaw rate that selects turn-in-place at low speed, radians per second. */
        float TurnYawRate{1.2F};

        /** Aim offset that selects a turn/aim direction, radians. */
        float AimTurnAngle{0.6F};
    };

    /**
     * @brief Compose and select the discrete contact pattern.
     *
     * The selector is deterministic and allocation-free. It reads body velocity,
     * facing, yaw rate, aim, support normals, and step heights from the query.
     */
    class PatternSelector
    {
    public:
        PatternSelector() = default;

        /** Clear the hysteresis state. */
        void Reset() noexcept;

        /** @return The current state, including per-axis hysteresis counters. */
        [[nodiscard]] const PatternState& GetState() const noexcept;

        /** @return The current selected pattern. */
        [[nodiscard]] const PatternSelection& GetSelection() const noexcept;

        /** @return The pattern id selected by the previous update; zero before the first. */
        [[nodiscard]] std::uint32_t GetLastPatternId() const noexcept;

        /**
         * @brief Select the pattern for one tick.
         *
         * @param InQuery Solver-authored query.
         * @param InSettings Selection thresholds.
         * @return The selected compatible pattern with the \c Changed flag set on a
         *         pattern-id change.
         */
        const PatternSelection& Update(const Coupling::MotionQuery& InQuery,
                                       const PatternSettings& InSettings,
                                       const BindingView* InBinding = nullptr) noexcept;

        /**
         * @brief Resolve the compatibility table for one tuple.
         *
         * Fallback order is terrain, then direction, then regime. The default tuple
         * walk/forward/flat is used when no compatible tuple exists, and the
         * \c Incompatible flag is set.
         */
        static void Resolve(Coupling::ContactRegime InRegime,
                            Coupling::GaitDirection InDirection,
                            Coupling::TerrainClass InTerrain,
                            PatternSelection& OutSelection) noexcept;

        /** @return Whether \p InRegime is compatible with the other two axes. */
        [[nodiscard]] static bool IsCompatible(Coupling::ContactRegime InRegime,
                                               Coupling::GaitDirection InDirection,
                                               Coupling::TerrainClass InTerrain) noexcept;

        /** @return The deterministic id of a tuple; always nonzero. */
        [[nodiscard]] static std::uint32_t MakePatternId(Coupling::ContactRegime InRegime,
                                                         Coupling::GaitDirection InDirection,
                                                         Coupling::TerrainClass InTerrain) noexcept;

        /**
         * @brief Build the single contact-window set for a pattern.
         *
         * This is the only live producer of plant/release windows. Phase offsets, duty,
         * stride, and swing clearance come from the selected regime and direction.
         */
        static void BuildWindows(Coupling::ContactRegime InRegime,
                                 Coupling::GaitDirection InDirection,
                                 Coupling::TerrainClass InTerrain,
                                 std::uint32_t InLimbCount,
                                 PatternSelection& OutSelection) noexcept;

    private:
        /**
         * @brief Fill the binding-derived gait data for the selected regime.
         *
         * @param InBinding Binding view; an empty view leaves the built-in fallback values.
         * @param InBindingState Preferred binding state index, or 0xFFFFFFFF to resolve it by regime.
         * @param InOutSelection Resolved pattern, updated in place.
         */
        static void ApplyBinding(const BindingView& InBinding,
                                 std::uint32_t InBindingState,
                                 PatternSelection& InOutSelection) noexcept;

        /**
         * @brief Resolve the host-selected ladder state in the binding.
         *
         * The query carries zero for "no state selected", so a selected state is one-based.
         *
         * @return The binding state index, or 0xFFFFFFFF when the query names none or an
         *         out-of-range state.
         */
        static std::uint32_t ResolveLadderState(const BindingView& InBinding, std::uint32_t InLadderStateId) noexcept;

        /** @return The regime candidate from body speed and yaw demand. */
        [[nodiscard]] static Coupling::ContactRegime SelectRegime(const Coupling::MotionQuery& InQuery,
                                                                  float InAimOffset,
                                                                  const PatternSettings& InSettings) noexcept;

        /** @return The direction candidate from body velocity and aim. */
        [[nodiscard]] static Coupling::GaitDirection SelectDirection(const Coupling::MotionQuery& InQuery,
                                                                     float InAimOffset,
                                                                     const PatternSettings& InSettings) noexcept;

        /** @return The terrain candidate from support normals and step height. */
        [[nodiscard]] static Coupling::TerrainClass SelectTerrain(const Coupling::MotionQuery& InQuery,
                                                                  float& OutTilt,
                                                                  float& OutStepHeight,
                                                                  const PatternSettings& InSettings) noexcept;

        /** Apply one candidate to an axis with counter hysteresis. */
        static void UpdateAxis(PatternAxisState& InOutAxis,
                               std::uint32_t InCandidate,
                               std::uint32_t InThreshold,
                               bool InBootstrap) noexcept;

        PatternState State_{};
    };
}  // namespace Cbl::Pcmf
