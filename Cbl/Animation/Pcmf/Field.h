// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Field.h
 * @brief Compact phase-parameterized motion field.
 *
 * The field is built once at initialization from caller-authored primitives. Each
 * primitive carries a fixed number of phase keys, and every key is a full local pose.
 * Evaluation blends keys inside a primitive and primitives by a diagonal-metric
 * distance and a top-k softmax; it does not search a pose database and does not
 * allocate.
 *
 * Contact is not part of the field. The discrete contact pattern owns support; pose
 * weights only ever blend pose values.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Skeleton.h>
#include <Cbl/Coupling/MotionData.h>

#include <cstdint>

namespace Cbl::Pcmf
{
    /** Maximum primitives in the compact field. */
    inline constexpr std::uint32_t MaxFieldPrimitives{20U};

    /** Phase keys per primitive. */
    inline constexpr std::uint32_t MaxFieldPhaseKeys{8U};

    /** Control dimensions of the field metric. */
    inline constexpr std::uint32_t MaxControlDimensions{9U};

    /** Maximum primitives blended at one evaluation. */
    inline constexpr std::uint32_t MaxFieldBlendWeights{8U};

    /** Control-dimension indices; each value is normalized before use. */
    enum class ControlDimension : std::uint32_t
    {
        Speed = 0U,

        YawRate = 1U,

        LateralVelocity = 2U,

        AimOffset = 3U,

        SupportTilt = 4U,

        StepHeight = 5U,

        LoadAsymmetry = 6U,

        PhaseRate = 7U,

        /** Signed body speed along the facing axis; negative walks backward. */
        ForwardVelocity = 8U,
    };

    /** Normalized query point in control space. */
    struct ControlPoint
    {
        float Values[MaxControlDimensions]{};
    };

    /** Build-time field settings. */
    struct FieldSettings
    {
        /** Number of primitives blended per evaluation; clamped to the display capacity. */
        std::uint32_t TopK{4U};

        /** Softmax temperature in squared normalized distance. */
        float Temperature{0.12F};

        /**
         * Requested phase keys per primitive for data builders; at most
         * \c MaxFieldPhaseKeys. \ref Field::Initialize uses each primitive's \c KeyCount.
         */
        std::uint32_t PhaseKeys{MaxFieldPhaseKeys};
    };

    /** Public description of one primitive for diagnostics and tests. */
    struct FieldPrimitiveInfo
    {
        std::uint32_t PrimitiveId{0U};

        std::uint32_t RegimeId{0U};

        std::uint32_t DirectionId{0U};

        std::uint32_t TerrainId{0U};

        std::uint32_t PhaseKeyCount{0U};

        float SpeedAnchor{0.0F};

        float Stride{1.4F};

        /** Measured world XY body-ground velocity of the clip, m/s; zero when unknown. */
        float VelocityX{0.0F};

        float VelocityY{0.0F};

        /** Reference body velocity of the CBL preview seed in the host frame, m/s. */
        float ReferenceVelocityX{0.0F};

        /** Reference body velocity Y in the host frame, m/s. */
        float ReferenceVelocityY{0.0F};

        /** One when @ref ReferenceVelocityX and @ref ReferenceVelocityY are usable. */
        std::uint8_t ReferenceValid{0U};

        /** ASCII primitive name for diagnostics and the showcase UI; may be empty. */
        char Name[40]{};

        /** ASCII authoring source (for example the UAL clip name); may be empty. */
        char SourceClip[40]{};
    };

    /**
     * @brief One primitive as build data.
     *
     * The array order passed to \ref Field::Initialize defines the primitive id.
     * Each primitive needs at least two and at most \c MaxFieldPhaseKeys keys; every
     * key is a full local pose at phase @c key / @c KeyCount.
     */
    struct FieldPrimitiveData
    {
        FieldPrimitiveInfo Info{};

        ControlPoint Anchor{};

        Pose Keys[MaxFieldPhaseKeys]{};

        std::uint32_t KeyCount{0U};
    };

    /** One evaluated weight; displayed in deterministic top-k order. */
    struct FieldWeight
    {
        std::uint32_t PrimitiveId{0U};

        Coupling::MotionFraction Weight{0U};

        float Distance{0.0F};
    };

    /** Result of one weight evaluation. */
    struct FieldWeights
    {
        std::uint32_t Count{0U};

        FieldWeight Entries[MaxFieldBlendWeights]{};
    };

    /**
     * @brief Compact motion field.
     *
     * Initialize once with a bind skeleton and caller-authored primitives. Evaluation is
     * a pure function of the control point and phase; it is deterministic,
     * allocation-free, and does not read the clock.
     */
    class Field
    {
    public:
        Field() = default;

        /**
         * @brief Build the field from caller-owned primitives.
         *
         * @param InSkeleton Bind skeleton.
         * @param InSettings Top-k and softmax settings.
         * @param InPrimitives Primitive array; owned by the caller.
         * @param InCount Number of primitives, in [1, \c MaxFieldPrimitives].
         * @return true when the field is built. Malformed skeleton or primitive data
         *         leaves the field reset.
         */
        [[nodiscard]] bool Initialize(const Skeleton& InSkeleton,
                                      const FieldSettings& InSettings,
                                      const FieldPrimitiveData* InPrimitives,
                                      std::uint32_t InCount) noexcept;

        /** Clear the built field. */
        void Reset() noexcept;

        /** @return Whether the field is built. */
        [[nodiscard]] bool IsInitialized() const noexcept;

        /** @return Number of primitives in the field. */
        [[nodiscard]] std::uint32_t GetPrimitiveCount() const noexcept;

        /** @return Number of phase keys for \p InPrimitiveId, or 0 when out of range. */
        [[nodiscard]] std::uint32_t GetPhaseKeyCount(std::uint32_t InPrimitiveId) const noexcept;

        /** @return Public primitive description; the id field is 0 when out of range. */
        [[nodiscard]] FieldPrimitiveInfo GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept;

        /** @return The configured top-k; useful for observability. */
        [[nodiscard]] std::uint32_t GetTopK() const noexcept;

        /**
         * @brief Evaluate normalized weights for \p InControl.
         *
         * Distance uses the diagonal metric. The top-k primitives are selected by
         * (distance, primitive id) and renormalized. Primitive-regime gating keeps the
         * pose inside the selected pattern family; if gating would leave nothing, the
         * whole field is used.
         */
        void EvaluateWeights(const ControlPoint& InControl,
                             std::uint32_t InPatternRegimeId,
                             FieldWeights& OutWeights) const noexcept;

        /**
         * @brief Blend the field pose at \p InPhase.
         *
         * @param InControl Control point.
         * @param InPatternRegimeId Selected contact regime used for family gating.
         * @param InPhase Body phase in [0,1).
         * @param OutPose Local pose.
         * @param OutWeights Optional evaluated weights.
         */
        void EvaluatePose(const ControlPoint& InControl,
                          std::uint32_t InPatternRegimeId,
                          float InPhase,
                          Pose& OutPose,
                          FieldWeights* OutWeights = nullptr) const noexcept;

        /** @brief Interpolate one primitive at \p InPhase (used for continuity checks). */
        void EvaluatePrimitivePose(std::uint32_t InPrimitiveId, float InPhase, Pose& OutPose) const noexcept;

    private:
        /** The public build data is also the internal representation. */
        using Primitive = FieldPrimitiveData;

        /** @return Interpolated local pose inside \p InPrimitive at \p InPhase. */
        void InterpolatePrimitive(const Primitive& InPrimitive, float InPhase, Pose& OutPose) const noexcept;

        Skeleton BindSkeleton_{};

        std::uint32_t PrimitiveCount_{0U};

        std::uint32_t TopK_{4U};

        float Temperature_{0.12F};

        Primitive Primitives_[MaxFieldPrimitives]{};

        std::uint8_t Initialized_{0U};
    };
}  // namespace Cbl::Pcmf
