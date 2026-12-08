// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ClipAnalysis.h
 * @brief Studio contact analysis for one clip: foot contact windows and ground velocity.
 *
 * The module ports the CBL Parameter Studio analyzer into the host, so the C++ demo derives the
 * same contact windows and virtual ground velocity as the Studio without loading the TypeScript
 * tool. It samples a clip on local buffers, evaluates the skinned sole probes in the Studio frame
 * (+X forward, +Y right, +Z up), and runs the same post-processing rules the Studio runs.
 *
 * @note The analysis is a pure function over the asset: it never drives AnimationPlayer and never
 *       mutates the asset. It does not throw and does not use RTTI.
 */

#pragma once

#include <Demo/Asset/GltfAsset.h>

#include <cstdint>
#include <vector>

namespace Cbl::Demo::Animation
{
    /** Number of phase samples in one baked per-foot plantedness curve. */
    inline constexpr std::uint32_t ClipPlantWeightSamples{64U};

    /** Contact detection settings; mirrors the project analysis table and the Studio defaults. */
    struct ClipAnalysisSettings
    {
        /** Base contact decision height, metres; ContactOffsetM is added per foot. */
        float EnterHeightM{0.005F};

        /**
         * Exit threshold as a multiple of the entry threshold.
         *
         * Not read by the contact rule: the Studio detector derives both edges from the sole height
         * at source frames. The field keeps the interface equal to the project analysis table.
         */
        float ExitFactor{1.0F};

        /**
         * Consecutive frames required to enter and leave contact.
         *
         * Not read by the contact rule: the Studio detector keeps runs of at least two source frames
         * on its own. The field keeps the interface equal to the project analysis table.
         */
        std::uint32_t MinFrames{2U};

        /** Analysis sampling rate, Hz. */
        std::uint32_t SampleRateHz{120U};

        /** Extra contact band per foot, metres; index 0 is the left foot, 1 the right foot. */
        float ContactOffsetM[2]{0.0F, 0.0F};

        /** True when both probes must touch; false for the Studio "any" contact mode. */
        bool BothFeet{false};

        /** True when the clip is a steady loop; a wrapped stance then counts as one plant. */
        bool Loop{true};
    };

    /** One foot contact window in clip time, seconds. */
    struct ClipContactWindow
    {
        /** Foot index: 0 left, 1 right. */
        std::uint8_t Foot{0U};

        /** Contact start, seconds. */
        float StartS{0.0F};

        /** Contact end, seconds. */
        float EndS{0.0F};
    };

    /** Contact windows and ground velocity of one clip. */
    struct ClipAnalysisResult
    {
        /**
         * Contact windows, sorted by start time and then by foot, exactly like the Studio contacts
         * array. A loop whose stance crosses the seam reports the tail and the head fragments as two
         * windows, and the Studio drops a head fragment shorter than two source frames.
         */
        std::vector<ClipContactWindow> Contacts{};

        /** Ground velocity X in the Studio frame, m/s. */
        float GroundVelocityX{0.0F};

        /** Ground velocity Y in the Studio frame, m/s. */
        float GroundVelocityY{0.0F};

        /** Ground speed, m/s: the length of the ground velocity. */
        float SpeedMps{0.0F};

        /**
         * Reference body velocity of the CBL preview seed, Studio frame, m/s.
         *
         * This is the body motion the planted soles imply: a loop uses the mean of the measured
         * loop speed profile, a one-shot uses its first loaded plant's pivot speed. The host maps
         * it into its own body frame; zero when no reference track can be built and the caller
         * must fall back to the shared ground.
         */
        float ReferenceVelocityX{0.0F};

        /** Reference body velocity Y, Studio frame, m/s. */
        float ReferenceVelocityY{0.0F};

        /** True when @ref ReferenceVelocityX and @ref ReferenceVelocityY are usable. */
        bool ReferenceValid{false};

        /**
         * @brief Maximum sole height above the clip ground, per foot, metres.
         *
         * This is the measured swing-foot clearance: the highest lowest-sole point over the
         * cycle. A stepped surface can only be climbed when its riser is below this value, so
         * the host uses it as the animation's step-height limit.
         */
        float MaxFootLiftM[2]{0.0F, 0.0F};

        /**
         * @brief Baked plantedness of each foot over clip phase, in [0, 1].
         *
         * Entry `k` is the plantedness at the phase `k / ClipPlantWeightSamples`; a host reads an
         * arbitrary phase with linear interpolation. The bake multiplies two gates:
         *
         * - The height gate is `clamp((hOff - h) / (hOff - hOn), 0, 1)`, where `h` is the signed
         *   lowest-sole height above the clip ground in metres, `hOn = EnterHeightM +
         *   ContactOffsetM[foot]`, and `hOff = hOn + max(0.02 m, 0.40 * MaxFootLiftM[foot])`.
         *   A sole at or below `hOn` reads 1; a sole at or above `hOff` reads 0.
         * - The window gate is 1 at every sample inside a detected contact range and 0 outside.
         *   It wins over the height gate: a low sole outside every range still reads 0.
         *
         * The product resamples to @ref ClipPlantWeightSamples phases and smooths with a 3-tap
         * `[0.25, 0.5, 0.25]` kernel. A loop clip resamples on a circular series whose period is
         * one wrapped clip and smooths with wrapped neighbours, so the curve is continuous across
         * the seam; a one-shot clamps at both ends.
         */
        float PlantWeight[2][ClipPlantWeightSamples]{};

        /** True when the clip could be sampled and analysed. */
        bool Valid{false};
    };

    /** One calibrated sole probe: a local point on a bone. */
    struct ClipSoleProbe
    {
        /** Node index of the anchor bone; -1 when the probe is unavailable. */
        std::int32_t Node{-1};

        /** Probe point in the bone local space, metres. */
        float Local[3]{};

        /** True when the probe was calibrated from the skinned sole. */
        bool Valid{false};
    };

    /** Probe set and contact count of one analysis run, for diagnostics. */
    struct ClipAnalysisDiagnostics
    {
        /** Heel probe per foot; index 0 is the left foot, 1 the right foot. */
        ClipSoleProbe Heel[2]{};

        /** Forefoot probe per foot. */
        ClipSoleProbe Toe[2]{};

        /** Toe-tip probe per foot. */
        ClipSoleProbe ToeTip[2]{};

        /** Number of samples the analysis took. */
        std::uint32_t SampleCount{0U};

        /** Number of contact windows the analysis kept. */
        std::uint32_t ContactCount{0U};

        /** Contact windows the analysis kept, in result order. */
        std::vector<ClipContactWindow> Contacts{};
    };

    /**
     * @brief Analyse one clip: foot contact windows and ground velocity.
     *
     * The clip is sampled between zero and its duration at the settings sample rate; the sole
     * probes come from the bind-pose skinned sole selection. Contact edges are snapped to the
     * authored source frame grid inferred from the clip keys, and the ground velocity is the shared
     * pin velocity of the detected plants. The result also carries the baked per-foot plantedness
     * curve the host reads at run time.
     *
     * @param InAsset Source asset; it must hold a skinned mesh, a skeleton, and the clip.
     * @param InClip Animation index into @p InAsset.
     * @param InSettings Contact detection settings.
     * @param OutResult Contact windows and ground velocity; zeroed when the call fails.
     * @return true when the clip was analysed.
     */
    [[nodiscard]] bool AnalyzeClip(const Asset::GltfAsset& InAsset,
                                   std::int32_t InClip,
                                   const ClipAnalysisSettings& InSettings,
                                   ClipAnalysisResult& OutResult);

    /**
     * @brief Analyse one clip and report the probe set the analysis calibrated.
     *
     * @param InAsset Source asset; it must hold a skinned mesh, a skeleton, and the clip.
     * @param InClip Animation index into @p InAsset.
     * @param InSettings Contact detection settings.
     * @param OutResult Contact windows and ground velocity; zeroed when the call fails.
     * @param OutDiagnostics Optional probe set and contact list; may be null.
     * @return true when the clip was analysed.
     */
    [[nodiscard]] bool AnalyzeClip(const Asset::GltfAsset& InAsset,
                                   std::int32_t InClip,
                                   const ClipAnalysisSettings& InSettings,
                                   ClipAnalysisResult& OutResult,
                                   ClipAnalysisDiagnostics* OutDiagnostics);
}  // namespace Cbl::Demo::Animation
