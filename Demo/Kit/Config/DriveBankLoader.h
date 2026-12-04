// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveBankLoader.h
 * @brief Host-side bake of the per-animation profile, binding, and tuning into one drive bank.
 *
 * The kernel never parses text. This loader reads the three authoring documents, resolves animation
 * and part names against the binding, samples the signed curves, quantizes the rows, and validates
 * the resulting bank.
 */

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <Cbl/Core/Drive/Bank.h>

namespace Cbl::Demo::Config
{
    /** One load warning; the bank is still usable. */
    struct DriveBankWarning
    {
        /** Authoring location: animation/part/index or document key. */
        std::string Where{};

        /** Human-readable reason. */
        std::string Message{};
    };

    /** One baked animation identity and its presentation timing. */
    struct DriveAnimationInfo
    {
        /** Animation name from the binding; the host uses it for selection. */
        std::string Name{};

        /** Numeric id assigned in the bank. */
        std::uint32_t AnimId{0U};

        /** Pattern regime named by the binding. */
        std::string Regime{};

        /** Stride of one cycle, m. */
        double StrideMeters{0.0};

        /** Maximum cadence, Hz. */
        double CadenceMaxHz{0.0};

        /** Stance window, s. */
        double StanceSeconds{0.0};
    };

    /**
     * @brief Analysis settings mirrored from the Studio project.
     *
     * The host's contact detection uses these values to decide the landing and lift-off frames.
     * They are read from the optional c [analysis] table of the project tuning document, so the
     * Demo's frames come from the same numbers the Studio analysis used.
     */
    struct AnalysisSettings
    {
        /** Probe height at or below which a sample may enter contact, metres. */
        float ContactEnterHeightM{0.005F};

        /** Exit height as a multiple of the entry height. */
        float ContactExitFactor{1.0F};

        /** Consecutive frames required to enter and leave contact. */
        std::uint32_t ContactMinFrames{2U};

        /** True when both heel and toe must touch; false for either probe ("any"). */
        bool ContactBothFeet{false};

        /** Analysis sampling rate, Hz. */
        std::uint32_t SampleRateHz{120U};

        /** Moving-average window over velocities and accelerations, frames. */
        std::uint32_t SmoothingFrames{5U};

        /** Extra contact band per foot, metres; the parameter panel's per-foot contact offset. */
        float ContactOffsetM[2]{0.0F, 0.0F};
    };

    /** One parsed medium row and its authoring name, in bank order. */
    struct DriveMediaInfo
    {
        /** Table name after the medium prefix; the first in the file is the default. */
        std::string Name{};

        /** Baked medium values. */
        Kernel::Drive::Media Values{};
    };

    /** The bake result. */
    struct DriveBankLoadResult
    {
        /** The baked bank. */
        Kernel::Drive::Bank Bank{};

        /** Baked animation identities and timing. */
        std::vector<DriveAnimationInfo> Animations{};

        /** Medium rows in bank order; the first is the default. */
        std::vector<DriveMediaInfo> Media{};

        /** Peak mechanical power per limb, W/kg of body mass; zero disables that limb's cap. */
        std::array<double, Kernel::Drive::MaxLimbs> LegPeakPowerWattsPerKilogram{};

        /** Maximum support force per limb, body-weight multiples; zero disables that limb's cap. */
        std::array<double, Kernel::Drive::MaxLimbs> MaxForceBodyWeights{};

        /** First-order support loading time per limb, seconds. */
        std::array<double, Kernel::Drive::MaxLimbs> ForceRiseSeconds{};

        /** Analysis settings from the tuning document; defaults when the table is absent. */
        AnalysisSettings Analysis{};

        /** Non-fatal warnings. */
        std::vector<DriveBankWarning> Warnings{};

        /** First fatal error; empty on success. */
        std::string Error{};

        /** True when the bank validates. */
        bool Ok{false};
    };

    /**
     * @brief Bake the three documents into one drive bank.
     *
     * @param InProfile The `cbl.profile` text.
     * @param InBinding The `cbl.binding` text.
     * @param InTuning The `cbl.tuning` text.
     * @return The bank, warnings, and the first fatal error.
     */
    [[nodiscard]] DriveBankLoadResult LoadDriveBank(std::string_view InProfile,
                                                    std::string_view InBinding,
                                                    std::string_view InTuning);

    /** @brief Read and bake the three documents from files. */
    [[nodiscard]] DriveBankLoadResult LoadDriveBankFromFiles(const char* InProfilePath,
                                                             const char* InBindingPath,
                                                             const char* InTuningPath);

    /**
     * @brief Bake a `cbl.project` and a `cbl.profile` into one drive bank.
     *
     * The project carries the project-wide settings and the animation/contact binding; the profile
     * carries the contact rows. A Phase-1 project may still carry the `[anim.<id>.bake]` measures;
     * they are folded into the binding view until the bake derives them from the clip analysis.
     */
    [[nodiscard]] DriveBankLoadResult LoadDriveBankFromProject(std::string_view InProject, std::string_view InProfile);

    /** @brief Read and bake a project and a profile from files. */
    [[nodiscard]] DriveBankLoadResult LoadDriveBankFromProjectFiles(const char* InProjectPath,
                                                                    const char* InProfilePath);
}  // namespace Cbl::Demo::Config
