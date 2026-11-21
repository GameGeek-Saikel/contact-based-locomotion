// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionForceConfig.h
 * @brief Designer-authored per-clip force parameters loaded from TOML.
 *
 * The kernel consumes force, windup, follow-through, direction, brake and slip
 * limits as host inputs. This module only parses the asset and exposes neutral
 * per-leg values; the reference AnimationLab maps them to its tuning table and the
 * three-layer Demo maps them to its kernel body.
 *
 * Supported subset: `[clips."Clip_Name"]`, `force_n`, `windup_s`,
 * `follow_through_s`, `direction_deg`, `brake_coefficient`, `slip_limit_m`.
 * Values are one number (both legs) or a two-element `[left, right]` array.
 */

#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace Cbl::Demo::Config
{
    /** One leg's authored force parameters; negative keeps the implementation default. */
    struct MotionForceLeg
    {
        /** Requested drive force, N; -1 = speed servo. */
        float ForceNewtons{-1.0F};

        /** Time to full drive from stance start, s; -1 = kernel global. */
        float WindupSeconds{-1.0F};

        /** Drive convergence after leaving stance, s; 0 = cut immediately. */
        float FollowThroughSeconds{0.0F};

        /** Drive direction offset around world Y, degrees. */
        float DirectionDegrees{0.0F};

        /** Brake coefficient; -1 = kernel global. */
        float BrakeCoefficient{-1.0F};

        /** Absolute foot-slip limit, m; -1 = kernel global. */
        float SlipLimitMeters{-1.0F};
    };

    /** One authored clip. */
    struct MotionForceEntry
    {
        std::string ClipName{};

        MotionForceLeg Legs[2]{};
    };

    /**
     * @brief Parse the supported TOML subset.
     *
     * @param InToml Source text.
     * @param OutEntries Parsed entries in file order.
     * @param OutError Human-readable reason on failure.
     * @return false on malformed input, unknown keys, or out-of-range values.
     */
    [[nodiscard]] bool ParseMotionForceConfig(std::string_view InToml,
                                              std::vector<MotionForceEntry>& OutEntries,
                                              std::string& OutError) noexcept;

    /** Read and parse a file. */
    [[nodiscard]] bool LoadMotionForceConfigFile(const char* InPath,
                                                 std::vector<MotionForceEntry>& OutEntries,
                                                 std::string& OutError) noexcept;

    /** @return The entry for \p InClipName, or nullptr. */
    [[nodiscard]] const MotionForceEntry* FindMotionForceEntry(const std::vector<MotionForceEntry>& InEntries,
                                                               std::string_view InClipName) noexcept;
}  // namespace Cbl::Demo::Config
