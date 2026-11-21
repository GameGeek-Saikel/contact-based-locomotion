// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabForceConfig.h
 * @brief Designer-authored per-clip force parameters loaded from TOML.
 *
 * The kernel consumes force, windup, follow-through, direction, brake and slip
 * limits as host inputs. This file maps those parameters onto the existing
 * LabClipTuning override table by UAL clip name, so designers can tune movement
 * data without recompiling.
 */

#pragma once

#include <AnimationLab/Lab/LabState.h>

#include <string>
#include <string_view>
#include <vector>

namespace Cbl::Demo::AnimationLab
{
    struct LabForceConfigEntry
    {
        std::string ClipName{};
        LabClipTuning Tuning{};
    };

    /**
     * @brief Parse the supported TOML subset.
     *
     * Supported:
     * `[clips."Clip_Name"]`, `force_n`, `windup_s`, `follow_through_s`,
     * `direction_deg`, `brake_coefficient`, `slip_limit_m`. Values are one number
     * (both legs) or a two-element array (left, right).
     * @return false on malformed input; OutError carries the reason.
     */
    [[nodiscard]] bool ParseLabForceConfig(std::string_view InToml,
                                           std::vector<LabForceConfigEntry>& OutEntries,
                                           std::string& OutError) noexcept;

    /** Read and parse a file. */
    [[nodiscard]] bool LoadLabForceConfigFile(const char* InPath,
                                              std::vector<LabForceConfigEntry>& OutEntries,
                                              std::string& OutError) noexcept;

    /** Apply entries to the loaded UAL database by clip name; returns matched count. */
    [[nodiscard]] std::size_t ApplyLabForceConfig(LabApp& InOutApp,
                                                  const std::vector<LabForceConfigEntry>& InEntries) noexcept;
}  // namespace Cbl::Demo::AnimationLab
