// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabForceConfig.cpp
 * @brief Mapping of the shared MotionForceConfig parser onto the reference Lab tuning table.
 */

#include <AnimationLab/Lab/LabForceConfig.h>

#include <Demo/Kit/Config/MotionForceConfig.h>

#include <cstddef>
#include <utility>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        [[nodiscard]] std::vector<LabForceConfigEntry> Convert(const std::vector<Config::MotionForceEntry>& InEntries)
        {
            std::vector<LabForceConfigEntry> converted{};
            converted.reserve(InEntries.size());
            for (const Config::MotionForceEntry& entry : InEntries)
            {
                LabForceConfigEntry output{};
                output.ClipName = entry.ClipName;
                for (std::size_t leg{0U}; leg < 2U; ++leg)
                {
                    const Config::MotionForceLeg& source{entry.Legs[leg]};
                    LabLegTuning& tuning{output.Tuning.Legs[leg]};
                    tuning.ForceNewtons = source.ForceNewtons;
                    tuning.WindupSeconds = source.WindupSeconds;
                    tuning.FollowThroughSeconds = source.FollowThroughSeconds;
                    tuning.DirectionDegrees = source.DirectionDegrees;
                    tuning.BrakeCoefficient = source.BrakeCoefficient;
                    tuning.SlipLimitMeters = source.SlipLimitMeters;
                }
                converted.push_back(std::move(output));
            }
            return converted;
        }
    }  // namespace

    bool ParseLabForceConfig(std::string_view InToml,
                             std::vector<LabForceConfigEntry>& OutEntries,
                             std::string& OutError) noexcept
    {
        std::vector<Config::MotionForceEntry> entries{};
        if (!Config::ParseMotionForceConfig(InToml, entries, OutError))
        {
            OutEntries.clear();
            return false;
        }
        OutEntries = Convert(entries);
        return true;
    }

    bool LoadLabForceConfigFile(const char* InPath,
                                std::vector<LabForceConfigEntry>& OutEntries,
                                std::string& OutError) noexcept
    {
        std::vector<Config::MotionForceEntry> entries{};
        if (!Config::LoadMotionForceConfigFile(InPath, entries, OutError))
        {
            OutEntries.clear();
            return false;
        }
        OutEntries = Convert(entries);
        return true;
    }

    std::size_t ApplyLabForceConfig(LabApp& InOutApp, const std::vector<LabForceConfigEntry>& InEntries) noexcept
    {
        if (!InOutApp.MotionMatchingReady)
        {
            return 0U;
        }
        const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
        std::size_t matched{0U};
        for (const LabForceConfigEntry& entry : InEntries)
        {
            for (std::size_t clip{0U}; clip < database.Clips.size(); ++clip)
            {
                if (database.Clips[clip].Name == entry.ClipName)
                {
                    if (clip < InOutApp.ClipTuning.size())
                    {
                        InOutApp.ClipTuning[clip] = entry.Tuning;
                        ++matched;
                    }
                    break;
                }
            }
        }
        return matched;
    }
}  // namespace Cbl::Demo::AnimationLab
