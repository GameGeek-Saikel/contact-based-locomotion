// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabForceConfig.cpp
 * @brief Minimal TOML force-config parser and per-clip application.
 */

#include <AnimationLab/Lab/LabForceConfig.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>

namespace Cbl::Demo::AnimationLab
{
    namespace
    {
        [[nodiscard]] std::string Trim(std::string_view InValue) noexcept
        {
            std::size_t begin{0U};
            std::size_t end{InValue.size()};
            while ((begin < end) && std::isspace(static_cast<unsigned char>(InValue[begin])) != 0)
            {
                ++begin;
            }
            while ((end > begin) && std::isspace(static_cast<unsigned char>(InValue[end - 1U])) != 0)
            {
                --end;
            }
            return std::string{InValue.substr(begin, end - begin)};
        }

        [[nodiscard]] bool ParseFloat(std::string_view InText, float& OutValue) noexcept
        {
            std::string text{Trim(InText)};
            if (text.empty())
            {
                return false;
            }
            char* end{nullptr};
            const double value{std::strtod(text.c_str(), &end)};
            if ((end == text.c_str()) || (*end != '\0') || !std::isfinite(value))
            {
                return false;
            }
            OutValue = static_cast<float>(value);
            return true;
        }

        [[nodiscard]] bool ParseValues(std::string_view InText, std::array<float, 2>& OutValues) noexcept
        {
            const std::string text{Trim(InText)};
            if (text.empty())
            {
                return false;
            }
            if (text.front() != '[')
            {
                float value{0.0F};
                if (!ParseFloat(text, value))
                {
                    return false;
                }
                OutValues = {value, value};
                return true;
            }
            if (text.back() != ']')
            {
                return false;
            }
            const std::string inner{Trim(std::string_view{text}.substr(1U, text.size() - 2U))};
            const std::size_t comma{inner.find(',')};
            if (comma == std::string::npos)
            {
                float value{0.0F};
                if (!ParseFloat(inner, value))
                {
                    return false;
                }
                OutValues = {value, value};
                return true;
            }
            float left{0.0F};
            float right{0.0F};
            if (!ParseFloat(std::string_view{inner}.substr(0U, comma), left) ||
                !ParseFloat(std::string_view{inner}.substr(comma + 1U), right))
            {
                return false;
            }
            OutValues = {left, right};
            return true;
        }

        [[nodiscard]] bool ParseSection(std::string_view InLine, std::string& OutClip) noexcept
        {
            const std::string line{Trim(InLine)};
            if ((line.size() < 4U) || (line.front() != '[') || (line.back() != ']'))
            {
                return false;
            }
            const std::string inner{Trim(std::string_view{line}.substr(1U, line.size() - 2U))};
            constexpr std::string_view prefix{"clips."};
            if (inner.compare(0U, prefix.size(), prefix) != 0)
            {
                return false;
            }
            std::string name{Trim(std::string_view{inner}.substr(prefix.size()))};
            if ((name.size() >= 2U) && (name.front() == '"') && (name.back() == '"'))
            {
                name = name.substr(1U, name.size() - 2U);
            }
            OutClip = name;
            return !name.empty();
        }

        [[nodiscard]] bool ApplyKey(LabClipTuning& InOutTuning,
                                    std::string_view InKey,
                                    const std::array<float, 2>& InValues,
                                    std::string& OutError) noexcept
        {
            if ((InKey == "force_n") || (InKey == "windup_s") || (InKey == "follow_through_s") ||
                (InKey == "direction_deg") || (InKey == "brake_coefficient") || (InKey == "slip_limit_m"))
            {
                for (std::uint32_t leg{0U}; leg < 2U; ++leg)
                {
                    LabLegTuning& tuning{InOutTuning.Legs[leg]};
                    const float value{InValues[leg]};
                    if (InKey == "force_n")
                    {
                        if ((value < -1.0F) || (value > 100000.0F))
                        {
                            OutError = "force_n out of range";
                            return false;
                        }
                        tuning.ForceNewtons = value;
                    }
                    else if (InKey == "windup_s")
                    {
                        if ((value < -1.0F) || (value > 5.0F))
                        {
                            OutError = "windup_s out of range";
                            return false;
                        }
                        tuning.WindupSeconds = value;
                    }
                    else if (InKey == "follow_through_s")
                    {
                        if ((value < 0.0F) || (value > 5.0F))
                        {
                            OutError = "follow_through_s out of range";
                            return false;
                        }
                        tuning.FollowThroughSeconds = value;
                    }
                    else if (InKey == "direction_deg")
                    {
                        if ((value < -180.0F) || (value > 180.0F))
                        {
                            OutError = "direction_deg out of range";
                            return false;
                        }
                        tuning.DirectionDegrees = value;
                    }
                    else if (InKey == "brake_coefficient")
                    {
                        if ((value < -1.0F) || (value > 2.0F))
                        {
                            OutError = "brake_coefficient out of range";
                            return false;
                        }
                        tuning.BrakeCoefficient = value;
                    }
                    else
                    {
                        if ((value < -1.0F) || (value > 1.0F))
                        {
                            OutError = "slip_limit_m out of range";
                            return false;
                        }
                        tuning.SlipLimitMeters = value;
                    }
                }
                return true;
            }
            OutError = "unknown key: " + std::string{InKey};
            return false;
        }
    }  // namespace

    bool ParseLabForceConfig(std::string_view InToml,
                             std::vector<LabForceConfigEntry>& OutEntries,
                             std::string& OutError) noexcept
    {
        OutEntries.clear();
        OutError.clear();
        std::size_t lineNumber{0U};
        std::istringstream stream{std::string{InToml}};
        std::string raw;
        std::string currentClip;
        while (std::getline(stream, raw))
        {
            ++lineNumber;
            std::string line{Trim(raw)};
            const std::size_t comment{line.find('#')};
            if (comment != std::string::npos)
            {
                line = Trim(std::string_view{line}.substr(0U, comment));
            }
            if (line.empty())
            {
                continue;
            }
            if (line.front() == '[')
            {
                if (!ParseSection(line, currentClip))
                {
                    OutError = "line " + std::to_string(lineNumber) + ": expected [clips.\"Name\"]";
                    return false;
                }
                OutEntries.push_back(LabForceConfigEntry{});
                OutEntries.back().ClipName = currentClip;
                continue;
            }
            const std::size_t equals{line.find('=')};
            if ((equals == std::string::npos) || currentClip.empty())
            {
                OutError = "line " + std::to_string(lineNumber) + ": expected key = value";
                return false;
            }
            const std::string key{Trim(std::string_view{line}.substr(0U, equals))};
            const std::string value{Trim(std::string_view{line}.substr(equals + 1U))};
            std::array<float, 2> values{};
            if (!ParseValues(value, values))
            {
                OutError = "line " + std::to_string(lineNumber) + ": invalid value";
                return false;
            }
            if (!ApplyKey(OutEntries.back().Tuning, key, values, OutError))
            {
                OutError = "line " + std::to_string(lineNumber) + ": " + OutError;
                return false;
            }
        }
        if (OutEntries.empty())
        {
            OutError = "no [clips.\"Name\"] sections";
            return false;
        }
        return true;
    }

    bool LoadLabForceConfigFile(const char* InPath,
                                std::vector<LabForceConfigEntry>& OutEntries,
                                std::string& OutError) noexcept
    {
        OutEntries.clear();
        OutError.clear();
        std::ifstream file{InPath, std::ios::binary};
        if (!file)
        {
            OutError = "cannot open force config";
            return false;
        }
        std::ostringstream buffer;
        buffer << file.rdbuf();
        return ParseLabForceConfig(buffer.str(), OutEntries, OutError);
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
