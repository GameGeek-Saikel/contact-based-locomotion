// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DriveBankLoader.cpp
 * @brief The TOML subset parser and the per-animation bank bake.
 */

#include <Demo/Kit/Config/DriveBankLoader.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Cbl/Math/Quantization.h>
#include <Cbl/Math/Quanta.h>

namespace Cbl::Demo::Config
{
    namespace Kernel = Cbl::Kernel;

    namespace
    {
        using Kernel::Drive::Bank;
        using Kernel::Drive::BankFlag;
        using Kernel::Drive::CurveSampleCount;
        using Kernel::Drive::MaxActiveAnims;
        using Kernel::Drive::MaxContactIndices;
        using Kernel::Drive::MaxCurveIntervals;
        using Kernel::Drive::MaxExternals;
        using Kernel::Drive::MaxLimbs;
        using Kernel::Drive::MaxMedia;
        using Kernel::Drive::MaxRows;
        using Kernel::Drive::Row;

        struct Table
        {
            std::vector<std::string> Path;
            std::vector<std::pair<std::string, std::string>> Values;
        };

        struct Document
        {
            std::vector<Table> Tables;
        };

        [[nodiscard]] std::string Trim(std::string_view InText)
        {
            std::size_t first{0U};
            while ((first < InText.size()) && std::isspace(static_cast<unsigned char>(InText[first])) != 0)
            {
                ++first;
            }
            std::size_t last{InText.size()};
            while ((last > first) && std::isspace(static_cast<unsigned char>(InText[last - 1U])) != 0)
            {
                --last;
            }
            return std::string(InText.substr(first, last - first));
        }

        [[nodiscard]] std::string StripComment(std::string_view InLine)
        {
            std::string out{};
            bool quoted{false};
            for (std::size_t index{0U}; index < InLine.size(); ++index)
            {
                const char ch{InLine[index]};
                if (ch == '"')
                {
                    quoted = !quoted;
                }
                if ((ch == '#') && !quoted)
                {
                    break;
                }
                out.push_back(ch);
            }
            return out;
        }

        [[nodiscard]] std::vector<std::string> SplitPath(std::string_view InPath, std::string& OutError)
        {
            std::vector<std::string> parts{};
            std::string current{};
            bool quoted{false};
            for (std::size_t index{0U}; index < InPath.size(); ++index)
            {
                const char ch{InPath[index]};
                if (ch == '"')
                {
                    quoted = !quoted;
                    current.push_back(ch);
                    continue;
                }
                if ((ch == '.') && !quoted)
                {
                    parts.push_back(Trim(current));
                    current.clear();
                    continue;
                }
                current.push_back(ch);
            }
            if (quoted)
            {
                OutError = "unterminated quoted table segment";
                return {};
            }
            parts.push_back(Trim(current));
            for (std::string& part : parts)
            {
                if ((part.size() >= 2U) && (part.front() == '"') && (part.back() == '"'))
                {
                    part = part.substr(1U, part.size() - 2U);
                }
            }
            return parts;
        }

        [[nodiscard]] int BracketBalance(std::string_view InText)
        {
            int balance{0};
            bool quoted{false};
            for (const char ch : InText)
            {
                if (ch == '"')
                {
                    quoted = !quoted;
                }
                if (quoted)
                {
                    continue;
                }
                if (ch == '[')
                {
                    ++balance;
                }
                else if (ch == ']')
                {
                    --balance;
                }
            }
            return balance;
        }

        [[nodiscard]] bool SplitKeyValue(const std::string& InLine, std::string& OutKey, std::string& OutValue)
        {
            bool quoted{false};
            for (std::size_t index{0U}; index < InLine.size(); ++index)
            {
                const char ch{InLine[index]};
                if (ch == '"')
                {
                    quoted = !quoted;
                }
                if ((ch == '=') && !quoted)
                {
                    OutKey = Trim(std::string_view(InLine).substr(0U, index));
                    OutValue = Trim(std::string_view(InLine).substr(index + 1U));
                    return !OutKey.empty();
                }
            }
            return false;
        }

        [[nodiscard]] bool ParseDocument(std::string_view InText, Document& OutDocument, std::string& OutError)
        {
            std::istringstream input{std::string(InText)};
            std::string line{};
            Table* current{nullptr};
            while (std::getline(input, line))
            {
                line = Trim(StripComment(line));
                if (line.empty())
                {
                    continue;
                }
                if (line.front() == '[')
                {
                    if (line.back() != ']')
                    {
                        OutError = "unterminated table header";
                        return false;
                    }
                    const std::vector<std::string> path{
                        SplitPath(std::string_view(line).substr(1U, line.size() - 2U), OutError)};
                    if (!OutError.empty())
                    {
                        return false;
                    }
                    Table table{};
                    table.Path = path;
                    OutDocument.Tables.push_back(std::move(table));
                    current = &OutDocument.Tables.back();
                    continue;
                }
                std::string key{};
                std::string value{};
                if (!SplitKeyValue(line, key, value))
                {
                    OutError = "expected key = value";
                    return false;
                }
                if (value.empty())
                {
                    OutError = "empty value for key " + key;
                    return false;
                }
                if (value.front() == '[')
                {
                    int balance{BracketBalance(value)};
                    while ((balance > 0) && std::getline(input, line))
                    {
                        line = Trim(StripComment(line));
                        if (line.empty())
                        {
                            continue;
                        }
                        value.push_back(' ');
                        value.append(line);
                        balance = BracketBalance(value);
                    }
                    if (balance != 0)
                    {
                        OutError = "unterminated array for key " + key;
                        return false;
                    }
                }
                if (current == nullptr)
                {
                    if (key == "format")
                    {
                        continue;
                    }
                    OutError = "key outside a table: " + key;
                    return false;
                }
                for (const auto& entry : current->Values)
                {
                    if (entry.first == key)
                    {
                        OutError = "duplicate key " + key;
                        return false;
                    }
                }
                current->Values.emplace_back(key, value);
            }
            return true;
        }

        [[nodiscard]] const Table* FindTable(const Document& InDocument, const std::vector<std::string>& InPath)
        {
            for (const Table& table : InDocument.Tables)
            {
                if (table.Path == InPath)
                {
                    return &table;
                }
            }
            return nullptr;
        }

        [[nodiscard]] const std::string* FindValue(const Table& InTable, std::string_view InKey)
        {
            for (const auto& entry : InTable.Values)
            {
                if (entry.first == InKey)
                {
                    return &entry.second;
                }
            }
            return nullptr;
        }

        /** Quote one table-path segment so a dotted animation id survives the parser. */
        [[nodiscard]] std::string QuotePathSegment(std::string_view InSegment)
        {
            std::string out{"\""};
            for (const char ch : InSegment)
            {
                out.push_back(ch);
            }
            out.push_back('"');
            return out;
        }

        /** Serialize the parsed document back to the parser's TOML subset. */
        [[nodiscard]] std::string SerializeDocument(const Document& InDocument, std::string_view InFormat)
        {
            std::string text{"format = \""};
            text += InFormat;
            text += "\"\n";
            for (const Table& table : InDocument.Tables)
            {
                text += "\n[";
                for (std::size_t index{0U}; index < table.Path.size(); ++index)
                {
                    if (index != 0U)
                    {
                        text.push_back('.');
                    }
                    text += QuotePathSegment(table.Path[index]);
                }
                text += "]\n";
                for (const auto& entry : table.Values)
                {
                    text += entry.first;
                    text += " = ";
                    text += entry.second;
                    text.push_back('\n');
                }
            }
            return text;
        }

        /**
         * @brief Split one project document into the three views the bank bake consumes.
         *
         * The project owns the character, the tuning, and the animation/contact binding. The
         * profile owns the contact rows and the external presets. A [anim.<id>.bake] table is
         * the Phase-1 compatibility form of the binding measures; it is folded into [anim.<id>]
         * here and will disappear once the bake derives those measures from the clip analysis.
         */
        [[nodiscard]] bool BuildProjectDocuments(const Document& InProject,
                                                 const Document& InProfile,
                                                 Document& OutProfile,
                                                 Document& OutBinding,
                                                 Document& OutTuning,
                                                 std::string& OutError)
        {
            const Table* character{FindTable(InProject, {"character"})};
            if (character == nullptr)
            {
                OutError = "project: missing [character]";
                return false;
            }
            Table mergedCharacter{*character};
            if (const Table* profileCharacter{FindTable(InProfile, {"character"})})
            {
                for (const char* key : {"max_force_bw",
                                        "max_force_left",
                                        "max_force_right",
                                        "force_rise_time",
                                        "peak_power_left",
                                        "peak_power_right"})
                {
                    const std::string* value{FindValue(*profileCharacter, key)};
                    if (value == nullptr)
                    {
                        continue;
                    }
                    bool replaced{false};
                    for (auto& entry : mergedCharacter.Values)
                    {
                        if (entry.first == key)
                        {
                            entry.second = *value;
                            replaced = true;
                            break;
                        }
                    }
                    if (!replaced)
                    {
                        mergedCharacter.Values.emplace_back(key, *value);
                    }
                }
            }
            OutProfile.Tables.push_back(std::move(mergedCharacter));
            for (const Table& table : InProfile.Tables)
            {
                if (table.Path.empty())
                {
                    continue;
                }
                if ((table.Path.size() == 2U) && (table.Path[0] == "character") &&
                    ((table.Path[1] == "left") || (table.Path[1] == "right")))
                {
                    OutProfile.Tables.push_back(table);
                    continue;
                }
                if (table.Path[0] == "character")
                {
                    continue;
                }
                if ((table.Path[0] == "anim") || (table.Path[0] == "external"))
                {
                    OutProfile.Tables.push_back(table);
                }
            }
            // A project may declare only the contact parts. Synthesize the identity table for
            // each part's animation so the binding view has a row to attach the part to.
            std::vector<std::string> partAnimations{};
            for (const Table& table : InProject.Tables)
            {
                if ((table.Path.size() == 4U) && (table.Path[0] == "anim") && (table.Path[2] == "part") &&
                    (std::find(partAnimations.begin(), partAnimations.end(), table.Path[1]) == partAnimations.end()))
                {
                    partAnimations.push_back(table.Path[1]);
                }
            }
            for (const std::string& name : partAnimations)
            {
                bool hasIdentity{false};
                for (const Table& table : InProject.Tables)
                {
                    if ((table.Path.size() >= 2U) && (table.Path[0] == "anim") && (table.Path[1] == name) &&
                        ((table.Path.size() == 2U) || ((table.Path.size() == 3U) && (table.Path[2] == "bake"))))
                    {
                        hasIdentity = true;
                        break;
                    }
                }
                if (!hasIdentity)
                {
                    Table identity{};
                    identity.Path = {"anim", name};
                    OutBinding.Tables.push_back(std::move(identity));
                }
            }
            for (const Table& table : InProject.Tables)
            {
                if (table.Path.empty())
                {
                    continue;
                }
                if (table.Path[0] == "anim")
                {
                    if ((table.Path.size() == 3U) && (table.Path[2] == "bake"))
                    {
                        Table anim{};
                        anim.Path = {"anim", table.Path[1]};
                        anim.Values = table.Values;
                        OutBinding.Tables.push_back(std::move(anim));
                    }
                    else
                    {
                        OutBinding.Tables.push_back(table);
                    }
                }
                else if ((table.Path[0] == "tuning") || (table.Path[0] == "medium") || (table.Path[0] == "analysis"))
                {
                    OutTuning.Tables.push_back(table);
                }
            }
            return true;
        }

        [[nodiscard]] bool ParseNumber(std::string_view InValue, double& OutNumber)
        {
            const std::string text{Trim(InValue)};
            if (text.empty())
            {
                return false;
            }
            char* end{nullptr};
            errno = 0;
            const double value{std::strtod(text.c_str(), &end)};
            if ((errno != 0) || (end == text.c_str()) || (*end != '\0') || !std::isfinite(value))
            {
                return false;
            }
            OutNumber = value;
            return true;
        }

        [[nodiscard]] bool ParseInteger(std::string_view InValue, std::int64_t& OutInteger)
        {
            const std::string text{Trim(InValue)};
            if (text.empty())
            {
                return false;
            }
            char* end{nullptr};
            errno = 0;
            const long long value{std::strtoll(text.c_str(), &end, 10)};
            if ((errno != 0) || (end == text.c_str()) || (*end != '\0'))
            {
                return false;
            }
            OutInteger = value;
            return true;
        }

        [[nodiscard]] bool ParseString(std::string_view InValue, std::string& OutString)
        {
            const std::string text{Trim(InValue)};
            if ((text.size() < 2U) || (text.front() != '"') || (text.back() != '"'))
            {
                return false;
            }
            OutString = text.substr(1U, text.size() - 2U);
            return true;
        }

        [[nodiscard]] std::vector<std::string> SplitArray(std::string_view InValue)
        {
            std::string text{Trim(InValue)};
            if ((text.size() >= 2U) && (text.front() == '[') && (text.back() == ']'))
            {
                text = text.substr(1U, text.size() - 2U);
            }
            std::vector<std::string> items{};
            std::string current{};
            bool quoted{false};
            for (const char ch : text)
            {
                if (ch == '"')
                {
                    quoted = !quoted;
                }
                if ((ch == ',') && !quoted)
                {
                    items.push_back(Trim(current));
                    current.clear();
                    continue;
                }
                current.push_back(ch);
            }
            const std::string last{Trim(current)};
            if (!last.empty())
            {
                items.push_back(last);
            }
            return items;
        }

        [[nodiscard]] bool ParseNumberArray(std::string_view InValue, std::vector<double>& OutNumbers)
        {
            const std::vector<std::string> items{SplitArray(InValue)};
            OutNumbers.clear();
            for (const std::string& item : items)
            {
                double number{0.0};
                if (!ParseNumber(item, number))
                {
                    return false;
                }
                OutNumbers.push_back(number);
            }
            return !OutNumbers.empty();
        }

        [[nodiscard]] bool ParseIntegerArray(std::string_view InValue, std::vector<std::int64_t>& OutIntegers)
        {
            const std::vector<std::string> items{SplitArray(InValue)};
            OutIntegers.clear();
            for (const std::string& item : items)
            {
                std::int64_t number{0};
                if (!ParseInteger(item, number))
                {
                    return false;
                }
                OutIntegers.push_back(number);
            }
            return !OutIntegers.empty();
        }

        struct BindingPart
        {
            std::uint32_t Limb{0U};
            std::vector<std::uint32_t> ContactIndices{};
        };

        struct BindingAnim
        {
            std::string Regime{};
            double StanceSeconds{0.0};
            double StrideMeters{0.0};
            double CadenceMaxHz{0.0};
            std::map<std::string, BindingPart> Parts{};
        };

        struct RowSpec
        {
            std::string Anim{};
            std::string Part{};
            std::uint32_t ContactIndex{0U};
            double Friction{0.0};
            double OnsetSeconds{0.0};
            std::vector<double> Impulse{};
            std::vector<double> Shape{1.0};
        };

        struct ExternalSpec
        {
            std::string Name{};
            std::vector<double> Impulse{};
            std::vector<double> Offset{};
            double Onset{0.0};
            double Duration{0.0};
            std::vector<double> Shape{1.0};
        };

        /**
         * @brief True when the authored samples form a valid delivery shape.
         *
         * A contact row is a signed cumulative curve that ends on a positive sample, so the row
         * always nets a push along its authored direction. The curve may rise above its final
         * sample and fall back, and it may end on a plateau; the bake samples it as authored and
         * the runtime delivers its signed delta. An external preset has no reverse lobe, so its
         * samples are non-decreasing.
         */
        [[nodiscard]] bool ShapeIsValid(const std::vector<double>& InShape, bool InAllowNegative) noexcept
        {
            if (InShape.empty() || (InShape.size() > MaxCurveIntervals))
            {
                return false;
            }
            const double low{InAllowNegative ? -1.0 : 0.0};
            double previous{0.0};
            for (const double value : InShape)
            {
                if (!std::isfinite(value) || (value < low) || (value > 1.0))
                {
                    return false;
                }
                if (!InAllowNegative && (value < (previous - 1.0e-9)))
                {
                    return false;
                }
                previous = value;
            }
            return InShape.back() > 0.0;
        }

        /**
         * @brief Bake the authored shape into the fixed Q16 sample table.
         *
         * The samples are relative: they are scaled so the positive increments sum to one, which
         * makes the row impulse the gross forward lobe and the last sample the net share. The
         * curve is sampled as authored: it may rise above its final sample and fall back, or end
         * on a plateau. The runtime delivers the signed delta of the table, so the bake never
         * forces the final sample to be the maximum; only the net share has to stay positive
         * because the resolver divides the authored net by it.
         */
        void SampleShape(const std::vector<double>& InShape, std::int32_t (&OutSamples)[CurveSampleCount]) noexcept
        {
            double positive{0.0};
            double previous{0.0};
            for (const double value : InShape)
            {
                const double delta{value - previous};
                if (delta > 0.0)
                {
                    positive += delta;
                }
                previous = value;
            }
            const double scale{positive > 1.0e-9 ? 1.0 / positive : 0.0};
            const double count{static_cast<double>(InShape.size())};
            const auto at = [&InShape, count](double InS) -> double
            {
                if (InS <= 0.0)
                {
                    return 0.0;
                }
                if (InS >= 1.0)
                {
                    return InShape.back();
                }
                const double position{InS * count};
                const std::size_t index{std::min(InShape.size() - 1U, static_cast<std::size_t>(position))};
                const double fraction{position - static_cast<double>(index)};
                const double before{index == 0U ? 0.0 : InShape[index - 1U]};
                const double after{InShape[index]};
                return before + ((after - before) * fraction);
            };
            for (std::uint32_t index{0U}; index < CurveSampleCount; ++index)
            {
                const double s{static_cast<double>(index) / static_cast<double>(MaxCurveIntervals)};
                const double raw{std::round(at(s) * scale * 65536.0)};
                OutSamples[index] = static_cast<std::int32_t>(std::clamp(raw, -65536.0, 65536.0));
            }
            OutSamples[0] = 0;
            OutSamples[CurveSampleCount - 1U] = std::max<std::int32_t>(1, OutSamples[CurveSampleCount - 1U]);
        }

        /** True when every key of one profile table is one the row class allows. */
        [[nodiscard]] bool HasOnlyKeys(const Table& InTable,
                                       std::initializer_list<std::string_view> InAllowed,
                                       std::string_view InPrefix,
                                       std::string& OutError)
        {
            for (const auto& entry : InTable.Values)
            {
                bool allowed{false};
                for (const std::string_view candidate : InAllowed)
                {
                    if (entry.first == candidate)
                    {
                        allowed = true;
                        break;
                    }
                }
                if (!allowed)
                {
                    OutError = std::string(InPrefix) + ": unknown key " + entry.first;
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] bool ReadNumber(const Table& InTable,
                                      std::string_view InKey,
                                      double& OutValue,
                                      std::string& OutError)
        {
            const std::string* value{FindValue(InTable, InKey)};
            if (value == nullptr)
            {
                OutError = "missing key " + std::string(InKey);
                return false;
            }
            if (!ParseNumber(*value, OutValue))
            {
                OutError = "invalid number for key " + std::string(InKey);
                return false;
            }
            return true;
        }

        [[nodiscard]] bool ReadOptionalNumber(const Table& InTable,
                                              std::string_view InKey,
                                              double& OutValue,
                                              std::string& OutError)
        {
            const std::string* value{FindValue(InTable, InKey)};
            if (value == nullptr)
            {
                return true;
            }
            if (!ParseNumber(*value, OutValue))
            {
                OutError = "invalid number for key " + std::string(InKey);
                return false;
            }
            return true;
        }

        [[nodiscard]] bool ReadString(const Table& InTable,
                                      std::string_view InKey,
                                      std::string& OutValue,
                                      std::string& OutError)
        {
            const std::string* value{FindValue(InTable, InKey)};
            if (value == nullptr)
            {
                OutError = "missing key " + std::string(InKey);
                return false;
            }
            if (!ParseString(*value, OutValue))
            {
                OutError = "invalid string for key " + std::string(InKey);
                return false;
            }
            return true;
        }
    }  // namespace

    DriveBankLoadResult LoadDriveBank(std::string_view InProfile, std::string_view InBinding, std::string_view InTuning)
    {
        DriveBankLoadResult result{};
        Document profile{};
        Document binding{};
        Document tuning{};
        if (!ParseDocument(InProfile, profile, result.Error) || !ParseDocument(InBinding, binding, result.Error) ||
            !ParseDocument(InTuning, tuning, result.Error))
        {
            return result;
        }

        std::map<std::string, BindingAnim> bindingAnimations{};
        for (const Table& table : binding.Tables)
        {
            if ((table.Path.size() == 2U) && (table.Path[0] == "anim"))
            {
                // The project carries identity and contact parts. Timing is derived at bake
                // time; a project that omits it gets neutral defaults, and the host overrides
                // stride and speed from the field primitive table.
                BindingAnim anim{};
                anim.StanceSeconds = 1.0;
                anim.StrideMeters = 1.4;
                anim.CadenceMaxHz = 8.0;
                std::string error{};
                const auto readOptional = [&table, &error](const char* InKey, double& OutValue) -> bool
                {
                    const std::string* value{FindValue(table, InKey)};
                    if (value == nullptr)
                    {
                        return true;
                    }
                    if (!ParseNumber(*value, OutValue))
                    {
                        error = std::string("invalid ") + InKey;
                        return false;
                    }
                    return true;
                };
                if (!readOptional("stance_window_s", anim.StanceSeconds) ||
                    !readOptional("stride_m", anim.StrideMeters) || !readOptional("cadence_max_hz", anim.CadenceMaxHz))
                {
                    result.Error = "binding " + table.Path[1] + ": " + error;
                    return result;
                }
                const std::string* regimeValue{FindValue(table, "pattern_regime")};
                if ((regimeValue != nullptr) && !ParseString(*regimeValue, anim.Regime))
                {
                    result.Error = "binding " + table.Path[1] + ": invalid pattern_regime";
                    return result;
                }
                bindingAnimations[table.Path[1]] = anim;
            }
        }
        for (const Table& table : binding.Tables)
        {
            if ((table.Path.size() == 4U) && (table.Path[0] == "anim") && (table.Path[2] == "part"))
            {
                auto anim{bindingAnimations.find(table.Path[1])};
                if (anim == bindingAnimations.end())
                {
                    result.Error = "binding part without animation: " + table.Path[1];
                    return result;
                }
                double limbValue{0.0};
                std::string error{};
                if (!ReadNumber(table, "limb", limbValue, error))
                {
                    result.Error = "binding part " + table.Path[1] + "." + table.Path[3] + ": " + error;
                    return result;
                }
                const std::string* indicesValue{FindValue(table, "contact_indices")};
                if (indicesValue == nullptr)
                {
                    result.Error = "binding part " + table.Path[1] + "." + table.Path[3] + ": missing contact_indices";
                    return result;
                }
                std::vector<std::int64_t> indices{};
                if (!ParseIntegerArray(*indicesValue, indices))
                {
                    result.Error = "binding part " + table.Path[1] + "." + table.Path[3] + ": invalid contact_indices";
                    return result;
                }
                BindingPart part{};
                part.Limb =
                    static_cast<std::uint32_t>(std::clamp<std::int64_t>(std::llround(limbValue), 0, MaxLimbs - 1));
                for (const std::int64_t index : indices)
                {
                    if ((index < 0) || (index >= MaxContactIndices))
                    {
                        result.Error = "binding contact index out of range: " + table.Path[1] + "." + table.Path[3];
                        return result;
                    }
                    part.ContactIndices.push_back(static_cast<std::uint32_t>(index));
                }
                if (anim->second.Parts.find(table.Path[3]) != anim->second.Parts.end())
                {
                    result.Error = "duplicate binding part: " + table.Path[1] + "." + table.Path[3];
                    return result;
                }
                anim->second.Parts[table.Path[3]] = std::move(part);
            }
        }

        double tickRate{60.0};
        double stepsPerSecond{60.0};
        double stopSpeed{0.05};
        double slipLimit{0.08};
        double maxStepHeight{0.22};
        double maxSlopeCos{0.7071067811865476};
        if (const Table* tuningTable{FindTable(tuning, {"tuning"})})
        {
            std::string error{};
            // The tuning table is closed: an unknown key is a project error, not silently ignored.
            if (!HasOnlyKeys(*tuningTable,
                             {"tick_rate_hz",
                              "steps_per_second",
                              "stop_speed_mps",
                              "slip_limit_m",
                              "max_step_height_m",
                              "max_slope_cos"},
                             "tuning",
                             error))
            {
                result.Error = error;
                return result;
            }
            if (!ReadNumber(*tuningTable, "tick_rate_hz", tickRate, error) ||
                !ReadNumber(*tuningTable, "steps_per_second", stepsPerSecond, error) ||
                !ReadNumber(*tuningTable, "stop_speed_mps", stopSpeed, error) ||
                !ReadNumber(*tuningTable, "slip_limit_m", slipLimit, error) ||
                !ReadNumber(*tuningTable, "max_step_height_m", maxStepHeight, error) ||
                !ReadNumber(*tuningTable, "max_slope_cos", maxSlopeCos, error))
            {
                result.Error = "tuning: " + error;
                return result;
            }
        }
        else
        {
            result.Error = "tuning: missing [tuning] table";
            return result;
        }
        std::vector<DriveMediaInfo> media{};
        for (const Table& table : tuning.Tables)
        {
            if ((table.Path.size() != 2U) || (table.Path[0] != "medium"))
            {
                continue;
            }
            if (media.size() >= MaxMedia)
            {
                result.Error = "tuning: too many [medium.*] tables";
                return result;
            }
            DriveMediaInfo entry{};
            entry.Name = table.Path[1];
            std::string error{};
            if (!ReadNumber(table, "gravity_mps2", entry.Values.GravityMps2, error) ||
                !ReadNumber(table, "buoyancy", entry.Values.Buoyancy, error) ||
                !ReadNumber(table, "linear_drag_per_s", entry.Values.LinearDragPerSecond, error) ||
                !ReadNumber(table, "quadratic_drag_per_m", entry.Values.QuadraticDragPerMeter, error) ||
                !ReadNumber(table, "mu_static", entry.Values.MuStatic, error) ||
                !ReadNumber(table, "mu_kinetic", entry.Values.MuKinetic, error))
            {
                result.Error = "medium " + entry.Name + ": " + error;
                return result;
            }
            media.push_back(std::move(entry));
        }
        if (media.empty())
        {
            result.Error = "tuning: missing a [medium.*] table";
            return result;
        }
        // Optional [analysis] table: the Studio analysis settings that decide the contact frames.
        if (const Table* analysisTable{FindTable(tuning, {"analysis"})})
        {
            const auto readOptional = [&analysisTable](const char* InKey, double& OutValue) -> bool
            {
                const std::string* value{FindValue(*analysisTable, InKey)};
                if (value == nullptr)
                {
                    return true;
                }
                return ParseNumber(*value, OutValue);
            };
            double enterHeight{static_cast<double>(result.Analysis.ContactEnterHeightM)};
            double exitFactor{static_cast<double>(result.Analysis.ContactExitFactor)};
            double minFrames{static_cast<double>(result.Analysis.ContactMinFrames)};
            double sampleRate{static_cast<double>(result.Analysis.SampleRateHz)};
            double smoothing{static_cast<double>(result.Analysis.SmoothingFrames)};
            double offsetLeft{static_cast<double>(result.Analysis.ContactOffsetM[0])};
            double offsetRight{static_cast<double>(result.Analysis.ContactOffsetM[1])};
            if (!readOptional("contact_height_tolerance_m", enterHeight) ||
                !readOptional("contact_exit_factor", exitFactor) || !readOptional("contact_min_frames", minFrames) ||
                !readOptional("sample_rate_hz", sampleRate) || !readOptional("smoothing_frames", smoothing) ||
                !readOptional("left_contact_offset_m", offsetLeft) ||
                !readOptional("right_contact_offset_m", offsetRight))
            {
                result.Error = "analysis: invalid number";
                return result;
            }
            if (const std::string* mode{FindValue(*analysisTable, "contact_mode")})
            {
                std::string parsed{};
                if (!ParseString(*mode, parsed))
                {
                    result.Error = "analysis: invalid contact_mode";
                    return result;
                }
                if (parsed == "both")
                {
                    result.Analysis.ContactBothFeet = true;
                }
                else if (parsed != "any")
                {
                    result.Error = "analysis: contact_mode must be any or both";
                    return result;
                }
            }
            result.Analysis.ContactEnterHeightM = static_cast<float>(std::max(0.0, enterHeight));
            result.Analysis.ContactExitFactor = static_cast<float>(std::max(1.0, exitFactor));
            result.Analysis.ContactMinFrames = static_cast<std::uint32_t>(std::clamp(minFrames, 1.0, 120.0));
            result.Analysis.SampleRateHz = static_cast<std::uint32_t>(std::clamp(sampleRate, 1.0, 1000.0));
            result.Analysis.SmoothingFrames = static_cast<std::uint32_t>(std::clamp(smoothing, 1.0, 120.0));
            result.Analysis.ContactOffsetM[0] = static_cast<float>(offsetLeft);
            result.Analysis.ContactOffsetM[1] = static_cast<float>(offsetRight);
        }

        std::vector<RowSpec> rows{};
        for (const Table& table : profile.Tables)
        {
            if ((table.Path.size() == 4U) && (table.Path[0] == "anim"))
            {
                RowSpec row{};
                row.Anim = table.Path[1];
                row.Part = table.Path[2];
                std::int64_t contactIndex{0};
                if (!ParseInteger(table.Path[3], contactIndex) || (contactIndex < 0) ||
                    (contactIndex >= static_cast<std::int64_t>(MaxContactIndices)))
                {
                    result.Error = "profile: invalid contact index " + table.Path[3];
                    return result;
                }
                row.ContactIndex = static_cast<std::uint32_t>(contactIndex);
                if (!HasOnlyKeys(table,
                                 {"friction", "onset", "impulse", "shape"},
                                 "profile " + row.Anim + "." + row.Part,
                                 result.Error))
                {
                    return result;
                }
                std::string error{};
                if (!ReadNumber(table, "friction", row.Friction, error) ||
                    !ReadNumber(table, "onset", row.OnsetSeconds, error))
                {
                    result.Error = "profile " + row.Anim + "." + row.Part + "." + table.Path[3] + ": " + error;
                    return result;
                }
                const std::string* impulseValue{FindValue(table, "impulse")};
                if ((impulseValue == nullptr) || !ParseNumberArray(*impulseValue, row.Impulse) ||
                    (row.Impulse.size() != 3U))
                {
                    result.Error = "profile " + row.Anim + "." + row.Part + ": invalid impulse";
                    return result;
                }
                if (const std::string* shapeValue{FindValue(table, "shape")})
                {
                    if (!ParseNumberArray(*shapeValue, row.Shape) || !ShapeIsValid(row.Shape, true))
                    {
                        result.Error = "profile " + row.Anim + "." + row.Part + ": invalid shape";
                        return result;
                    }
                }
                rows.push_back(std::move(row));
            }
        }

        std::vector<ExternalSpec> externals{};
        for (const Table& table : profile.Tables)
        {
            if ((table.Path.size() == 2U) && (table.Path[0] == "external"))
            {
                ExternalSpec spec{};
                spec.Name = table.Path[1];
                if (!HasOnlyKeys(table,
                                 {"impulse", "offset", "onset", "duration", "shape"},
                                 "external " + spec.Name,
                                 result.Error))
                {
                    return result;
                }
                std::string error{};
                const std::string* impulseValue{FindValue(table, "impulse")};
                const std::string* offsetValue{FindValue(table, "offset")};
                if ((impulseValue == nullptr) || !ParseNumberArray(*impulseValue, spec.Impulse) ||
                    (spec.Impulse.size() != 3U) || (offsetValue == nullptr) ||
                    !ParseNumberArray(*offsetValue, spec.Offset) || (spec.Offset.size() != 3U))
                {
                    result.Error = "external " + spec.Name + ": invalid impulse or offset";
                    return result;
                }
                if (const std::string* value{FindValue(table, "onset")})
                {
                    if (!ParseNumber(*value, spec.Onset))
                    {
                        result.Error = "external " + spec.Name + ": invalid onset";
                        return result;
                    }
                }
                if (const std::string* value{FindValue(table, "duration")})
                {
                    if (!ParseNumber(*value, spec.Duration))
                    {
                        result.Error = "external " + spec.Name + ": invalid duration";
                        return result;
                    }
                }
                if (const std::string* shapeValue{FindValue(table, "shape")})
                {
                    if (!ParseNumberArray(*shapeValue, spec.Shape) || !ShapeIsValid(spec.Shape, false))
                    {
                        result.Error = "external " + spec.Name + ": invalid shape";
                        return result;
                    }
                }
                externals.push_back(std::move(spec));
            }
        }

        const Table* characterTable{FindTable(profile, {"character"})};
        if (characterTable == nullptr)
        {
            result.Error = "profile: missing [character]";
            return result;
        }
        double mass{0.0};
        double turnAccel{0.0};
        double pivotRateDeg{0.0};
        double maxForceBw{0.0};
        double forceRiseTime{0.0};
        std::array<double, Kernel::Drive::MaxLimbs> legPeakPowerWPerKg{};
        std::array<double, Kernel::Drive::MaxLimbs> maxForcePerLimb{};
        std::array<double, Kernel::Drive::MaxLimbs> forceRisePerLimb{};
        {
            std::string error{};
            if (!ReadNumber(*characterTable, "mass", mass, error) ||
                !ReadNumber(*characterTable, "turn_accel", turnAccel, error) ||
                !ReadNumber(*characterTable, "pivot_rate", pivotRateDeg, error) ||
                !ReadOptionalNumber(*characterTable, "max_force_bw", maxForceBw, error) ||
                !ReadOptionalNumber(*characterTable, "force_rise_time", forceRiseTime, error))
            {
                result.Error = "character: " + error;
                return result;
            }
            if (!ReadOptionalNumber(*characterTable, "peak_power_left", legPeakPowerWPerKg[0U], error) ||
                !ReadOptionalNumber(*characterTable, "peak_power_right", legPeakPowerWPerKg[1U], error))
            {
                result.Error = "character: " + error;
                return result;
            }
            for (double power : legPeakPowerWPerKg)
            {
                if (!(power >= 0.0) || !std::isfinite(power))
                {
                    result.Error = "character: peak_power_<limb> must be finite and non-negative";
                    return result;
                }
            }
            if (!ReadOptionalNumber(*characterTable, "max_force_left", maxForcePerLimb[0U], error) ||
                !ReadOptionalNumber(*characterTable, "max_force_right", maxForcePerLimb[1U], error))
            {
                result.Error = "character: " + error;
                return result;
            }
            const bool hasPerLimbForce{(FindValue(*characterTable, "max_force_left") != nullptr) ||
                                       (FindValue(*characterTable, "max_force_right") != nullptr)};
            if (!hasPerLimbForce && (maxForceBw > 0.0))
            {
                maxForcePerLimb.fill(maxForceBw);
            }
            for (double force : maxForcePerLimb)
            {
                if (!(force >= 0.0) || !std::isfinite(force))
                {
                    result.Error = "character: max_force_<limb> must be finite and non-negative";
                    return result;
                }
                maxForceBw = std::max(maxForceBw, force);
            }
            forceRisePerLimb.fill(forceRiseTime);
            for (const auto& [name, index] :
                 {std::pair<const char*, std::size_t>{"left", 0U}, std::pair<const char*, std::size_t>{"right", 1U}})
            {
                const Table* limb{FindTable(profile, {"character", name})};
                if (limb == nullptr)
                {
                    continue;
                }
                if (!ReadOptionalNumber(*limb, "max_force", maxForcePerLimb[index], error) ||
                    !ReadOptionalNumber(*limb, "peak_power", legPeakPowerWPerKg[index], error))
                {
                    result.Error = "character " + std::string{name} + ": " + error;
                    return result;
                }
                if (FindValue(*limb, "force_rise") != nullptr)
                {
                    if (!ReadOptionalNumber(*limb, "force_rise", forceRisePerLimb[index], error))
                    {
                        result.Error = "character " + std::string{name} + ": " + error;
                        return result;
                    }
                }
                else
                {
                    forceRisePerLimb[index] = forceRiseTime;
                }
                if (!(maxForcePerLimb[index] >= 0.0) || !(legPeakPowerWPerKg[index] >= 0.0) ||
                    !(forceRisePerLimb[index] >= 0.0))
                {
                    result.Error = "character " + std::string{name} + ": values must be non-negative";
                    return result;
                }
                maxForceBw = std::max(maxForceBw, maxForcePerLimb[index]);
            }
        }

        if (rows.size() > MaxRows)
        {
            result.Error = "too many drive rows";
            return result;
        }
        if (externals.size() > MaxExternals)
        {
            result.Error = "too many external presets";
            return result;
        }

        Bank& bank{result.Bank};
        bank = Bank{};
        bank.Character.Mass = Kernel::Math::QuantizeMass(mass);
        bank.Character.TurnLatAccelRaw = static_cast<std::int32_t>(std::llround(turnAccel * 1024.0));
        bank.Character.PivotYawRate = Kernel::Math::QuantizeYawRate(pivotRateDeg * 3.14159265358979323846 / 180.0);
        bank.Character.MaxForceBodyWeights = maxForceBw;
        double bankForceRise{0.0};
        for (double rise : forceRisePerLimb)
        {
            bankForceRise = std::max(bankForceRise, rise);
        }
        bank.Character.ForceRiseSeconds = bankForceRise;
        result.LegPeakPowerWattsPerKilogram = legPeakPowerWPerKg;
        result.MaxForceBodyWeights = maxForcePerLimb;
        result.ForceRiseSeconds = forceRisePerLimb;
        bank.MediaCount = static_cast<std::uint16_t>(media.size());
        for (std::size_t index{0U}; index < media.size(); ++index)
        {
            bank.Media[index] = media[index].Values;
        }
        result.Media = std::move(media);
        bank.Policy.TickRate = static_cast<std::uint32_t>(std::clamp(std::llround(tickRate), 1LL, 65535LL));
        bank.Policy.StepsPerSecond = static_cast<std::uint32_t>(std::clamp(std::llround(stepsPerSecond), 1LL, 65535LL));
        bank.Policy.StopSpeedMps = stopSpeed;
        bank.Policy.SlipLimitM = slipLimit;
        bank.Policy.MaxStepHeightM = maxStepHeight;
        bank.Policy.MaxSlopeCos = maxSlopeCos;

        std::map<std::string, std::uint32_t> animIds{};
        std::map<std::string, std::uint16_t> partIds{};
        for (const RowSpec& spec : rows)
        {
            const auto bindingAnim{bindingAnimations.find(spec.Anim)};
            if (bindingAnim == bindingAnimations.end())
            {
                result.Error = "profile animation absent from binding: " + spec.Anim;
                return result;
            }
            const auto part{bindingAnim->second.Parts.find(spec.Part)};
            if (part == bindingAnim->second.Parts.end())
            {
                result.Error = "profile part absent from binding: " + spec.Anim + "." + spec.Part;
                return result;
            }
            if (std::find(part->second.ContactIndices.begin(), part->second.ContactIndices.end(), spec.ContactIndex) ==
                part->second.ContactIndices.end())
            {
                result.Error = "profile contact index absent from binding: " + spec.Anim + "." + spec.Part + "." +
                               std::to_string(spec.ContactIndex);
                return result;
            }
            if (!(spec.Friction > 0.0) || !(spec.OnsetSeconds >= 0.0) || !(bindingAnim->second.StanceSeconds > 0.0))
            {
                result.Error = "profile row has an invalid friction, onset, or stance: " + spec.Anim;
                return result;
            }
            if (!ShapeIsValid(spec.Shape, true))
            {
                result.Error = "profile row has an invalid shape: " + spec.Anim;
                return result;
            }
            if (std::fabs(spec.Impulse[2]) > 1.0e-9)
            {
                result.Error = "profile impulse has a nonzero up component: " + spec.Anim;
                return result;
            }
            const double stanceTicks{std::ceil(bindingAnim->second.StanceSeconds * stepsPerSecond)};
            // The onset is a "no delivery before this time" bound. The Studio preview enables a
            // plant on the first tick at or after the authored onset (ceil), so the bake uses the
            // same rule: rounding down would start delivery up to half a tick early and move every
            // following tick of the row by one.
            const double onsetTicks{std::ceil(spec.OnsetSeconds * stepsPerSecond)};
            if ((!std::isfinite(stanceTicks)) || (stanceTicks < 1.0) || (stanceTicks > 65535.0) ||
                (!std::isfinite(onsetTicks)) || (onsetTicks < 0.0) || (onsetTicks >= stanceTicks))
            {
                result.Error = "profile onset does not fit the stance window: " + spec.Anim;
                return result;
            }
            if (bank.RowCount >= MaxRows)
            {
                result.Error = "too many drive rows";
                return result;
            }
            Row& row{bank.Rows[bank.RowCount]};
            row = Row{};
            if (animIds.find(spec.Anim) == animIds.end())
            {
                animIds[spec.Anim] = static_cast<std::uint32_t>(animIds.size() + 1U);
            }
            if (partIds.find(spec.Part) == partIds.end())
            {
                partIds[spec.Part] = static_cast<std::uint16_t>(partIds.size() + 1U);
            }
            row.AnimId = animIds[spec.Anim];
            row.PartId = partIds[spec.Part];
            row.LimbChannel = static_cast<std::uint8_t>(part->second.Limb);
            row.ContactIndex = static_cast<std::uint8_t>(spec.ContactIndex);
            row.StanceTicks = static_cast<std::uint16_t>(stanceTicks);
            row.OnsetTicks = static_cast<std::uint16_t>(onsetTicks);
            row.ImpulseX = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Impulse[0] / Kernel::Math::ImpulseQuantum), -2147483647LL, 2147483647LL));
            row.ImpulseY = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Impulse[1] / Kernel::Math::ImpulseQuantum), -2147483647LL, 2147483647LL));
            row.ImpulseZ = 0;
            row.FrictionQ16 =
                static_cast<std::uint32_t>(std::clamp(std::llround(spec.Friction * 65536.0), 1LL, 4294967295LL));
            SampleShape(spec.Shape, row.CurveSamples);
            ++bank.RowCount;
        }

        for (const auto& entry : bindingAnimations)
        {
            const auto animId{animIds.find(entry.first)};
            if (animId == animIds.end())
            {
                continue;
            }
            DriveAnimationInfo info{};
            info.Name = entry.first;
            info.AnimId = animId->second;
            info.Regime = entry.second.Regime;
            info.StrideMeters = entry.second.StrideMeters;
            info.CadenceMaxHz = entry.second.CadenceMaxHz;
            info.StanceSeconds = entry.second.StanceSeconds;
            result.Animations.push_back(std::move(info));
        }

        for (const ExternalSpec& spec : externals)
        {
            if (bank.ExternalCount >= MaxExternals)
            {
                result.Error = "too many external presets";
                return result;
            }
            Kernel::Drive::External& external{bank.Externals[bank.ExternalCount]};
            external = Kernel::Drive::External{};
            external.ImpulseX = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Impulse[0] / Kernel::Math::ImpulseQuantum), -2147483647LL, 2147483647LL));
            external.ImpulseY = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Impulse[1] / Kernel::Math::ImpulseQuantum), -2147483647LL, 2147483647LL));
            external.ImpulseZ = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Impulse[2] / Kernel::Math::ImpulseQuantum), -2147483647LL, 2147483647LL));
            external.OffsetX = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Offset[0] * 65536.0), -2147483647LL, 2147483647LL));
            external.OffsetY = static_cast<std::int32_t>(
                std::clamp(std::llround(spec.Offset[1] * 65536.0), -2147483647LL, 2147483647LL));
            external.OffsetZ = 0;
            external.OnsetTicks =
                static_cast<std::uint16_t>(std::clamp(std::llround(spec.Onset * stepsPerSecond), 0LL, 65535LL));
            external.DurationTicks =
                static_cast<std::uint16_t>(std::clamp(std::llround(spec.Duration * stepsPerSecond), 0LL, 65535LL));
            SampleShape(spec.Shape, external.CurveSamples);
            ++bank.ExternalCount;
        }

        const Kernel::Drive::BankValidation validation{Kernel::Drive::ValidateBank(bank)};
        if (validation.Flags != 0U)
        {
            result.Error = "bank validation failed at index " + std::to_string(validation.Index);
            return result;
        }
        result.Ok = true;
        return result;
    }

    DriveBankLoadResult LoadDriveBankFromProject(std::string_view InProject, std::string_view InProfile)
    {
        DriveBankLoadResult result{};
        Document project{};
        Document profile{};
        if (!ParseDocument(InProject, project, result.Error) || !ParseDocument(InProfile, profile, result.Error))
        {
            return result;
        }
        Document profileDoc{};
        Document bindingDoc{};
        Document tuningDoc{};
        if (!BuildProjectDocuments(project, profile, profileDoc, bindingDoc, tuningDoc, result.Error))
        {
            return result;
        }
        return LoadDriveBank(SerializeDocument(profileDoc, "cbl.profile"),
                             SerializeDocument(bindingDoc, "cbl.binding"),
                             SerializeDocument(tuningDoc, "cbl.tuning"));
    }

    namespace
    {
        [[nodiscard]] std::string ReadFile(const char* InPath, std::string& OutError)
        {
            if (InPath == nullptr)
            {
                OutError = "null file path";
                return {};
            }
            std::ifstream stream{InPath, std::ios::binary};
            if (!stream)
            {
                OutError = std::string("cannot open ") + InPath;
                return {};
            }
            std::ostringstream buffer{};
            buffer << stream.rdbuf();
            return buffer.str();
        }
    }  // namespace

    DriveBankLoadResult LoadDriveBankFromFiles(const char* InProfilePath,
                                               const char* InBindingPath,
                                               const char* InTuningPath)
    {
        DriveBankLoadResult result{};
        const std::string profile{ReadFile(InProfilePath, result.Error)};
        if (!result.Error.empty())
        {
            return result;
        }
        const std::string binding{ReadFile(InBindingPath, result.Error)};
        if (!result.Error.empty())
        {
            return result;
        }
        const std::string tuning{ReadFile(InTuningPath, result.Error)};
        if (!result.Error.empty())
        {
            return result;
        }
        return LoadDriveBank(profile, binding, tuning);
    }

    DriveBankLoadResult LoadDriveBankFromProjectFiles(const char* InProjectPath, const char* InProfilePath)
    {
        DriveBankLoadResult result{};
        const std::string project{ReadFile(InProjectPath, result.Error)};
        if (!result.Error.empty())
        {
            return result;
        }
        const std::string profile{ReadFile(InProfilePath, result.Error)};
        if (!result.Error.empty())
        {
            return result;
        }
        return LoadDriveBankFromProject(project, profile);
    }

}  // namespace Cbl::Demo::Config
