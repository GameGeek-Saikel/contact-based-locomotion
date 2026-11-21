// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoLog.cpp
 * @brief Per-run session files for the showcase layers.
 */

#include <Demo/Kit/Log/DemoLog.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace Cbl::Demo::Log
{
    namespace
    {
        constexpr std::size_t MaxFormattedMessage{2048U};

        constexpr const char* CsvHeader{
            "frame,tick,mode,terrain,primitive,preset,has_kernel,body_x,body_y,body_z,velocity_x,velocity_y,yaw,"
            "speed,force,load_left,load_right,contacts,supports,slip_left,slip_right,phase,quality,healthy"};

        [[nodiscard]] const char* LevelTag(Level InLevel) noexcept
        {
            switch (InLevel)
            {
                case Level::Debug:
                    return "DEBUG";
                case Level::Warning:
                    return "WARN ";
                case Level::Error:
                    return "ERROR";
                case Level::Info:
                default:
                    return "INFO ";
            }
        }

        [[nodiscard]] const char* LevelName(Level InLevel) noexcept
        {
            switch (InLevel)
            {
                case Level::Debug:
                    return "debug";
                case Level::Warning:
                    return "warn";
                case Level::Error:
                    return "error";
                case Level::Info:
                default:
                    return "info";
            }
        }

        /** @return UTC timestamp with millisecond precision. */
        [[nodiscard]] std::string UtcTimestamp() noexcept
        {
            using namespace std::chrono;
            const system_clock::time_point now{system_clock::now()};
            const milliseconds fraction{duration_cast<milliseconds>(now.time_since_epoch()) % 1000};
            const std::time_t seconds{system_clock::to_time_t(now)};
            std::tm calendar{};
#ifdef _WIN32
            (void)gmtime_s(&calendar, &seconds);
#else
            (void)gmtime_r(&seconds, &calendar);
#endif
            char date[32]{};
            (void)std::strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &calendar);
            char result[64]{};
            (void)std::snprintf(result, sizeof(result), "%s.%03ldZ", date, static_cast<long>(fraction.count()));
            return result;
        }

        /** @return Compact UTC stamp used in the session directory name. */
        [[nodiscard]] std::string CompactTimestamp() noexcept
        {
            using namespace std::chrono;
            const system_clock::time_point now{system_clock::now()};
            const milliseconds fraction{duration_cast<milliseconds>(now.time_since_epoch()) % 1000};
            const std::time_t seconds{system_clock::to_time_t(now)};
            std::tm calendar{};
#ifdef _WIN32
            (void)gmtime_s(&calendar, &seconds);
#else
            (void)gmtime_r(&seconds, &calendar);
#endif
            char date[32]{};
            (void)std::strftime(date, sizeof(date), "%Y%m%d-%H%M%S", &calendar);
            char result[48]{};
            (void)std::snprintf(result, sizeof(result), "%s-%03ld", date, static_cast<long>(fraction.count()));
            return result;
        }

        [[nodiscard]] std::string SanitizeToken(const std::string& InValue) noexcept
        {
            std::string result{};
            result.reserve(InValue.size());
            for (const char character : InValue)
            {
                const bool safe{((character >= 'a') && (character <= 'z')) ||
                                ((character >= 'A') && (character <= 'Z')) ||
                                ((character >= '0') && (character <= '9')) || (character == '-') || (character == '_')};
                result.push_back(safe ? character : '_');
            }
            if (result.empty())
            {
                result = "demo";
            }
            return result;
        }

        /** @return The environment value, or an empty string. */
        [[nodiscard]] std::string Environment(const char* InName) noexcept
        {
            if (InName == nullptr)
            {
                return {};
            }
            const char* value{std::getenv(InName)};
            return (value != nullptr) ? std::string{value} : std::string{};
        }

        /** @return `Build/out/logs` next to the executable, or a temp fallback. */
        [[nodiscard]] std::filesystem::path DefaultLogRoot(const std::string& InExecutablePath) noexcept
        {
            std::error_code error;
            if (!InExecutablePath.empty())
            {
                std::filesystem::path executable{std::filesystem::absolute(InExecutablePath, error)};
                if (!error)
                {
                    std::filesystem::path root{executable.parent_path() / ".." / ".." / "logs"};
                    root = root.lexically_normal();
                    error.clear();
                    std::filesystem::create_directories(root, error);
                    if (!error)
                    {
                        return root;
                    }
                }
            }
            error.clear();
            std::filesystem::path temp{std::filesystem::temp_directory_path(error)};
            if (error || temp.empty())
            {
                temp = ".";
            }
            std::filesystem::path fallback{temp / "cbl-demo-logs"};
            error.clear();
            std::filesystem::create_directories(fallback, error);
            return fallback;
        }

        [[nodiscard]] std::string FormatMessage(const char* InFormat, va_list InArgs) noexcept
        {
            if (InFormat == nullptr)
            {
                return {};
            }
            char buffer[MaxFormattedMessage]{};
            const int written{std::vsnprintf(buffer, sizeof(buffer), InFormat, InArgs)};
            if (written <= 0)
            {
                return {};
            }
            const std::size_t length{
                std::min(static_cast<std::size_t>(written), static_cast<std::size_t>(sizeof(buffer) - 1U))};
            return std::string{buffer, length};
        }

        [[nodiscard]] bool ReadWholeFile(const std::string& InPath, std::string& OutContent) noexcept
        {
            std::ifstream stream{std::filesystem::path{InPath}, std::ios::in | std::ios::binary};
            if (!stream.is_open())
            {
                return false;
            }
            std::ostringstream content{};
            content << stream.rdbuf();
            OutContent = content.str();
            return stream.good() || stream.eof();
        }

        [[nodiscard]] std::size_t CountLines(const std::string& InContent) noexcept
        {
            if (InContent.empty())
            {
                return 0U;
            }
            return static_cast<std::size_t>(std::count(InContent.begin(), InContent.end(), '\n'));
        }
    }  // namespace

    struct Session::Impl
    {
        bool Enabled{false};

        bool CaptureInput{true};

        bool Closed{false};

        Level Minimum{Level::Debug};

        std::string Directory{};

        std::string DemoPath{};

        std::string InputPath{};

        std::string CsvPath{};

        std::ofstream Demo{};

        std::ofstream InputFile{};

        std::ofstream Csv{};

        std::uint32_t Warnings{0U};

        std::uint32_t Errors{0U};
    };

    Session::~Session()
    {
        if (Data != nullptr)
        {
            if (!Data->Closed)
            {
                Summary incomplete{};
                incomplete.Result = "INCOMPLETE";
                incomplete.Note = "session ended without Finalize";
                Finalize(incomplete);
            }
            delete Data;
            Data = nullptr;
        }
    }

    bool Session::Begin(const SessionOptions& InOptions)
    {
        if (Data != nullptr)
        {
            if (!Data->Closed)
            {
                Summary incomplete{};
                incomplete.Result = "INCOMPLETE";
                incomplete.Note = "session restarted";
                Finalize(incomplete);
            }
            delete Data;
            Data = nullptr;
        }
        Data = new Impl{};
        Data->Minimum = InOptions.MinimumLevel;
        Data->CaptureInput = InOptions.CaptureInput;
        if (!InOptions.Enabled)
        {
            return false;
        }

        std::filesystem::path root{};
        if (!InOptions.LogDirectory.empty())
        {
            root = InOptions.LogDirectory;
        }
        else
        {
            const std::string environment{Environment("CBL_DEMO_LOG_DIR")};
            root = environment.empty() ? DefaultLogRoot(InOptions.ExecutablePath) : std::filesystem::path{environment};
        }
        std::error_code error{};
        root = std::filesystem::absolute(root, error);
        if (error || root.empty())
        {
            return false;
        }

        const std::string mode{SanitizeToken(InOptions.Mode.empty() ? "demo" : InOptions.Mode)};
        const std::string base{CompactTimestamp() + "-" + mode};
        std::filesystem::path directory{};
        for (std::uint32_t attempt{0U}; attempt < 100U; ++attempt)
        {
            std::filesystem::path candidate{root / base};
            if (attempt != 0U)
            {
                candidate = root / (base + "-" + std::to_string(attempt));
            }
            error.clear();
            if (std::filesystem::create_directories(candidate, error))
            {
                directory = candidate;
                break;
            }
            error.clear();
            if (!std::filesystem::exists(candidate, error))
            {
                break;
            }
        }
        if (directory.empty())
        {
            return false;
        }

        Data->Directory = directory.string();
        Data->DemoPath = (directory / "demo.log").string();
        Data->InputPath = (directory / "input.log").string();
        Data->CsvPath = (directory / "ticks.csv").string();
        Data->Demo.open(std::filesystem::path{Data->DemoPath}, std::ios::out | std::ios::trunc);
        Data->InputFile.open(std::filesystem::path{Data->InputPath}, std::ios::out | std::ios::trunc);
        Data->Csv.open(std::filesystem::path{Data->CsvPath}, std::ios::out | std::ios::trunc);
        if (!Data->Demo.is_open() || !Data->InputFile.is_open() || !Data->Csv.is_open())
        {
            Data->Demo.close();
            Data->InputFile.close();
            Data->Csv.close();
            Data->Directory.clear();
            Data->DemoPath.clear();
            Data->InputPath.clear();
            Data->CsvPath.clear();
            return false;
        }

        Data->Demo << "CBL Demo session log\n"
                   << "started=" << UtcTimestamp() << "\n"
                   << "mode=" << (InOptions.Mode.empty() ? "demo" : InOptions.Mode) << "\n"
                   << "layer=" << (InOptions.Layer.empty() ? "-" : InOptions.Layer) << "\n"
                   << "arguments=" << (InOptions.Arguments.empty() ? "-" : InOptions.Arguments) << "\n"
                   << "executable=" << (InOptions.ExecutablePath.empty() ? "-" : InOptions.ExecutablePath) << "\n"
                   << "minimum_level=" << LevelName(InOptions.MinimumLevel) << "\n"
                   << "input_capture=" << (InOptions.CaptureInput ? 1 : 0) << "\n"
                   << "---\n";
        Data->Demo.flush();
        Data->InputFile << "# input events and per-tick state\n";
        Data->InputFile.flush();
        Data->Csv << CsvHeader << '\n';
        Data->Csv << std::fixed << std::setprecision(4);
        Data->Csv.flush();
        Data->Enabled = true;
        return true;
    }

    bool Session::IsEnabled() const noexcept
    {
        return (Data != nullptr) && Data->Enabled && !Data->Closed;
    }

    const std::string& Session::GetDirectory() const noexcept
    {
        static const std::string empty{};
        return (Data != nullptr) ? Data->Directory : empty;
    }

    const std::string& Session::GetDemoLogPath() const noexcept
    {
        static const std::string empty{};
        return (Data != nullptr) ? Data->DemoPath : empty;
    }

    void Session::SetMinimumLevel(Level InLevel) noexcept
    {
        if (Data != nullptr)
        {
            Data->Minimum = InLevel;
        }
    }

    Level Session::GetMinimumLevel() const noexcept
    {
        return (Data != nullptr) ? Data->Minimum : Level::Info;
    }

    std::uint32_t Session::GetWarningCount() const noexcept
    {
        return (Data != nullptr) ? Data->Warnings : 0U;
    }

    std::uint32_t Session::GetErrorCount() const noexcept
    {
        return (Data != nullptr) ? Data->Errors : 0U;
    }

    void Session::Debug(const char* InCategory, const char* InFormat, ...)
    {
        va_list args;
        va_start(args, InFormat);
        const std::string message{FormatMessage(InFormat, args)};
        va_end(args);
        WriteRaw(Level::Debug, InCategory, message);
    }

    void Session::Info(const char* InCategory, const char* InFormat, ...)
    {
        va_list args;
        va_start(args, InFormat);
        const std::string message{FormatMessage(InFormat, args)};
        va_end(args);
        WriteRaw(Level::Info, InCategory, message);
    }

    void Session::Warn(const char* InCategory, const char* InFormat, ...)
    {
        va_list args;
        va_start(args, InFormat);
        const std::string message{FormatMessage(InFormat, args)};
        va_end(args);
        WriteRaw(Level::Warning, InCategory, message);
    }

    void Session::Error(const char* InCategory, const char* InFormat, ...)
    {
        va_list args;
        va_start(args, InFormat);
        const std::string message{FormatMessage(InFormat, args)};
        va_end(args);
        WriteRaw(Level::Error, InCategory, message);
    }

    void Session::Input(std::uint64_t InFrame, const char* InFormat, ...)
    {
        va_list args;
        va_start(args, InFormat);
        const std::string message{FormatMessage(InFormat, args)};
        va_end(args);
        InputRaw(InFrame, message);
    }

    void Session::WriteRaw(Level InLevel, const char* InCategory, const std::string& InMessage)
    {
        if ((Data == nullptr) || !Data->Enabled || Data->Closed)
        {
            return;
        }
        if (InLevel == Level::Warning)
        {
            ++Data->Warnings;
        }
        else if (InLevel == Level::Error)
        {
            ++Data->Errors;
        }
        if (static_cast<int>(InLevel) < static_cast<int>(Data->Minimum))
        {
            return;
        }
        Data->Demo << UtcTimestamp() << " [" << LevelTag(InLevel) << "] ["
                   << ((InCategory != nullptr) ? InCategory : "-") << "] " << InMessage << '\n';
        Data->Demo.flush();
    }

    void Session::InputRaw(std::uint64_t InFrame, const std::string& InMessage)
    {
        if ((Data == nullptr) || !Data->Enabled || Data->Closed || !Data->CaptureInput)
        {
            return;
        }
        Data->InputFile << UtcTimestamp() << " frame=" << InFrame << ' ' << InMessage << '\n';
        Data->InputFile.flush();
    }

    void Session::TickCsv(const TickRecord& InRecord)
    {
        if ((Data == nullptr) || !Data->Enabled || Data->Closed || !Data->Csv.is_open())
        {
            return;
        }
        Data->Csv << InRecord.Frame << ',' << InRecord.Tick << ',' << ((InRecord.Mode != nullptr) ? InRecord.Mode : "")
                  << ',' << InRecord.Terrain << ',' << InRecord.Primitive << ',' << InRecord.Preset << ','
                  << (InRecord.HasKernel ? 1 : 0) << ',' << InRecord.PositionX << ',' << InRecord.PositionY << ','
                  << InRecord.PositionZ << ',' << InRecord.VelocityX << ',' << InRecord.VelocityY << ',' << InRecord.Yaw
                  << ',' << InRecord.Speed << ',' << InRecord.TotalForce << ',' << InRecord.LoadLeft << ','
                  << InRecord.LoadRight << ',' << InRecord.Contacts << ',' << InRecord.Supports << ','
                  << InRecord.SlipLeft << ',' << InRecord.SlipRight << ',' << InRecord.Phase << ',' << InRecord.Quality
                  << ',' << (InRecord.Healthy ? 1 : 0) << '\n';
        Data->Csv.flush();
    }

    void Session::Finalize(const Summary& InSummary)
    {
        if (Data == nullptr)
        {
            return;
        }
        if (Data->Closed)
        {
            return;
        }
        if (Data->Enabled)
        {
            Data->Demo << UtcTimestamp() << " [INFO ] [summary] frames=" << InSummary.Frames
                       << " ticks=" << InSummary.Ticks << " warnings=" << Data->Warnings << " errors=" << Data->Errors
                       << " max_slip=" << InSummary.MaxSlipMeters << " max_align=" << InSummary.MaxAlignmentMeters
                       << " min_height=" << InSummary.MinBodyHeight << " max_height=" << InSummary.MaxBodyHeight
                       << " max_speed=" << InSummary.MaxSpeedMetersPerSecond
                       << " max_force=" << InSummary.MaxForceNewtons << " healthy=" << (InSummary.Healthy ? 1 : 0)
                       << " finite=" << (InSummary.Finite ? 1 : 0)
                       << " result=" << ((InSummary.Result != nullptr) ? InSummary.Result : "UNKNOWN")
                       << " note=" << ((InSummary.Note != nullptr) ? InSummary.Note : "") << '\n';
            Data->Demo << UtcTimestamp() << " [INFO ] [session] directory=" << Data->Directory << '\n';
            Data->Demo.flush();
        }
        Data->Demo.close();
        Data->InputFile.close();
        Data->Csv.close();
        Data->Closed = true;
        Data->Enabled = false;
    }

    bool Session::ValidateFiles(std::string& OutReason) const noexcept
    {
        OutReason.clear();
        if ((Data == nullptr) || !Data->Closed)
        {
            OutReason = "session is not finalized";
            return false;
        }
        if (Data->Errors != 0U)
        {
            OutReason = "session contains " + std::to_string(Data->Errors) + " error line(s)";
            return false;
        }
        std::string demoContent{};
        if (!ReadWholeFile(Data->DemoPath, demoContent))
        {
            OutReason = "demo.log is missing";
            return false;
        }
        if ((demoContent.find("[INFO ] [session]") == std::string::npos) ||
            (demoContent.find("[INFO ] [summary]") == std::string::npos))
        {
            OutReason = "demo.log is missing the session or summary marker";
            return false;
        }
        std::string csvContent{};
        if (!ReadWholeFile(Data->CsvPath, csvContent))
        {
            OutReason = "ticks.csv is missing";
            return false;
        }
        if ((csvContent.find("frame,tick,mode") == std::string::npos) || (CountLines(csvContent) < 2U))
        {
            OutReason = "ticks.csv has no data rows";
            return false;
        }
        if (Data->CaptureInput)
        {
            std::string inputContent{};
            if (!ReadWholeFile(Data->InputPath, inputContent))
            {
                OutReason = "input.log is missing";
                return false;
            }
            if (CountLines(inputContent) < 2U)
            {
                OutReason = "input.log has no input records";
                return false;
            }
        }
        return true;
    }
}  // namespace Cbl::Demo::Log
