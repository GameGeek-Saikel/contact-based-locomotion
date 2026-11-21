// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file DemoLog.h
 * @brief Per-run demo log: session files, levels, animation/physics tick records, and input history.
 *
 * The host creates one session when a showcase layer starts. The session writes three
 * files in real time under a timestamped directory:
 *
 * - `demo.log`: session header, info/warning/error lines, animation/physics tick lines,
 *   and a final summary.
 * - `input.log`: every user input event and per-tick input snapshot.
 * - `ticks.csv`: one structured row per tick for post-run inspection.
 *
 * Logging is host-side only: it never touches simulation state and is safe to disable
 * or redirect. `ValidateFiles` is the self-test hook used by CTest and the launcher.
 */

#pragma once

#include <cstdint>
#include <string>

namespace Cbl::Demo::Log
{
    /** Message level; order matters for the minimum-level filter. */
    enum class Level : std::uint8_t
    {
        Debug = 0U,

        Info = 1U,

        Warning = 2U,

        Error = 3U,
    };

    /** Session creation inputs. */
    struct SessionOptions
    {
        /** Stable mode name, for example `fused`, `physics`, or `animation`. */
        std::string Mode{};

        /** Window title or layer name. */
        std::string Layer{};

        /** Original command line, including the mode switch. */
        std::string Arguments{};

        /** Executable path, used for the default log root next to the build tree. */
        std::string ExecutablePath{};

        /** Explicit log root; empty selects `CBL_DEMO_LOG_DIR` or `<exe>/../../logs`. */
        std::string LogDirectory{};

        /** Messages below this level are not written; warnings/errors still count. */
        Level MinimumLevel{Level::Debug};

        /** False disables all session files. */
        bool Enabled{true};

        /** False stops per-event input snapshots (the header still records the setting). */
        bool CaptureInput{true};
    };

    /** End-of-session metrics written as one summary line. */
    struct Summary
    {
        std::uint64_t Frames{0U};

        std::uint64_t Ticks{0U};

        double MaxSlipMeters{0.0};

        double MaxAlignmentMeters{0.0};

        double MinBodyHeight{0.0};

        double MaxBodyHeight{0.0};

        double MaxSpeedMetersPerSecond{0.0};

        double MaxForceNewtons{0.0};

        bool Healthy{true};

        bool Finite{true};

        /** `PASS`, `WARN`, `FAIL`, or `INCOMPLETE`. */
        const char* Result{"PASS"};

        /** Short human-readable note; may be empty. */
        const char* Note{""};
    };

    /** One structured tick row for `ticks.csv`. */
    struct TickRecord
    {
        std::uint64_t Frame{0U};

        std::uint64_t Tick{0U};

        const char* Mode{""};

        std::uint32_t Terrain{0U};

        std::int32_t Primitive{-1};

        std::uint32_t Preset{0U};

        bool HasKernel{false};

        float PositionX{0.0F};

        float PositionY{0.0F};

        float PositionZ{0.0F};

        float VelocityX{0.0F};

        float VelocityY{0.0F};

        float Yaw{0.0F};

        float Speed{0.0F};

        float TotalForce{0.0F};

        float LoadLeft{0.0F};

        float LoadRight{0.0F};

        std::uint32_t Contacts{0U};

        std::uint32_t Supports{0U};

        float SlipLeft{0.0F};

        float SlipRight{0.0F};

        float Phase{0.0F};

        std::uint32_t Quality{0U};

        bool Healthy{true};
    };

    /**
     * @brief One logging session. Single-threaded; all writes flush immediately.
     *
     * The object is pimpl-backed so it stays small on the stack and its stream buffers
     * live on the heap (the Demo keeps a 1 MB Windows stack budget).
     */
    class Session
    {
    public:
        Session() = default;
        ~Session();

        Session(const Session&) = delete;
        Session& operator=(const Session&) = delete;
        Session(Session&&) = delete;
        Session& operator=(Session&&) = delete;

        /** @return true when the session directory and all three files were created. */
        [[nodiscard]] bool Begin(const SessionOptions& InOptions);

        /** @return true while the session is writing. */
        [[nodiscard]] bool IsEnabled() const noexcept;

        /** @return The session directory; empty before Begin or when disabled. */
        [[nodiscard]] const std::string& GetDirectory() const noexcept;

        /** @return The `demo.log` path; empty before Begin or when disabled. */
        [[nodiscard]] const std::string& GetDemoLogPath() const noexcept;

        /** Change the minimum level for messages written after this call. */
        void SetMinimumLevel(Level InLevel) noexcept;

        [[nodiscard]] Level GetMinimumLevel() const noexcept;

        [[nodiscard]] std::uint32_t GetWarningCount() const noexcept;

        [[nodiscard]] std::uint32_t GetErrorCount() const noexcept;

        /** Write a debug line to `demo.log`. */
        void Debug(const char* InCategory, const char* InFormat, ...);

        /** Write an info line to `demo.log`. */
        void Info(const char* InCategory, const char* InFormat, ...);

        /** Write a warning line to `demo.log`; warnings always count. */
        void Warn(const char* InCategory, const char* InFormat, ...);

        /** Write an error line to `demo.log`; errors always count. */
        void Error(const char* InCategory, const char* InFormat, ...);

        /** Append one input event or per-tick snapshot to `input.log`. */
        void Input(std::uint64_t InFrame, const char* InFormat, ...);

        /** Append one structured row to `ticks.csv`. */
        void TickCsv(const TickRecord& InRecord);

        /**
         * @brief Write the summary and close the files.
         *
         * Idempotent. The destructor finalizes with `INCOMPLETE` when the caller did not.
         */
        void Finalize(const Summary& InSummary);

        /**
         * @brief Reopen and validate the three session files.
         *
         * Requires `Finalize` first. Checks that `demo.log` contains the session and
         * summary markers, `ticks.csv` has a header and at least one row, `input.log` has
         * at least one line when capture is enabled, and no error line was written.
         *
         * @param OutReason Human-readable failure reason; empty on success.
         * @return true when the files are complete and self-consistent.
         */
        [[nodiscard]] bool ValidateFiles(std::string& OutReason) const noexcept;

    private:
        struct Impl;

        void WriteRaw(Level InLevel, const char* InCategory, const std::string& InMessage);

        void InputRaw(std::uint64_t InFrame, const std::string& InMessage);

        Impl* Data{nullptr};
    };
}  // namespace Cbl::Demo::Log
