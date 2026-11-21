// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file LabRecording.cpp
 * @brief 动画 Lab 的输入录制/回放实现。
 *
 * 从 AnimationLabMain.cpp 抽出：录制/回放是独立于可视化的一个子系统，
 * 它只依赖 LabApp 状态与 TickLab 一步，不碰窗口、渲染与 ImGui。
 */

#include <AnimationLab/Lab/LabMetrics.h>
#include <AnimationLab/Lab/LabRecording.h>

#include <SDL3/SDL.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <utility>

namespace Cbl::Demo::AnimationLab
{

    [[nodiscard]] std::string TimestampedRecordingPath()
    {
        const std::time_t now{std::time(nullptr)};
        std::tm local{};
#ifdef _WIN32
        (void)localtime_s(&local, &now);
#else
        (void)localtime_r(&now, &local);
#endif
        char name[80]{};
        std::snprintf(name,
                      sizeof(name),
                      "anim-lab-recording-%04d%02d%02d-%02d%02d%02d.csv",
                      local.tm_year + 1900,
                      local.tm_mon + 1,
                      local.tm_mday,
                      local.tm_hour,
                      local.tm_min,
                      local.tm_sec);
        // 固定写到仓库的 Build/out/recordings：不依赖启动目录，调试者可直接找到最新文件。
#ifdef CBL_DEMO_ASSET_DIR
        const std::filesystem::path repository{std::filesystem::path{CBL_DEMO_ASSET_DIR}.parent_path().parent_path()};
        const std::filesystem::path directory{repository / "Build" / "out" / "recordings"};
#else
        const std::filesystem::path directory{"Build/out/recordings"};
#endif
        std::error_code error{};
        std::filesystem::create_directories(directory, error);
        return (directory / name).string();
    }

    [[nodiscard]] const char* ClipNameAt(const LabApp& InApp, std::int32_t InClip) noexcept
    {
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= InApp.Asset.Animations.size()))
        {
            return "?";
        }
        return InApp.Asset.Animations[static_cast<std::size_t>(InClip)].Name.c_str();
    }

    void WriteRecordingHeader(
        std::FILE* InFile, const LabRecordingHeader& InHeader, std::size_t InSamples, bool InCapped, bool InAutomatic)
    {
        std::fprintf(InFile, "# CBL Animation Lab input recording format=2\n");
        std::fprintf(InFile, "# model=%s\n", InHeader.ModelPath.c_str());
        std::fprintf(InFile, "# supplement=%s\n", InHeader.SupplementPath.c_str());
        std::fprintf(InFile, "# no_supplement=%d\n", InHeader.NoSupplement ? 1 : 0);
        std::fprintf(InFile, "# root_motion=%d\n", InHeader.RootMotion ? 1 : 0);
        std::fprintf(InFile, "# no_rm_turn=%d\n", InHeader.NoRootMotionTurns ? 1 : 0);
        std::fprintf(InFile, "# diagonal=%d\n", InHeader.Diagonal ? 1 : 0);
        std::fprintf(InFile, "# pivot_lock=%d\n", InHeader.PivotLock ? 1 : 0);
        std::fprintf(InFile, "# scene=%s\n", ToString(InHeader.Scene));
        std::fprintf(InFile, "# inertialization=%d\n", InHeader.Inertialization ? 1 : 0);
        std::fprintf(InFile, "# continuous=%d\n", InHeader.Continuous ? 1 : 0);
        std::fprintf(InFile, "# move_turn_rate=%.9g\n", static_cast<double>(InHeader.MoveTurnRate));
        std::fprintf(InFile, "# fast_turn_rate=%.9g\n", static_cast<double>(InHeader.FastTurnRate));
        std::fprintf(InFile, "# fixed_dt=%.9g\n", static_cast<double>(InHeader.FixedDeltaSeconds));
        std::fprintf(InFile, "# keys_bits=W,A,D,S,Shift\n");
        std::fprintf(InFile, "# trajectory_samples=%u\n", Anim::TrajectorySampleCount);
        if (InAutomatic)
        {
            std::fprintf(InFile, "# automatic=1\n");
            std::fprintf(InFile, "# samples=streaming capped=0\n");
        }
        else
        {
            std::fprintf(InFile, "# samples=%zu capped=%d\n", InSamples, InCapped ? 1 : 0);
        }
        // 轨迹列数由 TrajectorySampleCount 决定；旧 3 段日志的列数不同，重放会按列解析失败。
        std::string columns{"tick,keys,orbit_yaw,orbit_pitch,distance,target_x,target_y,target_z,pos_x,pos_y,pos_z,"
                            "body_yaw,view_yaw,vel_x,vel_z,wish_x,wish_z"};
        for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
        {
            char trajectoryColumn[24]{};
            std::snprintf(trajectoryColumn,
                          sizeof(trajectoryColumn),
                          ",t%ux,t%uz",
                          static_cast<unsigned>(sample),
                          static_cast<unsigned>(sample));
            columns += trajectoryColumn;
        }
        columns += ",clip,cost,blend\n";
        (void)std::fputs(columns.c_str(), InFile);
    }

    void WriteRecordingRow(std::FILE* InFile, const LabApp& InApp, const LabRecordSample& InSample, std::size_t InIndex)
    {
        std::fprintf(InFile,
                     "%zu,%u,%.6f,%.6f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f",
                     InIndex,
                     InSample.Keys,
                     static_cast<double>(InSample.OrbitYaw),
                     static_cast<double>(InSample.OrbitPitch),
                     static_cast<double>(InSample.Distance),
                     static_cast<double>(InSample.Target[0]),
                     static_cast<double>(InSample.Target[1]),
                     static_cast<double>(InSample.Target[2]),
                     static_cast<double>(InSample.Position[0]),
                     static_cast<double>(InSample.Position[1]),
                     static_cast<double>(InSample.Position[2]),
                     static_cast<double>(InSample.BodyYaw),
                     static_cast<double>(InSample.ViewYaw),
                     static_cast<double>(InSample.VelocityX),
                     static_cast<double>(InSample.VelocityZ),
                     static_cast<double>(InSample.DesiredX),
                     static_cast<double>(InSample.DesiredZ));
        for (std::uint32_t sample{0U}; sample < Anim::TrajectorySampleCount; ++sample)
        {
            std::fprintf(InFile,
                         ",%.4f,%.4f",
                         static_cast<double>(InSample.Trajectory[(sample * 2U) + 0U]),
                         static_cast<double>(InSample.Trajectory[(sample * 2U) + 1U]));
        }
        std::fprintf(InFile,
                     ",%s,%.3f,%.3f\n",
                     ClipNameAt(InApp, InSample.Clip),
                     static_cast<double>(InSample.Cost),
                     static_cast<double>(InSample.Blend));
    }

    /**
     * @brief 自动统计：CSV 同目录的 `.summary.txt`，运行中每 2 s 刷新一次，退出时写 final。
     *
     * 统计片段分布、Walk_Bwd 帧、Turn 帧、换片段次数、长按移动帧、过渡帧和 body/view 最大夹角。
     * 这样不需要用户按 F9，直接把 summary 文件发给调试者即可。
     */
    void WriteRecordingSummary(const LabRecorder& InRecorder, const LabApp& InApp, bool InFinal)
    {
        if (InRecorder.Path.empty())
        {
            return;
        }
        const std::string summaryPath{InRecorder.Path + ".summary.txt"};
        std::FILE* file{std::fopen(summaryPath.c_str(), "wb")};
        if (file == nullptr)
        {
            return;
        }
        (void)InApp;
        const LabRecordingStats& stats{InRecorder.Stats};
        std::fprintf(file, "CBL Animation Lab automatic summary\n");
        std::fprintf(file, "status=%s\n", InFinal ? "final" : "live");
        std::fprintf(file, "recording=%s\n", InRecorder.Path.c_str());
        std::fprintf(file, "ticks=%zu capped=%d\n", InRecorder.Samples.size(), InRecorder.Capped ? 1 : 0);
        std::fprintf(file,
                     "clips=%zu walks=%zu bwd=%zu turns=%zu switches=%zu moving=%zu bwd_forward=%zu blend=%zu\n",
                     stats.ClipCounts.size(),
                     stats.WalkFrames,
                     stats.BackwardFrames,
                     stats.TurnFrames,
                     stats.Switches,
                     stats.MovingFrames,
                     stats.BackwardWithForwardInput,
                     stats.BlendFrames);
        std::fprintf(file, "max_body_view_deg=%.1f\n", static_cast<double>(stats.MaxBodyViewRadians * 57.2957795F));
        // 脚与地面：支撑相残差（p50/p90/max）与世界脚位单帧跳变。这两个数就是"脚是否浮空、
        // 是否被硬吸附"的直接读数，和 --fused-terrain-probe 的 soleGap/liftStep 同口径。
        if (stats.StanceGapSamples > 0U)
        {
            std::uint32_t total{0U};
            for (const std::uint32_t count : stats.StanceGapBuckets)
            {
                total += count;
            }
            std::uint32_t running{0U};
            // 用 sentinel 而不是 0：0 号桶本身是合法取值（残差 < 1 cm），拿 0 当"未设置"
            // 会让 p50 永远报成 1 cm（实测侧向横移的支撑脚其实在 0 号桶）。
            constexpr std::uint32_t Unset{0xFFFFFFFFU};
            std::uint32_t p50Bucket{Unset};
            std::uint32_t p90Bucket{Unset};
            for (std::uint32_t bucket{0U}; bucket < stats.StanceGapBuckets.size(); ++bucket)
            {
                running += stats.StanceGapBuckets[bucket];
                if ((p50Bucket == Unset) && ((running * 2U) >= total))
                {
                    p50Bucket = bucket;
                }
                if ((p90Bucket == Unset) && ((running * 10U) >= (total * 9U)))
                {
                    p90Bucket = bucket;
                }
            }
            if (p50Bucket == Unset)
            {
                p50Bucket = 0U;
            }
            if (p90Bucket == Unset)
            {
                p90Bucket = 0U;
            }
            std::fprintf(file,
                         "foot_stance_gap_m: samples=%u p50=%.2f p90=%.2f max=%.3f@t%u/f%u\n",
                         stats.StanceGapSamples,
                         static_cast<double>(p50Bucket) * 0.01,
                         static_cast<double>(p90Bucket) * 0.01,
                         static_cast<double>(stats.StanceGapMaxMeters),
                         stats.StanceGapMaxTick,
                         stats.StanceGapMaxFoot);
        }
        std::fprintf(file,
                     "foot_touch_gap_m: samples=%u max=%.3f@t%u (lowest contact point, not sole centre)\n",
                     stats.TouchdownSamples,
                     static_cast<double>(stats.TouchdownGapMaxMeters),
                     stats.TouchdownGapMaxTick);
        std::fprintf(file,
                     "foot_world_step: max=%.3f@t%u/f%u jumps=%u (threshold 0.04 m/tick)\n",
                     static_cast<double>(stats.FootWorldStepMaxMeters),
                     stats.FootWorldStepMaxTick,
                     stats.FootWorldStepMaxFoot,
                     stats.FootWorldStepJumpFrames);
        std::fprintf(file, "clip_counts:\n");
        for (const auto& entry : stats.ClipCounts)
        {
            std::fprintf(file, "%s %zu\n", entry.first.c_str(), entry.second);
        }
        (void)std::fclose(file);
    }

    void RecordLabSample(LabRecorder& InOutRecorder,
                         const LabApp& InApp,
                         const Scene::Camera& InCamera,
                         const bool* InKeys) noexcept
    {
        if (InOutRecorder.Samples.size() >= MaxRecordedSamples)
        {
            InOutRecorder.Capped = true;
            return;
        }
        LabRecordSample sample{};
        sample.Keys = (InKeys[SDL_SCANCODE_W] ? 1U : 0U) | (InKeys[SDL_SCANCODE_A] ? 2U : 0U) |
                      (InKeys[SDL_SCANCODE_D] ? 4U : 0U) | (InKeys[SDL_SCANCODE_S] ? 8U : 0U) |
                      ((InKeys[SDL_SCANCODE_LSHIFT] || InKeys[SDL_SCANCODE_RSHIFT]) ? 16U : 0U);
        sample.OrbitYaw = InCamera.GetOrbitYaw();
        sample.OrbitPitch = InCamera.GetOrbitPitch();
        sample.Distance = InCamera.GetDistance();
        const Math::Vec3 target{InCamera.GetTarget()};
        sample.Target = {target.x, target.y, target.z};
        sample.Position = {InApp.Movement.Position.x, InApp.Movement.Position.y, InApp.Movement.Position.z};
        sample.BodyYaw = InApp.Movement.Yaw;
        const Math::Vec3 view{InCamera.GetForwardDirection()};
        sample.ViewYaw = std::atan2(view.x, view.z);
        sample.VelocityX = InApp.Movement.Velocity.x;
        sample.VelocityZ = InApp.Movement.Velocity.z;
        sample.DesiredX = InApp.Movement.DesiredVelocity.x;
        sample.DesiredZ = InApp.Movement.DesiredVelocity.z;
        for (std::uint32_t index{0U}; index < Anim::TrajectorySampleCount; ++index)
        {
            sample.Trajectory[(index * 2U) + 0U] = InApp.MotionQuery.Trajectory[index].Position.X;
            sample.Trajectory[(index * 2U) + 1U] = InApp.MotionQuery.Trajectory[index].Position.Y;
        }
        sample.Clip = InApp.Player.GetClipIndex();
        sample.Cost = InApp.MotionReport.Cost;
        sample.Blend = InApp.MotionReport.TransitionWeight;
        InOutRecorder.Samples.push_back(sample);

        // 摘要按 tick 增量更新；WriteRecordingSummary 不再遍历整个 Samples。
        LabRecordingStats& stats{InOutRecorder.Stats};
        {
            // 脚与地面：支撑相残差进分桶，世界脚位单帧变化记峰值。量的是**显示姿态**（玩家
            // 真正看到的脚），与 --fused-terrain-probe 的 soleGap/liftStep 同口径。
            const FootGroundingDebug& ground{InApp.GroundingDebug};
            for (std::uint32_t foot{0U}; (foot < ground.FootCount) && (foot < Anim::MaxFeet); ++foot)
            {
                if (ground.Phase[foot] == FootGroundingPhase::Stance)
                {
                    const float gap{std::max(0.0F, ground.Clearance[foot])};
                    const std::uint32_t bucket{
                        std::min<std::uint32_t>(static_cast<std::uint32_t>(gap * 100.0F),
                                                static_cast<std::uint32_t>(stats.StanceGapBuckets.size() - 1U))};
                    ++stats.StanceGapBuckets[bucket];
                    ++stats.StanceGapSamples;
                    if (gap > stats.StanceGapMaxMeters)
                    {
                        stats.StanceGapMaxMeters = gap;
                        stats.StanceGapMaxTick = static_cast<std::uint32_t>(InOutRecorder.Samples.size());
                        stats.StanceGapMaxFoot = foot;
                    }
                }
                // 落地那一帧的接触点间隙：这是"脚是不是踩在地面上"的直接量（按最低接触点，
                // 不是鞋底中点——下楼梯是趾先着地，中点天然高出十几厘米）。
                if (stats.PreviousSoleValid[foot] && !stats.PreviousStance[foot] &&
                    (static_cast<std::uint32_t>(ground.Phase[foot]) == 1U))
                {
                    const float gap{ground.TouchdownGapMeters[foot]};
                    if (gap > stats.TouchdownGapMaxMeters)
                    {
                        stats.TouchdownGapMaxMeters = gap;
                        stats.TouchdownGapMaxTick = static_cast<std::uint32_t>(InOutRecorder.Samples.size());
                    }
                    ++stats.TouchdownSamples;
                }
                // 只在**连续两帧都是支撑相**时统计，并且量**三维**位移：只量竖直会把落地
                // 那一帧的落脚速度当成滑移，也看不见横向滑移（实测三维是竖直的 4 倍）。
                if (stats.PreviousSoleValid[foot] && stats.PreviousStance[foot] &&
                    (static_cast<std::uint32_t>(ground.Phase[foot]) == 1U))
                {
                    const float stepX{static_cast<float>(ground.SoleWorld[foot].X) - stats.PreviousSoleX[foot]};
                    const float stepY{static_cast<float>(ground.SoleWorld[foot].Y) - stats.PreviousSoleY[foot]};
                    const float stepZ{static_cast<float>(ground.SoleWorld[foot].Z) - stats.PreviousSoleZ[foot]};
                    const float step{std::sqrt((stepX * stepX) + (stepY * stepY) + (stepZ * stepZ))};
                    if (step > stats.FootWorldStepMaxMeters)
                    {
                        stats.FootWorldStepMaxMeters = step;
                        stats.FootWorldStepMaxTick = static_cast<std::uint32_t>(InOutRecorder.Samples.size());
                        stats.FootWorldStepMaxFoot = foot;
                    }
                    if (step > 0.04F)
                    {
                        ++stats.FootWorldStepJumpFrames;
                    }
                }
                stats.PreviousSoleX[foot] = static_cast<float>(ground.SoleWorld[foot].X);
                stats.PreviousSoleY[foot] = static_cast<float>(ground.SoleWorld[foot].Y);
                stats.PreviousSoleZ[foot] = static_cast<float>(ground.SoleWorld[foot].Z);
                stats.PreviousStance[foot] = (static_cast<std::uint32_t>(ground.Phase[foot]) == 1U);
                stats.PreviousSoleValid[foot] = true;
            }
        }
        const char* clipName{ClipNameAt(InApp, sample.Clip)};
        bool counted{false};
        for (auto& entry : stats.ClipCounts)
        {
            if (entry.first == clipName)
            {
                ++entry.second;
                counted = true;
                break;
            }
        }
        if (!counted)
        {
            stats.ClipCounts.emplace_back(clipName, 1U);
        }
        const bool isWalk{std::strstr(clipName, "Walk") != nullptr};
        const bool isBackward{std::strstr(clipName, "Bwd") != nullptr};
        const bool isTurn{std::strstr(clipName, "Turn") != nullptr};
        stats.WalkFrames += isWalk ? 1U : 0U;
        stats.BackwardFrames += isBackward ? 1U : 0U;
        stats.TurnFrames += isTurn ? 1U : 0U;
        const bool hasInput{(sample.Keys & 0x0FU) != 0U};
        stats.MovingFrames += hasInput ? 1U : 0U;
        const bool forwardInput{((sample.Keys & 0x01U) != 0U) || ((sample.Keys & 0x02U) != 0U) ||
                                ((sample.Keys & 0x04U) != 0U)};
        stats.BackwardWithForwardInput += (isBackward && forwardInput && ((sample.Keys & 0x08U) == 0U)) ? 1U : 0U;
        stats.BlendFrames += (sample.Blend > 0.01F) ? 1U : 0U;
        if (sample.Clip != stats.PreviousClip)
        {
            ++stats.Switches;
            stats.PreviousClip = sample.Clip;
        }
        const float bodyView{std::remainder(sample.BodyYaw - sample.ViewYaw, 6.2831853F)};
        stats.MaxBodyViewRadians = std::max(stats.MaxBodyViewRadians, std::fabs(bodyView));

        if (InOutRecorder.File != nullptr)
        {
            WriteRecordingRow(
                InOutRecorder.File, InApp, InOutRecorder.Samples.back(), InOutRecorder.Samples.size() - 1U);
            if ((InOutRecorder.Samples.size() % 60U) == 0U)
            {
                std::fflush(InOutRecorder.File);
            }
        }
        if (InOutRecorder.Samples.size() >= InOutRecorder.NextSummaryTick)
        {
            InOutRecorder.NextSummaryTick += 120U;
            if (InOutRecorder.File != nullptr)
            {
                WriteRecordingSummary(InOutRecorder, InApp, false);
            }
        }
    }

    /** @brief 打开自动流式录制；视觉模式启动即调用，不依赖 F9。 */
    [[nodiscard]] bool OpenStreamingRecording(LabRecorder& InOutRecorder)
    {
        const std::string requested{TimestampedRecordingPath()};
        std::error_code error{};
        const std::filesystem::path absolute{std::filesystem::absolute(requested, error)};
        InOutRecorder.Path = error ? requested : absolute.string();
        InOutRecorder.File = std::fopen(InOutRecorder.Path.c_str(), "wb");
        if (InOutRecorder.File == nullptr)
        {
            return false;
        }
        WriteRecordingHeader(InOutRecorder.File, InOutRecorder.Header, 0U, false, true);
        std::fflush(InOutRecorder.File);
        return true;
    }

    /** @brief 退出时写 final summary 并关闭流式 CSV；CSV 已经逐 tick 落盘。 */
    void CloseStreamingRecording(LabRecorder& InOutRecorder, const LabApp& InApp)
    {
        if (InOutRecorder.File == nullptr)
        {
            return;
        }
        WriteRecordingSummary(InOutRecorder, InApp, true);
        std::fflush(InOutRecorder.File);
        (void)std::fclose(InOutRecorder.File);
        InOutRecorder.File = nullptr;
    }

    /**
     * @brief 把内存录制写成 CSV；空路径使用带时间戳的文件名。
     * @return 成功时 OutAbsolutePath 为可直接粘贴给调试者的绝对路径。
     */
    [[nodiscard]] bool SaveLabRecording(const LabRecorder& InRecorder,
                                        const LabApp& InApp,
                                        const std::string& InPath,
                                        std::string& OutAbsolutePath)
    {
        OutAbsolutePath.clear();
        if (InRecorder.Samples.empty())
        {
            return false;
        }
        const std::string requested{(InPath.empty() ? TimestampedRecordingPath() : InPath)};
        std::error_code error{};
        const std::filesystem::path absolute{std::filesystem::absolute(requested, error)};
        const std::string path{error ? requested : absolute.string()};
        std::FILE* file{std::fopen(path.c_str(), "wb")};
        if (file == nullptr)
        {
            return false;
        }
        // 与流式录制共用一份表头：两处各写一遍会漂移（落盘版曾漏掉 continuous 与转向速率键）。
        WriteRecordingHeader(file, InRecorder.Header, InRecorder.Samples.size(), InRecorder.Capped, false);
        for (std::size_t index{0U}; index < InRecorder.Samples.size(); ++index)
        {
            WriteRecordingRow(file, InApp, InRecorder.Samples[index], index);
        }
        (void)std::fclose(file);
        OutAbsolutePath = path;
        return true;
    }

    [[nodiscard]] bool ParseRecordFloat(const char*& InOutCursor, float& OutValue) noexcept
    {
        char* end{nullptr};
        const float value{std::strtof(InOutCursor, &end)};
        if (end == InOutCursor)
        {
            return false;
        }
        OutValue = value;
        InOutCursor = end;
        if (*InOutCursor == ',')
        {
            ++InOutCursor;
        }
        return true;
    }

    [[nodiscard]] bool ParseRecordUInt(const char*& InOutCursor, std::uint32_t& OutValue) noexcept
    {
        char* end{nullptr};
        const unsigned long value{std::strtoul(InOutCursor, &end, 10)};
        if (end == InOutCursor)
        {
            return false;
        }
        OutValue = static_cast<std::uint32_t>(value);
        InOutCursor = end;
        if (*InOutCursor == ',')
        {
            ++InOutCursor;
        }
        return true;
    }

    [[nodiscard]] bool ParseRecordText(const char*& InOutCursor, std::string& OutValue)
    {
        const char* start{InOutCursor};
        while ((*InOutCursor != ',') && (*InOutCursor != '\n') && (*InOutCursor != '\r') && (*InOutCursor != '\0'))
        {
            ++InOutCursor;
        }
        OutValue.assign(start, static_cast<std::size_t>(InOutCursor - start));
        if (*InOutCursor == ',')
        {
            ++InOutCursor;
        }
        return true;
    }

    /** @brief 读取录制头 + 全部样本；供 --replay 与录制自检共用。 */
    [[nodiscard]] bool ReadLabRecording(const char* InPath,
                                        LabRecordingHeader& OutHeader,
                                        std::vector<LabReplaySample>& OutSamples)
    {
        std::FILE* file{std::fopen(InPath, "rb")};
        if (file == nullptr)
        {
            return false;
        }
        OutHeader = LabRecordingHeader{};
        OutSamples.clear();
        std::array<char, 4096> line{};
        bool sawColumns{false};
        while (std::fgets(line.data(), static_cast<int>(line.size()), file) != nullptr)
        {
            const char* cursor{line.data()};
            if (*cursor == '#')
            {
                const char* equals{std::strchr(cursor, '=')};
                if (equals == nullptr)
                {
                    continue;
                }
                const char* keyStart{cursor + 1};
                while (*keyStart == ' ')
                {
                    ++keyStart;
                }
                const std::string key{keyStart, static_cast<std::size_t>(equals - keyStart)};
                std::string text{equals + 1};
                while (!text.empty() && ((text.back() == '\n') || (text.back() == '\r')))
                {
                    text.pop_back();
                }
                if (key == "model")
                {
                    OutHeader.ModelPath = text;
                }
                else if (key == "supplement")
                {
                    OutHeader.SupplementPath = text;
                }
                else if (key == "no_supplement")
                {
                    OutHeader.NoSupplement = (text == "1");
                }
                else if (key == "root_motion")
                {
                    OutHeader.RootMotion = (text == "1");
                }
                else if (key == "no_rm_turn")
                {
                    OutHeader.NoRootMotionTurns = (text == "1");
                }
                else if (key == "diagonal")
                {
                    OutHeader.Diagonal = (text == "1");
                }
                else if (key == "pivot_lock")
                {
                    OutHeader.PivotLock = (text == "1");
                }
                else if (key == "scene")
                {
                    // 旧日志只有 flat / full；course 是新测试地形，未知值按 flat 处理。
                    if (text == "full")
                    {
                        OutHeader.Scene = LabScene::Full;
                    }
                    else if (text == "course")
                    {
                        OutHeader.Scene = LabScene::Course;
                    }
                    else
                    {
                        OutHeader.Scene = LabScene::Flat;
                    }
                }
                else if (key == "inertialization")
                {
                    OutHeader.Inertialization = (text == "1");
                }
                else if (key == "continuous")
                {
                    OutHeader.Continuous = (text == "1");
                }
                else if (key == "move_turn_rate")
                {
                    const float value{std::strtof(text.c_str(), nullptr)};
                    OutHeader.MoveTurnRate = (value > 0.0F) ? value : 0.0F;
                }
                else if (key == "fast_turn_rate")
                {
                    const float value{std::strtof(text.c_str(), nullptr)};
                    OutHeader.FastTurnRate = (value > 0.0F) ? value : 0.0F;
                }
                else if (key == "fixed_dt")
                {
                    const float value{std::strtof(text.c_str(), nullptr)};
                    if (value > 0.0F)
                    {
                        OutHeader.FixedDeltaSeconds = value;
                    }
                }
                continue;
            }
            if (std::strncmp(cursor, "tick,", 5U) == 0)
            {
                sawColumns = true;
                continue;
            }
            if (!sawColumns)
            {
                continue;
            }
            LabReplaySample sample{};
            std::uint32_t ignoredTick{0U};
            if (!ParseRecordUInt(cursor, ignoredTick) || !ParseRecordUInt(cursor, sample.Keys))
            {
                continue;
            }
            // 15 个固定字段：轨道 3 + 目标点 3 + 位置 3 + 朝向 2 + 速度 2 + wish 2；
            // 之后是 2 × TrajectorySampleCount 个轨迹分量。
            std::array<float, 15U + (Anim::TrajectorySampleCount * 2U)> values{};
            bool valid{true};
            for (float& value : values)
            {
                valid = valid && ParseRecordFloat(cursor, value);
            }
            if (!valid)
            {
                continue;
            }
            sample.OrbitYaw = values[0];
            sample.OrbitPitch = values[1];
            sample.Distance = values[2];
            sample.Target = {values[3], values[4], values[5]};
            sample.Position = {values[6], values[7], values[8]};
            sample.BodyYaw = values[9];
            sample.ViewYaw = values[10];
            sample.VelocityX = values[11];
            sample.VelocityZ = values[12];
            sample.DesiredX = values[13];
            sample.DesiredZ = values[14];
            for (std::uint32_t index{0U}; index < Anim::TrajectorySampleCount * 2U; ++index)
            {
                sample.Trajectory[index] = values[15U + index];
            }
            (void)ParseRecordText(cursor, sample.ClipName);
            if (!ParseRecordFloat(cursor, sample.Cost) || !ParseRecordFloat(cursor, sample.Blend))
            {
                continue;
            }
            OutSamples.push_back(sample);
        }
        (void)std::fclose(file);
        return !OutSamples.empty();
    }

    /**
     * @brief 逐 tick 重放录制：恢复同一初始状态，按日志设置相机/按键后调用真实 TickLab。
     * @return 重放片段序列与日志完全一致时为 true。
     */
    [[nodiscard]] bool RunReplay(LabApp& InOutApp,
                                 const LabRecordingHeader& InHeader,
                                 const std::vector<LabReplaySample>& InSamples,
                                 bool InTraceGround) noexcept
    {
        if (InSamples.empty())
        {
            std::fprintf(stderr, "replay: no samples\n");
            return false;
        }
        InOutApp.Movement = LabMoveState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, InHeader.Diagonal));
        (void)ConfigureContinuousLocomotion(InOutApp, InHeader.Continuous);
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        std::vector<std::pair<std::string, std::uint32_t>> histogram{};
        const auto countClip = [&histogram](const std::string& InName)
        {
            for (auto& entry : histogram)
            {
                if (entry.first == InName)
                {
                    ++entry.second;
                    return;
                }
            }
            histogram.emplace_back(InName, 1U);
        };
        const auto printClip =
            [&InOutApp, &camera](std::size_t InTick, const LabReplaySample& InSample, const char* InName)
        {
            std::printf("REPLAY_T t=%zu keys=%u clip=%s body=%.1f view=%.1f ref=%s blend=%.2f\n",
                        InTick,
                        InSample.Keys,
                        InName,
                        static_cast<double>(InOutApp.Movement.Yaw * 57.2957795F),
                        static_cast<double>(std::atan2(camera.GetForwardDirection().x, camera.GetForwardDirection().z) *
                                            57.2957795F),
                        InSample.ClipName.c_str(),
                        static_cast<double>(InOutApp.MotionReport.TransitionWeight));
        };
        std::uint32_t mismatches{0U};
        std::uint32_t switches{0U};
        std::uint32_t backwardFrames{0U};
        std::uint32_t turnFrames{0U};
        const bool trackLegs{InOutApp.MotionMatchingReady};
        LabLegMetrics legs{};
        LabLegMetrics lastLegs{};
        float minimumLift{0.0F};
        float maximumLift{0.0F};
        float maximumAbsLift{0.0F};
        std::size_t maximumAbsLiftTick{0U};
        std::string maximumAbsLiftClip{};
        float minimumRootOffset{0.0F};
        float maximumRootOffset{0.0F};
        float lastMinimumLift{0.0F};
        float lastMaximumLift{0.0F};
        float lastMaximumAbsLift{0.0F};
        std::size_t lastMaximumAbsLiftTick{0U};
        std::string lastMaximumAbsLiftClip{};
        const std::size_t lastWindowStart{(InSamples.size() > 500U) ? (InSamples.size() - 500U) : 0U};
        float maxViewBody{0.0F};
        float maxWishBody{0.0F};
        std::string previousClip{};
        for (std::size_t index{0U}; index < InSamples.size(); ++index)
        {
            const LabReplaySample& sample{InSamples[index]};
            keys.fill(false);
            keys[SDL_SCANCODE_W] = (sample.Keys & 1U) != 0U;
            keys[SDL_SCANCODE_A] = (sample.Keys & 2U) != 0U;
            keys[SDL_SCANCODE_D] = (sample.Keys & 4U) != 0U;
            keys[SDL_SCANCODE_S] = (sample.Keys & 8U) != 0U;
            const bool sprint{(sample.Keys & 16U) != 0U};
            keys[SDL_SCANCODE_LSHIFT] = sprint;
            keys[SDL_SCANCODE_RSHIFT] = sprint;
            camera.SetOrbitAngles(sample.OrbitYaw, sample.OrbitPitch);
            camera.SetDistance(sample.Distance);
            camera.SetTarget({sample.Target[0], sample.Target[1], sample.Target[2]});
            TickLab(
                InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), InHeader.FixedDeltaSeconds, moveConfig);
            if (InTraceGround)
            {
                const FootGroundingDebug& ground{InOutApp.GroundingDebug};
                std::printf("GROUND t=%zu keys=%u clip=%s y=%.3f root=%+.3f po=%+.3f blend=%.2f",
                            index,
                            sample.Keys,
                            sample.ClipName.c_str(),
                            static_cast<double>(InOutApp.Movement.Position.y),
                            static_cast<double>(ground.RootOffset),
                            static_cast<double>(InOutApp.MotionReport.PoseOffset.Y),
                            static_cast<double>(InOutApp.MotionReport.TransitionWeight));
                for (std::uint32_t foot{0U}; foot < ground.FootCount; ++foot)
                {
                    std::printf(" | f%u ph%u clr%+.3f lift%+.3f rest%+.3f p%.2f sole=%.3f surf=%.3f flags=%u",
                                foot,
                                static_cast<unsigned>(ground.Phase[foot]),
                                static_cast<double>(ground.Clearance[foot]),
                                static_cast<double>(ground.Lift[foot]),
                                static_cast<double>(ground.RestShift[foot]),
                                static_cast<double>(ground.PitchWeight[foot]),
                                static_cast<double>(ground.SoleWorld[foot].Y),
                                static_cast<double>(ground.SurfaceHeight[foot]),
                                ground.Flags[foot]);
                }
                // 内核侧逐 tick 读数：坡上驱动走切平面（SlopeDrive）还是水平伺服，
                // 以及请求/实际推进与沿坡速率。行走上坡往左右飘只有这几个量能区分。
                {
                    const Math::Vec3 velocity{InOutApp.Movement.Velocity};
                    const float yaw{InOutApp.Movement.Yaw};
                    const float lateral{(-velocity.x * std::cos(yaw)) + (velocity.z * std::sin(yaw))};
                    const LabKernelState& kernel{InOutApp.Kernel};
                    const Math::Vec3 wish{InOutApp.Movement.RequestedVelocity};
                    const float wishSpeed{std::sqrt((wish.x * wish.x) + (wish.z * wish.z))};
                    const float velocitySpeed{std::sqrt((velocity.x * velocity.x) + (velocity.z * velocity.z))};
                    float wishAngle{0.0F};
                    if ((wishSpeed > 1.0e-4F) && (velocitySpeed > 1.0e-4F))
                    {
                        const float dot{(velocity.x * wish.x) + (velocity.z * wish.z)};
                        wishAngle = std::acos(std::clamp(dot / (wishSpeed * velocitySpeed), -1.0F, 1.0F)) * 57.2957795F;
                    }
                    std::printf(" k p=%.2f,%.2f n=%.2f,%.2f yaw=%.0f wish=%.2f,%.2f wang=%.0f v=%.2f,%.2f lat=%+.2f "
                                "req=%.2f prop=%.2f vt=%.2f sc=%.3f ss=%.3f sd=%u "
                                "sfo=%u bc=%u cn=%.0f st=%u",
                                static_cast<double>(InOutApp.Movement.Position.x),
                                static_cast<double>(InOutApp.Movement.Position.z),
                                static_cast<double>(kernel.Ground.NormalX) / 32768.0,
                                static_cast<double>(kernel.Ground.NormalY) / 32768.0,
                                static_cast<double>(yaw * 57.2957795F),
                                static_cast<double>(wish.x),
                                static_cast<double>(wish.z),
                                static_cast<double>(wishAngle),
                                static_cast<double>(velocity.x),
                                static_cast<double>(velocity.z),
                                static_cast<double>(lateral),
                                static_cast<double>(kernel.RequestedAccelMps2),
                                static_cast<double>(kernel.PropulsionAccelMps2),
                                static_cast<double>(kernel.SlopeTangentSpeedMps),
                                static_cast<double>(kernel.SlopeCosTheta),
                                static_cast<double>(kernel.SlopeSinTheta),
                                kernel.SlopeDrive ? 1U : 0U,
                                kernel.SlopeFeedForwardOnly ? 1U : 0U,
                                kernel.BudgetPointCount,
                                static_cast<double>(kernel.CarriedNormalNewtons),
                                static_cast<unsigned>(kernel.StanceFootCount));
                }
                std::printf("\n");
            }
            if (trackLegs)
            {
                if (index == lastWindowStart)
                {
                    lastLegs.Reset();
                    lastMinimumLift = 0.0F;
                    lastMaximumLift = 0.0F;
                    lastMaximumAbsLift = 0.0F;
                }
                legs.Sample(InOutApp);
                lastLegs.Sample(InOutApp);
                for (std::uint32_t foot{0U}; foot < InOutApp.GroundingDebug.FootCount; ++foot)
                {
                    const float lift{InOutApp.GroundingDebug.Lift[foot]};
                    minimumLift = std::min(minimumLift, lift);
                    maximumLift = std::max(maximumLift, lift);
                    lastMinimumLift = std::min(lastMinimumLift, lift);
                    lastMaximumLift = std::max(lastMaximumLift, lift);
                    if (std::fabs(lift) > maximumAbsLift)
                    {
                        maximumAbsLift = std::fabs(lift);
                        maximumAbsLiftTick = index;
                        maximumAbsLiftClip = ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex());
                    }
                    if (std::fabs(lift) > lastMaximumAbsLift)
                    {
                        lastMaximumAbsLift = std::fabs(lift);
                        lastMaximumAbsLiftTick = index;
                        lastMaximumAbsLiftClip = ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex());
                    }
                }
                minimumRootOffset = std::min(minimumRootOffset, InOutApp.GroundingDebug.RootOffset);
                maximumRootOffset = std::max(maximumRootOffset, InOutApp.GroundingDebug.RootOffset);
            }
            const std::string name{ClipNameAt(InOutApp, InOutApp.Player.GetClipIndex())};
            countClip(name);
            if (name.find("Walk_Bwd") != std::string::npos)
            {
                ++backwardFrames;
            }
            if ((name.find("Turn90") != std::string::npos) || (name.find("Turn180") != std::string::npos))
            {
                ++turnFrames;
            }
            if (name != previousClip)
            {
                ++switches;
                printClip(index, sample, name.c_str());
                previousClip = name;
            }
            const float viewBody{std::fabs(std::remainder(InOutApp.Movement.Yaw - sample.ViewYaw, 6.2831853F))};
            maxViewBody = std::max(maxViewBody, viewBody);
            const Math::Vec3 desired{InOutApp.Movement.DesiredVelocity.x, 0.0F, InOutApp.Movement.DesiredVelocity.z};
            if (glm::length(desired) > 0.05F)
            {
                const float wishYaw{std::atan2(desired.x, desired.z)};
                maxWishBody =
                    std::max(maxWishBody, std::fabs(std::remainder(wishYaw - InOutApp.Movement.Yaw, 6.2831853F)));
            }
            if (name != sample.ClipName)
            {
                ++mismatches;
                if (mismatches <= 12U)
                {
                    std::printf("REPLAY_MISMATCH t=%zu keys=%u expected=%s actual=%s body=%.1f view=%.1f "
                                "cost=%.1f blend=%.2f\n",
                                index,
                                sample.Keys,
                                sample.ClipName.c_str(),
                                name.c_str(),
                                static_cast<double>(InOutApp.Movement.Yaw * 57.2957795F),
                                static_cast<double>(sample.ViewYaw * 57.2957795F),
                                static_cast<double>(InOutApp.MotionReport.Cost),
                                static_cast<double>(InOutApp.MotionReport.TransitionWeight));
                }
            }
        }
        const LabReplaySample& last{InSamples.back()};
        const Math::Vec3 endDelta{InOutApp.Movement.Position.x - last.Position[0],
                                  InOutApp.Movement.Position.y - last.Position[1],
                                  InOutApp.Movement.Position.z - last.Position[2]};
        std::printf("REPLAY_SUMMARY ticks=%zu mismatches=%u switches=%u bwd=%u turn=%u maxViewBody=%.1f "
                    "maxWishBody=%.1f endDelta=%.3f\n",
                    InSamples.size(),
                    mismatches,
                    switches,
                    backwardFrames,
                    turnFrames,
                    static_cast<double>(maxViewBody * 57.2957795F),
                    static_cast<double>(maxWishBody * 57.2957795F),
                    static_cast<double>(glm::length(endDelta)));
        if (trackLegs)
        {
            const Anim::MotionDatabase& database{InOutApp.MotionRuntime.GetDatabase()};
            const auto clipName = [&database](std::uint32_t InClip) noexcept -> const char*
            { return (InClip < database.Clips.size()) ? database.Clips[InClip].Name.c_str() : "?"; };
            std::printf("REPLAY_LEGS knee=%.4f bodyLat=%.4f bodyMax=%.4f@%u/%u src=%.4f delta=%.4f@%u/%u clip=%s "
                        "ratio=%.4f transRatio=%.4f "
                        "ankle=%.3f@%u clip=%s cont=%u angle=%.1f trans=%u/%.2f gflags=0x%x lift=%.3f pitch=%.2f\n",
                        static_cast<double>(legs.MaxKneeLateral),
                        static_cast<double>(legs.MaxKneeLateralBody),
                        static_cast<double>(legs.MaxKneeLateralBodyAbs),
                        legs.MaxKneeLateralBodyTick,
                        legs.MaxKneeLateralBodyFoot,
                        static_cast<double>(legs.MaxKneeLateralSource),
                        static_cast<double>(legs.MaxKneeLateralDelta),
                        legs.MaxKneeLateralTick,
                        legs.MaxKneeLateralDeltaFrame,
                        clipName(legs.MaxKneeLateralClip),
                        static_cast<double>(legs.MaxLegRatio),
                        static_cast<double>(legs.MaxLegRatioTransition),
                        static_cast<double>(legs.MaxAnkleTwist),
                        legs.MaxAnkleTwistTick,
                        clipName(legs.MaxAnkleTwistClip),
                        legs.MaxKneeLateralContinuous ? 1U : 0U,
                        static_cast<double>(legs.MaxKneeLateralBlendAngle * 57.2957795F),
                        legs.MaxKneeLateralTransition ? 1U : 0U,
                        static_cast<double>(legs.MaxKneeLateralTransitionWeight),
                        legs.MaxKneeLateralGroundingFlags,
                        static_cast<double>(legs.MaxKneeLateralGroundingLift),
                        static_cast<double>(legs.MaxKneeLateralGroundingPitch));
            std::printf("REPLAY_GROUND liftMin=%.3f liftMax=%.3f absMax=%.3f@%zu clip=%s root=[%.3f,%.3f]\n",
                        static_cast<double>(minimumLift),
                        static_cast<double>(maximumLift),
                        static_cast<double>(maximumAbsLift),
                        maximumAbsLiftTick,
                        maximumAbsLiftClip.c_str(),
                        static_cast<double>(minimumRootOffset),
                        static_cast<double>(maximumRootOffset));
            std::printf("REPLAY_LAST_GROUND liftMin=%.3f liftMax=%.3f absMax=%.3f@%zu clip=%s\n",
                        static_cast<double>(lastMinimumLift),
                        static_cast<double>(lastMaximumLift),
                        static_cast<double>(lastMaximumAbsLift),
                        lastMaximumAbsLiftTick,
                        lastMaximumAbsLiftClip.c_str());
            std::printf("REPLAY_LAST_LEGS knee=%.4f bodyLat=%.4f bodyMax=%.4f@%u/%u src=%.4f delta=%.4f@%u/%u clip=%s "
                        "ratio=%.4f transRatio=%.4f "
                        "ankle=%.3f@%u clip=%s cont=%u angle=%.1f trans=%u/%.2f gflags=0x%x lift=%.3f pitch=%.2f\n",
                        static_cast<double>(lastLegs.MaxKneeLateral),
                        static_cast<double>(lastLegs.MaxKneeLateralBody),
                        static_cast<double>(lastLegs.MaxKneeLateralBodyAbs),
                        lastLegs.MaxKneeLateralBodyTick,
                        lastLegs.MaxKneeLateralBodyFoot,
                        static_cast<double>(lastLegs.MaxKneeLateralSource),
                        static_cast<double>(lastLegs.MaxKneeLateralDelta),
                        lastLegs.MaxKneeLateralTick,
                        lastLegs.MaxKneeLateralDeltaFrame,
                        clipName(lastLegs.MaxKneeLateralClip),
                        static_cast<double>(lastLegs.MaxLegRatio),
                        static_cast<double>(lastLegs.MaxLegRatioTransition),
                        static_cast<double>(lastLegs.MaxAnkleTwist),
                        lastLegs.MaxAnkleTwistTick,
                        clipName(lastLegs.MaxAnkleTwistClip),
                        lastLegs.MaxKneeLateralContinuous ? 1U : 0U,
                        static_cast<double>(lastLegs.MaxKneeLateralBlendAngle * 57.2957795F),
                        lastLegs.MaxKneeLateralTransition ? 1U : 0U,
                        static_cast<double>(lastLegs.MaxKneeLateralTransitionWeight),
                        lastLegs.MaxKneeLateralGroundingFlags,
                        static_cast<double>(lastLegs.MaxKneeLateralGroundingLift),
                        static_cast<double>(lastLegs.MaxKneeLateralGroundingPitch));
        }
        for (const auto& entry : histogram)
        {
            std::printf("REPLAY_CLIP %s %u\n", entry.first.c_str(), entry.second);
        }
        // 片段序列一致还不够：位置也必须收敛，否则说明录制的状态/输入有缺失。
        const bool ok{(mismatches == 0U) && (glm::length(endDelta) <= 0.001F)};
        std::printf("%s\n", ok ? "REPLAY_OK" : "REPLAY_FAIL");
        return ok;
    }

    /**
     * @brief 录制/回放自检：跑一段脚本输入，落盘后重新解析并逐 tick 重放，要求片段逐帧一致。
     */
    [[nodiscard]] bool RunRecordSelfTest(LabApp& InOutApp) noexcept
    {
        if (!InOutApp.MotionMatchingReady)
        {
            std::fprintf(stderr, "record selftest requires motion matching\n");
            return false;
        }
        constexpr std::uint32_t Ticks{480U};
        constexpr float Pi{3.141592653589793F};
        constexpr float DeltaSeconds{1.0F / 60.0F};
        LabRecorder recorder{};
        recorder.Header.ModelPath = InOutApp.ModelPath;
        recorder.Header.SupplementPath = InOutApp.SupplementPath;
        recorder.Header.RootMotion = InOutApp.RootMotionDriven;
        recorder.Header.Scene = InOutApp.SceneKind;
        recorder.Header.MoveTurnRate = InOutApp.Settings.MoveTurnRate;
        recorder.Header.FastTurnRate = InOutApp.Settings.FastTurnRate;
        recorder.Header.Continuous = false;
        recorder.Header.FixedDeltaSeconds = DeltaSeconds;

        InOutApp.Movement = LabMoveState{};
        ResetPivot(InOutApp);
        (void)InOutApp.MotionRuntime.Restart(MakeMotionConfig(InOutApp, false));
        InOutApp.Player.SetClip(InOutApp.Animations.Idle);
        InOutApp.Player.SetTime(0.0F);
        Scene::Camera camera{};
        camera.SetDistance(5.5F);
        camera.SetOrbitAngles(3.0F, 0.28F);
        camera.SetTarget({0.0F, 1.0F, 0.0F});
        const Math::Vec3 initialView{camera.GetForwardDirection()};
        InOutApp.Movement.Yaw = std::atan2(initialView.x, initialView.z);
        const LabMoveConfig moveConfig{MakeMoveConfig(InOutApp)};
        std::array<bool, SDL_SCANCODE_COUNT> keys{};
        keys[SDL_SCANCODE_W] = true;
        for (std::uint32_t tick{0U}; tick < Ticks; ++tick)
        {
            if (tick == 90U)
            {
                camera.Orbit(Pi, 0.0F);
            }
            if (tick == 150U)
            {
                keys[SDL_SCANCODE_A] = true;
            }
            if (tick == 190U)
            {
                keys[SDL_SCANCODE_A] = false;
            }
            // 覆盖 Shift 位、Sprint_Loop、松 Shift 回 Walk、再次冲刺与全停：
            // 录制/回放必须能逐 tick 复现整条冲刺生命周期，而不只是按一下 Shift。
            if (tick == 200U)
            {
                keys[SDL_SCANCODE_LSHIFT] = true;
            }
            if (tick == 380U)
            {
                keys[SDL_SCANCODE_LSHIFT] = false;
            }
            if (tick == 400U)
            {
                keys[SDL_SCANCODE_LSHIFT] = true;
            }
            if (tick == 420U)
            {
                keys[SDL_SCANCODE_W] = false;
            }
            if (tick == 430U)
            {
                keys[SDL_SCANCODE_LSHIFT] = false;
            }
            camera.SetTarget(
                {InOutApp.Movement.Position.x, InOutApp.Movement.Position.y + 1.0F, InOutApp.Movement.Position.z});
            TickLab(InOutApp, InOutApp.Scene.GetCollision(), camera, keys.data(), DeltaSeconds, moveConfig);
            RecordLabSample(recorder, InOutApp, camera, keys.data());
        }
        std::string savedPath{};
        if (!SaveLabRecording(recorder, InOutApp, "anim-record-selftest.csv", savedPath))
        {
            std::fprintf(stderr, "record selftest: save failed\n");
            return false;
        }
        std::printf("RECORD_SELFTEST saved=%s samples=%zu\n", savedPath.c_str(), recorder.Samples.size());
        LabRecordingHeader header{};
        std::vector<LabReplaySample> samples{};
        if (!ReadLabRecording(savedPath.c_str(), header, samples))
        {
            std::fprintf(stderr, "record selftest: read failed\n");
            return false;
        }
        header.RootMotion = InOutApp.RootMotionDriven;
        std::printf(
            "RECORD_SELFTEST parsed=%zu dt=%.6f\n", samples.size(), static_cast<double>(header.FixedDeltaSeconds));
        return RunReplay(InOutApp, header, samples, false);
    }
}  // namespace Cbl::Demo::AnimationLab
