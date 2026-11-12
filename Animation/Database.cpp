// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-Based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Database.cpp
 * @brief Motion Matching 数据库构建、特征、索引与二进制读写。
 */

#include <Animation/Database.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

namespace
{
    using namespace Cbl::Anim;

    constexpr std::uint32_t Magic{0x4D4D4243U};  // "CBMM"
    // v2: 6 段轨迹特征（57 维）与随库序列化的 TrajectoryTimes；旧 36 维布局不兼容。
    // v3: 原地片段 authoring 速度改为步幅估计（Sprint 8.18 → 3.66 m/s），旧库速度字段失效；
    //     Sprint_Enter/Exit 转场按 1× 播放（authoring speed 0）。
    // v9: ContactFrame 增加按实际接触时长归一化的前摇。
    // v10: 接触点改为鞋底最低点；冲量改为逐帧前馈差额，事件增加模型空间净冲量。
    constexpr std::uint32_t Version{10U};
    constexpr std::uint32_t MaxJointCount{1024U};
    constexpr std::uint32_t MaxClipCount{4096U};
    constexpr std::uint32_t MaxFrameCount{8U * 1024U * 1024U};

    /**
     * @brief 每帧载荷的保守字节下界：ClipIndex / FrameIndex / Time / localCount 四个 4 字节头，
     *        加 MotionFeatureCount 个 float 特征。
     *
     * 用途只有一个：用文件剩余字节数给 frameCount 定一个「文件装得下」的上界。少了这一步，
     * 一个 125 字节的文件头就能让 Load 直接 resize 出几 GB（Load 是 noexcept，bad_alloc 即 terminate）。
     */
    constexpr std::size_t MinFrameBytes{(4U * 4U) + (MotionFeatureCount * 4U)};

    [[nodiscard]] float ShortestAngle(float InFrom, float InTo) noexcept
    {
        const float delta{InTo - InFrom};
        return std::atan2(std::sin(delta), std::cos(delta));
    }

    [[nodiscard]] Quat YawRotation(float InYaw) noexcept
    {
        return FromAxisAngle(UpAxis, InYaw);
    }

    [[nodiscard]] Vec3 FootReference(const Pose& InPose, const FootDefinition& InFoot) noexcept
    {
        if ((InFoot.Toe >= 0) && (InFoot.Heel >= 0))
        {
            return ((InPose.JointPosition(InFoot.Toe) + InPose.JointPosition(InFoot.Heel)) * 0.5F) + InFoot.SoleOffset;
        }
        if (InFoot.Toe >= 0)
        {
            return InPose.JointPosition(InFoot.Toe) + InFoot.SoleOffset;
        }
        if (InFoot.Heel >= 0)
        {
            return InPose.JointPosition(InFoot.Heel) + InFoot.SoleOffset;
        }
        return InPose.JointPosition(InFoot.Ankle) + InFoot.SoleOffset;
    }

    void SampleLocalPose(const ClipData& InClip, float InTime, std::vector<Transform>& OutLocal)
    {
        OutLocal.resize(0U);
        if (InClip.Frames.empty())
        {
            return;
        }

        const float duration{std::max(InClip.Duration, 1.0e-5F)};
        float time{InTime};
        if (InClip.Looping)
        {
            time = std::fmod(time, duration);
            if (time < 0.0F)
            {
                time += duration;
            }
        }
        time = Clamp(time, 0.0F, duration);

        const float sampleRate{std::max(InClip.SampleRate, 1.0F)};
        const float position{time * sampleRate};
        const std::size_t lowerIndex{static_cast<std::size_t>(std::max(0.0F, std::floor(position)))};
        const std::size_t upperIndex{lowerIndex + 1U};
        const float alpha{position - static_cast<float>(lowerIndex)};
        const std::vector<Transform>& lower{InClip.Frames[std::min(lowerIndex, InClip.Frames.size() - 1U)].Local};
        const std::vector<Transform>& upper{InClip.Frames[std::min(upperIndex, InClip.Frames.size() - 1U)].Local};

        // 参差帧（某帧只采到部分关节）按两帧的较小关节数采样：越界读 upper[index] 曾让一个
        // 末帧被截断的片段在构建期触发堆越界。截断后由 Build 的关节数校验报错。
        const std::size_t sampleCount{std::min(lower.size(), upper.size())};
        OutLocal.resize(sampleCount);
        for (std::size_t index{0U}; index < sampleCount; ++index)
        {
            const Transform& from{lower[index]};
            const Transform& to{upper[index]};
            OutLocal[index].Translation = Lerp(from.Translation, to.Translation, alpha);
            OutLocal[index].Rotation = Slerp(from.Rotation, to.Rotation, alpha);
            OutLocal[index].Scale = Lerp(from.Scale, to.Scale, alpha);
        }
    }

    [[nodiscard]] float MedianAuthoredSpeed(const std::vector<MotionFrame>& InFrames)
    {
        if (InFrames.empty())
        {
            return 0.0F;
        }
        std::vector<float> speeds{};
        speeds.reserve(InFrames.size());
        for (const MotionFrame& frame : InFrames)
        {
            speeds.push_back(frame.AuthoredSpeedMps);
        }
        const std::size_t middle{speeds.size() / 2U};
        std::nth_element(speeds.begin(), speeds.begin() + static_cast<std::ptrdiff_t>(middle), speeds.end());
        return speeds[middle];
    }

    /**
     * @brief 用步幅/周期估计 in-place 片段的 authoring 速度。
     *
     * 一个循环两步：`v = 2 × 平均足水平峰峰位移 / 周期`。与 Demo 的
     * `--measure-gait` 同一口径；支撑相逐样本速度会被 ball 骨在支撑带边缘的
     * 快速滚动抬高（Sprint 实测 8.2 vs 步幅估计 3.7），不适合当参考速度。
     */
    /**
     * @brief 用步幅/周期估计 in-place 片段的 authoring 速度。
     *
     * 一个循环两步：`v = 2 × 平均足水平峰峰位移 / 周期`。与 Demo 的
     * `--measure-gait` 同一口径；支撑相逐样本速度会被 ball 骨在支撑带边缘的
     * 快速滚动抬高（Sprint 实测 8.2 vs 步幅估计 3.7），不适合当参考速度。
     */
    /**
     * @brief 用步幅/周期估计 in-place 片段的 authoring 速度。
     *
     * 一个循环两步：`v = 2 × 平均足水平峰峰位移 / 周期`。与 Demo 的
     * `--measure-gait` 同一口径；支撑相逐样本速度会被 ball 骨在支撑带边缘的
     * 快速滚动抬高（Sprint 实测 8.2 vs 步幅估计 3.7），不适合当参考速度。
     */
    /**
     * @brief 估计 in-place 片段的 authoring 速度。
     *
     * 无腾空的走路（单脚支撑占空比 >= 0.4）用 `2 × 足峰峰行程 / 周期`：这是
     * 一路验证过的口径，侧移/正向都稳定。有腾空的跑步（占空比 < 0.4）改用
     * **支撑相鞋底速度的中位数**：此时峰峰行程含腾空摆腿，会把速度算成一半。
     */
    [[nodiscard]] float MeasureInPlaceSpeed(const Skeleton& InSkeleton,
                                            const std::vector<MotionFrame>& InFrames,
                                            float InDeltaSeconds,
                                            const Vec3& InDirection) noexcept
    {
        if ((InFrames.size() < 3U) || !(InDeltaSeconds > 0.0F))
        {
            return 0.0F;
        }
        const Vec3 direction{Normalize(InDirection, Vec3{0.0F, 0.0F, 1.0F})};
        const float twoDelta{2.0F * InDeltaSeconds};
        const float frameCount{static_cast<float>(InFrames.size())};
        std::vector<float> flightSpeeds{};
        float excursionSum{0.0F};
        std::uint32_t excursionFeet{0U};
        for (std::size_t footIndex{0U}; footIndex < InSkeleton.Feet.size(); ++footIndex)
        {
            std::uint32_t supportFrames{0U};
            std::vector<float> speeds{};
            float excursion{0.0F};
            for (std::size_t frameIndex{0U}; frameIndex < InFrames.size(); ++frameIndex)
            {
                if (footIndex >= InFrames[frameIndex].FootCount)
                {
                    continue;
                }
                if (InFrames[frameIndex].Feet[footIndex].Phase != FootPhase::Support)
                {
                    continue;
                }
                ++supportFrames;
                if ((frameIndex > 0U) && ((frameIndex + 1U) < InFrames.size()))
                {
                    const Vec3 delta{InFrames[frameIndex + 1U].Feet[footIndex].PositionLocal -
                                     InFrames[frameIndex - 1U].Feet[footIndex].PositionLocal};
                    const float along{((delta.X * direction.X) + (delta.Z * direction.Z)) / twoDelta};
                    if (std::fabs(along) > 0.10F)
                    {
                        speeds.push_back(std::fabs(along));
                    }
                }
            }
            const float duty{supportFrames / frameCount};
            if (duty < 0.40F)
            {
                if (!speeds.empty())
                {
                    std::sort(speeds.begin(), speeds.end());
                    flightSpeeds.push_back(speeds[speeds.size() / 2U]);
                }
                continue;
            }
            for (std::size_t from{0U}; from < InFrames.size(); ++from)
            {
                if (footIndex >= InFrames[from].FootCount)
                {
                    continue;
                }
                const Vec3& a{InFrames[from].Feet[footIndex].PositionLocal};
                for (std::size_t to{from + 1U}; to < InFrames.size(); ++to)
                {
                    if (footIndex >= InFrames[to].FootCount)
                    {
                        continue;
                    }
                    const Vec3& b{InFrames[to].Feet[footIndex].PositionLocal};
                    const float dx{b.X - a.X};
                    const float dz{b.Z - a.Z};
                    excursion = std::max(excursion, std::sqrt((dx * dx) + (dz * dz)));
                }
            }
            if (excursion > 0.0F)
            {
                excursionSum += excursion;
                ++excursionFeet;
            }
        }
        if (!flightSpeeds.empty())
        {
            std::sort(flightSpeeds.begin(), flightSpeeds.end());
            return flightSpeeds[flightSpeeds.size() / 2U];
        }
        if (excursionFeet == 0U)
        {
            return 0.0F;
        }
        const float duration{InDeltaSeconds * frameCount};
        return (2.0F * (excursionSum / static_cast<float>(excursionFeet))) / duration;
    }
    void ComputeFootPhases(const Skeleton& InSkeleton,
                           const DatabaseBuildOptions& InOptions,
                           std::vector<MotionFrame>& InOutFrames,
                           float InDeltaSeconds)
    {
        for (std::size_t footIndex{0U}; footIndex < InSkeleton.Feet.size(); ++footIndex)
        {
            float lowest{std::numeric_limits<float>::max()};
            for (const MotionFrame& frame : InOutFrames)
            {
                if (footIndex < frame.FootCount)
                {
                    lowest = std::min(lowest, frame.Feet[footIndex].PositionLocal.Y);
                }
            }
            if (!(lowest < std::numeric_limits<float>::max()))
            {
                continue;
            }
            // 高度带来自构建选项而不是 FootDefinition::ContactHeight：后者随资产
            // 序列化、对全部克隆共享同一个默认值，一旦这里改成逐足读取，宿主显式
            // 传入的 ContactHeightMeters（例如 Demo 的 0.04 m）会被静默覆盖。
            // 逐足接触带需要先给该字段定义“未设置”语义，属于资产格式变更。
            const float band{lowest + InOptions.ContactHeightMeters};
            const std::uint32_t hysteresis{std::max(1U, InOptions.ContactHysteresisFrames)};
            bool supportState{false};
            bool initialized{false};
            std::uint32_t pendingSupport{0U};
            std::uint32_t pendingSwing{0U};
            for (std::size_t frameIndex{0U}; frameIndex < InOutFrames.size(); ++frameIndex)
            {
                MotionFrame& frame{InOutFrames[frameIndex]};
                if (footIndex >= frame.FootCount)
                {
                    continue;
                }
                const float currentY{frame.Feet[footIndex].PositionLocal.Y};
                float verticalSpeed{0.0F};
                if ((frameIndex > 0U) && (frameIndex + 1U < InOutFrames.size()))
                {
                    const float previousY{InOutFrames[frameIndex - 1U].Feet[footIndex].PositionLocal.Y};
                    const float nextY{InOutFrames[frameIndex + 1U].Feet[footIndex].PositionLocal.Y};
                    verticalSpeed = std::fabs(nextY - previousY) / (2.0F * InDeltaSeconds);
                }
                const bool supported{(currentY <= band) && (verticalSpeed <= InOptions.ContactVerticalSpeedMps)};
                if (!initialized)
                {
                    supportState = supported;
                    initialized = true;
                }
                else if (supported)
                {
                    ++pendingSupport;
                    pendingSwing = 0U;
                    if (!supportState && (pendingSupport >= hysteresis))
                    {
                        supportState = true;
                        pendingSupport = 0U;
                    }
                }
                else
                {
                    ++pendingSwing;
                    pendingSupport = 0U;
                    if (supportState && (pendingSwing >= hysteresis))
                    {
                        supportState = false;
                        pendingSwing = 0U;
                    }
                }
                frame.Feet[footIndex].Phase = supportState ? FootPhase::Support : FootPhase::Swing;
            }
        }
    }

    [[nodiscard]] bool ExtractRootMotion(const ClipData& InClip, std::int32_t InRootJoint) noexcept
    {
        if (InClip.RootPolicy == RootMotionPolicy::Extract)
        {
            return true;
        }
        if (InClip.RootPolicy == RootMotionPolicy::InPlace || InClip.RootPolicy == RootMotionPolicy::None)
        {
            return false;
        }
        if ((InClip.Frames.size() < 2U) || (InRootJoint < 0))
        {
            return false;
        }
        // 自动策略：看根关节平移峰峰值 + 根关节 yaw 范围。
        // 转身片段通常没有根平移，只有根旋转；只看平移会把 _RM Turn 误判成原地。
        float minValue{std::numeric_limits<float>::max()};
        float maxValue{std::numeric_limits<float>::lowest()};
        float minYaw{std::numeric_limits<float>::max()};
        float maxYaw{std::numeric_limits<float>::lowest()};
        for (const ClipFrame& frame : InClip.Frames)
        {
            if (static_cast<std::size_t>(InRootJoint) >= frame.Local.size())
            {
                continue;
            }
            const Transform& root{frame.Local[static_cast<std::size_t>(InRootJoint)]};
            minValue = std::min({minValue, root.Translation.X, root.Translation.Y, root.Translation.Z});
            maxValue = std::max({maxValue, root.Translation.X, root.Translation.Y, root.Translation.Z});
            const Vec3 forward{Rotate(root.Rotation, Vec3{0.0F, 0.0F, 1.0F})};
            const float yaw{YawFromDirection(forward)};
            minYaw = std::min(minYaw, yaw);
            maxYaw = std::max(maxYaw, yaw);
        }
        const bool hasTranslation{std::isfinite(minValue) && std::isfinite(maxValue) &&
                                  ((maxValue - minValue) > 1.0e-4F)};
        const bool hasRotation{std::isfinite(minYaw) && std::isfinite(maxYaw) && ((maxYaw - minYaw) > 1.0e-3F)};
        return hasTranslation || hasRotation;
    }

    struct FileGuard
    {
        std::FILE* Stream{nullptr};

        ~FileGuard()
        {
            if (Stream != nullptr)
            {
                (void)std::fclose(Stream);
            }
        }
    };

    void WriteUint32(std::FILE* InStream, std::uint32_t InValue)
    {
        (void)std::fwrite(&InValue, sizeof(InValue), 1U, InStream);
    }

    void WriteFloat(std::FILE* InStream, float InValue)
    {
        (void)std::fwrite(&InValue, sizeof(InValue), 1U, InStream);
    }

    void WriteString(std::FILE* InStream, const std::string& InValue)
    {
        WriteUint32(InStream, static_cast<std::uint32_t>(InValue.size()));
        if (!InValue.empty())
        {
            (void)std::fwrite(InValue.data(), 1U, InValue.size(), InStream);
        }
    }

    [[nodiscard]] bool ReadUint32(std::FILE* InStream, std::uint32_t& OutValue)
    {
        return std::fread(&OutValue, sizeof(OutValue), 1U, InStream) == 1U;
    }

    [[nodiscard]] bool ReadFloat(std::FILE* InStream, float& OutValue)
    {
        return std::fread(&OutValue, sizeof(OutValue), 1U, InStream) == 1U;
    }

    [[nodiscard]] bool ReadString(std::FILE* InStream, std::string& OutValue)
    {
        std::uint32_t length{0U};
        if (!ReadUint32(InStream, length) || (length > 4096U))
        {
            return false;
        }
        OutValue.resize(length);
        if (length > 0U)
        {
            return std::fread(OutValue.data(), 1U, length, InStream) == length;
        }
        return true;
    }

    void WriteTransform(std::FILE* InStream, const Transform& InValue)
    {
        WriteFloat(InStream, InValue.Translation.X);
        WriteFloat(InStream, InValue.Translation.Y);
        WriteFloat(InStream, InValue.Translation.Z);
        WriteFloat(InStream, InValue.Rotation.X);
        WriteFloat(InStream, InValue.Rotation.Y);
        WriteFloat(InStream, InValue.Rotation.Z);
        WriteFloat(InStream, InValue.Rotation.W);
        WriteFloat(InStream, InValue.Scale.X);
        WriteFloat(InStream, InValue.Scale.Y);
        WriteFloat(InStream, InValue.Scale.Z);
    }

    [[nodiscard]] bool ReadTransform(std::FILE* InStream, Transform& OutValue)
    {
        return ReadFloat(InStream, OutValue.Translation.X) && ReadFloat(InStream, OutValue.Translation.Y) &&
               ReadFloat(InStream, OutValue.Translation.Z) && ReadFloat(InStream, OutValue.Rotation.X) &&
               ReadFloat(InStream, OutValue.Rotation.Y) && ReadFloat(InStream, OutValue.Rotation.Z) &&
               ReadFloat(InStream, OutValue.Rotation.W) && ReadFloat(InStream, OutValue.Scale.X) &&
               ReadFloat(InStream, OutValue.Scale.Y) && ReadFloat(InStream, OutValue.Scale.Z);
    }

    void WriteVec3(std::FILE* InStream, const Vec3& InValue)
    {
        WriteFloat(InStream, InValue.X);
        WriteFloat(InStream, InValue.Y);
        WriteFloat(InStream, InValue.Z);
    }

    [[nodiscard]] bool ReadVec3(std::FILE* InStream, Vec3& OutValue)
    {
        return ReadFloat(InStream, OutValue.X) && ReadFloat(InStream, OutValue.Y) && ReadFloat(InStream, OutValue.Z);
    }

    void WriteQuat(std::FILE* InStream, const Quat& InValue)
    {
        WriteFloat(InStream, InValue.X);
        WriteFloat(InStream, InValue.Y);
        WriteFloat(InStream, InValue.Z);
        WriteFloat(InStream, InValue.W);
    }

    [[nodiscard]] bool ReadQuat(std::FILE* InStream, Quat& OutValue)
    {
        return ReadFloat(InStream, OutValue.X) && ReadFloat(InStream, OutValue.Y) && ReadFloat(InStream, OutValue.Z) &&
               ReadFloat(InStream, OutValue.W);
    }

}  // namespace

namespace Cbl::Anim
{
    bool MotionDatabase::IsValid() const noexcept
    {
        if (!SkeletonData.IsValid() || Clips.empty() || Frames.empty())
        {
            return false;
        }
        // 片段区间与帧的所有权必须自洽：搜索的循环取模、姿态采样与长时程累计都假定
        // FirstFrame + FrameCount 落在 Frames 内，且 FrameCount 不为 0（取模分母）。
        const std::uint32_t frameCount{FrameCount()};
        for (const ClipInfo& clip : Clips)
        {
            if ((clip.FrameCount == 0U) || (clip.FirstFrame > frameCount) ||
                ((frameCount - clip.FirstFrame) < clip.FrameCount))
            {
                return false;
            }
        }
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            if (!std::isfinite(TrajectoryTimes[sample]) || !(TrajectoryTimes[sample] > 0.0F) ||
                ((sample > 0U) && !(TrajectoryTimes[sample] > TrajectoryTimes[sample - 1U])))
            {
                return false;
            }
        }
        for (const MotionFrame& frame : Frames)
        {
            if ((frame.Local.size() != SkeletonData.Joints.size()) || (frame.ClipIndex >= Clips.size()) ||
                (frame.FootCount > MaxFeet))
            {
                return false;
            }
            for (const float value : frame.Features)
            {
                if (!std::isfinite(value))
                {
                    return false;
                }
            }
        }
        return true;
    }

    std::uint32_t MotionDatabase::FrameCount() const noexcept
    {
        return static_cast<std::uint32_t>(Frames.size());
    }

    const MotionFrame* MotionDatabase::GetFrame(std::uint32_t InFrame) const noexcept
    {
        return (InFrame < Frames.size()) ? &Frames[InFrame] : nullptr;
    }

    std::uint32_t MotionDatabase::FindClipFrame(std::uint32_t InClipIndex, float InTimeSeconds) const noexcept
    {
        if (InClipIndex >= Clips.size())
        {
            return 0U;
        }
        const ClipInfo& clip{Clips[InClipIndex]};
        std::uint32_t low{clip.FirstFrame};
        std::uint32_t high{clip.FirstFrame + clip.FrameCount};
        if (high <= low)
        {
            return low;
        }
        const float time{std::max(0.0F, InTimeSeconds)};
        while ((high - low) > 1U)
        {
            const std::uint32_t middle{(low + high) / 2U};
            if (Frames[middle].Time <= time)
            {
                low = middle;
            }
            else
            {
                high = middle;
            }
        }
        return low;
    }

    const ContactFrame* MotionDatabase::FindContactFrame(std::uint32_t InClipIndex,
                                                         std::uint32_t InFoot,
                                                         std::uint32_t InLocalFrame) const noexcept
    {
        const auto lower =
            std::lower_bound(ContactFrames.begin(),
                             ContactFrames.end(),
                             std::tuple{InClipIndex, InFoot, InLocalFrame},
                             [](const ContactFrame& InSample,
                                const std::tuple<std::uint32_t, std::uint32_t, std::uint32_t>& InKey) noexcept
                             {
                                 if (InSample.ClipIndex != std::get<0U>(InKey))
                                 {
                                     return InSample.ClipIndex < std::get<0U>(InKey);
                                 }
                                 if (InSample.Foot != std::get<1U>(InKey))
                                 {
                                     return InSample.Foot < std::get<1U>(InKey);
                                 }
                                 return InSample.Frame < std::get<2U>(InKey);
                             });
        if ((lower == ContactFrames.end()) || (lower->ClipIndex != InClipIndex) || (lower->Foot != InFoot) ||
            (lower->Frame != InLocalFrame))
        {
            return nullptr;
        }
        return &*lower;
    }

    const ContactEvent* MotionDatabase::FindContactEvent(std::uint32_t InClipIndex,
                                                         std::uint32_t InFoot,
                                                         std::uint32_t InLocalFrame) const noexcept
    {
        for (const ContactEvent& event : Contacts)
        {
            if (event.ClipIndex != InClipIndex)
            {
                if (event.ClipIndex > InClipIndex)
                {
                    break;
                }
                continue;
            }
            if (event.Foot < InFoot)
            {
                continue;
            }
            if (event.Foot > InFoot)
            {
                break;
            }
            if ((InLocalFrame >= event.FirstFrame) && (InLocalFrame < (event.FirstFrame + event.FrameCount)))
            {
                return &event;
            }
            if (event.FirstFrame > InLocalFrame)
            {
                break;
            }
        }
        return nullptr;
    }

    void MotionDatabase::BuildSearchIndex()
    {
        Boxes16.clear();
        Boxes64.clear();
        if (Frames.empty())
        {
            return;
        }

        const auto buildBoxes = [this](std::uint32_t InBlockSize, std::vector<FeatureBox>& OutBoxes)
        {
            for (std::uint32_t first{0U}; first < Frames.size(); first += InBlockSize)
            {
                const std::uint32_t last{std::min(first + InBlockSize, static_cast<std::uint32_t>(Frames.size())) - 1U};
                FeatureBox box{};
                box.FirstFrame = first;
                box.LastFrame = last;
                box.Min = Frames[first].Features;
                box.Max = Frames[first].Features;
                for (std::uint32_t frame{first + 1U}; frame <= last; ++frame)
                {
                    for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
                    {
                        box.Min[feature] = std::min(box.Min[feature], Frames[frame].Features[feature]);
                        box.Max[feature] = std::max(box.Max[feature], Frames[frame].Features[feature]);
                    }
                }
                OutBoxes.push_back(box);
            }
        };

        buildBoxes(16U, Boxes16);
        buildBoxes(64U, Boxes64);
        BuildRootDeltaPrefix();
    }

    void MotionDatabase::BuildRootDeltaPrefix()
    {
        RootDeltaPrefix.clear();
        if (Frames.empty() || Clips.empty())
        {
            return;
        }
        RootDeltaPrefix.assign(Frames.size() + Clips.size(), Vec3{});
        for (std::size_t clipIndex{0U}; clipIndex < Clips.size(); ++clipIndex)
        {
            const ClipInfo& clip{Clips[clipIndex]};
            if ((clip.FrameCount == 0U) || (clip.FirstFrame >= Frames.size()) ||
                ((Frames.size() - clip.FirstFrame) < clip.FrameCount))
            {
                continue;
            }
            const std::size_t base{static_cast<std::size_t>(clip.FirstFrame) + clipIndex};
            Vec3 sum{};
            for (std::uint32_t frame{0U}; frame < clip.FrameCount; ++frame)
            {
                RootDeltaPrefix[base + frame] = sum;
                sum += Frames[static_cast<std::size_t>(clip.FirstFrame) + frame].RootDelta;
            }
            RootDeltaPrefix[base + clip.FrameCount] = sum;
        }
    }

    void MotionDatabase::ComputeNormalization()
    {
        if (Frames.empty())
        {
            return;
        }
        std::array<double, MotionFeatureCount> sum{};
        std::array<double, MotionFeatureCount> sumSquared{};
        for (const MotionFrame& frame : Frames)
        {
            for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
            {
                const double value{frame.Features[feature]};
                sum[feature] += value;
                sumSquared[feature] += value * value;
            }
        }
        const double count{static_cast<double>(Frames.size())};
        for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
        {
            const double mean{sum[feature] / count};
            const double variance{std::max(0.0, (sumSquared[feature] / count) - (mean * mean))};
            Normalization.Mean[feature] = static_cast<float>(mean);
            Normalization.StdDev[feature] =
                static_cast<float>(std::max(static_cast<double>(FeatureStdDevFloor(feature)), std::sqrt(variance)));
        }
    }

    void MotionDatabase::Clear() noexcept
    {
        SkeletonData.Clear();
        Clips.clear();
        Frames.clear();
        Boxes16.clear();
        Boxes64.clear();
        RootDeltaPrefix.clear();
        Coverage.clear();
        Normalization = FeatureNormalization{};
        Weights = MakeDefaultFeatureWeights();
        FrameRate = DefaultDatabaseFrameRate;
        TrajectoryTimes = DefaultTrajectoryTimes;
    }

    bool MotionDatabase::Save(const char* InPath) const noexcept
    {
        if ((InPath == nullptr) || !IsValid())
        {
            return false;
        }
        std::FILE* stream{std::fopen(InPath, "wb")};
        if (stream == nullptr)
        {
            return false;
        }
        FileGuard guard{stream};

        WriteUint32(stream, Magic);
        WriteUint32(stream, Version);
        WriteFloat(stream, FrameRate);
        for (const float time : TrajectoryTimes)
        {
            WriteFloat(stream, time);
        }
        WriteUint32(stream, static_cast<std::uint32_t>(SkeletonData.Joints.size()));
        for (const Joint& joint : SkeletonData.Joints)
        {
            WriteString(stream, joint.Name);
            WriteUint32(stream, static_cast<std::uint32_t>(joint.Parent));
            WriteTransform(stream, joint.BindLocal);
        }
        WriteUint32(stream, static_cast<std::uint32_t>(SkeletonData.RootJoint));
        WriteUint32(stream, static_cast<std::uint32_t>(SkeletonData.SimulatedBone));
        WriteUint32(stream, static_cast<std::uint32_t>(SkeletonData.HipJoint));
        WriteUint32(stream, static_cast<std::uint32_t>(SkeletonData.Feet.size()));
        for (const FootDefinition& foot : SkeletonData.Feet)
        {
            WriteString(stream, foot.Name);
            WriteUint32(stream, static_cast<std::uint32_t>(foot.Hip));
            WriteUint32(stream, static_cast<std::uint32_t>(foot.Knee));
            WriteUint32(stream, static_cast<std::uint32_t>(foot.Ankle));
            WriteUint32(stream, static_cast<std::uint32_t>(foot.Toe));
            WriteUint32(stream, static_cast<std::uint32_t>(foot.Heel));
            WriteVec3(stream, foot.SoleOffset);
            WriteFloat(stream, foot.ContactHeight);
        }

        WriteUint32(stream, static_cast<std::uint32_t>(Clips.size()));
        for (const ClipInfo& clip : Clips)
        {
            WriteString(stream, clip.Name);
            WriteFloat(stream, clip.Duration);
            WriteFloat(stream, clip.SampleRate);
            WriteUint32(stream, clip.Looping ? 1U : 0U);
            WriteUint32(stream, clip.Tags);
            WriteUint32(stream, static_cast<std::uint32_t>(clip.RootPolicy));
            WriteFloat(stream, clip.AuthoredSpeedMps);
            WriteFloat(stream, clip.ContactSpeedMps);
            WriteFloat(stream, clip.ContactSeconds);
            WriteFloat(stream, clip.ContactImpulsePerKilogram);
            WriteUint32(stream, clip.FirstFrame);
            WriteUint32(stream, clip.FrameCount);
        }
        WriteUint32(stream, static_cast<std::uint32_t>(Contacts.size()));
        for (const ContactEvent& contact : Contacts)
        {
            WriteUint32(stream, contact.ClipIndex);
            WriteUint32(stream, contact.Foot);
            WriteUint32(stream, contact.FirstFrame);
            WriteUint32(stream, contact.FrameCount);
            WriteVec3(stream, contact.AnchorLocal);
            WriteVec3(stream, contact.ReleaseLocal);
            WriteVec3(stream, contact.BodyVelocityLocal);
            WriteVec3(stream, contact.ImpulsePerKilogramLocal);
            WriteFloat(stream, contact.SpeedMps);
            WriteFloat(stream, contact.DurationSeconds);
            WriteFloat(stream, contact.ImpulsePerKilogram);
        }
        WriteUint32(stream, static_cast<std::uint32_t>(ContactFrames.size()));
        for (const ContactFrame& sample : ContactFrames)
        {
            WriteUint32(stream, sample.ClipIndex);
            WriteUint32(stream, sample.Foot);
            WriteUint32(stream, sample.Frame);
            WriteVec3(stream, sample.AnchorLocal);
            WriteVec3(stream, sample.FootVelocityLocal);
            WriteVec3(stream, sample.BodyVelocityLocal);
            WriteVec3(stream, sample.ImpulsePerKilogramLocal);
            WriteFloat(stream, sample.WindupScale);
            WriteFloat(stream, sample.ContactSeconds);
        }

        WriteUint32(stream, static_cast<std::uint32_t>(Frames.size()));
        for (const MotionFrame& frame : Frames)
        {
            WriteUint32(stream, frame.ClipIndex);
            WriteUint32(stream, frame.FrameIndex);
            WriteFloat(stream, frame.Time);
            WriteUint32(stream, static_cast<std::uint32_t>(frame.Local.size()));
            for (const Transform& transform : frame.Local)
            {
                WriteTransform(stream, transform);
            }
            for (const float value : frame.Features)
            {
                WriteFloat(stream, value);
            }
            WriteUint32(stream, frame.FootCount);
            for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
            {
                WriteVec3(stream, frame.Feet[foot].PositionLocal);
                WriteVec3(stream, frame.Feet[foot].VelocityLocal);
                WriteUint32(stream, static_cast<std::uint32_t>(frame.Feet[foot].Phase));
            }
            WriteVec3(stream, frame.RootPosition);
            WriteQuat(stream, frame.RootRotation);
            WriteVec3(stream, frame.RootDelta);
            WriteFloat(stream, frame.RootYawDelta);
            WriteFloat(stream, frame.AuthoredSpeedMps);
            WriteFloat(stream, frame.BodyHeight);
            WriteUint32(stream, frame.Tags);
        }

        for (const float value : Normalization.Mean)
        {
            WriteFloat(stream, value);
        }
        for (const float value : Normalization.StdDev)
        {
            WriteFloat(stream, value);
        }
        for (const float value : Weights.Weight)
        {
            WriteFloat(stream, value);
        }
        WriteUint32(stream, static_cast<std::uint32_t>(Coverage.size()));
        for (const CoverageEntry& entry : Coverage)
        {
            WriteUint32(stream, entry.ClipIndex);
            WriteUint32(stream, entry.Tags);
            WriteFloat(stream, entry.MinSpeedMps);
            WriteFloat(stream, entry.MaxSpeedMps);
            WriteUint32(stream, entry.SupportFrames);
            WriteUint32(stream, entry.SwingFrames);
        }
        return std::ferror(stream) == 0;
    }

    bool MotionDatabase::Load(const char* InPath) noexcept
    {
        if (InPath == nullptr)
        {
            return false;
        }
        std::FILE* stream{std::fopen(InPath, "rb")};
        if (stream == nullptr)
        {
            return false;
        }
        FileGuard guard{stream};

        // 文件总长度：只用来给下面的 frameCount 定上界（见 MinFrameBytes）。
        long fileBytes{0};
        if ((std::fseek(stream, 0, SEEK_END) != 0) || ((fileBytes = std::ftell(stream)) < 0) ||
            (std::fseek(stream, 0, SEEK_SET) != 0))
        {
            return false;
        }

        Clear();
        std::uint32_t magic{0U};
        std::uint32_t version{0U};
        if (!ReadUint32(stream, magic) || !ReadUint32(stream, version) || (magic != Magic) || (version != Version))
        {
            return false;
        }
        if (!ReadFloat(stream, FrameRate) || !std::isfinite(FrameRate) || !(FrameRate > 0.0F))
        {
            // 帧率为 0 / 负 / NaN 时 AdvanceFrameAt 的 advance 恒为 0：动画会静默冻结，
            // 且不产生任何质量标记。这里在入口拒绝，与 Build 侧 max(1, FrameRate) 同口径。
            return false;
        }
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            if (!ReadFloat(stream, TrajectoryTimes[sample]))
            {
                return false;
            }
        }
        std::uint32_t jointCount{0U};
        if (!ReadUint32(stream, jointCount) || (jointCount == 0U) || (jointCount > MaxJointCount))
        {
            return false;
        }
        SkeletonData.Joints.resize(jointCount);
        for (Joint& joint : SkeletonData.Joints)
        {
            std::uint32_t parent{0U};
            if (!ReadString(stream, joint.Name) || !ReadUint32(stream, parent) ||
                !ReadTransform(stream, joint.BindLocal))
            {
                return false;
            }
            joint.Parent = static_cast<std::int32_t>(parent);
        }
        std::uint32_t root{0U};
        std::uint32_t simulated{0U};
        std::uint32_t hip{0U};
        if (!ReadUint32(stream, root) || !ReadUint32(stream, simulated) || !ReadUint32(stream, hip))
        {
            return false;
        }
        SkeletonData.RootJoint = static_cast<std::int32_t>(root);
        SkeletonData.SimulatedBone = static_cast<std::int32_t>(simulated);
        SkeletonData.HipJoint = static_cast<std::int32_t>(hip);
        // -1 以 0xFFFFFFFF 落盘；其余下标必须落在关节表内，否则后续按索引取关节越界。
        const auto validJointIndex = [jointCount](std::uint32_t InValue) noexcept
        { return (InValue == 0xFFFFFFFFU) || (InValue < jointCount); };
        if (!validJointIndex(root) || !validJointIndex(simulated) || !validJointIndex(hip))
        {
            return false;
        }

        std::uint32_t footCount{0U};
        if (!ReadUint32(stream, footCount) || (footCount > MaxFeet))
        {
            return false;
        }
        SkeletonData.Feet.resize(footCount);
        for (FootDefinition& foot : SkeletonData.Feet)
        {
            std::uint32_t hipIndex{0U};
            std::uint32_t kneeIndex{0U};
            std::uint32_t ankleIndex{0U};
            std::uint32_t toeIndex{0U};
            std::uint32_t heelIndex{0U};
            if (!ReadString(stream, foot.Name) || !ReadUint32(stream, hipIndex) || !ReadUint32(stream, kneeIndex) ||
                !ReadUint32(stream, ankleIndex) || !ReadUint32(stream, toeIndex) || !ReadUint32(stream, heelIndex) ||
                !ReadVec3(stream, foot.SoleOffset) || !ReadFloat(stream, foot.ContactHeight))
            {
                return false;
            }
            if (!validJointIndex(hipIndex) || !validJointIndex(kneeIndex) || !validJointIndex(ankleIndex) ||
                !validJointIndex(toeIndex) || !validJointIndex(heelIndex))
            {
                return false;
            }
            foot.Hip = static_cast<std::int32_t>(hipIndex);
            foot.Knee = static_cast<std::int32_t>(kneeIndex);
            foot.Ankle = static_cast<std::int32_t>(ankleIndex);
            foot.Toe = static_cast<std::int32_t>(toeIndex);
            foot.Heel = static_cast<std::int32_t>(heelIndex);
        }
        if (!SkeletonData.BuildParentOrder())
        {
            return false;
        }

        std::uint32_t clipCount{0U};
        if (!ReadUint32(stream, clipCount) || (clipCount == 0U) || (clipCount > MaxClipCount))
        {
            return false;
        }
        Clips.resize(clipCount);
        for (ClipInfo& clip : Clips)
        {
            std::uint32_t looping{0U};
            std::uint32_t policy{0U};
            if (!ReadString(stream, clip.Name) || !ReadFloat(stream, clip.Duration) ||
                !ReadFloat(stream, clip.SampleRate) || !ReadUint32(stream, looping) || !ReadUint32(stream, clip.Tags) ||
                !ReadUint32(stream, policy) || !ReadFloat(stream, clip.AuthoredSpeedMps) ||
                !ReadFloat(stream, clip.ContactSpeedMps) || !ReadFloat(stream, clip.ContactSeconds) ||
                !ReadFloat(stream, clip.ContactImpulsePerKilogram) || !ReadUint32(stream, clip.FirstFrame) ||
                !ReadUint32(stream, clip.FrameCount))
            {
                return false;
            }
            clip.Looping = looping != 0U;
            clip.RootPolicy = static_cast<RootMotionPolicy>(policy);
        }

        std::uint32_t contactCount{0U};
        if (!ReadUint32(stream, contactCount) || (contactCount > MaxFrameCount))
        {
            return false;
        }
        Contacts.resize(contactCount);
        for (ContactEvent& contact : Contacts)
        {
            if (!ReadUint32(stream, contact.ClipIndex) || !ReadUint32(stream, contact.Foot) ||
                !ReadUint32(stream, contact.FirstFrame) || !ReadUint32(stream, contact.FrameCount) ||
                !ReadVec3(stream, contact.AnchorLocal) || !ReadVec3(stream, contact.ReleaseLocal) ||
                !ReadVec3(stream, contact.BodyVelocityLocal) || !ReadVec3(stream, contact.ImpulsePerKilogramLocal) ||
                !ReadFloat(stream, contact.SpeedMps) || !ReadFloat(stream, contact.DurationSeconds) ||
                !ReadFloat(stream, contact.ImpulsePerKilogram))
            {
                return false;
            }
        }
        std::uint32_t contactFrameCount{0U};
        if (!ReadUint32(stream, contactFrameCount) || (contactFrameCount > MaxFrameCount))
        {
            return false;
        }
        ContactFrames.resize(contactFrameCount);
        for (ContactFrame& sample : ContactFrames)
        {
            if (!ReadUint32(stream, sample.ClipIndex) || !ReadUint32(stream, sample.Foot) ||
                !ReadUint32(stream, sample.Frame) || !ReadVec3(stream, sample.AnchorLocal) ||
                !ReadVec3(stream, sample.FootVelocityLocal) || !ReadVec3(stream, sample.BodyVelocityLocal) ||
                !ReadVec3(stream, sample.ImpulsePerKilogramLocal) || !ReadFloat(stream, sample.WindupScale) ||
                !ReadFloat(stream, sample.ContactSeconds))
            {
                return false;
            }
        }

        std::uint32_t frameCount{0U};
        if (!ReadUint32(stream, frameCount) || (frameCount == 0U) || (frameCount > MaxFrameCount))
        {
            return false;
        }
        // 剩余字节必须装得下这么多帧：只信文件头里的计数会让一个 125 字节的文件请求 GB 级分配，
        // 而 Load 是 noexcept，分配失败直接 terminate。
        const long payloadStart{std::ftell(stream)};
        if ((payloadStart < 0) || ((fileBytes - payloadStart) < 0) ||
            (static_cast<std::size_t>(frameCount) >
             ((static_cast<std::size_t>(fileBytes - payloadStart)) / MinFrameBytes)))
        {
            return false;
        }
        Frames.resize(frameCount);
        for (MotionFrame& frame : Frames)
        {
            std::uint32_t localCount{0U};
            if (!ReadUint32(stream, frame.ClipIndex) || !ReadUint32(stream, frame.FrameIndex) ||
                !ReadFloat(stream, frame.Time) || !ReadUint32(stream, localCount) || (localCount != jointCount) ||
                (frame.ClipIndex >= clipCount))
            {
                return false;
            }
            frame.Local.resize(localCount);
            for (Transform& transform : frame.Local)
            {
                if (!ReadTransform(stream, transform))
                {
                    return false;
                }
            }
            for (float& value : frame.Features)
            {
                if (!ReadFloat(stream, value))
                {
                    return false;
                }
            }
            if (!ReadUint32(stream, frame.FootCount) || (frame.FootCount > MaxFeet))
            {
                return false;
            }
            for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
            {
                std::uint32_t phase{0U};
                if (!ReadVec3(stream, frame.Feet[foot].PositionLocal) ||
                    !ReadVec3(stream, frame.Feet[foot].VelocityLocal) || !ReadUint32(stream, phase) ||
                    (phase > static_cast<std::uint32_t>(FootPhase::Support)))
                {
                    return false;
                }
                frame.Feet[foot].Phase = static_cast<FootPhase>(phase);
            }
            if (!ReadVec3(stream, frame.RootPosition) || !ReadQuat(stream, frame.RootRotation) ||
                !ReadVec3(stream, frame.RootDelta) || !ReadFloat(stream, frame.RootYawDelta) ||
                !ReadFloat(stream, frame.AuthoredSpeedMps) || !ReadFloat(stream, frame.BodyHeight) ||
                !ReadUint32(stream, frame.Tags))
            {
                return false;
            }
        }
        for (float& value : Normalization.Mean)
        {
            if (!ReadFloat(stream, value))
            {
                return false;
            }
        }
        for (float& value : Normalization.StdDev)
        {
            if (!ReadFloat(stream, value))
            {
                return false;
            }
        }
        for (float& value : Weights.Weight)
        {
            if (!ReadFloat(stream, value))
            {
                return false;
            }
        }
        std::uint32_t coverageCount{0U};
        if (!ReadUint32(stream, coverageCount) || (coverageCount > MaxClipCount))
        {
            return false;
        }
        Coverage.resize(coverageCount);
        for (CoverageEntry& entry : Coverage)
        {
            if (!ReadUint32(stream, entry.ClipIndex) || !ReadUint32(stream, entry.Tags) ||
                !ReadFloat(stream, entry.MinSpeedMps) || !ReadFloat(stream, entry.MaxSpeedMps) ||
                !ReadUint32(stream, entry.SupportFrames) || !ReadUint32(stream, entry.SwingFrames))
            {
                return false;
            }
        }
        BuildSearchIndex();
        return IsValid();
    }

    DatabaseBuildResult DatabaseBuilder::Build(const Skeleton& InSkeleton,
                                               const std::vector<ClipData>& InClips,
                                               const DatabaseBuildOptions& InOptions,
                                               MotionDatabase& OutDatabase)
    {
        DatabaseBuildResult result{};
        OutDatabase.Clear();

        if (!InSkeleton.IsValid() || InSkeleton.GetParentOrder().empty())
        {
            result.Error = "骨架无效或未构建父子序";
            return result;
        }
        if (InClips.empty())
        {
            result.Error = "没有可构建的片段";
            return result;
        }

        OutDatabase.SkeletonData = InSkeleton;
        OutDatabase.FrameRate = std::max(1.0F, InOptions.FrameRate);
        OutDatabase.TrajectoryTimes = InOptions.TrajectoryTimes;
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            const float time{OutDatabase.TrajectoryTimes[sample]};
            if (!std::isfinite(time) || !(time > 0.0F) ||
                ((sample > 0U) && !(time > OutDatabase.TrajectoryTimes[sample - 1U])))
            {
                result.Error = "轨迹采样时刻必须为严格递增的正数";
                OutDatabase.Clear();
                return result;
            }
        }
        const float targetDelta{1.0F / OutDatabase.FrameRate};

        // 近似骨骼质量：以绑定姿势的骨段长度作权重（根骨为 0）。总质量在运行时
        // 由 m 统一乘；这里只存归一化权重，避免资产格式新增质量字段。
        std::vector<float> jointWeights(InSkeleton.Joints.size(), 0.0F);
        double weightSum{0.0};
        for (std::size_t jointIndex{0U}; jointIndex < InSkeleton.Joints.size(); ++jointIndex)
        {
            const std::int32_t parent{InSkeleton.Joints[jointIndex].Parent};
            if ((parent < 0) || (static_cast<std::size_t>(parent) >= InSkeleton.Joints.size()))
            {
                continue;
            }
            const Vec3 head{InSkeleton.GetBindGlobal(static_cast<std::int32_t>(jointIndex)).Translation};
            const Vec3 tail{InSkeleton.GetBindGlobal(parent).Translation};
            const float length{Length(head - tail)};
            jointWeights[jointIndex] = length;
            weightSum += static_cast<double>(length);
        }
        if (weightSum > 1.0e-6)
        {
            const float inverse{static_cast<float>(1.0 / weightSum)};
            for (float& weight : jointWeights)
            {
                weight *= inverse;
            }
        }
        else
        {
            const float uniform{1.0F / static_cast<float>(std::max<std::size_t>(1U, InSkeleton.Joints.size()))};
            for (float& weight : jointWeights)
            {
                weight = uniform;
            }
        }

        for (std::size_t clipIndex{0U}; clipIndex < InClips.size(); ++clipIndex)
        {
            const ClipData& clip{InClips[clipIndex]};
            if ((clip.Duration <= 0.0F) || clip.Frames.empty())
            {
                result.Warnings.push_back("跳过空片段: " + clip.Name);
                continue;
            }

            const bool extract{ExtractRootMotion(clip, InSkeleton.RootJoint)};
            const std::uint32_t targetCount{
                clip.Looping
                    ? std::max(2U, static_cast<std::uint32_t>(std::lround(clip.Duration * OutDatabase.FrameRate)))
                    : std::max(2U,
                               static_cast<std::uint32_t>(std::lround(clip.Duration * OutDatabase.FrameRate)) + 1U)};

            struct TempFrame
            {
                MotionFrame Frame;
                std::array<Vec3, MaxFeet> FootAbsolute{};
                std::array<Vec3, MaxFeet> FootLocal{};
                /** 鞋底球部/跟部（模型空间，含根位移）；接触点取其中更低的一个。 */
                std::array<Vec3, MaxFeet> ToePoint{};
                std::array<Vec3, MaxFeet> HeelPoint{};
                /** 踝位置与朝向；用于求脚刚体角速度，避免把“接触点位置漂移”当材料点速度。 */
                std::array<Vec3, MaxFeet> AnklePoint{};
                std::array<Quat, MaxFeet> AnkleRotation{};
                Vec3 HipPosition{};
            };

            std::array<FootSoleFrame, MaxFeet> soleFrames{};
            for (std::uint32_t foot{0U}; (foot < InSkeleton.Feet.size()) && (foot < MaxFeet); ++foot)
            {
                soleFrames[foot] = ComputeFootSoleFrame(InSkeleton, InSkeleton.Feet[foot]);
            }
            std::vector<TempFrame> tempFrames;
            tempFrames.reserve(targetCount);
            float previousYaw{0.0F};
            bool haveYaw{false};

            for (std::uint32_t localFrame{0U}; localFrame < targetCount; ++localFrame)
            {
                const float rawTime{static_cast<float>(localFrame) * targetDelta};
                const float time{clip.Looping ? std::fmod(rawTime, std::max(clip.Duration, 1.0e-5F))
                                              : std::min(rawTime, clip.Duration)};
                TempFrame temp{};
                // 跳过空片段时 clipIndex 与 Clips 的下标会错位：帧必须记**输出**下标，
                // 否则其后所有帧的 ClipIndex 都大于等于 Clips.size()，IsValid 直接判整库失败。
                temp.Frame.ClipIndex = static_cast<std::uint32_t>(OutDatabase.Clips.size());
                temp.Frame.FrameIndex = localFrame;
                temp.Frame.Time = time;
                temp.Frame.Tags =
                    clip.Tags | (clip.Looping ? ToMask(ClipTag::Loop) : 0U) | (extract ? 0U : ToMask(ClipTag::InPlace));

                SampleLocalPose(clip, time, temp.Frame.Local);
                if (temp.Frame.Local.size() != InSkeleton.Joints.size())
                {
                    result.Error = "片段帧的关节数与骨架不一致: " + clip.Name;
                    OutDatabase.Clear();
                    return result;
                }

                Pose pose{};
                pose.Local = temp.Frame.Local;
                pose.ComputeGlobals(InSkeleton);

                const std::int32_t simBone{(InSkeleton.SimulatedBone >= 0) ? InSkeleton.SimulatedBone
                                                                           : InSkeleton.RootJoint};
                const Vec3 simForward{Rotate(pose.JointRotation(simBone), Vec3{0.0F, 0.0F, 1.0F})};
                float yaw{YawFromDirection(simForward)};
                if (extract && (localFrame < clip.AuthoredRootYaw.size()))
                {
                    yaw = clip.AuthoredRootYaw[localFrame];
                }
                temp.Frame.RootRotation = YawRotation(yaw);
                if (extract)
                {
                    temp.Frame.RootPosition = pose.JointPosition(InSkeleton.RootJoint);
                    if (haveYaw)
                    {
                        temp.Frame.RootYawDelta = ShortestAngle(previousYaw, yaw);
                    }
                }
                previousYaw = yaw;
                haveYaw = true;

                temp.HipPosition =
                    (InSkeleton.HipJoint >= 0) ? pose.JointPosition(InSkeleton.HipJoint) : pose.JointPosition(simBone);
                float lowestY{std::numeric_limits<float>::max()};
                float highestY{std::numeric_limits<float>::lowest()};
                for (const Transform& transform : pose.Global)
                {
                    lowestY = std::min(lowestY, transform.Translation.Y);
                    highestY = std::max(highestY, transform.Translation.Y);
                }
                temp.Frame.BodyHeight = std::max(0.1F, highestY - lowestY);

                temp.Frame.FootCount =
                    static_cast<std::uint32_t>(std::min<std::size_t>(InSkeleton.Feet.size(), MaxFeet));
                for (std::uint32_t foot{0U}; foot < temp.Frame.FootCount; ++foot)
                {
                    const FootDefinition& definition{InSkeleton.Feet[foot]};
                    temp.FootAbsolute[foot] = FootReference(pose, definition);
                    temp.Frame.Feet[foot].PositionLocal = temp.FootAbsolute[foot];
                    if (soleFrames[foot].Valid && (definition.Ankle >= 0) &&
                        (static_cast<std::size_t>(definition.Ankle) < pose.Global.size()))
                    {
                        const Vec3 ankle{pose.JointPosition(definition.Ankle)};
                        const Quat rotation{pose.Global[static_cast<std::size_t>(definition.Ankle)].Rotation};
                        temp.AnklePoint[foot] = ankle;
                        temp.AnkleRotation[foot] = rotation;
                        temp.ToePoint[foot] = ankle + Rotate(rotation, soleFrames[foot].ToeLocal);
                        temp.HeelPoint[foot] = ankle + Rotate(rotation, soleFrames[foot].HeelLocal);
                    }
                    else
                    {
                        temp.AnklePoint[foot] = temp.FootAbsolute[foot];
                        temp.AnkleRotation[foot] = Quat{};
                        temp.ToePoint[foot] = temp.FootAbsolute[foot];
                        temp.HeelPoint[foot] = temp.FootAbsolute[foot];
                    }
                }

                tempFrames.push_back(temp);
            }

            std::vector<MotionFrame> clipFrames;
            clipFrames.reserve(targetCount);
            for (TempFrame& temp : tempFrames)
            {
                clipFrames.push_back(temp.Frame);
            }

            // 先算脚相位与伪支撑清理，再测速度：腾空步态要用支撑相数据。
            ComputeFootPhases(InSkeleton, InOptions, clipFrames, targetDelta);

            if (!extract)
            {
                const Vec3 intended{Normalize(clip.InPlaceDirection, Vec3{0.0F, 0.0F, 1.0F})};
                for (std::uint32_t foot{0U}; foot < clipFrames.front().FootCount; ++foot)
                {
                    std::uint32_t runStart{0U};
                    bool active{false};
                    const auto evaluateRun = [&](std::uint32_t InFirst, std::uint32_t InLast) noexcept
                    {
                        const std::uint32_t count{InLast - InFirst + 1U};
                        if (count == 0U)
                        {
                            return;
                        }
                        Vec3 sum{};
                        for (std::uint32_t index{InFirst}; index <= InLast; ++index)
                        {
                            sum += clipFrames[index].Feet[foot].VelocityLocal;
                        }
                        const Vec3 average{sum / static_cast<float>(count)};
                        if (((average.X * intended.X) + (average.Z * intended.Z)) > 0.0F)
                        {
                            for (std::uint32_t index{InFirst}; index <= InLast; ++index)
                            {
                                clipFrames[index].Feet[foot].Phase = FootPhase::Swing;
                            }
                        }
                    };
                    for (std::uint32_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                    {
                        const bool support{clipFrames[frameIndex].Feet[foot].Phase == FootPhase::Support};
                        if (support && !active)
                        {
                            active = true;
                            runStart = frameIndex;
                        }
                        else if (!support && active)
                        {
                            evaluateRun(runStart, frameIndex - 1U);
                            active = false;
                        }
                    }
                    if (active)
                    {
                        evaluateRun(runStart, static_cast<std::uint32_t>(clipFrames.size() - 1U));
                    }
                }
            }

            // Enter/Exit 是转场 one-shot，没有可距离匹配的行进速度：按 1× 播放。
            const bool sprintTransition{HasTag(clip.Tags, ClipTag::SprintEnter) ||
                                        HasTag(clip.Tags, ClipTag::SprintExit)};
            float authoredSpeed{sprintTransition ? 0.0F : clip.InPlaceSpeedMps};
            if (!extract && !sprintTransition)
            {
                const Vec3 direction{Normalize(clip.InPlaceDirection, Vec3{0.0F, 0.0F, 1.0F})};
                if (!(authoredSpeed > 0.0F))
                {
                    authoredSpeed = MeasureInPlaceSpeed(InSkeleton, clipFrames, targetDelta, direction);
                }
                authoredSpeed = std::max(0.0F, authoredSpeed);
                if (authoredSpeed < InOptions.InPlaceSpeedFloorMps)
                {
                    authoredSpeed = 0.0F;
                }
                const Vec3 facing{Normalize(clip.InPlaceFacing, Vec3{0.0F, 0.0F, 1.0F})};
                const float facingYaw{YawFromDirection(facing)};
                for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    MotionFrame& frame{clipFrames[frameIndex]};
                    frame.AuthoredSpeedMps = authoredSpeed;
                    frame.RootPosition = Vec3{};
                    frame.RootRotation = YawRotation(facingYaw);
                    frame.RootDelta = direction * (authoredSpeed * targetDelta);
                    frame.RootYawDelta = 0.0F;
                }
            }
            else
            {
                for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    MotionFrame& frame{clipFrames[frameIndex]};
                    if (frameIndex == 0U)
                    {
                        frame.RootDelta = Vec3{};
                    }
                    else
                    {
                        frame.RootDelta = frame.RootPosition - clipFrames[frameIndex - 1U].RootPosition;
                    }
                    frame.AuthoredSpeedMps = Length(Vec3{frame.RootDelta.X, 0.0F, frame.RootDelta.Z}) / targetDelta;
                }
            }

            for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
            {
                MotionFrame& frame{clipFrames[frameIndex]};
                const float yaw{YawFromDirection(Rotate(frame.RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
                for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
                {
                    const Vec3 local{Rotate(FromAxisAngle(UpAxis, -yaw),
                                            tempFrames[frameIndex].FootAbsolute[foot] - frame.RootPosition)};
                    frame.Feet[foot].PositionLocal = local;
                    const std::size_t previousIndex{(frameIndex > 0U) ? frameIndex - 1U : frameIndex};
                    const std::size_t nextIndex{std::min(frameIndex + 1U, clipFrames.size() - 1U)};
                    const float divisor{targetDelta * static_cast<float>(nextIndex - previousIndex)};
                    const Vec3 previousLocal{
                        Rotate(FromAxisAngle(UpAxis, -yaw),
                               tempFrames[previousIndex].FootAbsolute[foot] - clipFrames[previousIndex].RootPosition)};
                    const Vec3 nextLocal{
                        Rotate(FromAxisAngle(UpAxis, -yaw),
                               tempFrames[nextIndex].FootAbsolute[foot] - clipFrames[nextIndex].RootPosition)};
                    frame.Feet[foot].VelocityLocal =
                        (divisor > 1.0e-6F) ? ((nextLocal - previousLocal) / divisor) : Vec3{};
                }

                const std::size_t previousIndex{(frameIndex > 0U) ? frameIndex - 1U : frameIndex};
                const std::size_t nextIndex{std::min(frameIndex + 1U, clipFrames.size() - 1U)};
                const float divisor{targetDelta * static_cast<float>(nextIndex - previousIndex)};
                const Vec3 hipVelocity{
                    (divisor > 1.0e-6F)
                        ? ((tempFrames[nextIndex].HipPosition - tempFrames[previousIndex].HipPosition) / divisor)
                        : Vec3{}};
                const Vec3 hipVelocityLocal{Rotate(FromAxisAngle(UpAxis, -yaw), hipVelocity)};

                for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
                {
                    const std::uint32_t steps{static_cast<std::uint32_t>(
                        std::max(1.0F, std::round(InOptions.TrajectoryTimes[sample] * OutDatabase.FrameRate)))};
                    Vec3 delta{};
                    for (std::uint32_t step{1U}; step <= steps; ++step)
                    {
                        std::size_t target{frameIndex + step};
                        if (target >= clipFrames.size())
                        {
                            if (!clip.Looping)
                            {
                                target = clipFrames.size() - 1U;
                            }
                            else
                            {
                                target %= clipFrames.size();
                            }
                        }
                        delta += clipFrames[target].RootDelta;
                    }
                    const Vec3 local{Rotate(FromAxisAngle(UpAxis, -yaw), delta)};
                    frame.Features[TrajectoryPositionFeatureOffset + (sample * 2U) + 0U] = local.X;
                    frame.Features[TrajectoryPositionFeatureOffset + (sample * 2U) + 1U] = local.Z;
                    // 轨迹方向特征表示“角色朝向”，不是位移方向。侧移/后退时两者不同；
                    // 旧代码用位移方向，导致 Walk_L/R/Bwd 的方向特征永远和查询的朝向特征对不上，
                    // 搜索只能退化成 Fwd / Fwd_L / Fwd_R 三个片段。
                    const Vec3 facingLocal{
                        Rotate(FromAxisAngle(UpAxis, -yaw), Rotate(frame.RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
                    const Vec2 direction{Normalize(Vec2{facingLocal.X, facingLocal.Z}, Vec2{0.0F, 1.0F})};
                    frame.Features[TrajectoryDirectionFeatureOffset + (sample * 2U) + 0U] = direction.X;
                    frame.Features[TrajectoryDirectionFeatureOffset + (sample * 2U) + 1U] = direction.Y;
                    frame.Features[EnvironmentFeatureOffset + (sample * 3U) + 0U] = local.X;
                    frame.Features[EnvironmentFeatureOffset + (sample * 3U) + 1U] = local.Z;
                    frame.Features[EnvironmentFeatureOffset + (sample * 3U) + 2U] = frame.BodyHeight;
                }

                for (std::uint32_t foot{0U}; foot < 2U; ++foot)
                {
                    const FootSample& source{(foot < frame.FootCount) ? frame.Feet[foot] : FootSample{}};
                    const std::uint32_t base{FootFeatureOffset + (foot * 6U)};
                    frame.Features[base + 0U] = source.PositionLocal.X;
                    frame.Features[base + 1U] = source.PositionLocal.Y;
                    frame.Features[base + 2U] = source.PositionLocal.Z;
                    frame.Features[base + 3U] = source.VelocityLocal.X;
                    frame.Features[base + 4U] = source.VelocityLocal.Y;
                    frame.Features[base + 5U] = source.VelocityLocal.Z;
                }
                frame.Features[HipFeatureOffset + 0U] = hipVelocityLocal.X;
                frame.Features[HipFeatureOffset + 1U] = hipVelocityLocal.Y;
                frame.Features[HipFeatureOffset + 2U] = hipVelocityLocal.Z;
            }

            ClipInfo info{};
            info.Name = clip.Name;
            info.Duration = clip.Duration;
            info.SampleRate = OutDatabase.FrameRate;
            info.Looping = clip.Looping;
            info.Tags = clip.Tags;
            info.RootPolicy = extract ? RootMotionPolicy::Extract : RootMotionPolicy::InPlace;
            // 片段速度取逐帧速度的中位数，而不是第 0 帧：Extract 片段的首帧 RootDelta
            // 被强制清零，front() 会让整条 RM 片段的 AuthoredSpeedMps 恒为 0，
            // distance matching 的播放率与 Coverage 的速度区间随之失效。
            info.AuthoredSpeedMps = MedianAuthoredSpeed(clipFrames);
            info.FirstFrame = static_cast<std::uint32_t>(OutDatabase.Frames.size());
            info.FrameCount = static_cast<std::uint32_t>(clipFrames.size());

            CoverageEntry coverage{};
            coverage.ClipIndex = static_cast<std::uint32_t>(OutDatabase.Clips.size());
            coverage.Tags = clip.Tags;
            coverage.MinSpeedMps = std::numeric_limits<float>::max();
            coverage.MaxSpeedMps = 0.0F;
            for (const MotionFrame& frame : clipFrames)
            {
                coverage.MinSpeedMps = std::min(coverage.MinSpeedMps, frame.AuthoredSpeedMps);
                coverage.MaxSpeedMps = std::max(coverage.MaxSpeedMps, frame.AuthoredSpeedMps);
                for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
                {
                    if (frame.Feet[foot].Phase == FootPhase::Support)
                    {
                        ++coverage.SupportFrames;
                    }
                    else if (frame.Feet[foot].Phase == FootPhase::Swing)
                    {
                        ++coverage.SwingFrames;
                    }
                }
            }
            if (!std::isfinite(coverage.MinSpeedMps))
            {
                coverage.MinSpeedMps = 0.0F;
            }
            OutDatabase.Coverage.push_back(coverage);
            const std::uint32_t contactClipIndex{static_cast<std::uint32_t>(OutDatabase.Clips.size())};
            const std::size_t contactFrameStart{OutDatabase.ContactFrames.size()};
            const std::uint32_t clipFootCount{
                clipFrames.empty() ? 0U : std::min<std::uint32_t>(clipFrames.front().FootCount, MaxFeet)};
            // 鞋底接触点：球部/跟部里当前更低的一个。脚掌滚动时接触点会从跟换到球，
            // 用中点会把滚动本身读成滑移；用更低点才和显示层/滑移判据同一口径。
            // 近似 COM：等权平均全部关节。资产没有逐骨骼质量/惯量，等权是当前
            // 可用的最简近似；水平加速度给出接触净冲量 J/m = a_com·dt。
            std::vector<Vec3> comLocal(clipFrames.size());
            for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
            {
                Pose pose{};
                pose.Local = clipFrames[frameIndex].Local;
                pose.ComputeGlobals(InSkeleton);
                Vec3 sum{};
                for (std::size_t jointIndex{0U}; jointIndex < pose.Global.size(); ++jointIndex)
                {
                    sum += pose.Global[jointIndex].Translation *
                           ((jointIndex < jointWeights.size()) ? jointWeights[jointIndex] : 0.0F);
                }
                const Vec3 com{sum};
                const float yaw{YawFromDirection(Rotate(clipFrames[frameIndex].RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
                comLocal[frameIndex] = Rotate(FromAxisAngle(UpAxis, -yaw), com - clipFrames[frameIndex].RootPosition);
            }
            std::vector<Vec3> comVelocity(clipFrames.size());
            std::vector<Vec3> comAcceleration(clipFrames.size());
            for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
            {
                const std::size_t previous{(frameIndex > 0U) ? (frameIndex - 1U) : frameIndex};
                const std::size_t next{(frameIndex + 1U < clipFrames.size()) ? (frameIndex + 1U) : frameIndex};
                const float span{targetDelta * static_cast<float>(next - previous)};
                comVelocity[frameIndex] = (span > 1.0e-6F) ? ((comLocal[next] - comLocal[previous]) / span) : Vec3{};
            }
            for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
            {
                const std::size_t previous{(frameIndex > 0U) ? (frameIndex - 1U) : frameIndex};
                const std::size_t next{(frameIndex + 1U < clipFrames.size()) ? (frameIndex + 1U) : frameIndex};
                const float span{targetDelta * static_cast<float>(next - previous)};
                const Vec3 acceleration{(span > 1.0e-6F) ? ((comVelocity[next] - comVelocity[previous]) / span)
                                                         : Vec3{}};
                comAcceleration[frameIndex] = Vec3{acceleration.X, 0.0F, acceleration.Z};
            }

            std::array<std::vector<Vec3>, MaxFeet> toeModel{};
            std::array<std::vector<Vec3>, MaxFeet> heelModel{};
            std::array<std::vector<Vec3>, MaxFeet> pointModel{};
            std::array<std::vector<Vec3>, MaxFeet> pointVelocity{};
            std::array<std::vector<Vec3>, MaxFeet> ankleVelocityTrack{};
            std::vector<float> clipContactSpeeds{};
            std::vector<float> clipContactSeconds{};
            std::vector<float> clipContactImpulses{};
            for (std::uint32_t foot{0U}; foot < clipFootCount; ++foot)
            {
                toeModel[foot].reserve(clipFrames.size());
                heelModel[foot].reserve(clipFrames.size());
                pointModel[foot].resize(clipFrames.size());
                pointVelocity[foot].resize(clipFrames.size());
                std::vector<Vec3> ankleModel(clipFrames.size());
                std::vector<Quat> ankleRotation(clipFrames.size());
                for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    const TempFrame& temp{tempFrames[frameIndex]};
                    const float yaw{YawFromDirection(Rotate(temp.Frame.RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
                    const Quat inverseYaw{FromAxisAngle(UpAxis, -yaw)};
                    ankleModel[frameIndex] = Rotate(inverseYaw, temp.AnklePoint[foot] - temp.Frame.RootPosition);
                    ankleRotation[frameIndex] = inverseYaw * temp.AnkleRotation[foot];
                    toeModel[foot].push_back(Rotate(inverseYaw, temp.ToePoint[foot] - temp.Frame.RootPosition));
                    heelModel[foot].push_back(Rotate(inverseYaw, temp.HeelPoint[foot] - temp.Frame.RootPosition));
                }
                std::vector<Vec3> ankleVelocity(clipFrames.size());
                std::vector<Vec3> angularVelocity(clipFrames.size());
                const auto finiteDifference = [&](const std::vector<Vec3>& InTrack,
                                                  std::size_t InIndex) noexcept -> Vec3
                {
                    const std::size_t previous{(InIndex > 0U) ? (InIndex - 1U) : InIndex};
                    const std::size_t next{(InIndex + 1U < InTrack.size()) ? (InIndex + 1U) : InIndex};
                    const float divisor{targetDelta * static_cast<float>(next - previous)};
                    return (divisor > 1.0e-6F) ? ((InTrack[next] - InTrack[previous]) / divisor) : Vec3{};
                };
                for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    ankleVelocity[frameIndex] = finiteDifference(ankleModel, frameIndex);
                    const std::size_t previous{(frameIndex > 0U) ? (frameIndex - 1U) : frameIndex};
                    const std::size_t next{(frameIndex + 1U < clipFrames.size()) ? (frameIndex + 1U) : frameIndex};
                    const float sampleSpan{targetDelta * static_cast<float>(next - previous)};
                    Quat delta{ankleRotation[next] * Inverse(ankleRotation[previous])};
                    if (delta.W < 0.0F)
                    {
                        delta = Quat{-delta.X, -delta.Y, -delta.Z, -delta.W};
                    }
                    const Vec3 vectorPart{delta.X, delta.Y, delta.Z};
                    const float vectorLength{Length(vectorPart)};
                    if ((sampleSpan > 1.0e-6F) && (vectorLength > 1.0e-6F))
                    {
                        const float angle{2.0F * std::acos(std::clamp(delta.W, -1.0F, 1.0F))};
                        angularVelocity[frameIndex] = vectorPart * (angle / (vectorLength * sampleSpan));
                    }
                }
                std::vector<Vec3> toeVelocity(clipFrames.size());
                std::vector<Vec3> heelVelocity(clipFrames.size());
                for (std::size_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    // 接触点的**材料点**速度 = 踝线速度 + ω × r。直接对“最低点”
                    // 做差分会把接触点在鞋底上的移动也算进去，Jog 会读出 5–7 m/s；
                    // 正确值应约为 3.4 m/s，身体不需要跟到 5.9。
                    toeVelocity[frameIndex] =
                        ankleVelocity[frameIndex] +
                        Cross(angularVelocity[frameIndex], toeModel[foot][frameIndex] - ankleModel[frameIndex]);
                    heelVelocity[frameIndex] =
                        ankleVelocity[frameIndex] +
                        Cross(angularVelocity[frameIndex], heelModel[foot][frameIndex] - ankleModel[frameIndex]);
                    const bool toeLower{toeModel[foot][frameIndex].Y <= heelModel[foot][frameIndex].Y};
                    pointModel[foot][frameIndex] = toeLower ? toeModel[foot][frameIndex] : heelModel[foot][frameIndex];
                    pointVelocity[foot][frameIndex] = toeLower ? toeVelocity[frameIndex] : heelVelocity[frameIndex];
                }
                ankleVelocityTrack[foot] = ankleVelocity;
            }

            // 一次接触 = 连续 Support 帧。逐帧记录“脚不动时身体应有的速度”与相对动画
            // 根速度的差额；前摇按实际接触帧数归一化，不再使用配置的固定蓄力时间。
            for (std::uint32_t foot{0U}; foot < clipFootCount; ++foot)
            {
                bool active{false};
                std::uint32_t first{0U};
                const auto appendRun = [&](std::uint32_t InFirst, std::uint32_t InLast) noexcept
                {
                    const std::uint32_t count{InLast - InFirst + 1U};
                    if (count == 0U)
                    {
                        return;
                    }
                    const float duration{static_cast<float>(count) / OutDatabase.FrameRate};
                    const std::size_t sampleStart{OutDatabase.ContactFrames.size()};
                    Vec3 rootSum{};
                    for (std::uint32_t index{InFirst}; index <= InLast; ++index)
                    {
                        const MotionFrame& frame{clipFrames[index]};
                        const float yaw{YawFromDirection(Rotate(frame.RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
                        const Quat inverseYaw{FromAxisAngle(UpAxis, -yaw)};
                        Vec3 contactVelocity{pointVelocity[foot][index].X, 0.0F, pointVelocity[foot][index].Z};
                        // 身体推进取**踝/腿根**的线速度，不是鞋底材料点速度。脚掌滚动时
                        // 趾/跟点可以到 6–7 m/s，踝只有约 3.4 m/s；把点速当身体速度会
                        // 把身体推快，再靠刹车拉回。
                        const Vec3 ankleVelocity{
                            ankleVelocityTrack[foot][index].X, 0.0F, ankleVelocityTrack[foot][index].Z};
                        // 原地片段里踝在模型空间向后走；身体前进方向取其反。
                        const Vec3 bodyVelocity{-ankleVelocity.X, 0.0F, -ankleVelocity.Z};
                        const Vec3 animatedLocal{Rotate(inverseYaw, frame.RootDelta / targetDelta)};
                        const Vec3 animatedBodyVelocity{animatedLocal.X, 0.0F, animatedLocal.Z};
                        ContactFrame sample{};
                        sample.ClipIndex = contactClipIndex;
                        sample.Foot = foot;
                        sample.Frame = index;
                        sample.AnchorLocal = pointModel[foot][index];
                        sample.FootVelocityLocal = contactVelocity;
                        sample.BodyVelocityLocal = bodyVelocity;
                        std::uint32_t supportCount{0U};
                        for (std::uint32_t other{0U}; other < frame.FootCount; ++other)
                        {
                            supportCount += (frame.Feet[other].Phase == FootPhase::Support) ? 1U : 0U;
                        }
                        const float contactShare{1.0F / static_cast<float>(std::max(1U, supportCount))};
                        sample.ImpulsePerKilogramLocal = comAcceleration[index] * (targetDelta * contactShare);
                        sample.WindupScale = static_cast<float>(index - InFirst + 1U) / static_cast<float>(count);
                        sample.ContactSeconds = duration;
                        OutDatabase.ContactFrames.push_back(sample);
                        rootSum += animatedBodyVelocity;
                    }
                    // 接触首/末帧可能还带着摆动相的高速滚动（支撑标注有两帧迟滞），
                    // 单帧 8 m/s 的步速不是可执行的腿冲量。以本次接触的中位速度为基准
                    // 限幅；正常步态的中位速度就是 authored 步速，不受影响。
                    std::vector<float> speeds{};
                    speeds.reserve(count);
                    for (std::size_t index{sampleStart}; index < OutDatabase.ContactFrames.size(); ++index)
                    {
                        speeds.push_back(Length(OutDatabase.ContactFrames[index].BodyVelocityLocal));
                    }
                    const std::size_t middle{speeds.size() / 2U};
                    std::nth_element(
                        speeds.begin(), speeds.begin() + static_cast<std::ptrdiff_t>(middle), speeds.end());
                    const float maxBodySpeed{std::max(0.35F, speeds[middle] * 2.0F)};
                    Vec3 impulseSum{};
                    for (std::size_t index{sampleStart}; index < OutDatabase.ContactFrames.size(); ++index)
                    {
                        ContactFrame& sample{OutDatabase.ContactFrames[index]};
                        const float bodySpeed{Length(sample.BodyVelocityLocal)};
                        if (bodySpeed > maxBodySpeed)
                        {
                            const float scale{maxBodySpeed / bodySpeed};
                            sample.BodyVelocityLocal = sample.BodyVelocityLocal * scale;
                            sample.ImpulsePerKilogramLocal = sample.ImpulsePerKilogramLocal * scale;
                        }
                        impulseSum += sample.ImpulsePerKilogramLocal;
                    }
                    ContactEvent event{};
                    event.ClipIndex = contactClipIndex;
                    event.Foot = foot;
                    event.FirstFrame = InFirst;
                    event.FrameCount = count;
                    event.AnchorLocal = pointModel[foot][InFirst];
                    event.ReleaseLocal = pointModel[foot][InLast];
                    event.DurationSeconds = duration;
                    // 事件平均速度取**动画根速度**（身体平移）；ContactFrame 里
                    // 另存踝线速度与鞋底材料点速度，分别服务腿根/脚掌约束。
                    event.BodyVelocityLocal = rootSum / static_cast<float>(count);
                    event.ImpulsePerKilogramLocal = impulseSum;
                    event.ImpulsePerKilogram = Length(impulseSum);
                    clipContactSpeeds.push_back(event.SpeedMps);
                    clipContactSeconds.push_back(event.DurationSeconds);
                    clipContactImpulses.push_back(event.ImpulsePerKilogram);
                    OutDatabase.Contacts.push_back(event);
                };
                for (std::uint32_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
                {
                    const bool support{clipFrames[frameIndex].Feet[foot].Phase == FootPhase::Support};
                    if (support && !active)
                    {
                        active = true;
                        first = frameIndex;
                    }
                    else if (!support && active)
                    {
                        appendRun(first, frameIndex - 1U);
                        active = false;
                    }
                }
                if (active)
                {
                    appendRun(first, static_cast<std::uint32_t>(clipFrames.size() - 1U));
                }
            }
            if (clip.Looping && (OutDatabase.ContactFrames.size() > contactFrameStart))
            {
                Vec3 sum{};
                for (std::size_t index{contactFrameStart}; index < OutDatabase.ContactFrames.size(); ++index)
                {
                    sum += OutDatabase.ContactFrames[index].ImpulsePerKilogramLocal;
                }
                const Vec3 mean{sum / static_cast<float>(OutDatabase.ContactFrames.size() - contactFrameStart)};
                for (std::size_t index{contactFrameStart}; index < OutDatabase.ContactFrames.size(); ++index)
                {
                    OutDatabase.ContactFrames[index].ImpulsePerKilogramLocal -= mean;
                }
                // 事件净冲量同步重算：循环的净冲量必须为零，否则身体会被缓慢刹停。
                for (ContactEvent& event : OutDatabase.Contacts)
                {
                    if (event.ClipIndex != contactClipIndex)
                    {
                        continue;
                    }
                    Vec3 eventSum{};
                    for (std::size_t index{contactFrameStart}; index < OutDatabase.ContactFrames.size(); ++index)
                    {
                        const ContactFrame& sample{OutDatabase.ContactFrames[index]};
                        if ((sample.Foot == event.Foot) && (sample.Frame >= event.FirstFrame) &&
                            (sample.Frame < (event.FirstFrame + event.FrameCount)))
                        {
                            eventSum += sample.ImpulsePerKilogramLocal;
                        }
                    }
                    event.ImpulsePerKilogramLocal = eventSum;
                    event.ImpulsePerKilogram = Length(eventSum);
                }
            }
            if (!clipContactSpeeds.empty())
            {
                const std::size_t middle{clipContactSpeeds.size() / 2U};
                std::nth_element(clipContactSpeeds.begin(),
                                 clipContactSpeeds.begin() + static_cast<std::ptrdiff_t>(middle),
                                 clipContactSpeeds.end());
                info.ContactSpeedMps = clipContactSpeeds[middle];
            }
            if (!clipContactSeconds.empty())
            {
                double sum{0.0};
                for (const float value : clipContactSeconds)
                {
                    sum += static_cast<double>(value);
                }
                info.ContactSeconds = static_cast<float>(sum / static_cast<double>(clipContactSeconds.size()));
            }
            if (!clipContactImpulses.empty())
            {
                const std::size_t middle{clipContactImpulses.size() / 2U};
                std::nth_element(clipContactImpulses.begin(),
                                 clipContactImpulses.begin() + static_cast<std::ptrdiff_t>(middle),
                                 clipContactImpulses.end());
                info.ContactImpulsePerKilogram = clipContactImpulses[middle];
            }
            OutDatabase.Clips.push_back(info);
            OutDatabase.Frames.insert(OutDatabase.Frames.end(), clipFrames.begin(), clipFrames.end());
        }

        if (OutDatabase.Frames.empty())
        {
            result.Error = "没有生成任何动画帧";
            OutDatabase.Clear();
            return result;
        }

        // 接触样本按 (片段, 足, 帧) 排序，运行时二分查表；事件按 (片段, 足, 首帧) 排序。
        std::sort(OutDatabase.ContactFrames.begin(),
                  OutDatabase.ContactFrames.end(),
                  [](const ContactFrame& InA, const ContactFrame& InB) noexcept
                  {
                      if (InA.ClipIndex != InB.ClipIndex)
                      {
                          return InA.ClipIndex < InB.ClipIndex;
                      }
                      if (InA.Foot != InB.Foot)
                      {
                          return InA.Foot < InB.Foot;
                      }
                      return InA.Frame < InB.Frame;
                  });
        std::sort(OutDatabase.Contacts.begin(),
                  OutDatabase.Contacts.end(),
                  [](const ContactEvent& InA, const ContactEvent& InB) noexcept
                  {
                      if (InA.ClipIndex != InB.ClipIndex)
                      {
                          return InA.ClipIndex < InB.ClipIndex;
                      }
                      if (InA.Foot != InB.Foot)
                      {
                          return InA.Foot < InB.Foot;
                      }
                      return InA.FirstFrame < InB.FirstFrame;
                  });

        OutDatabase.ComputeNormalization();
        OutDatabase.BuildSearchIndex();
        if (!OutDatabase.IsValid())
        {
            result.Error = "数据库校验失败";
            OutDatabase.Clear();
            return result;
        }
        result.Success = true;
        return result;
    }
}  // namespace Cbl::Anim
