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
#include <vector>

namespace
{
    using namespace Cbl::Anim;

    constexpr std::uint32_t Magic{0x4D4D4243U};  // "CBMM"
    // v2: 6 段轨迹特征（57 维）与随库序列化的 TrajectoryTimes；旧 36 维布局不兼容。
    // v3: 原地片段 authoring 速度改为步幅估计（Sprint 8.18 → 3.66 m/s），旧库速度字段失效；
    //     Sprint_Enter/Exit 转场按 1× 播放（authoring speed 0）。
    // v9: ContactFrame 增加按实际接触时长归一化的前摇。
    constexpr std::uint32_t Version{9U};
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
    [[nodiscard]] float MeasureInPlaceSpeed(const Skeleton& InSkeleton,
                                            const std::vector<MotionFrame>& InFrames,
                                            float InDeltaSeconds) noexcept
    {
        if (InFrames.size() < 3U || !(InDeltaSeconds > 0.0F))
        {
            return 0.0F;
        }

        float excursionSum{0.0F};
        std::uint32_t validFeet{0U};
        for (std::size_t footIndex{0U}; footIndex < InSkeleton.Feet.size(); ++footIndex)
        {
            float excursion{0.0F};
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
                ++validFeet;
            }
        }
        if (validFeet == 0U)
        {
            return 0.0F;
        }
        const float duration{InDeltaSeconds * static_cast<float>(InFrames.size())};
        return (2.0F * (excursionSum / static_cast<float>(validFeet))) / duration;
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
                !ReadVec3(stream, contact.BodyVelocityLocal) || !ReadFloat(stream, contact.SpeedMps) ||
                !ReadFloat(stream, contact.DurationSeconds) ||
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
                !ReadVec3(stream, sample.ImpulsePerKilogramLocal) || !ReadFloat(stream, sample.WindupScale))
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
                Vec3 HipPosition{};
            };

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
                    temp.FootAbsolute[foot] = FootReference(pose, InSkeleton.Feet[foot]);
                    temp.Frame.Feet[foot].PositionLocal = temp.FootAbsolute[foot];
                }

                tempFrames.push_back(temp);
            }

            std::vector<MotionFrame> clipFrames;
            clipFrames.reserve(targetCount);
            for (TempFrame& temp : tempFrames)
            {
                clipFrames.push_back(temp.Frame);
            }

            // Enter/Exit 是转场 one-shot，没有可距离匹配的行进速度：按 1× 播放。
            // 若沿用步幅速度，停止收跑时 bodySpeed→0 会把 Exit 压到 0.2× 并停住。
            const bool sprintTransition{HasTag(clip.Tags, ClipTag::SprintEnter) ||
                                        HasTag(clip.Tags, ClipTag::SprintExit)};
            float authoredSpeed{sprintTransition ? 0.0F : clip.InPlaceSpeedMps};
            if (!extract && !sprintTransition)
            {
                if (!(authoredSpeed > 0.0F))
                {
                    authoredSpeed = MeasureInPlaceSpeed(InSkeleton, clipFrames, targetDelta);
                }
                authoredSpeed = std::max(0.0F, authoredSpeed);
                if (authoredSpeed < InOptions.InPlaceSpeedFloorMps)
                {
                    authoredSpeed = 0.0F;
                }
                const Vec3 direction{Normalize(clip.InPlaceDirection, Vec3{0.0F, 0.0F, 1.0F})};
                const Vec3 facing{Normalize(clip.InPlaceFacing, Vec3{0.0F, 0.0F, 1.0F})};
                const float facingYaw{YawFromDirection(facing)};
                // 原地片段的姿态根骨没有位移，脚特征必须表达为“相对模型原点”的位置。
                // 这里曾把合成 RootDelta 累加到 RootPosition 再拿脚绝对位置去减，结果
                // 每条原地 Walk 的脚特征在循环内被拉出 1.4 m 的斜坡；查询侧没有这个
                // 合成根，脚位置/速度特征从第二帧起就与数据库错位。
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

            ComputeFootPhases(InSkeleton, InOptions, clipFrames, targetDelta);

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
            // 预处理：支撑相速度与接触时长。Demo 只消费这些数值，不再逐帧从姿态反推。
            std::vector<float> contactSpeeds{};
            std::array<bool, MaxFeet> contactActive{};
            std::array<std::uint32_t, MaxFeet> contactRunFrames{};
            std::uint32_t contactRuns{0U};
            double contactSecondsTotal{0.0};
            for (const MotionFrame& frame : clipFrames)
            {
                for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
                {
                    const bool support{frame.Feet[foot].Phase == FootPhase::Support};
                    if (support)
                    {
                        contactSpeeds.push_back(Length(frame.Feet[foot].VelocityLocal));
                        if (!contactActive[foot])
                        {
                            contactActive[foot] = true;
                            contactRunFrames[foot] = 0U;
                        }
                        ++contactRunFrames[foot];
                    }
                    else if (contactActive[foot])
                    {
                        contactActive[foot] = false;
                        contactSecondsTotal +=
                            static_cast<double>(contactRunFrames[foot]) / static_cast<double>(OutDatabase.FrameRate);
                        ++contactRuns;
                    }
                }
            }
            for (std::uint32_t foot{0U}; foot < MaxFeet; ++foot)
            {
                if (contactActive[foot])
                {
                    contactSecondsTotal +=
                        static_cast<double>(contactRunFrames[foot]) / static_cast<double>(OutDatabase.FrameRate);
                    ++contactRuns;
                }
            }
            if (!contactSpeeds.empty())
            {
                const std::size_t middle{contactSpeeds.size() / 2U};
                std::nth_element(contactSpeeds.begin(), contactSpeeds.begin() + middle, contactSpeeds.end());
                info.ContactSpeedMps = contactSpeeds[middle];
                info.ContactImpulsePerKilogram = info.ContactSpeedMps;
            }
            if (contactRuns > 0U)
            {
                info.ContactSeconds = static_cast<float>(contactSecondsTotal / static_cast<double>(contactRuns));
            }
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
            // 单次接触事件：锚点、释放点、时长、速度与单位质量冲量。按脚分别记录，
            // 双支撑不会被平均掉。
            std::array<bool, MaxFeet> eventActive{};
            std::array<std::uint32_t, MaxFeet> eventFirst{};
            std::array<std::uint32_t, MaxFeet> eventFrames{};
            std::array<float, MaxFeet> eventSpeedSum{};
            std::array<Vec3, MaxFeet> eventVelocitySum{};
            std::array<Vec3, MaxFeet> eventAnchor{};
            std::array<Vec3, MaxFeet> eventRelease{};
            std::array<Vec3, MaxFeet> previousContactVelocity{};
            std::array<Vec3, MaxFeet> contactBodyVelocity{};
            std::array<std::uint32_t, MaxFeet> eventSampleStart{};
            const auto finalizeContact = [&](std::uint32_t InFoot) noexcept
            {
                const std::uint32_t total{eventFrames[InFoot]};
                if ((total == 0U) || (eventSampleStart[InFoot] >= OutDatabase.ContactFrames.size()))
                {
                    return;
                }
                const float maxImpulse{9.81F * targetDelta};
                Vec3 totalImpulse{};
                std::uint32_t done{0U};
                for (std::size_t index{eventSampleStart[InFoot]};
                     (index < OutDatabase.ContactFrames.size()) && (done < total); ++index)
                {
                    ContactFrame& sample{OutDatabase.ContactFrames[index]};
                    if (sample.Foot != InFoot)
                    {
                        continue;
                    }
                    ++done;
                    const float length{Length(sample.ImpulsePerKilogramLocal)};
                    if (length > maxImpulse)
                    {
                        sample.ImpulsePerKilogramLocal =
                            sample.ImpulsePerKilogramLocal * (maxImpulse / length);
                    }
                    totalImpulse += sample.ImpulsePerKilogramLocal;
                }
                // 接触内归一化：每帧份额之和为 1，总冲量只在 Kernel 合并一次。
                float weightSum{0.0F};
                done = 0U;
                for (std::size_t index{eventSampleStart[InFoot]};
                     (index < OutDatabase.ContactFrames.size()) && (done < total); ++index)
                {
                    ContactFrame& sample{OutDatabase.ContactFrames[index]};
                    if (sample.Foot != InFoot)
                    {
                        continue;
                    }
                    ++done;
                    sample.WindupScale = static_cast<float>(done) / static_cast<float>(total);
                    weightSum += sample.WindupScale;
                }
                done = 0U;
                for (std::size_t index{eventSampleStart[InFoot]};
                     (index < OutDatabase.ContactFrames.size()) && (done < total); ++index)
                {
                    ContactFrame& sample{OutDatabase.ContactFrames[index]};
                    if (sample.Foot != InFoot)
                    {
                        continue;
                    }
                    ++done;
                    const float weight{sample.WindupScale / std::max(weightSum, 1.0e-6F)};
                    sample.WindupScale = weight;
                    sample.ImpulsePerKilogramLocal = totalImpulse * weight;
                }
            };
            for (std::uint32_t frameIndex{0U}; frameIndex < clipFrames.size(); ++frameIndex)
            {
                const MotionFrame& frame{clipFrames[frameIndex]};
                for (std::uint32_t foot{0U}; foot < frame.FootCount; ++foot)
                {
                    const bool support{frame.Feet[foot].Phase == FootPhase::Support};
                    if (support)
                    {
                        if (!eventActive[foot])
                        {
                            eventActive[foot] = true;
                            eventFirst[foot] = frameIndex;
                            eventFrames[foot] = 0U;
                            eventSpeedSum[foot] = 0.0F;
                            eventVelocitySum[foot] = Vec3{};
                            eventAnchor[foot] = frame.Feet[foot].PositionLocal;
                            previousContactVelocity[foot] = frame.Feet[foot].VelocityLocal;
                            eventSampleStart[foot] = static_cast<std::uint32_t>(OutDatabase.ContactFrames.size());
                        }
                        ++eventFrames[foot];
                        eventSpeedSum[foot] += Length(frame.Feet[foot].VelocityLocal);
                        eventVelocitySum[foot] -= frame.Feet[foot].VelocityLocal;
                        eventRelease[foot] = frame.Feet[foot].PositionLocal;
                        ContactFrame sample{};
                        sample.ClipIndex = contactClipIndex;
                        sample.Foot = foot;
                        sample.Frame = frameIndex;
                        sample.AnchorLocal = eventAnchor[foot];
                        sample.FootVelocityLocal = frame.Feet[foot].VelocityLocal;
                        sample.BodyVelocityLocal =
                            Vec3{-frame.Feet[foot].VelocityLocal.X, -frame.Feet[foot].VelocityLocal.Y,
                                 -frame.Feet[foot].VelocityLocal.Z};
                        // 动画本身的身体速度：RM 用 root 位移；原地片段用
                        // 方向 × authored speed。冲量 = 无滑移目标 - 动画身体速度。
                        Vec3 animatedBodyVelocity{frame.RootDelta.X / targetDelta,
                                                  frame.RootDelta.Y / targetDelta,
                                                  frame.RootDelta.Z / targetDelta};
                        if (Length(animatedBodyVelocity) < 1.0e-4F)
                        {
                            const Vec3 moveDirection{
                                Normalize(clip.InPlaceDirection, Vec3{0.0F, 0.0F, 1.0F})};
                            animatedBodyVelocity = moveDirection * frame.AuthoredSpeedMps;
                        }
                        if (eventFrames[foot] == 1U)
                        {
                            contactBodyVelocity[foot] = animatedBodyVelocity;
                        }
                        sample.ImpulsePerKilogramLocal =
                            sample.BodyVelocityLocal - contactBodyVelocity[foot];
                        // 离线积分：这一帧冲量施加后，身体速度就是无滑移目标；
                        // 下一帧的冲量只补脚速继续变化的部分。
                        contactBodyVelocity[foot] += sample.ImpulsePerKilogramLocal;
                        previousContactVelocity[foot] = frame.Feet[foot].VelocityLocal;
                        OutDatabase.ContactFrames.push_back(sample);
                    }
                    else if (eventActive[foot] && (eventFrames[foot] > 0U))
                    {
                        finalizeContact(foot);
                        ContactEvent event{};
                        event.ClipIndex = contactClipIndex;
                        event.Foot = foot;
                        event.FirstFrame = eventFirst[foot];
                        event.FrameCount = eventFrames[foot];
                        event.AnchorLocal = eventAnchor[foot];
                        event.ReleaseLocal = eventRelease[foot];
                        event.SpeedMps = eventSpeedSum[foot] / static_cast<float>(eventFrames[foot]);
                        event.BodyVelocityLocal =
                            eventVelocitySum[foot] / static_cast<float>(eventFrames[foot]);
                        event.DurationSeconds =
                            static_cast<float>(eventFrames[foot]) / static_cast<float>(OutDatabase.FrameRate);
                        event.ImpulsePerKilogram = event.SpeedMps;
                        OutDatabase.Contacts.push_back(event);
                        eventActive[foot] = false;
                    }
                }
            }
            for (std::uint32_t foot{0U}; foot < MaxFeet; ++foot)
            {
                if (!eventActive[foot] || (eventFrames[foot] == 0U))
                {
                    continue;
                }
                finalizeContact(foot);
                ContactEvent event{};
                event.ClipIndex = contactClipIndex;
                event.Foot = foot;
                event.FirstFrame = eventFirst[foot];
                event.FrameCount = eventFrames[foot];
                event.AnchorLocal = eventAnchor[foot];
                event.ReleaseLocal = eventRelease[foot];
                event.SpeedMps = eventSpeedSum[foot] / static_cast<float>(eventFrames[foot]);
                event.BodyVelocityLocal = eventVelocitySum[foot] / static_cast<float>(eventFrames[foot]);
                event.DurationSeconds =
                    static_cast<float>(eventFrames[foot]) / static_cast<float>(OutDatabase.FrameRate);
                event.ImpulsePerKilogram = event.SpeedMps;
                OutDatabase.Contacts.push_back(event);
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
