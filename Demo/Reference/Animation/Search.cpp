// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-Based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Search.cpp
 * @brief 特征提取、代价函数与确定性 AABB 搜索。
 */

#include <Animation/Search.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace
{
    using namespace Cbl::Anim;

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

    [[nodiscard]] float BodyHeight(const Pose& InPose) noexcept
    {
        if (InPose.Global.empty())
        {
            return 1.8F;
        }
        float lowest{std::numeric_limits<float>::max()};
        float highest{std::numeric_limits<float>::lowest()};
        for (const Transform& transform : InPose.Global)
        {
            lowest = std::min(lowest, transform.Translation.Y);
            highest = std::max(highest, transform.Translation.Y);
        }
        return std::max(0.1F, highest - lowest);
    }

    [[nodiscard]] Vec3 RotateYaw(float InYaw, const Vec3& InValue) noexcept
    {
        return Rotate(FromAxisAngle(UpAxis, InYaw), InValue);
    }

}  // namespace

namespace Cbl::Anim
{
    QueryFeatures MotionSearch::ExtractQueryFeatures(const MotionDatabase& InDatabase,
                                                     const MotionQuery& InQuery,
                                                     const Pose& InPose,
                                                     const PoseHistory& InHistory,
                                                     float InDeltaSeconds) const noexcept
    {
        QueryFeatures features{};
        features.BodyHeight = BodyHeight(InPose);
        features.Valid = InPose.IsValid(InDatabase.SkeletonData.Joints.size());
        if (!features.Valid)
        {
            return features;
        }

        const Vec3 localVelocity{RotateYaw(-InQuery.Yaw, InQuery.Velocity)};
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            Vec2 position{InQuery.Trajectory[sample].Position};
            Vec2 direction{InQuery.Trajectory[sample].Direction};
            if ((LengthSquared(position) <= 1.0e-8F) && (LengthSquared(localVelocity) > 1.0e-8F))
            {
                position = Vec2{localVelocity.X, localVelocity.Z} * InQuery.Trajectory[sample].Time;
            }
            if ((LengthSquared(direction) <= 1.0e-8F) && (LengthSquared(position) > 1.0e-8F))
            {
                direction = Normalize(position);
            }
            features.Values[TrajectoryPositionFeatureOffset + (sample * 2U) + 0U] = position.X;
            features.Values[TrajectoryPositionFeatureOffset + (sample * 2U) + 1U] = position.Y;
            features.Values[TrajectoryDirectionFeatureOffset + (sample * 2U) + 0U] = direction.X;
            features.Values[TrajectoryDirectionFeatureOffset + (sample * 2U) + 1U] = direction.Y;
            features.Values[EnvironmentFeatureOffset + (sample * 3U) + 0U] = position.X;
            features.Values[EnvironmentFeatureOffset + (sample * 3U) + 1U] = position.Y;
            features.Values[EnvironmentFeatureOffset + (sample * 3U) + 2U] = features.BodyHeight;
        }

        const Pose* latest{InHistory.Latest()};
        const Pose* previous{InHistory.AtAge(1U)};
        if (latest == nullptr)
        {
            latest = &InPose;
        }
        if (previous == nullptr)
        {
            previous = latest;
        }
        const float delta{std::max(InDeltaSeconds, 1.0e-5F)};

        for (std::uint32_t footIndex{0U}; (footIndex < 2U) && (footIndex < InDatabase.SkeletonData.Feet.size());
             ++footIndex)
        {
            const FootDefinition& foot{InDatabase.SkeletonData.Feet[footIndex]};
            const Vec3 position{FootReference(*latest, foot)};
            const Vec3 prior{FootReference(*previous, foot)};
            const Vec3 velocity{(position - prior) * (1.0F / delta)};
            const std::uint32_t base{FootFeatureOffset + (footIndex * 6U)};
            features.Values[base + 0U] = position.X;
            features.Values[base + 1U] = position.Y;
            features.Values[base + 2U] = position.Z;
            features.Values[base + 3U] = velocity.X;
            features.Values[base + 4U] = velocity.Y;
            features.Values[base + 5U] = velocity.Z;
        }

        const std::int32_t hip{(InDatabase.SkeletonData.HipJoint >= 0) ? InDatabase.SkeletonData.HipJoint
                                                                       : InDatabase.SkeletonData.SimulatedBone};
        if (hip >= 0)
        {
            const Vec3 position{latest->JointPosition(hip)};
            const Vec3 prior{previous->JointPosition(hip)};
            const Vec3 velocity{(position - prior) * (1.0F / delta)};
            features.Values[HipFeatureOffset + 0U] = velocity.X;
            features.Values[HipFeatureOffset + 1U] = velocity.Y;
            features.Values[HipFeatureOffset + 2U] = velocity.Z;
        }
        return features;
    }

    MotionSearch::FeatureScales MotionSearch::FeatureScales::Build(const MotionDatabase& InDatabase,
                                                                   const SearchConfig& InConfig) noexcept
    {
        FeatureScales scales{};
        for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
        {
            const float weight{InConfig.Weights.Weight[feature]};
            scales.Weight[feature] = weight;
            scales.StdDev[feature] = std::max(FeatureStdDevFloor(feature), InDatabase.Normalization.StdDev[feature]);
            if (weight > 0.0F)
            {
                scales.Active[scales.ActiveCount] = feature;
                ++scales.ActiveCount;
            }
        }
        return scales;
    }

    MotionSearch::CandidateContext MotionSearch::MakeCandidateContext(const MotionDatabase& InDatabase,
                                                                      std::uint32_t InCurrentFrame) noexcept
    {
        CandidateContext context{};
        context.CurrentFrame = InCurrentFrame;
        const MotionFrame* current{InDatabase.GetFrame(InCurrentFrame)};
        if (current == nullptr)
        {
            context.CurrentClip = static_cast<std::uint32_t>(InDatabase.Clips.size());
            return context;
        }
        context.CurrentClip = current->ClipIndex;
        context.CurrentClipFrameCount =
            (current->ClipIndex < InDatabase.Clips.size()) ? InDatabase.Clips[current->ClipIndex].FrameCount : 0U;
        return context;
    }

    float MotionSearch::ComputeCost(const MotionDatabase& InDatabase,
                                    const MotionQuery& InQuery,
                                    const QueryFeatures& InQueryFeatures,
                                    std::uint32_t InFrame,
                                    const SearchConfig& InConfig) const noexcept
    {
        return ComputeCostWithScales(
            InDatabase, InQuery, InQueryFeatures, InFrame, InConfig, FeatureScales::Build(InDatabase, InConfig));
    }

    float MotionSearch::ComputeCostWithScales(const MotionDatabase& InDatabase,
                                              const MotionQuery& InQuery,
                                              const QueryFeatures& InQueryFeatures,
                                              std::uint32_t InFrame,
                                              const SearchConfig& InConfig,
                                              const FeatureScales& InScales) const noexcept
    {
        const MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return std::numeric_limits<float>::infinity();
        }

        float cost{0.0F};
        for (std::uint32_t index{0U}; index < InScales.ActiveCount; ++index)
        {
            const std::uint32_t feature{InScales.Active[index]};
            const float difference{(InQueryFeatures.Values[feature] - frame->Features[feature]) /
                                   InScales.StdDev[feature]};
            cost += InScales.Weight[feature] * difference * difference;
        }
        // 显式方向项：脚位置/相位在方向切换瞬间会“自洽”地支持当前片段，
        // 仅靠它们无法从 Fwd_L 切到纯 L。用根位移方向与查询移动方向的夹角
        // 提供持续的方向意图，避免八向 Walk 退化成 Fwd/Fwd_L/Fwd_R。
        if (InConfig.DirectionWeight > 0.0F)
        {
            const Vec2 trajectoryDirection{InQuery.Trajectory[TrajectorySampleCount - 1U].Position};
            const float querySpeed{Length(trajectoryDirection)};
            const float candidateSpeed{Length(Vec2{frame->RootDelta.X, frame->RootDelta.Z})};
            if ((querySpeed > 0.10F) && (candidateSpeed > 1.0e-5F))
            {
                const Vec2 queryDirection{Normalize(trajectoryDirection)};
                const Vec2 candidateDirection{Normalize(Vec2{frame->RootDelta.X, frame->RootDelta.Z})};
                const float alignment{(queryDirection.X * candidateDirection.X) +
                                      (queryDirection.Y * candidateDirection.Y)};
                cost += InConfig.DirectionWeight * (1.0F - alignment);
            }
        }
        cost += ComputeEnvironmentCost(InDatabase, InQuery, InQueryFeatures, InFrame, InConfig);
        cost += ComputeLongHorizonCost(InDatabase, InQuery, InQueryFeatures, InFrame, InConfig);

        // 转身候选：正 yaw 绕 +Y 把 +Z 转向 +X（右转）。没有 yaw rate 时给 idle 惩罚；
        // 有转向需求时匹配方向的 turn 片段获得负偏置，反向片段受罚。
        const bool turnLeft{HasTag(frame->Tags, ClipTag::TurnLeft)};
        const bool turnRight{HasTag(frame->Tags, ClipTag::TurnRight)};
        const float yawRate{InQuery.YawRate};
        if (turnLeft || turnRight)
        {
            if (std::fabs(yawRate) < 0.20F)
            {
                cost += InConfig.TurnIdlePenalty;
            }
            else if (((yawRate > 0.0F) && turnRight) || ((yawRate < 0.0F) && turnLeft))
            {
                cost -= InConfig.TurnMatchBonus;
            }
            else
            {
                cost += InConfig.TurnMismatchPenalty;
            }
        }
        else if (std::fabs(yawRate) > 0.60F)
        {
            cost += InConfig.TurnMismatchPenalty;
        }
        return std::isfinite(cost) ? cost : std::numeric_limits<float>::infinity();
    }

    float MotionSearch::ComputeBoxLowerBound(const MotionDatabase& InDatabase,
                                             const QueryFeatures& InQueryFeatures,
                                             const FeatureBox& InBox,
                                             const SearchConfig& InConfig) const noexcept
    {
        return ComputeBoxLowerBoundWithScales(InQueryFeatures, InBox, FeatureScales::Build(InDatabase, InConfig));
    }

    float MotionSearch::ComputeBoxLowerBoundWithScales(const QueryFeatures& InQueryFeatures,
                                                       const FeatureBox& InBox,
                                                       const FeatureScales& InScales) const noexcept
    {
        float cost{0.0F};
        for (std::uint32_t index{0U}; index < InScales.ActiveCount; ++index)
        {
            const std::uint32_t feature{InScales.Active[index]};
            const float value{InQueryFeatures.Values[feature]};
            float difference{0.0F};
            if (value < InBox.Min[feature])
            {
                difference = (InBox.Min[feature] - value) / InScales.StdDev[feature];
            }
            else if (value > InBox.Max[feature])
            {
                difference = (value - InBox.Max[feature]) / InScales.StdDev[feature];
            }
            cost += InScales.Weight[feature] * difference * difference;
        }
        return cost;
    }

    bool MotionSearch::IsCandidateAllowed(const MotionDatabase& InDatabase,
                                          std::uint32_t InFrame,
                                          const CandidateContext& InContext,
                                          const SearchConfig& InConfig) const noexcept
    {
        if (InFrame >= InDatabase.Frames.size())
        {
            return false;
        }
        const MotionFrame& frame{InDatabase.Frames[InFrame]};
        if ((InConfig.ForcedClip != 0xFFFFFFFFU) && (frame.ClipIndex != InConfig.ForcedClip))
        {
            return false;
        }
        if ((InConfig.RequiredTags != 0U) && ((frame.Tags & InConfig.RequiredTags) != InConfig.RequiredTags))
        {
            return false;
        }
        if ((InConfig.ExcludedTags != 0U) && ((frame.Tags & InConfig.ExcludedTags) != 0U))
        {
            return false;
        }
        if (frame.FrameIndex > InConfig.MaxFrameOffset)
        {
            return false;
        }

        if (InContext.CurrentClip == frame.ClipIndex)
        {
            // 只排除片段末尾，避免把 one-shot 的最后一帧当成稳定循环。
            // 之前还排除了当前帧前后 N 帧，结果当前帧永远不是候选，搜索只能
            // 跳到同片段的远处相位；每 0.16 s 重启一次过渡，脚锁和姿态都在抖。
            if ((frame.FrameIndex + InConfig.IgnoreEndFrames) >= InContext.CurrentClipFrameCount)
            {
                return false;
            }
        }
        return true;
    }

    float MotionSearch::ComputeEnvironmentCost(const MotionDatabase& InDatabase,
                                               const MotionQuery& InQuery,
                                               const QueryFeatures& InQueryFeatures,
                                               std::uint32_t InFrame,
                                               const SearchConfig& InConfig) const noexcept
    {
        (void)InDatabase;
        (void)InQueryFeatures;
        if (!InConfig.EnableEnvironment || (InQuery.EnvironmentCount == 0U) || !(InConfig.EnvironmentWeight > 0.0F))
        {
            return 0.0F;
        }
        const MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return 0.0F;
        }

        float penalty{0.0F};
        for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
        {
            const Vec3 local{frame->Features[TrajectoryPositionFeatureOffset + (sample * 2U)],
                             0.0F,
                             frame->Features[TrajectoryPositionFeatureOffset + (sample * 2U) + 1U]};
            const Vec3 world{InQuery.Position + RotateYaw(InQuery.Yaw, local)};
            const float top{InQuery.Position.Y + frame->BodyHeight};
            const float bottom{InQuery.Position.Y};
            for (std::uint32_t proxyIndex{0U}; proxyIndex < InQuery.EnvironmentCount; ++proxyIndex)
            {
                const EnvironmentProxy& proxy{InQuery.Environment[proxyIndex]};
                const float radiusX{std::max(0.05F, proxy.Radii.X)};
                const float radiusZ{std::max(0.05F, proxy.Radii.Y)};
                const float dx{(world.X - proxy.Center.X) / radiusX};
                const float dz{(world.Z - proxy.Center.Z) / radiusZ};
                const float normalizedDistance{std::sqrt((dx * dx) + (dz * dz))};
                if (normalizedDistance < 2.0F)
                {
                    const float proximity{2.0F - normalizedDistance};
                    const float sampleWeight{(sample + 1U == TrajectorySampleCount) ? 1.5F : 1.0F};
                    penalty += sampleWeight * proximity * proximity * InConfig.EnvironmentWeight;
                }
                if ((proxy.HeightMax > proxy.HeightMin) && (bottom < proxy.HeightMax) && (top > proxy.HeightMin))
                {
                    const float overlap{std::min(top, proxy.HeightMax) - std::max(bottom, proxy.HeightMin)};
                    if (overlap > 0.0F)
                    {
                        penalty += 4.0F * overlap * InConfig.EnvironmentWeight;
                    }
                }
            }
        }
        return penalty;
    }

    float MotionSearch::ComputeLongHorizonCost(const MotionDatabase& InDatabase,
                                               const MotionQuery& InQuery,
                                               const QueryFeatures& InQueryFeatures,
                                               std::uint32_t InFrame,
                                               const SearchConfig& InConfig) const noexcept
    {
        (void)InQuery;
        if (!InConfig.LongHorizon)
        {
            return 0.0F;
        }
        const MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return 0.0F;
        }

        // 有界长时程：用查询最后两段的外推速度继续推 T + k·ΔT，再沿候选片段累计
        // root delta，比较同一局部坐标系下的未来轨迹。采样时刻与间隔来自数据库，
        // 不再硬编码 0.8/1.0/1.2 s——轨迹段数或时长改动时这里自动跟随。
        // 这不是完整递归 beam，但它使用候选未来帧而不是只比较当前方向。
        const std::uint32_t lastIndex{TrajectorySampleCount - 1U};
        const std::uint32_t previousIndex{TrajectorySampleCount - 2U};
        const Vec2 queryLast{InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (lastIndex * 2U)],
                             InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (lastIndex * 2U) + 1U]};
        const Vec2 queryPrevious{InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (previousIndex * 2U)],
                                 InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (previousIndex * 2U) + 1U]};
        const Vec2 step{queryLast - queryPrevious};
        const float sampleInterval{
            std::max(1.0e-3F, InDatabase.TrajectoryTimes[lastIndex] - InDatabase.TrajectoryTimes[previousIndex])};
        const ClipInfo& clip{InDatabase.Clips[frame->ClipIndex]};
        const float frameYaw{YawFromDirection(Rotate(frame->RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
        const std::uint32_t depth{std::min(std::max(1U, InConfig.LongHorizonDepth), 6U)};
        // 各 horizon 的步数是对应时刻的帧数；窗口和按前缀和取，累加顺序与逐帧相同。
        std::array<std::uint32_t, 6U> horizonSteps{};
        for (std::uint32_t horizon{0U}; horizon < depth; ++horizon)
        {
            const float time{InDatabase.TrajectoryTimes[lastIndex] +
                             (sampleInterval * static_cast<float>(horizon + 1U))};
            horizonSteps[horizon] = static_cast<std::uint32_t>(std::max(1.0F, std::round(time * InDatabase.FrameRate)));
        }
        const float stdX{std::max(FeatureStdDevFloor(TrajectoryPositionFeatureOffset),
                                  InDatabase.Normalization.StdDev[TrajectoryPositionFeatureOffset])};
        const float stdZ{std::max(FeatureStdDevFloor(TrajectoryPositionFeatureOffset + 1U),
                                  InDatabase.Normalization.StdDev[TrajectoryPositionFeatureOffset + 1U])};
        const Quat inverseYaw{FromAxisAngle(UpAxis, -frameYaw)};
        // 前缀和解出窗口和：长时程在每次搜索里对每个候选帧都要三个 horizon 的
        // root 累计（默认最大 1.8 s ≈ 108 帧），逐帧累加会成为搜索的第一热点。
        const std::size_t clipIndex{frame->ClipIndex};
        const bool prefixUsable{
            (clipIndex < InDatabase.Clips.size()) &&
            (InDatabase.RootDeltaPrefix.size() >= (InDatabase.Frames.size() + InDatabase.Clips.size()))};
        const std::size_t prefixBase{clipIndex + static_cast<std::size_t>(clip.FirstFrame)};
        const auto windowSum = [&](std::uint32_t InSteps) noexcept -> Vec3
        {
            if (!prefixUsable || (InSteps == 0U))
            {
                return Vec3{};
            }
            const std::size_t count{clip.FrameCount};
            // local 是片段内下标，必须落在 [0, count-1]：钳到 count 会让 start 变成 count+1，
            // 非循环分支随即读 RootDeltaPrefix[prefixBase + count + 1]——前缀块只有 count+1 格。
            const std::size_t local{((count == 0U) || (static_cast<std::size_t>(InFrame) < clip.FirstFrame))
                                        ? 0U
                                        : std::min(static_cast<std::size_t>(InFrame) - clip.FirstFrame, count - 1U)};
            const std::size_t start{local + 1U};
            if (!clip.Looping)
            {
                const std::size_t remaining{count - std::min(start, count)};
                const std::size_t taken{std::min<std::size_t>(InSteps, remaining)};
                Vec3 sum{InDatabase.RootDeltaPrefix[prefixBase + start + taken] -
                         InDatabase.RootDeltaPrefix[prefixBase + std::min(start, count)]};
                if (taken < InSteps)
                {
                    sum += InDatabase.Frames[static_cast<std::size_t>(clip.FirstFrame) + count - 1U].RootDelta *
                           static_cast<float>(InSteps - taken);
                }
                return sum;
            }
            if (start >= count)
            {
                return InDatabase.RootDeltaPrefix[prefixBase + count] * static_cast<float>(InSteps);
            }
            const std::size_t firstRun{count - start};
            if (InSteps <= firstRun)
            {
                return InDatabase.RootDeltaPrefix[prefixBase + start + InSteps] -
                       InDatabase.RootDeltaPrefix[prefixBase + start];
            }
            Vec3 sum{InDatabase.RootDeltaPrefix[prefixBase + count] - InDatabase.RootDeltaPrefix[prefixBase + start]};
            const std::size_t remaining{InSteps - firstRun};
            const std::size_t laps{remaining / count};
            const std::size_t tail{remaining % count};
            if (laps > 0U)
            {
                sum += InDatabase.RootDeltaPrefix[prefixBase + count] * static_cast<float>(laps);
            }
            if (tail > 0U)
            {
                sum += InDatabase.RootDeltaPrefix[prefixBase + tail];
            }
            return sum;
        };
        float cost{0.0F};
        for (std::uint32_t horizon{0U}; horizon < depth; ++horizon)
        {
            const Vec3 local{Rotate(inverseYaw, windowSum(horizonSteps[horizon]))};
            const float expectedX{queryLast.X + (step.X * static_cast<float>(horizon + 1U))};
            const float expectedZ{queryLast.Y + (step.Y * static_cast<float>(horizon + 1U))};
            const float dx{(local.X - expectedX) / stdX};
            const float dz{(local.Z - expectedZ) / stdZ};
            cost += (dx * dx) + (dz * dz);
        }
        return cost * InConfig.LongHorizonDiscount;
    }

    SearchResult MotionSearch::Search(const MotionDatabase& InDatabase,
                                      const MotionQuery& InQuery,
                                      const QueryFeatures& InQueryFeatures,
                                      std::uint32_t InCurrentFrame,
                                      const SearchConfig& InConfig) const noexcept
    {
        SearchResult result{};
        result.BestFrame = InCurrentFrame;
        result.PreviousFrame = InCurrentFrame;
        // 权重/标准差与当前帧上下文在一次 Search 内不变：只建一次，逐帧复用。
        const FeatureScales scales{FeatureScales::Build(InDatabase, InConfig)};
        const CandidateContext context{MakeCandidateContext(InDatabase, InCurrentFrame)};
        // 负偏置（TurnMatchBonus）让盒下界不再是真下界；剪枝前把这段余量补回去，
        // 否则转向候选所在的整块可能被误剪，RequiredTags 搜索会拿不到候选。
        const float pruneSlack{std::max(0.0F, InConfig.TurnMatchBonus)};
        const float currentCost{
            ComputeCostWithScales(InDatabase, InQuery, InQueryFeatures, InCurrentFrame, InConfig, scales)};
        result.CurrentCost = std::isfinite(currentCost) ? currentCost : std::numeric_limits<float>::infinity();
        result.BestCost = (InConfig.RequiredTags != 0U) ? std::numeric_limits<float>::infinity() : result.CurrentCost;
        result.RunnerUpCost = std::numeric_limits<float>::infinity();

        if (!InQueryFeatures.Valid || (InDatabase.FrameCount() == 0U))
        {
            result.NoCandidate = true;
            return result;
        }

        float bestCost{std::numeric_limits<float>::infinity()};
        float runnerUp{std::numeric_limits<float>::infinity()};
        std::uint32_t bestFrame{InCurrentFrame};
        std::uint32_t evaluated{0U};
        std::uint32_t pruned{0U};

        constexpr std::size_t MaxBeam{8U};
        const std::uint32_t beamLimit{
            std::min<std::uint32_t>(std::max<std::uint32_t>(1U, InConfig.LongHorizonBeam), MaxBeam)};
        std::array<std::uint32_t, MaxBeam> beamFrames{};
        std::array<float, MaxBeam> beamCosts{};
        std::uint32_t beamCount{0U};

        const auto consider = [&](std::uint32_t InFrame) noexcept
        {
            // 当前帧在普通搜索里始终保留（避免“当前姿势永远不是候选”）；
            // 但带 RequiredTags 的强制搜索不能保留不满足标签的当前帧，否则
            // 转向/one-shot 请求会被当前 Walk 帧挡住，forced 也切不出去。
            const bool currentExcluded{(InFrame == InCurrentFrame) &&
                                       ((InDatabase.Frames[InFrame].Tags & InConfig.ExcludedTags) != 0U)};
            const bool currentForced{(InConfig.ForcedClip == 0xFFFFFFFFU) ||
                                     ((InCurrentFrame < InDatabase.Frames.size()) &&
                                      (InDatabase.Frames[InCurrentFrame].ClipIndex == InConfig.ForcedClip))};
            const bool keepCurrent{(InFrame == InCurrentFrame) && (InConfig.RequiredTags == 0U) && !currentExcluded &&
                                   currentForced};
            if (!keepCurrent && !IsCandidateAllowed(InDatabase, InFrame, context, InConfig))
            {
                return;
            }
            ++evaluated;
            float cost{ComputeCostWithScales(InDatabase, InQuery, InQueryFeatures, InFrame, InConfig, scales)};
            if (InConfig.FrameContinuityWeight > 0.0F)
            {
                // 当前帧来自调用方，可能已经被替换成越界值：其它路径都用 GetFrame 容忍它，
                // 这里也不能直接下标。
                const MotionFrame* current{InDatabase.GetFrame(InCurrentFrame)};
                const MotionFrame& candidate{InDatabase.Frames[InFrame]};
                if ((current != nullptr) && (current->ClipIndex == candidate.ClipIndex))
                {
                    const std::uint32_t distance{(candidate.FrameIndex > current->FrameIndex)
                                                     ? (candidate.FrameIndex - current->FrameIndex)
                                                     : (current->FrameIndex - candidate.FrameIndex)};
                    cost += InConfig.FrameContinuityWeight * static_cast<float>(distance);
                }
            }
            if (cost < bestCost - 1.0e-6F)
            {
                runnerUp = bestCost;
                bestCost = cost;
                bestFrame = InFrame;
            }
            else if (cost < runnerUp)
            {
                runnerUp = cost;
            }

            if (InConfig.LongHorizon && std::isfinite(cost))
            {
                bool duplicate{false};
                for (std::uint32_t index{0U}; index < beamCount; ++index)
                {
                    duplicate = duplicate || (beamFrames[index] == InFrame);
                }
                if (!duplicate)
                {
                    std::uint32_t position{beamCount};
                    while ((position > 0U) && (cost < beamCosts[position - 1U]))
                    {
                        --position;
                    }
                    if (position < beamLimit)
                    {
                        const std::uint32_t last{std::min(beamCount, beamLimit - 1U)};
                        for (std::uint32_t index{last}; index > position; --index)
                        {
                            beamFrames[index] = beamFrames[index - 1U];
                            beamCosts[index] = beamCosts[index - 1U];
                        }
                        beamFrames[position] = InFrame;
                        beamCosts[position] = cost;
                        beamCount = std::min(beamCount + 1U, beamLimit);
                    }
                }
            }
        };

        if ((InConfig.Mode == SearchMode::BruteForce) || InDatabase.Boxes64.empty() || InDatabase.Boxes16.empty())
        {
            for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
            {
                consider(frame);
            }
        }
        else
        {
            // 16 帧盒与 64 帧盒都从帧 0 起按固定块长切分，因此大盒覆盖的小盒是一个
            // 连续下标区间：直接算区间，不再对大盒逐个线性扫全部小盒（旧写法是
            // O(n64 x n16) 的包含性检查，真实数据库下每次搜索上万次空转）。
            constexpr std::uint32_t SmallBoxFrames{16U};
            for (const FeatureBox& box64 : InDatabase.Boxes64)
            {
                const float lower64{ComputeBoxLowerBoundWithScales(InQueryFeatures, box64, scales) - pruneSlack};
                if (std::isfinite(bestCost) && (lower64 > bestCost))
                {
                    ++pruned;
                    continue;
                }
                const std::uint32_t firstSmall{box64.FirstFrame / SmallBoxFrames};
                const std::uint32_t lastSmall{std::min(box64.LastFrame / SmallBoxFrames,
                                                       static_cast<std::uint32_t>(InDatabase.Boxes16.size() - 1U))};
                for (std::uint32_t small{firstSmall}; small <= lastSmall; ++small)
                {
                    const FeatureBox& box16{InDatabase.Boxes16[small]};
                    const float lower16{ComputeBoxLowerBoundWithScales(InQueryFeatures, box16, scales) - pruneSlack};
                    if (std::isfinite(bestCost) && (lower16 > bestCost))
                    {
                        ++pruned;
                        continue;
                    }
                    for (std::uint32_t frame{box16.FirstFrame}; frame <= box16.LastFrame; ++frame)
                    {
                        consider(frame);
                    }
                }
            }
        }

        if (InConfig.LongHorizon && (beamCount > 0U) && std::isfinite(bestCost))
        {
            // 递归 beam 的前瞻 rollout：每个 top-K 候选沿未来查询做若干段贪心搜索，
            // 用折扣未来代价选出当前应提交的候选。未来查询的轨迹按当前查询最后一段外推。
            const std::uint32_t depth{
                std::min<std::uint32_t>(std::max<std::uint32_t>(1U, InConfig.LongHorizonDepth), 6U)};
            const std::uint32_t lastIndex{TrajectorySampleCount - 1U};
            const std::uint32_t previousIndex{TrajectorySampleCount - 2U};
            const Vec2 queryLast{InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (lastIndex * 2U)],
                                 InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (lastIndex * 2U) + 1U]};
            const Vec2 step{
                queryLast.X - InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (previousIndex * 2U)],
                queryLast.Y - InQueryFeatures.Values[TrajectoryPositionFeatureOffset + (previousIndex * 2U) + 1U]};
            const float sampleInterval{
                std::max(1.0e-3F, InDatabase.TrajectoryTimes[lastIndex] - InDatabase.TrajectoryTimes[previousIndex])};
            const Vec2 direction{Normalize(step)};
            const auto makeFuture = [&](std::uint32_t InHorizon, QueryFeatures& OutFeatures, MotionQuery& OutQuery)
            {
                OutFeatures = InQueryFeatures;
                OutQuery = InQuery;
                for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
                {
                    const float advance{static_cast<float>(InHorizon + 1U + sample)};
                    const Vec2 position{queryLast.X + (step.X * advance), queryLast.Y + (step.Y * advance)};
                    OutFeatures.Values[TrajectoryPositionFeatureOffset + (sample * 2U) + 0U] = position.X;
                    OutFeatures.Values[TrajectoryPositionFeatureOffset + (sample * 2U) + 1U] = position.Y;
                    OutFeatures.Values[TrajectoryDirectionFeatureOffset + (sample * 2U) + 0U] = direction.X;
                    OutFeatures.Values[TrajectoryDirectionFeatureOffset + (sample * 2U) + 1U] = direction.Y;
                    OutFeatures.Values[EnvironmentFeatureOffset + (sample * 3U) + 0U] = position.X;
                    OutFeatures.Values[EnvironmentFeatureOffset + (sample * 3U) + 1U] = position.Y;
                    OutFeatures.Values[EnvironmentFeatureOffset + (sample * 3U) + 2U] = InQueryFeatures.BodyHeight;
                    OutQuery.Trajectory[sample].Position = position;
                    OutQuery.Trajectory[sample].Direction = direction;
                }
                OutQuery.Position = InQuery.Position + RotateYaw(InQuery.Yaw, Vec3{queryLast.X, 0.0F, queryLast.Y});
                OutQuery.Velocity = Vec3{step.X / sampleInterval, 0.0F, step.Y / sampleInterval};
                OutQuery.Tick += static_cast<std::uint64_t>(InHorizon + 1U) * 12U;
            };

            SearchConfig rolloutConfig{InConfig};
            rolloutConfig.LongHorizon = false;
            rolloutConfig.RequiredTags = 0U;
            const FeatureScales rolloutScales{FeatureScales::Build(InDatabase, rolloutConfig)};
            // 前向 rollout 的每一步都是一次“用未来查询做完整搜索”。旧实现直接对全部帧
            // 暴力求最小，代价是 beam x depth x N 次全代价计算（8x3x3815 ≈ 9.2 万次/搜索，
            // 实测把单次搜索推到 1.4 ms）。这里复用同一套 AABB 遍历与下界剪枝：
            // 剪掉的块一定严格劣于当前最优，取值与 tie-break 结果不变。
            const bool rolloutUseBoxes{(InConfig.Mode != SearchMode::BruteForce) && !InDatabase.Boxes64.empty() &&
                                       !InDatabase.Boxes16.empty()};
            constexpr std::uint32_t SmallBoxFrames{16U};
            const auto rolloutBest = [&](const MotionQuery& InFutureQuery,
                                         const QueryFeatures& InFutureFeatures,
                                         std::uint32_t InRolloutFrame) noexcept
            {
                const CandidateContext rolloutContext{MakeCandidateContext(InDatabase, InRolloutFrame)};
                float bestFutureCost{std::numeric_limits<float>::infinity()};
                std::uint32_t bestFutureFrame{InRolloutFrame};
                const auto considerFuture = [&](std::uint32_t InFrame) noexcept
                {
                    if (!IsCandidateAllowed(InDatabase, InFrame, rolloutContext, rolloutConfig))
                    {
                        return;
                    }
                    const float cost{ComputeCostWithScales(
                        InDatabase, InFutureQuery, InFutureFeatures, InFrame, rolloutConfig, rolloutScales)};
                    if (cost < bestFutureCost)
                    {
                        bestFutureCost = cost;
                        bestFutureFrame = InFrame;
                    }
                };
                if (!rolloutUseBoxes)
                {
                    for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
                    {
                        considerFuture(frame);
                    }
                }
                else
                {
                    for (const FeatureBox& box64 : InDatabase.Boxes64)
                    {
                        const float lower64{ComputeBoxLowerBoundWithScales(InFutureFeatures, box64, rolloutScales) -
                                            std::max(0.0F, rolloutConfig.TurnMatchBonus)};
                        if (std::isfinite(bestFutureCost) && (lower64 > bestFutureCost))
                        {
                            continue;
                        }
                        const std::uint32_t firstSmall{box64.FirstFrame / SmallBoxFrames};
                        const std::uint32_t lastSmall{
                            std::min(box64.LastFrame / SmallBoxFrames,
                                     static_cast<std::uint32_t>(InDatabase.Boxes16.size() - 1U))};
                        for (std::uint32_t small{firstSmall}; small <= lastSmall; ++small)
                        {
                            const FeatureBox& box16{InDatabase.Boxes16[small]};
                            const float lower16{ComputeBoxLowerBoundWithScales(InFutureFeatures, box16, rolloutScales) -
                                                std::max(0.0F, rolloutConfig.TurnMatchBonus)};
                            if (std::isfinite(bestFutureCost) && (lower16 > bestFutureCost))
                            {
                                continue;
                            }
                            for (std::uint32_t frame{box16.FirstFrame}; frame <= box16.LastFrame; ++frame)
                            {
                                considerFuture(frame);
                            }
                        }
                    }
                }
                return std::pair<std::uint32_t, float>{bestFutureFrame, bestFutureCost};
            };

            // 前瞻步骤的结果只取决于 (horizon, 当前帧所属片段)：候选过滤只看“当前片段”
            // 与“当前片段帧数”，不看当前帧本身。beam 内多个候选常常落在同一片段，
            // 因此同一 horizon 下可直接复用，实测把 24 次遍历压到个位数。
            struct RolloutMemo
            {
                std::uint32_t Horizon{0U};
                std::uint32_t Clip{0U};
                std::uint32_t Frame{0U};
                float Cost{0.0F};
            };
            constexpr std::uint32_t MaxRolloutMemo{8U * 6U + 8U};
            std::array<RolloutMemo, MaxRolloutMemo> memo{};
            std::uint32_t memoCount{0U};
            const auto clipOf = [&InDatabase](std::uint32_t InFrame) noexcept
            {
                return (InFrame < InDatabase.Frames.size()) ? InDatabase.Frames[InFrame].ClipIndex
                                                            : static_cast<std::uint32_t>(InDatabase.Clips.size());
            };

            std::uint32_t planFrame{bestFrame};
            float planBaseCost{bestCost};
            float planTotal{std::numeric_limits<float>::infinity()};
            for (std::uint32_t candidateIndex{0U}; candidateIndex < beamCount; ++candidateIndex)
            {
                std::uint32_t rolloutFrame{beamFrames[candidateIndex]};
                float total{beamCosts[candidateIndex]};
                float discount{InConfig.LongHorizonDiscount};
                for (std::uint32_t horizon{0U}; horizon < depth; ++horizon)
                {
                    QueryFeatures futureFeatures{};
                    MotionQuery futureQuery{};
                    makeFuture(horizon, futureFeatures, futureQuery);
                    const std::uint32_t rolloutClip{clipOf(rolloutFrame)};
                    std::uint32_t futureFrame{0U};
                    float futureCost{std::numeric_limits<float>::infinity()};
                    bool cached{false};
                    for (std::uint32_t index{0U}; index < memoCount; ++index)
                    {
                        if ((memo[index].Horizon == horizon) && (memo[index].Clip == rolloutClip))
                        {
                            futureFrame = memo[index].Frame;
                            futureCost = memo[index].Cost;
                            cached = true;
                            break;
                        }
                    }
                    if (!cached)
                    {
                        const auto [bestFutureFrame,
                                    bestFutureCost]{rolloutBest(futureQuery, futureFeatures, rolloutFrame)};
                        futureFrame = bestFutureFrame;
                        futureCost = bestFutureCost;
                        if (memoCount < MaxRolloutMemo)
                        {
                            memo[memoCount] = RolloutMemo{horizon, rolloutClip, futureFrame, futureCost};
                            ++memoCount;
                        }
                    }
                    if (!std::isfinite(futureCost))
                    {
                        break;
                    }
                    total += discount * futureCost;
                    discount *= InConfig.LongHorizonDiscount;
                    rolloutFrame = futureFrame;
                }
                if (total < planTotal)
                {
                    planTotal = total;
                    planFrame = beamFrames[candidateIndex];
                    planBaseCost = beamCosts[candidateIndex];
                }
            }
            bestFrame = planFrame;
            bestCost = planBaseCost;
        }

        result.EvaluatedFrames = evaluated;
        result.PrunedBlocks = pruned;
        result.RunnerUpCost = runnerUp;
        if (!std::isfinite(bestCost))
        {
            result.NoCandidate = true;
            result.BestFrame = InCurrentFrame;
            result.BestCost = result.CurrentCost;
            return result;
        }

        const bool hasCurrent{std::isfinite(result.CurrentCost)};
        const bool switchAllowed{InConfig.ForceSwitch || !hasCurrent ||
                                 (bestCost < (result.CurrentCost * InConfig.ImprovementThreshold))};
        bool forced{InConfig.RequiredTags != 0U};
        if (forced && InConfig.ForceSwitchWhenTagsMissing)
        {
            // 当前片段已经满足 RequiredTags（例如已经是 Walk）时不再强制换片段，
            // 让 ImprovementThreshold/ForceSwitch 决定，避免 10 Hz 搜索重开过渡。
            const MotionFrame* current{InDatabase.GetFrame(InCurrentFrame)};
            forced = (current == nullptr) || ((current->Tags & InConfig.RequiredTags) != InConfig.RequiredTags);
        }
        result.Switched = (bestFrame != InCurrentFrame) && (forced || switchAllowed);
        if (result.Switched && !forced)
        {
            const MotionFrame* current{InDatabase.GetFrame(InCurrentFrame)};
            const MotionFrame* best{InDatabase.GetFrame(bestFrame)};
            if ((current != nullptr) && (best != nullptr) && (current->ClipIndex == best->ClipIndex))
            {
                const std::uint32_t distance{(best->FrameIndex > current->FrameIndex)
                                                 ? (best->FrameIndex - current->FrameIndex)
                                                 : (current->FrameIndex - best->FrameIndex)};
                // 与 O3DE 的 sameLocation 同理：同一片段、相距不到 ~0.2 s 时不值得
                // 重启过渡；让播放自然走到目标帧即可。
                if (distance <= InConfig.IgnoreSurroundingFrames)
                {
                    result.Switched = false;
                }
            }
        }
        if (result.Switched)
        {
            result.BestFrame = bestFrame;
            result.BestCost = bestCost;
        }
        else
        {
            result.BestFrame = InCurrentFrame;
            result.BestCost = result.CurrentCost;
            result.Switched = false;
        }
        return result;
    }
}  // namespace Cbl::Anim
