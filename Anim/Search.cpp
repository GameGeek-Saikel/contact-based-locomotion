// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-Based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Search.cpp
 * @brief 特征提取、代价函数与确定性 AABB 搜索。
 */

#include <Anim/Search.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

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

    [[nodiscard]] Vec2 DirectionFrom(const Vec3& InValue) noexcept
    {
        const Vec2 direction{Normalize(Vec2{InValue.X, InValue.Z})};
        return direction;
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
            features.Values[(sample * 2U) + 0U] = position.X;
            features.Values[(sample * 2U) + 1U] = position.Y;
            features.Values[6U + (sample * 2U) + 0U] = direction.X;
            features.Values[6U + (sample * 2U) + 1U] = direction.Y;
            features.Values[27U + (sample * 3U) + 0U] = position.X;
            features.Values[27U + (sample * 3U) + 1U] = position.Y;
            features.Values[27U + (sample * 3U) + 2U] = features.BodyHeight;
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
            const std::uint32_t base{12U + (footIndex * 6U)};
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
            features.Values[24U] = velocity.X;
            features.Values[25U] = velocity.Y;
            features.Values[26U] = velocity.Z;
        }
        return features;
    }

    float MotionSearch::ComputeCost(const MotionDatabase& InDatabase,
                                    const MotionQuery& InQuery,
                                    const QueryFeatures& InQueryFeatures,
                                    std::uint32_t InFrame,
                                    const SearchConfig& InConfig) const noexcept
    {
        const MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return std::numeric_limits<float>::infinity();
        }

        float cost{0.0F};
        for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
        {
            const float weight{InConfig.Weights.Weight[feature]};
            if (!(weight > 0.0F))
            {
                continue;
            }
            const float stdDev{std::max(FeatureStdDevFloor(feature), InDatabase.Normalization.StdDev[feature])};
            const float difference{(InQueryFeatures.Values[feature] - frame->Features[feature]) / stdDev};
            cost += weight * difference * difference;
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
        float cost{0.0F};
        for (std::uint32_t feature{0U}; feature < MotionFeatureCount; ++feature)
        {
            const float weight{InConfig.Weights.Weight[feature]};
            if (!(weight > 0.0F))
            {
                continue;
            }
            const float stdDev{std::max(FeatureStdDevFloor(feature), InDatabase.Normalization.StdDev[feature])};
            const float value{InQueryFeatures.Values[feature]};
            float difference{0.0F};
            if (value < InBox.Min[feature])
            {
                difference = (InBox.Min[feature] - value) / stdDev;
            }
            else if (value > InBox.Max[feature])
            {
                difference = (value - InBox.Max[feature]) / stdDev;
            }
            cost += weight * difference * difference;
        }
        return cost;
    }

    bool MotionSearch::IsCandidateAllowed(const MotionDatabase& InDatabase,
                                          const QueryFeatures& InQueryFeatures,
                                          std::uint32_t InFrame,
                                          std::uint32_t InCurrentFrame,
                                          const SearchConfig& InConfig) const noexcept
    {
        (void)InQueryFeatures;
        const MotionFrame* frame{InDatabase.GetFrame(InFrame)};
        if (frame == nullptr)
        {
            return false;
        }
        if ((InConfig.RequiredTags != 0U) && ((frame->Tags & InConfig.RequiredTags) != InConfig.RequiredTags))
        {
            return false;
        }
        if ((InConfig.ExcludedTags != 0U) && ((frame->Tags & InConfig.ExcludedTags) != 0U))
        {
            return false;
        }
        if (frame->FrameIndex > InConfig.MaxFrameOffset)
        {
            return false;
        }

        const MotionFrame* current{InDatabase.GetFrame(InCurrentFrame)};
        if ((current != nullptr) && (current->ClipIndex == frame->ClipIndex))
        {
            // 只排除片段末尾，避免把 one-shot 的最后一帧当成稳定循环。
            // 之前还排除了当前帧前后 N 帧，结果当前帧永远不是候选，搜索只能
            // 跳到同片段的远处相位；每 0.16 s 重启一次过渡，脚锁和姿态都在抖。
            if (frame->FrameIndex + InConfig.IgnoreEndFrames >= InDatabase.Clips[frame->ClipIndex].FrameCount)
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
            const Vec3 local{frame->Features[(sample * 2U)], 0.0F, frame->Features[(sample * 2U) + 1U]};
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
                    const float sampleWeight{(sample == 2U) ? 1.5F : 1.0F};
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

        // 有界长时程：用查询 0.2/0.4/0.6 s 的最后一段速度外推 0.8/1.0/1.2 s，
        // 再沿候选片段累计 root delta，比较同一局部坐标系下的未来轨迹。
        // 这不是完整递归 beam，但它使用候选未来帧而不是只比较当前方向。
        const Vec2 query0{InQueryFeatures.Values[0], InQueryFeatures.Values[1]};
        const Vec2 query1{InQueryFeatures.Values[2], InQueryFeatures.Values[3]};
        const Vec2 query2{InQueryFeatures.Values[4], InQueryFeatures.Values[5]};
        (void)query0;
        const Vec2 step{query2 - query1};
        const ClipInfo& clip{InDatabase.Clips[frame->ClipIndex]};
        const float frameYaw{YawFromDirection(Rotate(frame->RootRotation, Vec3{0.0F, 0.0F, 1.0F}))};
        const std::uint32_t depth{std::min(std::max(1U, InConfig.LongHorizonDepth), 6U)};
        float cost{0.0F};
        for (std::uint32_t horizon{0U}; horizon < depth; ++horizon)
        {
            const float time{0.8F + (0.2F * static_cast<float>(horizon))};
            const std::uint32_t steps{
                static_cast<std::uint32_t>(std::max(1.0F, std::round(time * InDatabase.FrameRate)))};
            Vec3 deltaSum{};
            for (std::uint32_t stepIndex{1U}; stepIndex <= steps; ++stepIndex)
            {
                std::uint32_t target{InFrame + stepIndex};
                if (target >= (clip.FirstFrame + clip.FrameCount))
                {
                    if (clip.Looping)
                    {
                        target = clip.FirstFrame + ((target - clip.FirstFrame) % clip.FrameCount);
                    }
                    else
                    {
                        target = clip.FirstFrame + clip.FrameCount - 1U;
                    }
                }
                deltaSum += InDatabase.Frames[target].RootDelta;
            }
            const Vec3 local{Rotate(FromAxisAngle(UpAxis, -frameYaw), deltaSum)};
            const float stdX{std::max(FeatureStdDevFloor(0U), InDatabase.Normalization.StdDev[0])};
            const float stdZ{std::max(FeatureStdDevFloor(1U), InDatabase.Normalization.StdDev[1])};
            const float expectedX{query2.X + (step.X * static_cast<float>(horizon + 1U))};
            const float expectedZ{query2.Y + (step.Y * static_cast<float>(horizon + 1U))};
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
        result.CurrentCost = std::isfinite(ComputeCost(InDatabase, InQuery, InQueryFeatures, InCurrentFrame, InConfig))
                                 ? ComputeCost(InDatabase, InQuery, InQueryFeatures, InCurrentFrame, InConfig)
                                 : std::numeric_limits<float>::infinity();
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
            const bool keepCurrent{(InFrame == InCurrentFrame) && (InConfig.RequiredTags == 0U) && !currentExcluded};
            if (!keepCurrent && !IsCandidateAllowed(InDatabase, InQueryFeatures, InFrame, InCurrentFrame, InConfig))
            {
                return;
            }
            ++evaluated;
            float cost{ComputeCost(InDatabase, InQuery, InQueryFeatures, InFrame, InConfig)};
            if (InConfig.FrameContinuityWeight > 0.0F)
            {
                const MotionFrame& current{InDatabase.Frames[InCurrentFrame]};
                const MotionFrame& candidate{InDatabase.Frames[InFrame]};
                if (current.ClipIndex == candidate.ClipIndex)
                {
                    const std::uint32_t distance{(candidate.FrameIndex > current.FrameIndex)
                                                     ? (candidate.FrameIndex - current.FrameIndex)
                                                     : (current.FrameIndex - candidate.FrameIndex)};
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

        if (InConfig.Mode == SearchMode::BruteForce)
        {
            for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
            {
                consider(frame);
            }
        }
        else
        {
            for (const FeatureBox& box64 : InDatabase.Boxes64)
            {
                const float lower64{ComputeBoxLowerBound(InDatabase, InQueryFeatures, box64, InConfig)};
                if (std::isfinite(bestCost) && (lower64 > bestCost))
                {
                    ++pruned;
                    continue;
                }
                for (const FeatureBox& box16 : InDatabase.Boxes16)
                {
                    if ((box16.FirstFrame < box64.FirstFrame) || (box16.LastFrame > box64.LastFrame))
                    {
                        continue;
                    }
                    const float lower16{ComputeBoxLowerBound(InDatabase, InQueryFeatures, box16, InConfig)};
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
            const Vec2 query2{InQueryFeatures.Values[4], InQueryFeatures.Values[5]};
            const Vec2 step{query2.X - InQueryFeatures.Values[2], query2.Y - InQueryFeatures.Values[3]};
            const Vec2 direction{Normalize(step)};
            const auto makeFuture = [&](std::uint32_t InHorizon, QueryFeatures& OutFeatures, MotionQuery& OutQuery)
            {
                OutFeatures = InQueryFeatures;
                OutQuery = InQuery;
                for (std::uint32_t sample{0U}; sample < TrajectorySampleCount; ++sample)
                {
                    const float advance{static_cast<float>(InHorizon + 1U + sample)};
                    const Vec2 position{query2.X + (step.X * advance), query2.Y + (step.Y * advance)};
                    OutFeatures.Values[(sample * 2U) + 0U] = position.X;
                    OutFeatures.Values[(sample * 2U) + 1U] = position.Y;
                    OutFeatures.Values[6U + (sample * 2U) + 0U] = direction.X;
                    OutFeatures.Values[6U + (sample * 2U) + 1U] = direction.Y;
                    OutFeatures.Values[27U + (sample * 3U) + 0U] = position.X;
                    OutFeatures.Values[27U + (sample * 3U) + 1U] = position.Y;
                    OutFeatures.Values[27U + (sample * 3U) + 2U] = InQueryFeatures.BodyHeight;
                    OutQuery.Trajectory[sample].Position = position;
                    OutQuery.Trajectory[sample].Direction = direction;
                }
                OutQuery.Position = InQuery.Position + RotateYaw(InQuery.Yaw, Vec3{query2.X, 0.0F, query2.Y});
                OutQuery.Velocity = Vec3{step.X / 0.2F, 0.0F, step.Y / 0.2F};
                OutQuery.Tick += static_cast<std::uint64_t>(InHorizon + 1U) * 12U;
            };

            SearchConfig rolloutConfig{InConfig};
            rolloutConfig.LongHorizon = false;
            rolloutConfig.RequiredTags = 0U;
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
                    float futureCost{std::numeric_limits<float>::infinity()};
                    std::uint32_t futureFrame{rolloutFrame};
                    for (std::uint32_t frame{0U}; frame < InDatabase.FrameCount(); ++frame)
                    {
                        if (!IsCandidateAllowed(InDatabase, futureFeatures, frame, rolloutFrame, rolloutConfig))
                        {
                            continue;
                        }
                        const float cost{ComputeCost(InDatabase, futureQuery, futureFeatures, frame, rolloutConfig)};
                        if (cost < futureCost)
                        {
                            futureCost = cost;
                            futureFrame = frame;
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
