// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundRebase.cpp
 * @brief 先埋后抬地面重基实现。
 */

#include <Animation/GroundRebase.h>

#include <Animation/FootLock.h>

#include <algorithm>
#include <cmath>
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

    [[nodiscard]] const SupportPlane* FindFootSupport(const MotionQuery& InQuery, std::uint32_t InFoot) noexcept
    {
        const SupportPlane* best{nullptr};
        for (std::uint32_t index{0U}; index < InQuery.SupportCount; ++index)
        {
            const SupportPlane& support{InQuery.Supports[index]};
            if ((support.FootIndex == InFoot) && HasSupportFlag(support.Flags, SupportPlaneFlag::Confirmed))
            {
                best = &support;
                if (HasSupportFlag(support.Flags, SupportPlaneFlag::Toe))
                {
                    return best;
                }
            }
        }
        return best;
    }
}  // namespace

namespace Cbl::Anim
{
    void GroundRebaseSolver::Reset() noexcept
    {
        LastResult = GroundRebaseResult{};
    }

    void GroundRebaseSolver::Apply(Pose& InOutPose,
                                   const Skeleton& InSkeleton,
                                   const MotionFrame& InFrame,
                                   const MotionQuery& InQuery,
                                   bool InAirborne,
                                   const GroundRebaseConfig& InConfig,
                                   GroundRebaseResult& OutResult,
                                   const FootLockConfig& InFootConfig) noexcept
    {
        OutResult = GroundRebaseResult{};
        const std::uint32_t footCount{
            std::min<std::uint32_t>({static_cast<std::uint32_t>(InSkeleton.Feet.size()), InFrame.FootCount, MaxFeet})};
        OutResult.FootCount = footCount;
        if ((footCount == 0U) || InAirborne || (InQuery.Grounded == 0U) || (InSkeleton.RootJoint < 0))
        {
            LastResult = OutResult;
            return;
        }

        struct FootSupport
        {
            std::uint32_t FootIndex{0U};
            // 成员不能叫 Plane：GCC 的 -Wchanges-meaning 会把“同名成员隐藏外层类型”判为错误。
            Plane Surface{};
            float Distance{0.0F};
            float Cosine{1.0F};
        };
        std::array<FootSupport, MaxFeet> supports{};
        std::uint32_t supportCount{0U};
        float minimumRatio{std::numeric_limits<float>::max()};
        for (std::uint32_t foot{0U}; foot < footCount; ++foot)
        {
            // 只对**动画接触相**的脚做地面重基；向下扫掠在摆动脚上也会命中地面，
            // 若把它当成支撑脚会把根向下拉到摆动脚的高度，进而把支撑脚推穿地面。
            if ((foot < InFrame.FootCount) && (InFrame.Feet[foot].Phase != FootPhase::Support))
            {
                continue;
            }
            const SupportPlane* support{FindFootSupport(InQuery, foot)};
            if (support == nullptr)
            {
                continue;
            }
            const Vec3 reference{FootReference(InOutPose, InSkeleton.Feet[foot])};
            const Plane plane{MakePlane(support->Point, support->Normal)};
            const float distance{SignedDistance(plane, reference)};
            const float cosine{Dot(plane.Normal, UpAxis)};
            if (!(cosine > 1.0e-4F))
            {
                continue;
            }
            supports[supportCount] = FootSupport{foot, plane, distance, cosine};
            ++supportCount;
            minimumRatio = std::min(minimumRatio, distance / cosine);
        }
        if (supportCount == 0U)
        {
            LastResult = OutResult;
            return;
        }

        float rootOffset{Clamp((-minimumRatio) - 1.0e-5F, -InConfig.MaxEmbed, 0.0F)};
        if (rootOffset <= (-InConfig.MaxEmbed + 1.0e-6F))
        {
            OutResult.Flags |= static_cast<std::uint32_t>(QualityFlag::RebaseClamped);
        }
        OutResult.RootOffset = rootOffset;
        if (std::fabs(rootOffset) > 1.0e-7F)
        {
            InOutPose.Local[static_cast<std::size_t>(InSkeleton.RootJoint)].Translation += UpAxis * rootOffset;
            InOutPose.ComputeGlobals(InSkeleton);
        }

        bool anyIk{false};
        for (std::uint32_t index{0U}; index < supportCount; ++index)
        {
            const FootSupport& support{supports[index]};
            const Vec3 reference{FootReference(InOutPose, InSkeleton.Feet[support.FootIndex])};
            const float lift{
                Clamp(std::max(0.0F, -(support.Distance + (rootOffset * support.Cosine))), 0.0F, InConfig.MaxLift)};
            OutResult.FootLift[support.FootIndex] = lift;
            const Vec3 target{reference + (support.Surface.Normal * lift)};
            if (SolveTwoBoneIk(InOutPose, InSkeleton, InSkeleton.Feet[support.FootIndex], target, InFootConfig))
            {
                anyIk = true;
            }
            else
            {
                OutResult.Flags |= static_cast<std::uint32_t>(QualityFlag::FootUnreachable);
            }
        }
        if (anyIk)
        {
            InOutPose.ComputeGlobals(InSkeleton);
        }

        for (std::uint32_t iteration{0U}; iteration < InConfig.MaxIterations; ++iteration)
        {
            bool corrected{false};
            for (std::uint32_t index{0U}; index < supportCount; ++index)
            {
                const FootSupport& support{supports[index]};
                const Vec3 reference{FootReference(InOutPose, InSkeleton.Feet[support.FootIndex])};
                const float distance{SignedDistance(support.Surface, reference)};
                if (distance < -InConfig.Skin)
                {
                    const float extra{-distance};
                    OutResult.FootLift[support.FootIndex] += extra;
                    const Vec3 target{reference + (support.Surface.Normal * extra)};
                    if (SolveTwoBoneIk(InOutPose, InSkeleton, InSkeleton.Feet[support.FootIndex], target, InFootConfig))
                    {
                        corrected = true;
                    }
                }
            }
            if (!corrected)
            {
                break;
            }
            InOutPose.ComputeGlobals(InSkeleton);
        }

        for (std::uint32_t index{0U}; index < supportCount; ++index)
        {
            const FootSupport& support{supports[index]};
            const Vec3 reference{FootReference(InOutPose, InSkeleton.Feet[support.FootIndex])};
            const float distance{SignedDistance(support.Surface, reference)};
            if (distance < -InConfig.Skin)
            {
                OutResult.Flags |= static_cast<std::uint32_t>(QualityFlag::RebaseClamped);
            }
            else if (distance > InConfig.FloatTolerance)
            {
                OutResult.Flags |= static_cast<std::uint32_t>(QualityFlag::FootUnreachable);
            }
        }

        LastResult = OutResult;
    }
}  // namespace Cbl::Anim
