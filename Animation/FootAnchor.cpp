// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootAnchor.cpp
 * @brief 单脚世界锚定原语的实现。
 */

#include <Animation/FootAnchor.h>

#include <Animation/FootLock.h>

#include <algorithm>

namespace Cbl::Anim
{
    namespace
    {
        /** @return 渐变步长；时间非正时一 tick 到位。 */
        [[nodiscard]] float FadeStep(float InDeltaSeconds, float InDuration) noexcept
        {
            return (InDuration > 1.0e-5F) ? (std::max(0.0F, InDeltaSeconds) / InDuration) : 1.0F;
        }
    }  // namespace

    void FootAnchorLock::Reset() noexcept
    {
        Active = Slot{};
        Previous = Slot{};
    }

    void FootAnchorLock::MoveActiveToPrevious() noexcept
    {
        if (!Active.Active)
        {
            return;
        }
        Previous.Active = true;
        Previous.Foot = Active.Foot;
        Previous.AnchorWorld = Active.AnchorWorld;
        Previous.Weight = std::max(Previous.Weight, Active.Weight);
        Active = Slot{};
    }

    void FootAnchorLock::Tick(Pose& InOutPose,
                              const Skeleton& InSkeleton,
                              std::int32_t InFoot,
                              const Vec3& InFootWorld,
                              const Vec3& InBodyPosition,
                              float InBodyYaw,
                              float InDeltaSeconds,
                              const FootAnchorConfig& InConfig) noexcept
    {
        const float delta{std::max(0.0F, InDeltaSeconds)};
        if (InFoot < 0)
        {
            MoveActiveToPrevious();
        }
        else if (!Active.Active || (Active.Foot != InFoot))
        {
            MoveActiveToPrevious();
            Active.Active = true;
            Active.Foot = InFoot;
            Active.AnchorWorld = InFootWorld;
            Active.Weight = 0.0F;
            Active.PlantedSeconds = 0.0F;
        }
        else
        {
            Active.PlantedSeconds += delta;
            if ((InConfig.RefreshSeconds > 0.0F) && (Active.PlantedSeconds > InConfig.RefreshSeconds))
            {
                // 站立 pivot：整段转身不拧腿，超过窗口就贴回当前脚位。
                Active.AnchorWorld = InFootWorld;
                Active.PlantedSeconds = 0.0F;
            }
        }

        if (Active.Active)
        {
            const float maximum{std::max(0.0F, InConfig.MaxWeight)};
            Active.Weight = std::min(maximum, Active.Weight + FadeStep(delta, InConfig.FadeInSeconds));
        }
        if (Previous.Active)
        {
            Previous.Weight = std::max(0.0F, Previous.Weight - FadeStep(delta, InConfig.FadeOutSeconds));
            if (Previous.Weight <= 0.0F)
            {
                Previous = Slot{};
            }
        }

        bool applied{false};
        if (Previous.Active && (Previous.Foot != Active.Foot))
        {
            applied = ApplySlot(InOutPose, InSkeleton, Previous, InBodyPosition, InBodyYaw, InConfig.MaxReachScale) ||
                      applied;
        }
        if (Active.Active)
        {
            applied =
                ApplySlot(InOutPose, InSkeleton, Active, InBodyPosition, InBodyYaw, InConfig.MaxReachScale) || applied;
        }
        if (applied)
        {
            InOutPose.ComputeGlobals(InSkeleton);
        }
    }

    bool FootAnchorLock::ApplySlot(Pose& InOutPose,
                                   const Skeleton& InSkeleton,
                                   const Slot& InSlot,
                                   const Vec3& InBodyPosition,
                                   float InBodyYaw,
                                   float InMaxReachScale) const noexcept
    {
        if (!InSlot.Active || (InSlot.Weight <= 0.0F) || (InSlot.Foot < 0) ||
            (static_cast<std::size_t>(InSlot.Foot) >= InSkeleton.Feet.size()))
        {
            return false;
        }
        const FootDefinition& foot{InSkeleton.Feet[static_cast<std::size_t>(InSlot.Foot)]};
        if (!InSkeleton.IsFootValid(foot))
        {
            return false;
        }
        const Quat inverseYaw{FromAxisAngle(UpAxis, -InBodyYaw)};
        const Vec3 anchorLocal{Rotate(inverseYaw, InSlot.AnchorWorld - InBodyPosition)};
        const Vec3 reference{FootSolePoint(InOutPose, foot)};
        Vec3 target{Lerp(reference, anchorLocal, std::clamp(InSlot.Weight, 0.0F, 1.0F))};
        // 只锁水平：竖直保留动画踝高，交给地面重基。
        target.Y = reference.Y;
        FootLockConfig config{};
        config.MaxReachScale = InMaxReachScale;
        bool clamped{false};
        return SolveTwoBoneIk(InOutPose, InSkeleton, foot, target, config, &clamped);
    }

    bool FootAnchorLock::IsActive() const noexcept
    {
        return Active.Active || Previous.Active;
    }

    std::int32_t FootAnchorLock::Foot() const noexcept
    {
        return Active.Active ? Active.Foot : -1;
    }

    float FootAnchorLock::Weight() const noexcept
    {
        return Active.Active ? Active.Weight : 0.0F;
    }
}  // namespace Cbl::Anim
