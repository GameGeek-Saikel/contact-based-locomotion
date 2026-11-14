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
                              const FootAnchorConfig& InConfig,
                              FootAnchorDebug* OutDebug) noexcept
    {
        const float delta{std::max(0.0F, InDeltaSeconds)};
        bool broke{false};
        // 断裂后同一只脚不要立刻重锚：上一槽还在渐出，两个槽同时对同一只脚下 IK
        // 会把目标来回拉，表现为腿部闪动。等渐出权重降到 0.15 以下再接。
        const bool deferReanchor{!Active.Active && Previous.Active && (Previous.Foot == InFoot) &&
                                 (Previous.Weight > 0.15F)};
        if (InFoot < 0)
        {
            MoveActiveToPrevious();
        }
        else if (deferReanchor)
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

        // 断裂判据：锚点在世界上不动，脚已经被动画/身体带远时优先释放，别让 IK 把腿
        // 拉直。只比较水平距离：竖直方向由地面重基负责。
        if (Active.Active && (InConfig.BreakDistance > 0.0F) &&
            (static_cast<std::size_t>(Active.Foot) < InSkeleton.Feet.size()))
        {
            const FootDefinition& foot{InSkeleton.Feet[static_cast<std::size_t>(Active.Foot)]};
            if (InSkeleton.IsFootValid(foot))
            {
                const Quat inverseYaw{FromAxisAngle(UpAxis, -InBodyYaw)};
                const Vec3 anchorLocal{Rotate(inverseYaw, Active.AnchorWorld - InBodyPosition)};
                const Vec3 reference{FootSolePoint(InOutPose, foot)};
                const float dx{anchorLocal.X - reference.X};
                const float dz{anchorLocal.Z - reference.Z};
                if (std::sqrt((dx * dx) + (dz * dz)) > InConfig.BreakDistance)
                {
                    // 断裂时把锚点放到**当前显示目标**——pose 与锚点按当前权重插值的结果，
                    // 而不是 pose 本身。贴 pose 会让刚才还钉住的脚一帧跳回动画（实测
                    // 0.2 m 的腿部瞬移）；贴显示目标则目标连续，渐出从当前脚位平滑
                    // 滑回动画轨迹（残余距离乘了权重，只剩几厘米）。
                    const float weight{std::clamp(Active.Weight, 0.0F, 1.0F)};
                    const Vec3 displayLocal{Lerp(reference, anchorLocal, weight)};
                    Active.AnchorWorld = InBodyPosition + Rotate(FromAxisAngle(UpAxis, InBodyYaw), displayLocal);
                    MoveActiveToPrevious();
                    broke = true;
                }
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

        if (OutDebug != nullptr)
        {
            OutDebug->Active = Active.Active || Previous.Active;
            OutDebug->Foot = Active.Active ? Active.Foot : (Previous.Active ? Previous.Foot : -1);
            OutDebug->Weight = Active.Active ? Active.Weight : Previous.Weight;
            OutDebug->PlantedSeconds = Active.PlantedSeconds;
            OutDebug->Broke = broke;
            OutDebug->StretchMeters = 0.0F;
            if (OutDebug->Foot >= 0)
            {
                const std::size_t footIndex{static_cast<std::size_t>(OutDebug->Foot)};
                if (footIndex < InSkeleton.Feet.size())
                {
                    const FootDefinition& foot{InSkeleton.Feet[footIndex]};
                    if (InSkeleton.IsFootValid(foot))
                    {
                        const Slot& slot{Active.Active ? Active : Previous};
                        const Quat inverseYaw{FromAxisAngle(UpAxis, -InBodyYaw)};
                        const Vec3 anchorLocal{Rotate(inverseYaw, slot.AnchorWorld - InBodyPosition)};
                        const Vec3 reference{FootSolePoint(InOutPose, foot)};
                        const float dx{anchorLocal.X - reference.X};
                        const float dz{anchorLocal.Z - reference.Z};
                        OutDebug->StretchMeters = std::sqrt((dx * dx) + (dz * dz));
                    }
                }
            }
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
