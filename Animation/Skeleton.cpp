// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Skeleton.cpp
 * @brief 骨架层级校验与父子序缓存。
 */

#include <Animation/Skeleton.h>

namespace Cbl::Anim
{
    void Skeleton::Clear() noexcept
    {
        Joints.clear();
        Feet.clear();
        RootJoint = InvalidJoint;
        SimulatedBone = InvalidJoint;
        HipJoint = InvalidJoint;
        ParentOrder.clear();
    }

    bool Skeleton::IsValid() const noexcept
    {
        if (Joints.empty())
        {
            return false;
        }
        if ((RootJoint < 0) || (RootJoint >= static_cast<std::int32_t>(Joints.size())))
        {
            return false;
        }
        for (std::int32_t index{0}; index < static_cast<std::int32_t>(Joints.size()); ++index)
        {
            const std::int32_t parent{Joints[static_cast<std::size_t>(index)].Parent};
            if (parent == index)
            {
                return false;
            }
            if ((parent < InvalidJoint) || (parent >= static_cast<std::int32_t>(Joints.size())))
            {
                return false;
            }
        }
        for (const FootDefinition& foot : Feet)
        {
            if (!IsFootValid(foot))
            {
                return false;
            }
        }
        return true;
    }

    std::int32_t Skeleton::FindJoint(std::string_view InName) const noexcept
    {
        for (std::size_t index{0U}; index < Joints.size(); ++index)
        {
            if (Joints[index].Name == InName)
            {
                return static_cast<std::int32_t>(index);
            }
        }
        return InvalidJoint;
    }

    bool Skeleton::BuildParentOrder() noexcept
    {
        ParentOrder.clear();
        ParentOrder.reserve(Joints.size());
        if (Joints.empty())
        {
            return false;
        }

        const std::size_t count{Joints.size()};
        std::vector<std::uint8_t> state(count, 0U);
        std::vector<std::int32_t> chain;
        chain.reserve(count);

        for (std::int32_t start{0}; start < static_cast<std::int32_t>(count); ++start)
        {
            if (state[static_cast<std::size_t>(start)] == 2U)
            {
                continue;
            }
            chain.clear();
            std::int32_t current{start};
            while (current >= 0)
            {
                const std::size_t index{static_cast<std::size_t>(current)};
                if (state[index] == 2U)
                {
                    break;
                }
                if (state[index] == 1U)
                {
                    return false;  // 环
                }
                state[index] = 1U;
                chain.push_back(current);
                const std::int32_t parent{Joints[index].Parent};
                if (parent == current)
                {
                    return false;
                }
                // 父索引越界必须在这里挡住：下面的循环直接把它当 vector 下标用，
                // 而反序列化的骨架会在调用方运行 IsValid() 之前先走这一步。
                if ((parent < InvalidJoint) || (parent >= static_cast<std::int32_t>(count)))
                {
                    return false;
                }
                current = parent;
            }
            for (auto iterator = chain.rbegin(); iterator != chain.rend(); ++iterator)
            {
                const std::int32_t joint{*iterator};
                state[static_cast<std::size_t>(joint)] = 2U;
                ParentOrder.push_back(joint);
            }
        }

        std::int32_t root{InvalidJoint};
        for (std::int32_t index{0}; index < static_cast<std::int32_t>(count); ++index)
        {
            if (Joints[static_cast<std::size_t>(index)].Parent < 0)
            {
                if (root >= 0)
                {
                    return false;  // 多根
                }
                root = index;
            }
        }
        if (root < 0)
        {
            return false;
        }
        RootJoint = root;
        return ParentOrder.size() == count;
    }

    const std::vector<std::int32_t>& Skeleton::GetParentOrder() const noexcept
    {
        return ParentOrder;
    }

    Transform Skeleton::GetBindGlobal(std::int32_t InJoint) const noexcept
    {
        if ((InJoint < 0) || (InJoint >= static_cast<std::int32_t>(Joints.size())))
        {
            return Transform{};
        }

        Transform result{Joints[static_cast<std::size_t>(InJoint)].BindLocal};
        std::int32_t parent{Joints[static_cast<std::size_t>(InJoint)].Parent};
        std::uint32_t guard{0U};
        while ((parent >= 0) && (parent < static_cast<std::int32_t>(Joints.size())) &&
               (guard < static_cast<std::uint32_t>(Joints.size())))
        {
            result = Compose(Joints[static_cast<std::size_t>(parent)].BindLocal, result);
            parent = Joints[static_cast<std::size_t>(parent)].Parent;
            ++guard;
        }
        return result;
    }

    bool Skeleton::IsFootValid(const FootDefinition& InFoot) const noexcept
    {
        const auto valid = [this](std::int32_t InJoint) noexcept
        { return (InJoint >= 0) && (InJoint < static_cast<std::int32_t>(Joints.size())); };
        return valid(InFoot.Hip) && valid(InFoot.Knee) && valid(InFoot.Ankle);
    }

    FootSoleFrame ComputeFootSoleFrame(const Skeleton& InSkeleton, const FootDefinition& InFoot) noexcept
    {
        FootSoleFrame frame{};
        if ((InFoot.Ankle < 0) || (InFoot.Toe < 0) || (InFoot.Heel < 0))
        {
            return frame;
        }
        const Transform ankleBind{InSkeleton.GetBindGlobal(InFoot.Ankle)};
        const Transform toeBind{InSkeleton.GetBindGlobal(InFoot.Toe)};
        const Transform heelBind{InSkeleton.GetBindGlobal(InFoot.Heel)};
        // 与 FootContactPoint 同一口径：绑定姿势里“趾/跟中点 + 鞋底偏移”就是鞋底平面。
        // 两个点都投到这个平面，再转到踝局部空间；直接给关节加 SoleOffset 会一高一低。
        const float soleY{(0.5F * (toeBind.Translation.Y + heelBind.Translation.Y)) + InFoot.SoleOffset.Y};
        const Quat inverseAnkle{Inverse(ankleBind.Rotation)};
        frame.ToeLocal =
            Rotate(inverseAnkle, Vec3{toeBind.Translation.X, soleY, toeBind.Translation.Z} - ankleBind.Translation);
        frame.HeelLocal =
            Rotate(inverseAnkle, Vec3{heelBind.Translation.X, soleY, heelBind.Translation.Z} - ankleBind.Translation);
        frame.Valid = true;
        return frame;
    }
}  // namespace Cbl::Anim
