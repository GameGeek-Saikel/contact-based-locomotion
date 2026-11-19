// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-Locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file MotionAdapter.cpp
 * @brief glTF 资产到动画运行时的参考适配实现。
 */

#include <Demo/Animation/MotionAdapter.h>

#include <Demo/Animation/FootProbeFit.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace
{
    namespace Anim = Cbl::Anim;
    namespace Asset = Cbl::Demo::Asset;
    namespace Math = Cbl::Demo::Math;

    [[nodiscard]] Anim::Vec3 ToAnim(const Math::Vec3& InValue) noexcept
    {
        return Anim::Vec3{InValue.x, InValue.y, InValue.z};
    }

    [[nodiscard]] Anim::Quat ToAnim(const Math::Quat& InValue) noexcept
    {
        return Anim::Quat{InValue.x, InValue.y, InValue.z, InValue.w};
    }

    [[nodiscard]] Anim::Transform ToAnim(const Asset::NodeTrs& InValue) noexcept
    {
        Anim::Transform transform{};
        transform.Translation = ToAnim(InValue.Translation);
        transform.Rotation = ToAnim(InValue.Rotation);
        transform.Scale = ToAnim(InValue.Scale);
        return transform;
    }

    [[nodiscard]] Asset::NodeTrs ToAsset(const Anim::Transform& InValue) noexcept
    {
        Asset::NodeTrs transform{};
        transform.Translation = Math::Vec3{InValue.Translation.X, InValue.Translation.Y, InValue.Translation.Z};
        transform.Rotation =
            Math::FromXyzw(InValue.Rotation.X, InValue.Rotation.Y, InValue.Rotation.Z, InValue.Rotation.W);
        transform.Scale = Math::Vec3{InValue.Scale.X, InValue.Scale.Y, InValue.Scale.Z};
        return transform;
    }

    [[nodiscard]] std::uint32_t TagsForClip(const std::string& InName) noexcept
    {
        std::uint32_t tags{0U};
        const auto has = [&InName](const char* InToken) noexcept { return InName.find(InToken) != std::string::npos; };
        if (has("Idle"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Idle);
        }
        if (has("Walk"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Walk);
        }
        if (has("Jog"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Jog);
        }
        if (has("Sprint"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Sprint);
        }
        // Run 与 Sprint 在资产里可能分开命名；WallRun/Zombie_Run 不能被当成玩家 Run。
        const bool runNamed{(InName == "Run") || (InName.rfind("Run_", 0U) == 0U)};
        const bool jogNamed{InName.rfind("Jog_", 0U) == 0U};
        if (runNamed)
        {
            tags |= Anim::ToMask(Anim::ClipTag::Run);
        }
        if ((runNamed || jogNamed) && (has("Start") || has("Enter") || has("Entry")))
        {
            tags |= Anim::ToMask(Anim::ClipTag::RunEnter);
        }
        if ((runNamed || jogNamed) && (has("Stop") || has("End") || has("Exit")))
        {
            tags |= Anim::ToMask(Anim::ClipTag::RunExit);
        }
        if (has("Shield"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::SprintShield);
        }
        if (has("Crouch"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Crouch);
        }
        if (has("Jump"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Jump);
        }
        if (has("Land"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Land);
        }
        if (has("Roll"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Roll);
        }
        if (has("Swim"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Swim);
        }
        if (has("Loop"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Loop);
        }
        if (has("_Fwd_L_Loop") || has("_Fwd_R_Loop") || has("_Bwd_L_Loop") || has("_Bwd_R_Loop"))
        {
            tags |= Anim::ToMask(Anim::ClipTag::Diagonal);
        }
        return tags;
    }

    /**
     * @brief 从基础步态生成方向变体。
     *
     * Walk/Jog/Crouch 已经由 UAL1/UAL2 原生八向片段覆盖；本函数只给尚未覆盖的
     * 档位（目前是 Sprint）和 Idle 转身生成占位：
     * - 反向：时间反转 Sprint，根方向 -Z；
     * - 侧移：保持躯干朝前，每条腿的足参考绕髋旋转 ±90°，再用两骨 IK 放回同长度横向目标；
     * - 转身：Idle 的 root 在片段内累计 ±360°，作为原地转向占位。
     *
     * 这些是**内容占位**，不是动捕质量；接入真实 directional DB 后应直接替换，无需改运行时。
     */
    [[nodiscard]] Anim::Vec3 FootReference(const Anim::Pose& InPose, const Anim::FootDefinition& InFoot) noexcept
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

    void AddDirectionalVariants(const Anim::Skeleton& InSkeleton,
                                std::vector<Anim::ClipData>& InOutClips,
                                const std::vector<int32_t>& InBaseAssetIndices,
                                std::vector<int32_t>& InOutAssetIndices,
                                std::vector<std::string>& InOutNames)
    {
        // 只从基础片段派生；补充资产已经提供的同名方向片段优先，不再重复生成。
        const std::size_t baseCount{InBaseAssetIndices.size()};

        const auto append = [&](const Anim::ClipData& InClip, int32_t InAssetIndex)
        {
            InOutClips.push_back(InClip);
            InOutAssetIndices.push_back(InAssetIndex);
            InOutNames.push_back(InClip.Name);
        };
        const auto hasClip = [&InOutClips](const std::string& InName) noexcept
        {
            for (const Anim::ClipData& clip : InOutClips)
            {
                if (clip.Name == InName)
                {
                    return true;
                }
            }
            return false;
        };
        const bool hasNativeTurn{hasClip("Turn90_L") || hasClip("Turn90_R") || hasClip("Turn180_L") ||
                                 hasClip("Turn180_R")};

        for (std::size_t index{0U}; index < baseCount; ++index)
        {
            const Anim::ClipData& base{InOutClips[index]};
            const int32_t assetIndex{InBaseAssetIndices[index]};
            const bool locomotion{Anim::HasTag(base.Tags, Anim::ClipTag::Walk) ||
                                  Anim::HasTag(base.Tags, Anim::ClipTag::Jog) ||
                                  Anim::HasTag(base.Tags, Anim::ClipTag::Sprint)};

            // 原地转身从 Idle 生成；它不属于 locomotion，必须放在 locomotion 过滤之前。
            if ((base.Name == "Idle_Loop") && !hasNativeTurn && (InSkeleton.RootJoint >= 0))
            {
                for (const float side : {1.0F, -1.0F})
                {
                    Anim::ClipData turn{base};
                    turn.Name = (side > 0.0F) ? "TurnRight" : "TurnLeft";
                    turn.Looping = false;
                    turn.Tags = Anim::ToMask((side > 0.0F) ? Anim::ClipTag::TurnRight : Anim::ClipTag::TurnLeft);
                    if (hasClip(turn.Name))
                    {
                        continue;
                    }
                    turn.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 0.0F};
                    turn.InPlaceSpeedMps = 0.0F;
                    const float duration{std::max(base.Duration, 0.5F)};
                    for (std::size_t frameIndex{0U}; frameIndex < turn.Frames.size(); ++frameIndex)
                    {
                        const float time{duration * static_cast<float>(frameIndex) /
                                         static_cast<float>(std::max<std::size_t>(1U, turn.Frames.size() - 1U))};
                        const float yawAngle{side * 6.28318530718F * (time / duration)};
                        const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, yawAngle)};
                        Anim::Transform& rootTransform{
                            turn.Frames[frameIndex].Local[static_cast<std::size_t>(InSkeleton.RootJoint)]};
                        rootTransform.Rotation = Anim::Normalize(yaw * rootTransform.Rotation);
                    }
                    append(turn, assetIndex);
                }
            }

            if (!locomotion)
            {
                continue;
            }
            // Sprint 是正向 gait，不生成后退/侧向冲刺。
            if (Anim::HasTag(base.Tags, Anim::ClipTag::Sprint))
            {
                continue;
            }

            // 方向变体的合成速度：UAL base 的速度由 MeasureInPlaceSpeed 得到，侧移/后退变体
            // 在部分左右侧可能测得过低；显式给 nominal，保证 DB 覆盖完整的 8 向集合。
            const float nominalSpeed{
                Anim::HasTag(base.Tags, Anim::ClipTag::Walk)
                    ? 1.0F
                    : ((Anim::HasTag(base.Tags, Anim::ClipTag::Jog) || Anim::HasTag(base.Tags, Anim::ClipTag::Run))
                           ? 2.8F
                           : 8.0F)};

            Anim::ClipData backward{base};
            backward.Name = base.Name + "_Back";
            backward.Tags = base.Tags | Anim::ToMask(Anim::ClipTag::Backward);
            backward.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, -1.0F};
            backward.InPlaceFacing = Anim::Vec3{0.0F, 0.0F, 1.0F};
            backward.InPlaceSpeedMps = nominalSpeed;
            std::reverse(backward.Frames.begin(), backward.Frames.end());
            if (!hasClip(backward.Name))
            {
                append(backward, assetIndex);
            }

            for (const float side : {1.0F, -1.0F})
            {
                Anim::ClipData strafe{base};
                strafe.Name = base.Name + ((side > 0.0F) ? "_StrafeR" : "_StrafeL");
                strafe.Tags =
                    base.Tags | Anim::ToMask((side > 0.0F) ? Anim::ClipTag::StrafeRight : Anim::ClipTag::StrafeLeft);
                if (hasClip(strafe.Name))
                {
                    continue;
                }
                strafe.InPlaceDirection = Anim::Vec3{-side, 0.0F, 0.0F};
                strafe.InPlaceFacing = Anim::Vec3{0.0F, 0.0F, 1.0F};
                strafe.InPlaceSpeedMps = nominalSpeed;
                const Anim::Quat yaw{Anim::FromAxisAngle(Anim::UpAxis, -side * 1.57079632679F)};
                Anim::FootLockConfig ikConfig{};
                ikConfig.MaxReachScale = 1.0F;

                // 不扭转骨盆：保持躯干朝前，仅把每条腿的足参考绕髋关节旋转 ±90°，
                // 再用两骨 IK 把脚放回同长度的横向目标。这样脚的高度/腿长不被压缩，
                // 地面重基不会为了摆正扭转姿势把根下拉 0.3 m。
                for (Anim::ClipFrame& frame : strafe.Frames)
                {
                    Anim::Pose pose{};
                    pose.Local = frame.Local;
                    pose.ComputeGlobals(InSkeleton);
                    for (const Anim::FootDefinition& foot : InSkeleton.Feet)
                    {
                        if (!InSkeleton.IsFootValid(foot))
                        {
                            continue;
                        }
                        const Anim::Vec3 hip{pose.JointPosition(foot.Hip)};
                        const Anim::Vec3 reference{FootReference(pose, foot)};
                        const Anim::Vec3 target{hip + Anim::Rotate(yaw, reference - hip)};
                        (void)Anim::SolveTwoBoneIk(pose, InSkeleton, foot, target, ikConfig);
                    }
                    pose.ComputeGlobals(InSkeleton);
                    frame.Local = pose.Local;
                }
                append(strafe, assetIndex);
            }
        }
    }

    [[nodiscard]] int32_t FindJointByNode(const std::vector<int32_t>& InJointNodes, int32_t InNode) noexcept
    {
        for (std::size_t joint{0U}; joint < InJointNodes.size(); ++joint)
        {
            if (InJointNodes[joint] == InNode)
            {
                return static_cast<int32_t>(joint);
            }
        }
        return Anim::InvalidJoint;
    }

    void AddFoot(const Asset::GltfAsset& InAsset,
                 const std::vector<int32_t>& InJointNodes,
                 const char* InName,
                 const char* InThigh,
                 const char* InCalf,
                 const char* InFoot,
                 const char* InToe,
                 Anim::Skeleton& InOutSkeleton)
    {
        Anim::FootDefinition definition{};
        definition.Name = InName;
        definition.Hip = FindJointByNode(InJointNodes, InAsset.FindNode(InThigh));
        definition.Knee = FindJointByNode(InJointNodes, InAsset.FindNode(InCalf));
        definition.Ankle = FindJointByNode(InJointNodes, InAsset.FindNode(InFoot));
        definition.Toe = FindJointByNode(InJointNodes, InAsset.FindNode(InToe));
        definition.Heel = definition.Ankle;

        // ===== 鞋底接触点：从**蒙皮顶点**拟合，接地层唯一的几何真值 =====
        //
        // 取权重落在踝/球骨上的顶点（整只鞋），取最低那一层（鞋底）的包围盒四角，转到踝
        // 局部空间。逐点探针、静止位移、平面拟合、落位目标全部由这四个点派生，因此"可见
        // 鞋底"与"接地判定"不再分家（旧口径按 Idle 片段最低足骨标定 SoleOffset，坡上差
        // 1.7–2.5 cm）。
        {
            // 鞋底足迹：**从蒙皮顶点拟合**。只取权重落在踝/球骨上的顶点（即整只鞋），
            // 找最低那一层（鞋底），取该层的包围盒四角。
            //
            // 不能用"两根骨骼盒的并集"：那是轴对齐包围盒，角点会跑到鞋面之外，坡上四角探针
            // 会踩到鞋外的面（实测 soleGap 0.22、接触闩锁直接掉）。
            const std::int32_t ankleNode{InAsset.FindNode(InFoot)};
            const std::int32_t toeNode{InAsset.FindNode(InToe)};
            const auto jointOfNode = [&InJointNodes](std::int32_t InNode) noexcept -> std::int32_t
            {
                for (std::size_t joint{0U}; joint < InJointNodes.size(); ++joint)
                {
                    if (InJointNodes[joint] == InNode)
                    {
                        return static_cast<std::int32_t>(joint);
                    }
                }
                return -1;
            };
            const std::int32_t ankleJoint{jointOfNode(ankleNode)};
            const std::int32_t toeJoint{jointOfNode(toeNode)};
            if ((ankleJoint >= 0) && (definition.Ankle >= 0))
            {
                float lowest{std::numeric_limits<float>::max()};
                for (const Asset::SkinnedVertex& vertex : InAsset.Vertices)
                {
                    for (int32_t channel{0}; channel < 4; ++channel)
                    {
                        const std::int32_t joint{static_cast<std::int32_t>(vertex.JointIndices[channel])};
                        if ((joint == ankleJoint || joint == toeJoint) && (vertex.JointWeights[channel] >= 0.5F))
                        {
                            lowest = std::min(lowest, vertex.Position.y);
                            break;
                        }
                    }
                }
                if (std::isfinite(lowest))
                {
                    constexpr float SoleBandMeters{0.004F};
                    Math::Vec3 lower{1.0e9F, 1.0e9F, 1.0e9F};
                    Math::Vec3 upper{-1.0e9F, -1.0e9F, -1.0e9F};
                    bool any{false};
                    for (const Asset::SkinnedVertex& vertex : InAsset.Vertices)
                    {
                        if (vertex.Position.y > (lowest + SoleBandMeters))
                        {
                            continue;
                        }
                        for (int32_t channel{0}; channel < 4; ++channel)
                        {
                            const std::int32_t joint{static_cast<std::int32_t>(vertex.JointIndices[channel])};
                            if ((joint == ankleJoint || joint == toeJoint) && (vertex.JointWeights[channel] >= 0.5F))
                            {
                                lower = glm::min(lower, vertex.Position);
                                upper = glm::max(upper, vertex.Position);
                                any = true;
                                break;
                            }
                        }
                    }
                    if (any)
                    {
                        const Math::Mat4 toAnkleLocal{
                            InAsset.Skin.InverseBindMatrices[static_cast<std::size_t>(definition.Ankle)]};
                        const std::array<Math::Vec3, 4U> corners{Math::Vec3{lower.x, lowest, lower.z},
                                                                 Math::Vec3{lower.x, lowest, upper.z},
                                                                 Math::Vec3{upper.x, lowest, lower.z},
                                                                 Math::Vec3{upper.x, lowest, upper.z}};
                        for (std::size_t index{0U}; index < corners.size(); ++index)
                        {
                            const Math::Vec4 local{toAnkleLocal * Math::Vec4{corners[index], 1.0F}};
                            definition.SoleLocal[index] = Anim::Vec3{local.x, local.y, local.z};
                        }
                        definition.SoleCount = 4U;
                    }
                }
            }
        }

        if (InOutSkeleton.IsFootValid(definition))
        {
            InOutSkeleton.Feet.push_back(definition);
        }
    }
}  // namespace

namespace Cbl::Demo::Animation
{ /**
     * @brief UAL1/UAL2 原生八向片段。
     *
     * 方向使用运行时坐标：Y 上、前 -Z、后 +Z、左 -X、右 +X。Walk 由 UAL2 补充资产提供，
     * Jog/Crouch 由 UAL1 基础资产提供。存在原生片段时不再生成程序化方向占位。
     */
    struct NativeDirectionalClip
    {
        const char* Name;
        Anim::Vec3 Direction;
        std::uint32_t ExtraTags;
        float InPlaceSpeedMps;
    };

    const NativeDirectionalClip NativeDirectionalClips[] = {
        // 动画局部坐标：前 +Z、后 -Z、左 +X、右 -X。世界 W 的 -Z 在查询里会转到局部 +Z。
        // Walk (UAL2 full library, merged as a skeleton-only supplement).
        // 速度留 0，由 DatabaseBuilder 按每条片段的实际足部行程测量：侧移步幅约 0.58 m/s，
        // 正向/斜向约 1.07 m/s。硬编码同一个 1.1 会让左右侧移滑步。
        {"Walk_Fwd_Loop", Anim::Vec3{0.0F, 0.0F, 1.0F}, 0U, 0.0F},
        {"Walk_Fwd_L_Loop", Anim::Vec3{0.7071068F, 0.0F, 0.7071068F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 0.0F},
        {"Walk_Fwd_R_Loop", Anim::Vec3{-0.7071068F, 0.0F, 0.7071068F}, Anim::ToMask(Anim::ClipTag::StrafeRight), 0.0F},
        {"Walk_L_Loop", Anim::Vec3{1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 0.0F},
        {"Walk_R_Loop", Anim::Vec3{-1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeRight), 0.0F},
        {"Walk_Bwd_Loop", Anim::Vec3{0.0F, 0.0F, -1.0F}, Anim::ToMask(Anim::ClipTag::Backward), 0.0F},
        {"Walk_Bwd_L_Loop",
         Anim::Vec3{0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeLeft),
         0.0F},
        {"Walk_Bwd_R_Loop",
         Anim::Vec3{-0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeRight),
         0.0F},

        // Jog (UAL1 full library, already present in the base asset).
        // 与 Walk 一样留 0，由数据库逐片段测量；奔跑八向的步幅并不相同，
        // 统一写 2.8 会让转向/侧向奔跑的播放率与位移脱节。
        {"Jog_Fwd_Loop", Anim::Vec3{0.0F, 0.0F, 1.0F}, 0U, 0.0F},
        {"Jog_Fwd_L_Loop", Anim::Vec3{0.7071068F, 0.0F, 0.7071068F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 0.0F},
        {"Jog_Fwd_R_Loop", Anim::Vec3{-0.7071068F, 0.0F, 0.7071068F}, Anim::ToMask(Anim::ClipTag::StrafeRight), 0.0F},
        {"Jog_Left_Loop", Anim::Vec3{1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 0.0F},
        {"Jog_Right_Loop", Anim::Vec3{-1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeRight), 0.0F},
        {"Jog_Bwd_Loop", Anim::Vec3{0.0F, 0.0F, -1.0F}, Anim::ToMask(Anim::ClipTag::Backward), 0.0F},
        {"Jog_Bwd_L_Loop",
         Anim::Vec3{0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeLeft),
         0.0F},
        {"Jog_Bwd_R_Loop",
         Anim::Vec3{-0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeRight),
         0.0F},

        // Crouch (UAL1 full library).
        {"Crouch_Fwd_Loop", Anim::Vec3{0.0F, 0.0F, 1.0F}, 0U, 1.0F},
        {"Crouch_Fwd_L_Loop", Anim::Vec3{0.7071068F, 0.0F, 0.7071068F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 1.0F},
        {"Crouch_Fwd_R_Loop",
         Anim::Vec3{-0.7071068F, 0.0F, 0.7071068F},
         Anim::ToMask(Anim::ClipTag::StrafeRight),
         1.0F},
        {"Crouch_Left_Loop", Anim::Vec3{1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeLeft), 1.0F},
        {"Crouch_Right_Loop", Anim::Vec3{-1.0F, 0.0F, 0.0F}, Anim::ToMask(Anim::ClipTag::StrafeRight), 1.0F},
        {"Crouch_Bwd_Loop", Anim::Vec3{0.0F, 0.0F, -1.0F}, Anim::ToMask(Anim::ClipTag::Backward), 1.0F},
        {"Crouch_Bwd_L_Loop",
         Anim::Vec3{0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeLeft),
         1.0F},
        {"Crouch_Bwd_R_Loop",
         Anim::Vec3{-0.7071068F, 0.0F, -0.7071068F},
         Anim::ToMask(Anim::ClipTag::Backward) | Anim::ToMask(Anim::ClipTag::StrafeRight),
         1.0F},
    };

    /** @brief 原生 one-shot：转身、Run/Jog 起止、Sprint 进出、蹲伏进出。 */
    struct NativeActionClip
    {
        const char* Name;
        std::uint32_t ExtraTags;
    };

    const NativeActionClip NativeActionClips[] = {
        {"Turn90_L", Anim::ToMask(Anim::ClipTag::TurnLeft) | Anim::ToMask(Anim::ClipTag::Turn90)},
        {"Turn90_R", Anim::ToMask(Anim::ClipTag::TurnRight) | Anim::ToMask(Anim::ClipTag::Turn90)},
        {"Turn180_L", Anim::ToMask(Anim::ClipTag::TurnLeft) | Anim::ToMask(Anim::ClipTag::Turn180)},
        {"Turn180_R", Anim::ToMask(Anim::ClipTag::TurnRight) | Anim::ToMask(Anim::ClipTag::Turn180)},
        // Run 起跑/收跑；缺失时由 ResolveSprintProfile 降级为循环+斜坡。
        {"Run_Start", 0U},
        {"Run_Enter", 0U},
        {"Run_Entry", 0U},
        {"Run_Stop", 0U},
        {"Run_End", 0U},
        {"Run_Exit", 0U},
        {"Jog_Start", 0U},
        {"Jog_Enter", 0U},
        {"Jog_Fwd_L_Enter", 0U},
        {"Jog_Fwd_R_Enter", 0U},
        {"Jog_Entry", 0U},
        {"Jog_Stop", 0U},
        {"Jog_End", 0U},
        {"Jog_Exit", 0U},
        {"Crouch_Enter", 0U},
        {"Crouch_Exit", 0U},
    };

    bool BuildMotionAssets(AnimationPlayer& InOutPlayer,
                           const Asset::GltfAsset& InAsset,
                           MotionAssets& OutAssets,
                           std::string& OutError)
    {
        OutAssets = MotionAssets{};
        OutError.clear();

        const std::vector<int32_t>& jointNodes{InAsset.Skin.JointNodes};
        if (jointNodes.empty() || (InAsset.NodeTransforms.size() != InAsset.NodeParents.size()))
        {
            OutError = "资产缺少骨架或节点层级";
            return false;
        }

        std::vector<int32_t> jointByNode(InAsset.NodeNames.size(), Anim::InvalidJoint);
        for (std::size_t joint{0U}; joint < jointNodes.size(); ++joint)
        {
            const int32_t node{jointNodes[joint]};
            if ((node < 0) || (node >= static_cast<int32_t>(jointByNode.size())))
            {
                OutError = "关节节点索引越界";
                return false;
            }
            jointByNode[static_cast<std::size_t>(node)] = static_cast<int32_t>(joint);
        }

        Anim::Skeleton& skeleton{OutAssets.Skeleton};
        skeleton.Joints.resize(jointNodes.size());
        skeleton.RootJoint = Anim::InvalidJoint;
        for (std::size_t joint{0U}; joint < jointNodes.size(); ++joint)
        {
            const int32_t node{jointNodes[joint]};
            Anim::Joint& output{skeleton.Joints[joint]};
            output.Name = InAsset.NodeNames[static_cast<std::size_t>(node)];
            output.BindLocal = ToAnim(InAsset.NodeTransforms[static_cast<std::size_t>(node)]);
            const int32_t parentNode{InAsset.NodeParents[static_cast<std::size_t>(node)]};
            output.Parent = (parentNode >= 0) ? jointByNode[static_cast<std::size_t>(parentNode)] : Anim::InvalidJoint;
            if (output.Parent < 0)
            {
                if (skeleton.RootJoint < 0)
                {
                    skeleton.RootJoint = static_cast<int32_t>(joint);
                }
                else
                {
                    OutError = "骨架存在多个根关节";
                    return false;
                }
            }
        }
        if (skeleton.RootJoint < 0)
        {
            OutError = "骨架没有根关节";
            return false;
        }

        const auto findJoint = [&skeleton](const char* InName) noexcept { return skeleton.FindJoint(InName); };
        skeleton.SimulatedBone = findJoint("spine_03");
        if (skeleton.SimulatedBone < 0)
        {
            skeleton.SimulatedBone = findJoint("spine_02");
        }
        if (skeleton.SimulatedBone < 0)
        {
            skeleton.SimulatedBone = findJoint("pelvis");
        }
        skeleton.HipJoint = findJoint("pelvis");
        if (skeleton.HipJoint < 0)
        {
            skeleton.HipJoint = skeleton.SimulatedBone;
        }

        const int32_t leftToe{InAsset.FindNode("ball_l")};
        const int32_t rightToe{InAsset.FindNode("ball_r")};
        if (leftToe < 0 || rightToe < 0)
        {
            OutError = "资产缺少左右足骨（ball_l / ball_r）";
            return false;
        }
        AddFoot(InAsset, jointNodes, "left", "thigh_l", "calf_l", "foot_l", "ball_l", skeleton);
        AddFoot(InAsset, jointNodes, "right", "thigh_r", "calf_r", "foot_r", "ball_r", skeleton);
        if (skeleton.Feet.size() < 2U)
        {
            OutError = "资产缺少完整的左右足链";
            return false;
        }
        if (!skeleton.BuildParentOrder())
        {
            OutError = "骨架父子序无效";
            return false;
        }

        OutAssets.JointNodes = jointNodes;
        const char* clipNames[] = {"Idle_Loop",
                                   "Run_Loop",
                                   "Run_Fwd_Loop",
                                   "Jog_Loop",
                                   "Crouch_Idle_Loop",
                                   "Jump_Start",
                                   "Jump_Loop",
                                   "Jump_Land",
                                   "Roll",
                                   "Swim_Fwd_Loop",
                                   "Swim_Idle_Loop"};
        const int32_t savedClip{InOutPlayer.GetClipIndex()};
        const float savedTime{InOutPlayer.GetTime()};
        std::vector<Math::Mat4> scratch{};
        std::vector<int32_t> baseAssetIndices{};

        const auto appendAssetClip = [&](const char* InClipName, std::uint32_t InExtraTags) -> int32_t
        {
            const int32_t assetClip{InAsset.FindAnimation(InClipName)};
            if (assetClip < 0)
            {
                return -1;
            }
            const Asset::AnimationClip& source{InAsset.Animations[static_cast<std::size_t>(assetClip)]};
            if (!(source.Duration > 0.0F))
            {
                return -1;
            }
            Anim::ClipData clip{};
            clip.Name = InClipName;
            clip.Duration = source.Duration;
            clip.SampleRate = 60.0F;
            clip.Looping = source.Name.find("Loop") != std::string::npos;
            clip.Tags = TagsForClip(source.Name) | InExtraTags;
            clip.RootPolicy = Anim::RootMotionPolicy::Auto;
            clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 1.0F};
            const float nominalSpeed{
                Anim::HasTag(clip.Tags, Anim::ClipTag::Walk)
                    ? 1.0F
                    : ((Anim::HasTag(clip.Tags, Anim::ClipTag::Jog) || Anim::HasTag(clip.Tags, Anim::ClipTag::Run))
                           ? 2.8F
                           : 8.0F)};
            const std::string name{InClipName};
            if (Anim::HasTag(InExtraTags, Anim::ClipTag::Backward))
            {
                clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, -1.0F};
                clip.InPlaceSpeedMps = nominalSpeed;
            }
            else if (Anim::HasTag(InExtraTags, Anim::ClipTag::StrafeLeft))
            {
                clip.InPlaceDirection = Anim::Vec3{-1.0F, 0.0F, 0.0F};
                clip.InPlaceSpeedMps = nominalSpeed;
            }
            else if (Anim::HasTag(InExtraTags, Anim::ClipTag::StrafeRight))
            {
                clip.InPlaceDirection = Anim::Vec3{1.0F, 0.0F, 0.0F};
                clip.InPlaceSpeedMps = nominalSpeed;
            }
            const int32_t frameCount{clip.Looping
                                         ? std::max(2, static_cast<int>(std::lround(source.Duration * 60.0F)))
                                         : std::max(2, static_cast<int>(std::lround(source.Duration * 60.0F)) + 1)};
            clip.Frames.resize(static_cast<std::size_t>(frameCount));
            InOutPlayer.SetClip(assetClip, clip.Looping);
            for (int32_t frame{0}; frame < frameCount; ++frame)
            {
                const float time{clip.Looping
                                     ? source.Duration * static_cast<float>(frame) / static_cast<float>(frameCount)
                                     : std::min(source.Duration, static_cast<float>(frame) / 60.0F)};
                // AnimationPlayer::SetTime 会对所有片段取 fmod；非循环片段的最后一帧
                // 若正好采样在 duration 上会被折回第 0 帧，导致 one-shot 末尾姿势跳回起点。
                // 采样到 duration 前 0.1 ms，既保留末帧姿势，又不触发回绕。
                const float sampleTime{clip.Looping ? time : std::min(time, std::max(0.0F, source.Duration - 1.0e-4F))};
                InOutPlayer.SetTime(sampleTime);
                InOutPlayer.Evaluate(scratch);
                Anim::ClipFrame& clipFrame{clip.Frames[static_cast<std::size_t>(frame)]};
                clipFrame.Local.resize(jointNodes.size());
                for (std::size_t joint{0U}; joint < jointNodes.size(); ++joint)
                {
                    Asset::NodeTrs local{};
                    if (InOutPlayer.GetNodeLocalTransform(jointNodes[joint], local))
                    {
                        clipFrame.Local[joint] = ToAnim(local);
                    }
                }
            }
            OutAssets.AssetClipIndices.push_back(assetClip);
            OutAssets.ClipNames.emplace_back(InClipName);
            OutAssets.Clips.push_back(std::move(clip));
            return assetClip;
        };

        for (const char* clipName : clipNames)
        {
            const int32_t assetClip{appendAssetClip(clipName, 0U)};
            if (assetClip >= 0)
            {
                baseAssetIndices.push_back(assetClip);
            }
        }

        // UAL1/UAL2 原生八向片段优先；只有仍缺失的档位才由
        // AddDirectionalVariants() 生成运行时占位。
        for (const NativeDirectionalClip& spec : NativeDirectionalClips)
        {
            const int32_t assetClip{appendAssetClip(spec.Name, spec.ExtraTags)};
            if (assetClip < 0)
            {
                continue;
            }
            Anim::ClipData& clip{OutAssets.Clips.back()};
            clip.InPlaceDirection = spec.Direction;
            clip.InPlaceFacing = Anim::Vec3{0.0F, 0.0F, 1.0F};
            clip.InPlaceSpeedMps = spec.InPlaceSpeedMps;
        }

        // 自定义模型可能只有 UAL1 的 Walk_Loop，没有 UAL2 的八向 Walk。
        // 这时至少保留一个正向前进的 Walk，避免 MM 数据库完全没有 Walk 候选；
        // 数据库里命名为 Walk_Fwd_Loop 以便搜索/统计；AssetClipIndices 仍指回 Walk_Loop 资产。
        const bool hasWalkClip{std::any_of(OutAssets.Clips.begin(),
                                           OutAssets.Clips.end(),
                                           [](const Anim::ClipData& InClip)
                                           { return Anim::HasTag(InClip.Tags, Anim::ClipTag::Walk); })};
        if (!hasWalkClip && (InAsset.FindAnimation("Walk_Loop") >= 0))
        {
            if (appendAssetClip("Walk_Loop", 0U) >= 0)
            {
                Anim::ClipData& clip{OutAssets.Clips.back()};
                clip.Name = "Walk_Fwd_Loop";
                if (!OutAssets.ClipNames.empty())
                {
                    OutAssets.ClipNames.back() = clip.Name;
                }
                clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 1.0F};
                clip.InPlaceFacing = Anim::Vec3{0.0F, 0.0F, 1.0F};
                clip.InPlaceSpeedMps = 1.0F;
            }
        }

        // 移动转向的 Lean 循环：与 8 向 Jog 同相位的左右倾斜变体。它们只由
        // Turn-in-Place 混合按相位采样，不进常规 8 向搜索（Lab 在 ExcludedTags 里排除）。
        struct NativeLeanClip
        {
            const char* Name;
            std::uint32_t ExtraTags;
        };
        constexpr NativeLeanClip NativeLeanClips[] = {
            {"Jog_Fwd_LeanL_Loop", Anim::ToMask(Anim::ClipTag::LeanLeft)},
            {"Jog_Fwd_LeanR_Loop", Anim::ToMask(Anim::ClipTag::LeanRight)},
        };
        for (const NativeLeanClip& spec : NativeLeanClips)
        {
            if (appendAssetClip(spec.Name, spec.ExtraTags) < 0)
            {
                continue;
            }
            Anim::ClipData& clip{OutAssets.Clips.back()};
            clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 1.0F};
            clip.InPlaceSpeedMps = 0.0F;
        }

        // 原生 one-shot：转身、Run/Jog 起止、Sprint 进出、蹲伏进出。它们没有水平根方向，
        // 由动作本身的 root rotation 提供转向。
        for (const NativeActionClip& spec : NativeActionClips)
        {
            const int32_t assetClip{appendAssetClip(spec.Name, spec.ExtraTags)};
            if (assetClip < 0)
            {
                continue;
            }
            Anim::ClipData& clip{OutAssets.Clips.back()};
            clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 0.0F};
            clip.InPlaceSpeedMps = 0.0F;
        }

        AddDirectionalVariants(
            skeleton, OutAssets.Clips, baseAssetIndices, OutAssets.AssetClipIndices, OutAssets.ClipNames);

        InOutPlayer.SetClip(savedClip);
        InOutPlayer.SetTime(savedTime);

        // UAL 的足骨（foot/ball）在模型空间高于鞋底约 6–8 cm；若直接把趾/跟骨平均当脚底，
        // 地面重基会把整根向下拉 7 cm，脚锁随后因腿长不足而释放。这里用片段里的最低足骨点
        // 标定每条腿的模型空间鞋底偏移；真实引擎接入时可由足部包围盒/网格拟合给出同一量。
        const Anim::ClipData* calibrationClip{nullptr};
        for (const Anim::ClipData& clip : OutAssets.Clips)
        {
            if (Anim::HasTag(clip.Tags, Anim::ClipTag::Idle))
            {
                calibrationClip = &clip;
                break;
            }
        }
        if (calibrationClip == nullptr && !OutAssets.Clips.empty())
        {
            calibrationClip = &OutAssets.Clips.front();
        }
        for (Anim::FootDefinition& foot : OutAssets.Skeleton.Feet)
        {
            float lowest{std::numeric_limits<float>::max()};
            if (calibrationClip != nullptr)
            {
                for (const Anim::ClipFrame& frame : calibrationClip->Frames)
                {
                    Anim::Pose pose{};
                    pose.Local = frame.Local;
                    pose.ComputeGlobals(OutAssets.Skeleton);
                    if ((foot.Toe >= 0) && (foot.Heel >= 0))
                    {
                        const Anim::Vec3 reference{(pose.JointPosition(foot.Toe) + pose.JointPosition(foot.Heel)) *
                                                   0.5F};
                        lowest = std::min(lowest, reference.Y);
                    }
                }
            }
            if (std::isfinite(lowest))
            {
                foot.SoleOffset = Anim::Vec3{0.0F, std::clamp(-lowest, -0.20F, 0.20F), 0.0F};
                std::printf("animation runtime: foot %s sole offset=%.4f m\n", foot.Name.c_str(), foot.SoleOffset.Y);
            }
        }

        if (OutAssets.Clips.empty())
        {
            OutError = "没有可用的动画片段";
            return false;
        }
        std::printf("animation runtime: skeleton %zu joints / %zu feet, sampled %zu clips\n",
                    skeleton.Joints.size(),
                    skeleton.Feet.size(),
                    OutAssets.Clips.size());
        return true;
    }

    Anim::DatabaseBuildResult BuildMotionDatabase(const MotionAssets& InAssets, Anim::MotionDatabase& OutDatabase)
    {
        Anim::DatabaseBuildOptions options{};
        options.FrameRate = 60.0F;
        options.ContactHeightMeters = 0.04F;
        options.ContactVerticalSpeedMps = 0.60F;
        return Anim::DatabaseBuilder::Build(InAssets.Skeleton, InAssets.Clips, options, OutDatabase);
    }

    bool AppendRootMotionTurnClips(MotionAssets& InOutAssets,
                                   const Asset::GltfAsset& InPrimaryAsset,
                                   const Asset::GltfAsset& InRootMotionAsset,
                                   std::string& OutError)
    {
        if (InOutAssets.Skeleton.Joints.empty() || (InOutAssets.Skeleton.RootJoint < 0))
        {
            OutError = "RM turn: 主骨架为空";
            return false;
        }
        constexpr const char* TurnNames[4]{"Turn90_L", "Turn90_R", "Turn180_L", "Turn180_R"};
        AnimationPlayer player{};
        player.Initialize(InRootMotionAsset);
        std::vector<Math::Mat4> scratch{};

        std::vector<Anim::ClipData> clips{};
        std::vector<int32_t> assetIndices{};
        std::vector<std::string> names{};
        clips.reserve(InOutAssets.Clips.size() + 4U);
        assetIndices.reserve(InOutAssets.AssetClipIndices.size() + 4U);
        names.reserve(InOutAssets.ClipNames.size() + 4U);
        for (std::size_t index{0U}; index < InOutAssets.Clips.size(); ++index)
        {
            const std::string& name{InOutAssets.Clips[index].Name};
            if (((name.find("Turn90") != std::string::npos) || (name.find("Turn180") != std::string::npos)) &&
                (InOutAssets.Clips[index].RootPolicy != Anim::RootMotionPolicy::Extract))
            {
                continue;
            }
            clips.push_back(InOutAssets.Clips[index]);
            if (index < InOutAssets.AssetClipIndices.size())
            {
                assetIndices.push_back(InOutAssets.AssetClipIndices[index]);
            }
            if (index < InOutAssets.ClipNames.size())
            {
                names.push_back(InOutAssets.ClipNames[index]);
            }
        }

        for (const char* name : TurnNames)
        {
            const bool alreadyRootMotion{std::any_of(
                clips.begin(),
                clips.end(),
                [name](const Anim::ClipData& InClip)
                { return (InClip.Name == name) && (InClip.RootPolicy == Anim::RootMotionPolicy::Extract); })};
            if (alreadyRootMotion)
            {
                continue;
            }
            const int32_t rmClip{InRootMotionAsset.FindAnimation(name)};
            if (rmClip < 0)
            {
                continue;
            }
            const Asset::AnimationClip& source{InRootMotionAsset.Animations[static_cast<std::size_t>(rmClip)]};
            if (!(source.Duration > 0.0F))
            {
                continue;
            }
            Anim::ClipData clip{};
            clip.Name = name;
            clip.Duration = source.Duration;
            clip.SampleRate = 60.0F;
            clip.Looping = false;
            clip.RootPolicy = Anim::RootMotionPolicy::Extract;
            clip.InPlaceSpeedMps = 0.0F;
            clip.InPlaceDirection = Anim::Vec3{0.0F, 0.0F, 0.0F};
            const bool turnLeft{std::string{name}.find("_L") != std::string::npos};
            clip.Tags = Anim::ToMask(turnLeft ? Anim::ClipTag::TurnLeft : Anim::ClipTag::TurnRight) |
                        Anim::ToMask((std::string{name}.find("180") != std::string::npos) ? Anim::ClipTag::Turn180
                                                                                          : Anim::ClipTag::Turn90);
            const std::uint32_t frameCount{
                std::max(2U, static_cast<std::uint32_t>(std::lround(source.Duration * 60.0F)) + 1U)};
            clip.Frames.resize(frameCount);
            clip.AuthoredRootYaw.resize(frameCount);
            player.SetClip(rmClip, false);
            for (std::uint32_t frame{0U}; frame < frameCount; ++frame)
            {
                const float time{
                    std::min(static_cast<float>(frame) / 60.0F, std::max(0.0F, source.Duration - 1.0e-4F))};
                player.SetTime(time);
                player.Evaluate(scratch);
                Anim::ClipFrame& clipFrame{clip.Frames[frame]};
                clipFrame.Local.resize(InOutAssets.Skeleton.Joints.size());
                for (std::size_t joint{0U}; joint < InOutAssets.Skeleton.Joints.size(); ++joint)
                {
                    const int32_t node{InRootMotionAsset.FindNode(InOutAssets.Skeleton.Joints[joint].Name.c_str())};
                    if (node < 0)
                    {
                        OutError = "RM turn: 缺少关节 " + InOutAssets.Skeleton.Joints[joint].Name;
                        return false;
                    }
                    Asset::NodeTrs local{};
                    if (!player.GetNodeLocalTransform(node, local))
                    {
                        OutError = "RM turn: 采样关节失败";
                        return false;
                    }
                    clipFrame.Local[joint] = ToAnim(local);
                }

                Anim::Pose pose{};
                pose.Local = clipFrame.Local;
                pose.ComputeGlobals(InOutAssets.Skeleton);
                const std::int32_t simBone{(InOutAssets.Skeleton.SimulatedBone >= 0)
                                               ? InOutAssets.Skeleton.SimulatedBone
                                               : InOutAssets.Skeleton.RootJoint};
                const Anim::Vec3 forward{Anim::Rotate(pose.JointRotation(simBone), Anim::Vec3{0.0F, 0.0F, 1.0F})};
                const float yaw{Anim::YawFromDirection(forward)};
                clip.AuthoredRootYaw[frame] = yaw;

                // 从 pose 里剥掉 root yaw：运行时用 RootYawDelta 驱动角色 yaw，
                // 避免“动画转 90° + 控制器再转 90°”的双转。剥到**绑定朝向**，
                // 不是世界 0：UAL 的绑定根骨朝 -Z，剥到世界 0 会让 Turn 片段的
                // 姿势相对 Idle/Walk 翻 180°，片段一开始身体就“回正/转回去”。
                const Anim::Vec3 bindForward{
                    Anim::Rotate(InOutAssets.Skeleton.GetBindGlobal(simBone).Rotation, Anim::Vec3{0.0F, 0.0F, 1.0F})};
                const float bindYaw{Anim::YawFromDirection(bindForward)};
                const float relativeYaw{std::remainder(yaw - bindYaw, 6.2831853F)};
                Anim::Transform& root{clipFrame.Local[static_cast<std::size_t>(InOutAssets.Skeleton.RootJoint)]};
                const Anim::Quat strip{Anim::FromAxisAngle(Anim::UpAxis, -relativeYaw)};
                root.Rotation = Anim::Normalize(strip * root.Rotation);
                root.Translation = Anim::Rotate(strip, root.Translation);
            }
            assetIndices.push_back(InPrimaryAsset.FindAnimation(name));
            names.emplace_back(name);
            clips.push_back(std::move(clip));
        }

        InOutAssets.Clips = std::move(clips);
        InOutAssets.AssetClipIndices = std::move(assetIndices);
        InOutAssets.ClipNames = std::move(names);
        return true;
    }

    bool ApplyMotionPose(AnimationPlayer& InOutPlayer,
                         const Asset::GltfAsset& InAsset,
                         const MotionAssets& InAssets,
                         const Anim::Pose& InPose,
                         std::vector<Math::Mat4>& OutJointMatrices)
    {
        if (InPose.Local.size() != InAssets.JointNodes.size())
        {
            return false;
        }
        std::vector<Asset::NodeTrs> nodes{InAsset.NodeTransforms};
        for (std::size_t joint{0U}; joint < InAssets.JointNodes.size(); ++joint)
        {
            const int32_t node{InAssets.JointNodes[joint]};
            if ((node < 0) || (node >= static_cast<int32_t>(nodes.size())))
            {
                continue;
            }
            nodes[static_cast<std::size_t>(node)] = ToAsset(InPose.Local[joint]);
        }
        InOutPlayer.ApplyLocalTransforms(nodes, OutJointMatrices);
        return true;
    }

    int32_t GetAssetClipIndex(const MotionAssets& InAssets, std::uint32_t InDatabaseClip) noexcept
    {
        return (InDatabaseClip < InAssets.AssetClipIndices.size()) ? InAssets.AssetClipIndices[InDatabaseClip] : -1;
    }
}  // namespace Cbl::Demo::Animation
