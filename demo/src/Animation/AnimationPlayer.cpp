// Copyright (C) 2026 游戏极客工作室. All Rights Reserved.
//
// @file AnimationPlayer.cpp
// @brief 骨骼动画求值的实现。

#include <Animation/AnimationPlayer.h>

#include <cmath>

namespace Cbl::Demo::Animation
{
namespace
{
/// 在关键帧时间序列上定位区间与插值系数。
void FindKeyframe(
    const std::vector<float>& InTimes, float InTime, size_t& OutLower, size_t& OutUpper, float& OutAlpha) noexcept
{
    OutLower = 0;
    OutUpper = 0;
    OutAlpha = 0.0F;

    if (InTimes.empty())
    {
        return;
    }

    if (InTime <= InTimes.front())
    {
        OutUpper = 0;
        return;
    }

    if (InTime >= InTimes.back())
    {
        OutLower = InTimes.size() - 1;
        OutUpper = OutLower;
        return;
    }

    // 关键帧数量有限，用二分定位足够。
    size_t Low{0};
    size_t High{InTimes.size() - 1};
    while ((High - Low) > 1)
    {
        const size_t Middle{(Low + High) / 2};
        if (InTimes[Middle] <= InTime)
        {
            Low = Middle;
        }
        else
        {
            High = Middle;
        }
    }

    OutLower = Low;
    OutUpper = High;

    const float Span{InTimes[High] - InTimes[Low]};
    OutAlpha = (Span > 0.0F) ? ((InTime - InTimes[Low]) / Span) : 0.0F;
}

/// 线性插值。
[[nodiscard]] float Lerp(float InFrom, float InTo, float InAlpha) noexcept
{
    return InFrom + ((InTo - InFrom) * InAlpha);
}
}  // namespace

void AnimationPlayer::Initialize(const Asset::GltfAsset& InAsset) noexcept
{
    BoundAsset = &InAsset;

    const size_t NodeCount{InAsset.NodeLocalTransforms.size()};
    Translations = InAsset.NodeTranslations;
    Rotations = InAsset.NodeRotations;
    Scales = InAsset.NodeScales;
    Locals.assign(NodeCount, Math::Identity());
    Globals.assign(NodeCount, Math::Identity());
    Resolved.assign(NodeCount, 0U);

    ClipIndex = -1;
    Time = 0.0F;
}

void AnimationPlayer::SetClip(int32_t InClipIndex) noexcept
{
    ClipIndex = InClipIndex;
    Time = 0.0F;
}

void AnimationPlayer::SetTime(float InTimeSeconds) noexcept
{
    const float Duration{GetDuration()};
    if (Duration <= 0.0F)
    {
        Time = 0.0F;
        return;
    }

    Time = std::fmod(InTimeSeconds, Duration);
    if (Time < 0.0F)
    {
        Time += Duration;
    }
}

void AnimationPlayer::Advance(float InDeltaSeconds) noexcept
{
    SetTime(Time + InDeltaSeconds);
}

float AnimationPlayer::GetTime() const noexcept
{
    return Time;
}

float AnimationPlayer::GetDuration() const noexcept
{
    if ((BoundAsset == nullptr) || (ClipIndex < 0) ||
        (ClipIndex >= static_cast<int32_t>(BoundAsset->Animations.size())))
    {
        return 0.0F;
    }
    return BoundAsset->Animations[static_cast<size_t>(ClipIndex)].Duration;
}

const std::vector<Math::Mat4>& AnimationPlayer::GetNodeGlobals() const noexcept
{
    return Globals;
}

Math::Mat4 AnimationPlayer::ResolveGlobal(int32_t InNode) noexcept
{
    if ((InNode < 0) || (InNode >= static_cast<int32_t>(Globals.size())))
    {
        return Math::Identity();
    }

    const size_t Node{static_cast<size_t>(InNode)};
    if (Resolved[Node] != 0U)
    {
        return Globals[Node];
    }

    // 先置位，避免层级异常时无限递归。
    Resolved[Node] = 1U;

    const int32_t Parent{BoundAsset->NodeParents[Node]};
    const Math::Mat4 Result{
        (Parent >= 0) ? (ResolveGlobal(Parent) * Locals[Node]) : Locals[Node]};

    Globals[Node] = Result;
    return Result;
}

void AnimationPlayer::Evaluate(std::vector<Math::Mat4>& OutJointMatrices) noexcept
{
    if (BoundAsset == nullptr)
    {
        return;
    }

    const Asset::GltfAsset& Asset{*BoundAsset};

    // ===== 1) 复位到绑定姿势 =====
    Translations = Asset.NodeTranslations;
    Rotations = Asset.NodeRotations;
    Scales = Asset.NodeScales;

    const size_t NodeCount{Translations.size()};

    // ===== 2) 用当前动画通道覆盖 =====
    if ((ClipIndex >= 0) && (ClipIndex < static_cast<int32_t>(Asset.Animations.size())))
    {
        const Asset::AnimationClip& Clip{Asset.Animations[static_cast<size_t>(ClipIndex)]};

        for (const Asset::AnimationChannel& Channel : Clip.Channels)
        {
            if ((Channel.TargetNode < 0) || (Channel.TargetNode >= static_cast<int32_t>(NodeCount)) ||
                (Channel.ComponentCount <= 0) || Channel.Times.empty())
            {
                continue;
            }

            size_t Lower{0};
            size_t Upper{0};
            float Alpha{0.0F};
            FindKeyframe(Channel.Times, Time, Lower, Upper, Alpha);

            const size_t Components{static_cast<size_t>(Channel.ComponentCount)};
            const size_t Node{static_cast<size_t>(Channel.TargetNode)};

            const auto ComponentAt = [&Channel, Components](size_t InKey, size_t InComponent) -> float
            {
                return Channel.Values[(InKey * Components) + InComponent];
            };

            switch (Channel.Path)
            {
                case Asset::EAnimationPath::Translation:
                    Translations[Node] = Math::Vec3{
                        Lerp(ComponentAt(Lower, 0U), ComponentAt(Upper, 0U), Alpha),
                        Lerp(ComponentAt(Lower, 1U), ComponentAt(Upper, 1U), Alpha),
                        Lerp(ComponentAt(Lower, 2U), ComponentAt(Upper, 2U), Alpha)};
                    break;

                case Asset::EAnimationPath::Rotation:
                {
                    const Math::Quat From{Math::FromXyzw(
                        ComponentAt(Lower, 0U),
                        ComponentAt(Lower, 1U),
                        ComponentAt(Lower, 2U),
                        ComponentAt(Lower, 3U))};
                    const Math::Quat To{Math::FromXyzw(
                        ComponentAt(Upper, 0U),
                        ComponentAt(Upper, 1U),
                        ComponentAt(Upper, 2U),
                        ComponentAt(Upper, 3U))};
                    Rotations[Node] = Math::SafeSlerp(From, To, Alpha);
                    break;
                }

                case Asset::EAnimationPath::Scale:
                    Scales[Node] = Math::Vec3{
                        Lerp(ComponentAt(Lower, 0U), ComponentAt(Upper, 0U), Alpha),
                        Lerp(ComponentAt(Lower, 1U), ComponentAt(Upper, 1U), Alpha),
                        Lerp(ComponentAt(Lower, 2U), ComponentAt(Upper, 2U), Alpha)};
                    break;
            }
        }
    }

    // ===== 3) 组合局部变换并解算全局变换 =====
    for (size_t Node{0}; Node < NodeCount; ++Node)
    {
        Locals[Node] = Math::ComposeTrs(Translations[Node], Rotations[Node], Scales[Node]);
        Resolved[Node] = 0U;
    }

    for (size_t Node{0}; Node < NodeCount; ++Node)
    {
        (void)ResolveGlobal(static_cast<int32_t>(Node));
    }

    // ===== 4) 关节矩阵 = 网格节点全局逆 × 关节全局 × 逆绑定矩阵 =====
    const size_t JointCount{Asset.Skin.JointNodes.size()};
    OutJointMatrices.resize(JointCount);

    const Math::Mat4 MeshInverse{
        (Asset.MeshNodeIndex >= 0) && (Asset.MeshNodeIndex < static_cast<int32_t>(Globals.size()))
            ? glm::inverse(Globals[static_cast<size_t>(Asset.MeshNodeIndex)])
            : Math::Identity()};

    for (size_t Joint{0}; Joint < JointCount; ++Joint)
    {
        const int32_t JointNode{Asset.Skin.JointNodes[Joint]};
        const Math::Mat4 JointGlobal{
            ((JointNode >= 0) && (JointNode < static_cast<int32_t>(Globals.size())))
                ? Globals[static_cast<size_t>(JointNode)]
                : Math::Identity()};

        OutJointMatrices[Joint] = MeshInverse * JointGlobal * Asset.Skin.InverseBindMatrices[Joint];
    }
}
}  // namespace Cbl::Demo::Animation
