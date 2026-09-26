// CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationPlayer.cpp
 * @brief 骨骼动画求值的实现。
 */

#include <Animation/AnimationPlayer.h>

#include <cmath>

namespace Cbl::Demo::Animation
{
    namespace
    {
        /** 一次采样的关键帧区间与插值系数。 */
        struct KeyframeSpan
        {
            size_t Lower{0};
            size_t Upper{0};
            float Alpha{0.0F};
        };

        /** 线性插值。 */
        [[nodiscard]] float Lerp(float InFrom, float InTo, float InAlpha) noexcept
        {
            return InFrom + ((InTo - InFrom) * InAlpha);
        }

        /** 在关键帧时间序列上定位区间与插值系数。 */
        [[nodiscard]] KeyframeSpan FindKeyframe(const std::vector<float>& InTimes, float InTime) noexcept
        {
            KeyframeSpan Span{};

            if (InTimes.empty())
            {
                return Span;
            }

            if (InTime <= InTimes.front())
            {
                return Span;
            }

            if (InTime >= InTimes.back())
            {
                Span.Lower = InTimes.size() - 1;
                Span.Upper = Span.Lower;
                return Span;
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

            Span.Lower = Low;
            Span.Upper = High;

            const float Duration{InTimes[High] - InTimes[Low]};
            Span.Alpha = (Duration > 0.0F) ? ((InTime - InTimes[Low]) / Duration) : 0.0F;
            return Span;
        }

        /** 取一条通道在指定关键帧上的某个分量。 */
        [[nodiscard]] float ComponentAt(const Asset::AnimationChannel& InChannel,
                                        size_t InKey,
                                        size_t InComponent) noexcept
        {
            return InChannel.Values[(InKey * static_cast<size_t>(InChannel.ComponentCount)) + InComponent];
        }

        /** 采样三分量通道（平移或缩放）。 */
        [[nodiscard]] Math::Vec3 SampleVector3(const Asset::AnimationChannel& InChannel,
                                               const KeyframeSpan& InSpan) noexcept
        {
            return Math::Vec3{
                Lerp(ComponentAt(InChannel, InSpan.Lower, 0U), ComponentAt(InChannel, InSpan.Upper, 0U), InSpan.Alpha),
                Lerp(ComponentAt(InChannel, InSpan.Lower, 1U), ComponentAt(InChannel, InSpan.Upper, 1U), InSpan.Alpha),
                Lerp(ComponentAt(InChannel, InSpan.Lower, 2U), ComponentAt(InChannel, InSpan.Upper, 2U), InSpan.Alpha)};
        }

        /** 采样旋转通道；glTF 的分量次序为 (x, y, z, w)。 */
        [[nodiscard]] Math::Quat SampleRotation(const Asset::AnimationChannel& InChannel,
                                                const KeyframeSpan& InSpan) noexcept
        {
            const Math::Quat From{Math::FromXyzw(ComponentAt(InChannel, InSpan.Lower, 0U),
                                                 ComponentAt(InChannel, InSpan.Lower, 1U),
                                                 ComponentAt(InChannel, InSpan.Lower, 2U),
                                                 ComponentAt(InChannel, InSpan.Lower, 3U))};

            const Math::Quat To{Math::FromXyzw(ComponentAt(InChannel, InSpan.Upper, 0U),
                                               ComponentAt(InChannel, InSpan.Upper, 1U),
                                               ComponentAt(InChannel, InSpan.Upper, 2U),
                                               ComponentAt(InChannel, InSpan.Upper, 3U))};

            return Math::SafeSlerp(From, To, InSpan.Alpha);
        }

        /** 采样一条通道并写入对应的 TRS 分量。 */
        void ApplyChannel(const Asset::AnimationChannel& InChannel, float InTime, Asset::NodeTrs& OutTrs) noexcept
        {
            if ((InChannel.ComponentCount <= 0) || InChannel.Times.empty())
            {
                return;
            }

            const KeyframeSpan Span{FindKeyframe(InChannel.Times, InTime)};

            switch (InChannel.Path)
            {
                case Asset::EAnimationPath::Translation:
                    OutTrs.Translation = SampleVector3(InChannel, Span);
                    break;

                case Asset::EAnimationPath::Rotation:
                    OutTrs.Rotation = SampleRotation(InChannel, Span);
                    break;

                case Asset::EAnimationPath::Scale:
                    OutTrs.Scale = SampleVector3(InChannel, Span);
                    break;
            }
        }
    }  // namespace

    void AnimationPlayer::Initialize(const Asset::GltfAsset& InAsset) noexcept
    {
        BoundAsset = &InAsset;

        const size_t NodeCount{InAsset.NodeLocalTransforms.size()};
        Nodes = InAsset.NodeTransforms;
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
        const Math::Mat4 Result{(Parent >= 0) ? (ResolveGlobal(Parent) * Locals[Node]) : Locals[Node]};

        Globals[Node] = Result;
        return Result;
    }

    void AnimationPlayer::ResetToBindPose() noexcept
    {
        Nodes = BoundAsset->NodeTransforms;
    }

    void AnimationPlayer::ApplyCurrentClip() noexcept
    {
        if ((ClipIndex < 0) || (ClipIndex >= static_cast<int32_t>(BoundAsset->Animations.size())))
        {
            return;
        }

        const Asset::AnimationClip& Clip{BoundAsset->Animations[static_cast<size_t>(ClipIndex)]};
        for (const Asset::AnimationChannel& Channel : Clip.Channels)
        {
            if ((Channel.TargetNode < 0) || (Channel.TargetNode >= static_cast<int32_t>(Nodes.size())))
            {
                continue;
            }

            ApplyChannel(Channel, Time, Nodes[static_cast<size_t>(Channel.TargetNode)]);
        }
    }

    void AnimationPlayer::ResolveAllGlobals() noexcept
    {
        for (size_t Node{0}; Node < Nodes.size(); ++Node)
        {
            Locals[Node] = Math::ComposeTrs(Nodes[Node].Translation, Nodes[Node].Rotation, Nodes[Node].Scale);
            Resolved[Node] = 0U;
        }

        for (size_t Node{0}; Node < Nodes.size(); ++Node)
        {
            (void)ResolveGlobal(static_cast<int32_t>(Node));
        }
    }

    void AnimationPlayer::BuildJointMatrices(std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        const size_t JointCount{BoundAsset->Skin.JointNodes.size()};
        OutJointMatrices.resize(JointCount);

        const Math::Mat4 MeshInverse{(BoundAsset->MeshNodeIndex >= 0) &&
                                             (BoundAsset->MeshNodeIndex < static_cast<int32_t>(Globals.size()))
                                         ? glm::inverse(Globals[static_cast<size_t>(BoundAsset->MeshNodeIndex)])
                                         : Math::Identity()};

        for (size_t Joint{0}; Joint < JointCount; ++Joint)
        {
            const int32_t JointNode{BoundAsset->Skin.JointNodes[Joint]};
            const Math::Mat4 JointGlobal{((JointNode >= 0) && (JointNode < static_cast<int32_t>(Globals.size())))
                                             ? Globals[static_cast<size_t>(JointNode)]
                                             : Math::Identity()};

            OutJointMatrices[Joint] = MeshInverse * JointGlobal * BoundAsset->Skin.InverseBindMatrices[Joint];
        }
    }

    void AnimationPlayer::Evaluate(std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if (BoundAsset == nullptr)
        {
            return;
        }

        ResetToBindPose();
        ApplyCurrentClip();
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
    }
}  // namespace Cbl::Demo::Animation
