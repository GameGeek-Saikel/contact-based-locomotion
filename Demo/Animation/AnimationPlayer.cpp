// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file AnimationPlayer.cpp
 * @brief 骨骼动画求值的实现。
 */

#include <Demo/Animation/AnimationPlayer.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace
{
    namespace Math = Cbl::Demo::Math;
    namespace Asset = Cbl::Demo::Asset;

    struct KeyframeSpan
    {
        size_t Lower{0};
        size_t Upper{0};
        float Alpha{0.0F};
    };

    [[nodiscard]] float Lerp(float InFrom, float InTo, float InAlpha) noexcept
    {
        return InFrom + ((InTo - InFrom) * InAlpha);
    }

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

    [[nodiscard]] float ComponentAt(const Asset::AnimationChannel& InChannel, size_t InKey, size_t InComponent) noexcept
    {
        return InChannel.Values[(InKey * static_cast<size_t>(InChannel.ComponentCount)) + InComponent];
    }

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

    void ApplyChannel(const Asset::AnimationChannel& InChannel, float InTime, Asset::NodeTrs& OutTrs) noexcept
    {
        if ((InChannel.ComponentCount <= 0) || InChannel.Times.empty())
        {
            return;
        }

        const KeyframeSpan Span{FindKeyframe(InChannel.Times, InTime)};

        switch (InChannel.Path)
        {
            case Asset::AnimationPath::Translation:
                OutTrs.Translation = SampleVector3(InChannel, Span);
                break;

            case Asset::AnimationPath::Rotation:
                OutTrs.Rotation = SampleRotation(InChannel, Span);
                break;

            case Asset::AnimationPath::Scale:
                OutTrs.Scale = SampleVector3(InChannel, Span);
                break;
        }
    }
}  // namespace

namespace Cbl::Demo::Animation
{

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

    void AnimationPlayer::SetClip(int32_t InClipIndex, bool InLooping) noexcept
    {
        ClipIndex = InClipIndex;
        Time = 0.0F;
        Looping = InLooping;
    }

    void AnimationPlayer::SetClip(int32_t InClipIndex) noexcept
    {
        bool looping{false};
        if ((BoundAsset != nullptr) && (InClipIndex >= 0) &&
            (InClipIndex < static_cast<int32_t>(BoundAsset->Animations.size())))
        {
            // UAL 用 _Loop 后缀标记循环片段；没有标记的 Turn/Sprint_Enter/Exit 都是
            // 一次性片段，不能按时长回绕。
            looping = BoundAsset->Animations[static_cast<size_t>(InClipIndex)].Name.find("Loop") != std::string::npos;
        }
        SetClip(InClipIndex, looping);
    }

    void AnimationPlayer::SetTime(float InTimeSeconds) noexcept
    {
        const float Duration{GetDuration()};
        if (Duration <= 0.0F)
        {
            Time = 0.0F;
            return;
        }

        if (!Looping)
        {
            // 一次性片段必须能采到末帧；旧实现对所有片段 fmod，Sprint_Exit/Turn
            // 的最后一帧会折回第 0 帧，阶段状态机也会把“播完”误判成“刚开始”。
            Time = std::clamp(InTimeSeconds, 0.0F, Duration);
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

    bool AnimationPlayer::IsLooping() const noexcept
    {
        return Looping;
    }

    int32_t AnimationPlayer::GetClipIndex() const noexcept
    {
        return ClipIndex;
    }

    bool AnimationPlayer::GetJointLocalTranslation(int32_t InNode, Math::Vec3& OutTranslation) const noexcept
    {
        OutTranslation = Math::Vec3{0.0F, 0.0F, 0.0F};
        if ((BoundAsset == nullptr) || (InNode < 0) || (InNode >= static_cast<int32_t>(Globals.size())))
        {
            return false;
        }

        // 参考关节取根骨：模型空间绝对平移 − 根骨绝对平移 = 相对人物根的偏移。
        // 直接用模型空间的绝对平移会把模型自身的位置算两次（那正是探针与模型错位的来源）。
        const int32_t rootNode{BoundAsset->FindNode("root")};
        if ((rootNode < 0) || (rootNode >= static_cast<int32_t>(Globals.size())))
        {
            return false;
        }

        const Math::Vec3 absolute{Math::Vec3{Globals[static_cast<size_t>(InNode)][3]}};
        const Math::Vec3 rootAbsolute{Math::Vec3{Globals[static_cast<size_t>(rootNode)][3]}};
        OutTranslation = absolute - rootAbsolute;
        return true;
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

    bool AnimationPlayer::GetNodeLocalTransform(std::int32_t InNode, Asset::NodeTrs& OutTransform) const noexcept
    {
        if ((BoundAsset == nullptr) || (InNode < 0) || (InNode >= static_cast<std::int32_t>(Nodes.size())))
        {
            OutTransform = Asset::NodeTrs{};
            return false;
        }
        OutTransform = Nodes[static_cast<std::size_t>(InNode)];
        return true;
    }

    void AnimationPlayer::ApplyLocalTransforms(const std::vector<Asset::NodeTrs>& InTransforms,
                                               std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if ((BoundAsset == nullptr) || (InTransforms.size() != BoundAsset->NodeTransforms.size()))
        {
            return;
        }
        Nodes = InTransforms;
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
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

    int32_t AnimationPlayer::GetRootJointNode() noexcept
    {
        if (BoundAsset == nullptr)
        {
            return -1;
        }
        if (RootJointNode != -2)
        {
            return RootJointNode;
        }

        // 骨架的根关节 = 父节点**不是关节**的那一个；从它往下覆盖全部关节。
        RootJointNode = -1;
        const std::vector<int32_t>& joints{BoundAsset->Skin.JointNodes};
        for (const int32_t joint : joints)
        {
            if ((joint < 0) || (joint >= static_cast<int32_t>(BoundAsset->NodeParents.size())))
            {
                continue;
            }
            const int32_t parent{BoundAsset->NodeParents[static_cast<size_t>(joint)]};
            bool parentIsJoint{false};
            for (const int32_t candidate : joints)
            {
                if (candidate == parent)
                {
                    parentIsJoint = true;
                    break;
                }
            }
            if (!parentIsJoint)
            {
                RootJointNode = joint;
                break;
            }
        }
        return RootJointNode;
    }

    void AnimationPlayer::AddRootOffset(const Math::Vec3& InOffsetModelSpace,
                                        std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if ((BoundAsset == nullptr) || (glm::dot(InOffsetModelSpace, InOffsetModelSpace) <= 0.0F))
        {
            return;
        }

        const int32_t root{GetRootJointNode()};
        if ((root < 0) || (root >= static_cast<int32_t>(Nodes.size())))
        {
            return;
        }

        // 模型空间偏移换算到根关节的**父空间**：父通常是场景根（单位阵），换算后不变；
        // 有旋转 / 缩放时按父全局的线性部分求逆，保证「模型空间 +Y」始终是竖直向上。
        Math::Vec3 localOffset{InOffsetModelSpace};
        const int32_t parent{BoundAsset->NodeParents[static_cast<size_t>(root)]};
        if ((parent >= 0) && (parent < static_cast<int32_t>(Globals.size())))
        {
            const glm::mat3 parentLinear{Globals[static_cast<size_t>(parent)]};
            localOffset = glm::inverse(parentLinear) * InOffsetModelSpace;
        }

        Nodes[static_cast<size_t>(root)].Translation += localOffset;
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
    }

    bool AnimationPlayer::GetNodeLocalRotation(int32_t InNode, Math::Quat& OutRotation) const noexcept
    {
        OutRotation = Math::Quat{1.0F, 0.0F, 0.0F, 0.0F};
        if ((BoundAsset == nullptr) || (InNode < 0) || (InNode >= static_cast<int32_t>(Nodes.size())))
        {
            return false;
        }
        OutRotation = Nodes[static_cast<size_t>(InNode)].Rotation;
        return true;
    }

    void AnimationPlayer::SetNodeLocalTranslation(int32_t InNode,
                                                  const Math::Vec3& InTranslation,
                                                  std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if ((BoundAsset == nullptr) || (InNode < 0) || (InNode >= static_cast<std::int32_t>(Nodes.size())))
        {
            return;
        }
        Nodes[static_cast<std::size_t>(InNode)].Translation = InTranslation;
        if (BatchDepth > 0U)
        {
            return;
        }
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
    }

    void AnimationPlayer::SetNodeLocalRotation(int32_t InNode,
                                               const Math::Quat& InRotation,
                                               std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if ((BoundAsset == nullptr) || (InNode < 0) || (InNode >= static_cast<int32_t>(Nodes.size())))
        {
            return;
        }
        // 与 AddRootOffset 同一套路径：只改 Nodes（姿势来源），再走 ResolveAllGlobals → BuildJointMatrices。
        // ResolveAllGlobals 每次从 Nodes 重建 Locals，因此根骨偏移与之前写入的其它节点旋转都会被保留。
        Nodes[static_cast<size_t>(InNode)].Rotation = Math::SafeNormalize(InRotation);
        if (BatchDepth > 0U)
        {
            return;  // 批内只写节点，解算留到 EndBatch（一次）
        }
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
    }

    void AnimationPlayer::BeginBatch() noexcept
    {
        ++BatchDepth;
    }

    void AnimationPlayer::EndBatch(std::vector<Math::Mat4>& OutJointMatrices) noexcept
    {
        if (BatchDepth == 0U)
        {
            return;
        }
        --BatchDepth;
        if (BatchDepth > 0U)
        {
            return;
        }
        if (BoundAsset == nullptr)
        {
            return;
        }
        ResolveAllGlobals();
        BuildJointMatrices(OutJointMatrices);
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
