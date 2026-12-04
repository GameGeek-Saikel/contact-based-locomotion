// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.cpp
 * @brief Sample UAL clips into the PCMF field and drive the UAL skin from the same pose.
 */

#include <Demo/App/PcmfLab/UalPreview.h>

#include <Demo/Animation/ClipAnalysis.h>

#include <Demo/Asset/GltfLoader.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Demo::PcmfLab
{
    namespace Coupling = Cbl::Kernel::Coupling;

    namespace
    {
        /** Demo Y-up to kernel L. */
        [[nodiscard]] Pcmf::Vector3 ToKernel(const Math::Vec3& InValue) noexcept
        {
            return Pcmf::Vector3{-InValue.z, InValue.x, InValue.y};
        }

        /**
         * @brief Demo Y-up rotation to kernel L.
         *
         * The basis change is a reflection (det = -1), so the quaternion vector part is negated:
         * `q_L = (w, -M v)` with `M = (x,y,z) -> (-z,x,y)`.
         */
        [[nodiscard]] Pcmf::Quaternion ToKernel(const Math::Quat& InValue) noexcept
        {
            return Pcmf::Normalize(Pcmf::Quaternion{InValue.z, -InValue.x, -InValue.y, InValue.w});
        }

        /** Kernel L rotation to demo Y-up; the inverse of the reflection map. */
        [[nodiscard]] Pcmf::Quaternion FromKernel(const Pcmf::Quaternion& InValue) noexcept
        {
            return Pcmf::Normalize(Pcmf::Quaternion{-InValue.Y, -InValue.Z, InValue.X, InValue.W});
        }

        /** Kernel L vector to demo Y-up. */
        [[nodiscard]] Math::Vec3 FromKernel(const Pcmf::Vector3& InValue) noexcept
        {
            return Math::Vec3{InValue.Y, InValue.Z, -InValue.X};
        }

        [[nodiscard]] Math::Quat ToUal(const Pcmf::Quaternion& InKernel) noexcept
        {
            const Pcmf::Quaternion value{FromKernel(InKernel)};
            return Math::Quat{value.W, value.X, value.Y, value.Z};
        }

        [[nodiscard]] Pcmf::Quaternion Inverse(const Pcmf::Quaternion& InValue) noexcept
        {
            return Pcmf::Quaternion{-InValue.X, -InValue.Y, -InValue.Z, InValue.W};
        }

        /** Retarget frame `F`: a 180 degree yaw that turns UAL facing (-X) into kernel L facing (+X). */
        [[nodiscard]] Pcmf::Quaternion RetargetFrame() noexcept
        {
            return Pcmf::Quaternion{0.0F, 0.0F, 1.0F, 0.0F};
        }

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        /**
         * @brief Bind-pose vertices influenced by the foot or toe node, kernel frame.
         *
         * In the bind pose a skinned vertex is its rest position in world space, so the vertex is
         * already its bind world point; the Studio probe selection runs on exactly this set.
         */
        [[nodiscard]] std::vector<Pcmf::Vector3> CollectFootVertices(const Asset::GltfAsset& InAsset,
                                                                     std::int32_t InFootNode,
                                                                     std::int32_t InToeNode)
        {
            std::vector<Pcmf::Vector3> vertices{};
            const std::vector<std::int32_t>& joints{InAsset.Skin.JointNodes};
            for (const Asset::SkinnedVertex& vertex : InAsset.Vertices)
            {
                bool influenced{false};
                for (std::uint32_t slot{0U}; slot < 4U; ++slot)
                {
                    if (!(vertex.JointWeights[slot] > 0.15F))
                    {
                        continue;
                    }
                    const std::int32_t joint{static_cast<std::int32_t>(vertex.JointIndices[slot] + 0.5F)};
                    if ((joint < 0) || (static_cast<std::size_t>(joint) >= joints.size()))
                    {
                        continue;
                    }
                    const std::int32_t node{joints[static_cast<std::size_t>(joint)]};
                    if ((node == InFootNode) || (node == InToeNode))
                    {
                        influenced = true;
                        break;
                    }
                }
                if (influenced)
                {
                    vertices.push_back(ToKernel(vertex.Position));
                }
            }
            return vertices;
        }

        /** @brief Dominant authored key interval of a clip, seconds; zero when keys are irregular. */
        [[nodiscard]] float InferSourceFrameSeconds(const Asset::AnimationClip& InClip) noexcept
        {
            std::vector<float> deltas{};
            for (const Asset::AnimationChannel& channel : InClip.Channels)
            {
                for (std::size_t index{1U}; index < channel.Times.size(); ++index)
                {
                    const float delta{channel.Times[index] - channel.Times[index - 1U]};
                    if ((delta > 1.0e-4F) && (delta <= 0.2F))
                    {
                        deltas.push_back(delta);
                    }
                }
                if (deltas.size() >= 4U)
                {
                    break;
                }
            }
            if (deltas.size() < 4U)
            {
                return 0.0F;
            }
            std::sort(deltas.begin(), deltas.end());
            return deltas[deltas.size() / 2U];
        }

        /**
         * @brief Contact ranges over one sampled foot height, the Studio stable-run rule.
         *
         * A frame is stable when the decision height stays inside the contact band, above the
         * penetration floor, and does not jump more than the jitter limit from the previous frame.
         * Runs shorter than two frames are dropped, runs within the bridge gap merge, and the
         * boundary moves to the frame nearest the stable run: a below-floor neighbour extends the
         * contact, an above-floor key followed by a clear rise is the lift frame.
         */
        [[nodiscard]] std::vector<ClipContact> DetectStableContacts(const std::vector<float>& InHeights,
                                                                    float InDurationS,
                                                                    float InFrameSeconds,
                                                                    float InEnterHeight,
                                                                    bool InLoop)
        {
            constexpr float StableContactHeightM{0.02F};
            constexpr float StableContactJitterM{0.004F};
            constexpr std::size_t StableContactBridgeFrames{2U};
            constexpr float StablePenetrationFloorM{-0.04F};
            constexpr float StableLiftHeightM{0.002F};
            constexpr float StableTailDropM{-0.006F};
            constexpr float StableSwingDescentM{-0.001F};
            constexpr float StableSwingDepthM{-0.008F};
            constexpr float StableSwingReboundM{0.005F};
            std::vector<ClipContact> contacts{};
            const std::size_t count{InHeights.size()};
            if ((count < 2U) || !(InDurationS > 0.0F))
            {
                return contacts;
            }
            const float sampleStep{InDurationS / static_cast<float>(count - 1U)};
            const float frameStep{(InFrameSeconds > 1.0e-4F) ? InFrameSeconds : sampleStep};
            const std::size_t lastFrame{static_cast<std::size_t>(std::floor(InDurationS / frameStep + 1.0e-6F))};
            if (lastFrame < 1U)
            {
                return contacts;
            }
            std::vector<float> heights(lastFrame + 1U, 0.0F);
            for (std::size_t frame{0U}; frame <= lastFrame; ++frame)
            {
                const float time{static_cast<float>(frame) * frameStep};
                const std::size_t index{std::min(count - 1U, static_cast<std::size_t>(std::lround(time / sampleStep)))};
                heights[frame] = InHeights[index];
            }
            const float heightBand{std::max(InEnterHeight, StableContactHeightM)};
            std::vector<std::uint8_t> stable(lastFrame + 1U, 0U);
            for (std::size_t frame{0U}; frame <= lastFrame; ++frame)
            {
                const float value{heights[frame]};
                const bool stableValue{
                    (value <= heightBand) && (value >= StablePenetrationFloorM) &&
                    ((frame == 0U) || (std::fabs(value - heights[frame - 1U]) <= StableContactJitterM))};
                stable[frame] = stableValue ? 1U : 0U;
            }
            std::vector<std::pair<std::size_t, std::size_t>> runs{};
            std::size_t runStart{static_cast<std::size_t>(-1)};
            for (std::size_t frame{0U}; frame <= lastFrame; ++frame)
            {
                if ((stable[frame] != 0U) && (runStart == static_cast<std::size_t>(-1)))
                {
                    runStart = frame;
                }
                if (((stable[frame] == 0U) || (frame == lastFrame)) && (runStart != static_cast<std::size_t>(-1)))
                {
                    runs.emplace_back(runStart, (stable[frame] != 0U) ? frame : (frame - 1U));
                    runStart = static_cast<std::size_t>(-1);
                }
            }
            std::vector<std::pair<std::size_t, std::size_t>> merged{};
            for (const std::pair<std::size_t, std::size_t>& run : runs)
            {
                if (!merged.empty() && ((run.first - merged.back().second - 1U) <= StableContactBridgeFrames))
                {
                    merged.back().second = run.second;
                }
                else
                {
                    merged.push_back(run);
                }
            }
            std::vector<std::pair<std::size_t, std::size_t>> kept{};
            for (const std::pair<std::size_t, std::size_t>& run : merged)
            {
                if ((run.second - run.first + 1U) >= 2U)
                {
                    kept.push_back(run);
                }
            }
            for (std::pair<std::size_t, std::size_t>& run : kept)
            {
                if ((run.first > 0U) && (heights[run.first - 1U] <= 0.0F))
                {
                    --run.first;
                }
                while ((run.second + 1U < heights.size()) && (heights[run.second + 1U] <= 0.0F) &&
                       (heights[run.second + 1U] >= StablePenetrationFloorM))
                {
                    ++run.second;
                }
                if ((run.second > 0U) && (heights[run.second] > StableLiftHeightM) &&
                    (heights[run.second - 1U] <= 0.001F))
                {
                    --run.second;
                }
            }
            if (InLoop && (lastFrame >= 2U))
            {
                const std::size_t last{lastFrame};
                std::size_t tailStart{static_cast<std::size_t>(-1)};
                const std::size_t floorFrame{(last >= 4U) ? (last - 4U) : 1U};
                for (std::size_t frame{last}; frame >= floorFrame; --frame)
                {
                    if ((heights[frame] <= heightBand) && ((heights[frame] - heights[frame - 1U]) < StableTailDropM))
                    {
                        tailStart = frame;
                        break;
                    }
                    if (frame == floorFrame)
                    {
                        break;
                    }
                }
                const bool covered{std::any_of(kept.begin(),
                                               kept.end(),
                                               [&](const std::pair<std::size_t, std::size_t>& run)
                                               { return run.second == last; })};
                const bool penetrated{std::any_of(heights.begin() + static_cast<std::ptrdiff_t>(tailStart),
                                                  heights.end(),
                                                  [](float value) { return value < 0.0F; })};
                if ((tailStart != static_cast<std::size_t>(-1)) && ((last - tailStart + 1U) >= 2U) && !covered &&
                    (heights[last] <= heightBand) && penetrated)
                {
                    kept.emplace_back(tailStart, last);
                }
            }
            std::sort(kept.begin(), kept.end());
            std::vector<std::pair<std::size_t, std::size_t>> mergedKept{};
            for (const std::pair<std::size_t, std::size_t>& run : kept)
            {
                if (!mergedKept.empty() && (run.first <= (mergedKept.back().second + 1U)))
                {
                    mergedKept.back().second = std::max(mergedKept.back().second, run.second);
                }
                else
                {
                    mergedKept.push_back(run);
                }
            }
            for (const std::pair<std::size_t, std::size_t>& run : mergedKept)
            {
                // Trim the swing penetration and the lift rebound from the stable core. The
                // Studio applies the same trim before it snaps the boundary to a source frame;
                // without it a mirrored clip can keep one extra frame and a seam continuation
                // can look like a second plant.
                std::size_t start{run.first};
                std::size_t end{run.second};
                while ((start < end) && (heights[start] < StableSwingDescentM) &&
                       (heights[start + 1U] < (heights[start] - 0.0005F)))
                {
                    ++start;
                }
                while ((start < end) && (heights[start] < StableSwingDepthM) &&
                       ((heights[start + 1U] - heights[start]) > StableSwingReboundM))
                {
                    ++start;
                }
                if (end > start)
                {
                    std::vector<float> window(heights.begin() + static_cast<std::ptrdiff_t>(start),
                                              heights.begin() + static_cast<std::ptrdiff_t>(end) + 1);
                    std::sort(window.begin(), window.end());
                    const float contactMedian{window[window.size() / 2U]};
                    if ((heights[end] > -StableLiftHeightM) && (heights[end] > (heights[end - 1U] + 0.0005F)) &&
                        (heights[end] < contactMedian))
                    {
                        --end;
                    }
                }
                contacts.push_back(
                    ClipContact{static_cast<float>(start) * frameStep, static_cast<float>(end) * frameStep});
            }
            if (InLoop && !contacts.empty())
            {
                // A start-of-clip continuation shorter than two source frames is a seam artifact,
                // not a second plant. The tail already covers the authored stance, so drop the
                // fragment; the same rule lives in the Studio postprocess.
                const bool hasTail{std::any_of(contacts.begin(),
                                               contacts.end(),
                                               [InDurationS](const ClipContact& InContact)
                                               { return InContact.EndS >= (InDurationS - 1.0e-4F); })};
                if (hasTail)
                {
                    const float minContinuation{2.0F * frameStep};
                    contacts.erase(std::remove_if(contacts.begin(),
                                                  contacts.end(),
                                                  [minContinuation](const ClipContact& InContact)
                                                  {
                                                      // Two source frames is the seam fragment at
                                                      // the C++ frame grid; a real plant is longer.
                                                      return (InContact.StartS <= 1.0e-4F) &&
                                                             ((InContact.EndS - InContact.StartS) <= minContinuation);
                                                  }),
                                   contacts.end());
                }
            }
            return contacts;
        }

        [[nodiscard]] std::int32_t FindNode(const Asset::GltfAsset& InAsset, const char* InName) noexcept
        {
            const std::int32_t direct{InAsset.FindNode(InName)};
            if (direct >= 0)
            {
                return direct;
            }
            std::string lower{InName};
            std::transform(lower.begin(),
                           lower.end(),
                           lower.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return InAsset.FindNode(lower.c_str());
        }

        /** One UAL clip sampled into a PCMF primitive. */
        struct Preset
        {
            const char* Clip;
            Coupling::ContactRegime Regime;
            Coupling::GaitDirection Direction;
            float Stride;
            bool Field;
        };

        // The Studio demo set. Every entry is selectable in the pure-physics showcase; the Field
        // flag marks the twenty locomotion animation states the PCMF field evaluates. The entry
        // speed is measured from the clip's contact windows, never authored here.
        constexpr std::array<Preset, 26> Presets{{
            {"Idle_Loop", Coupling::ContactRegime::Stop, Coupling::GaitDirection::Forward, 1.2F, true},
            {"Walk_Fwd_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Forward, 1.4F, true},
            {"Walk_Fwd_L_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Forward, 1.4F, true},
            {"Walk_Fwd_R_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Forward, 1.4F, true},
            {"Walk_L_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeLeft, 1.2F, true},
            {"Walk_R_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeRight, 1.2F, true},
            {"Walk_Bwd_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Back, 1.4F, true},
            {"Walk_Bwd_L_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Back, 1.4F, true},
            {"Walk_Bwd_R_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Back, 1.4F, true},
            {"Jog_Fwd_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, true},
            {"Jog_Fwd_L_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, true},
            {"Jog_Fwd_R_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, true},
            {"Jog_Left_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::StrafeLeft, 2.4F, true},
            {"Jog_Right_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::StrafeRight, 2.4F, true},
            {"Jog_Bwd_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Back, 2.4F, true},
            {"Jog_Bwd_L_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Back, 2.4F, true},
            {"Jog_Bwd_R_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Back, 2.4F, true},
            {"Jog_Fwd_LeanL_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, true},
            {"Jog_Fwd_LeanR_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, true},
            {"Turn90_L", Coupling::ContactRegime::Turn, Coupling::GaitDirection::AimLeft, 1.2F, true},
            {"Turn90_R", Coupling::ContactRegime::Turn, Coupling::GaitDirection::AimRight, 1.2F, false},
            {"Turn180_L", Coupling::ContactRegime::Turn, Coupling::GaitDirection::AimLeft, 1.2F, false},
            {"Turn180_R", Coupling::ContactRegime::Turn, Coupling::GaitDirection::AimRight, 1.2F, false},
            {"Jog_Fwd_Enter", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, false},
            {"Jog_Fwd_L_Enter", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, false},
            {"Jog_Fwd_R_Enter", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.6F, false},
        }};
    }  // namespace

    bool UalPreview::LoadAssets(const char* InModelPath,
                                const char* InSupplementPath,
                                const char* InExpandedPath) noexcept
    {
        if (!Asset::LoadGltf(InModelPath, Asset))
        {
            return false;
        }
        const auto loadSupplement = [this](const char* InPath) noexcept
        {
            if ((InPath == nullptr) || (InPath[0] == '\0'))
            {
                return;
            }
            if (!Asset::LoadAnimationSupplement(InPath, Asset))
            {
                std::fprintf(stderr, "UalPreview: supplement has no usable animations: %s\n", InPath);
            }
        };
        loadSupplement(InSupplementPath);
        loadSupplement(InExpandedPath);
        if ((Asset.Skin.JointNodes.size() < 8U) || (Asset.Animations.empty()))
        {
            std::fprintf(stderr, "UalPreview: asset needs a skin and at least one animation\n");
            return false;
        }
        RootBoneNode = FindNode(Asset, "root");
        PelvisNode = FindNode(Asset, "pelvis");
        if (RootBoneNode < 0)
        {
            RootBoneNode = Asset.Skin.JointNodes.front();
        }
        if (PelvisNode < 0)
        {
            PelvisNode = (Asset.Skin.JointNodes.size() > 1U) ? Asset.Skin.JointNodes[1] : RootBoneNode;
        }
        return (RootBoneNode >= 0) && (PelvisNode >= 0);
    }

    bool UalPreview::BuildRetargetSkeleton(std::int32_t InRootNode, std::int32_t InPelvisNode) noexcept
    {
        const std::size_t nodeCount{Asset.NodeNames.size()};
        const std::vector<std::int32_t>& jointNodes{Asset.Skin.JointNodes};

        // World bind rotation and position of every node, in the kernel frame.
        std::vector<Pcmf::Quaternion> worldRotation(nodeCount, Pcmf::Quaternion{});
        std::vector<Pcmf::Vector3> worldPosition(nodeCount, Pcmf::Vector3{});
        std::vector<std::uint8_t> resolved(nodeCount, 0U);
        const auto resolve = [&](const auto& InSelf, std::int32_t InNode) -> void
        {
            if ((InNode < 0) || (static_cast<std::size_t>(InNode) >= nodeCount) ||
                (resolved[static_cast<std::size_t>(InNode)] != 0U))
            {
                return;
            }
            resolved[static_cast<std::size_t>(InNode)] = 1U;
            const Asset::NodeTrs& local{Asset.NodeTransforms[static_cast<std::size_t>(InNode)]};
            const std::int32_t parent{Asset.NodeParents[static_cast<std::size_t>(InNode)]};
            if ((parent >= 0) && (static_cast<std::size_t>(parent) < nodeCount))
            {
                InSelf(InSelf, parent);
                const Pcmf::Quaternion& parentRotation{worldRotation[static_cast<std::size_t>(parent)]};
                worldRotation[static_cast<std::size_t>(InNode)] =
                    Pcmf::Normalize(Pcmf::Multiply(parentRotation, ToKernel(local.Rotation)));
                worldPosition[static_cast<std::size_t>(InNode)] =
                    Pcmf::Add(worldPosition[static_cast<std::size_t>(parent)],
                              Pcmf::Rotate(parentRotation, ToKernel(local.Translation)));
            }
            else
            {
                worldRotation[static_cast<std::size_t>(InNode)] = ToKernel(local.Rotation);
                worldPosition[static_cast<std::size_t>(InNode)] = ToKernel(local.Translation);
            }
        };
        for (std::int32_t node{0}; static_cast<std::size_t>(node) < nodeCount; ++node)
        {
            resolve(resolve, node);
        }

        // The pelvis is the PCMF body-root joint. The UAL root bone is folded into it.
        std::vector<std::int32_t> retained{};
        std::vector<std::int32_t> nodeToJoint(nodeCount, -1);
        for (const std::int32_t node : jointNodes)
        {
            if (node != InRootNode)
            {
                retained.push_back(node);
            }
        }
        if (retained.empty())
        {
            return false;
        }

        // Place the pelvis first, then repeatedly attach children whose parent is placed.
        Retarget.clear();
        Retarget.reserve(retained.size());
        std::vector<std::int32_t> pending{retained};
        const auto nearestRetainedParent = [&](std::int32_t InNode) noexcept -> std::int32_t
        {
            for (std::int32_t parent{Asset.NodeParents[static_cast<std::size_t>(InNode)]}; parent >= 0;
                 parent = Asset.NodeParents[static_cast<std::size_t>(parent)])
            {
                if (nodeToJoint[static_cast<std::size_t>(parent)] >= 0)
                {
                    return nodeToJoint[static_cast<std::size_t>(parent)];
                }
            }
            return -1;
        };
        bool placedPelvis{false};
        while (!pending.empty())
        {
            bool progressed{false};
            for (std::size_t index{0U}; index < pending.size();)
            {
                const std::int32_t node{pending[index]};
                const std::int32_t parentJoint{(node == InPelvisNode) ? -1 : nearestRetainedParent(node)};
                if ((node != InPelvisNode) && (parentJoint < 0))
                {
                    ++index;
                    continue;
                }
                if ((node != InPelvisNode) && !placedPelvis)
                {
                    ++index;
                    continue;
                }
                RetargetJoint joint{};
                joint.Node = node;
                joint.Parent = parentJoint;
                joint.BindLocal = Asset.NodeTransforms[static_cast<std::size_t>(node)];
                joint.BindWorld = worldRotation[static_cast<std::size_t>(node)];
                joint.ParentWorld =
                    (node == InPelvisNode)
                        ? worldRotation[static_cast<std::size_t>(InRootNode)]
                        : worldRotation[static_cast<std::size_t>(Asset.NodeParents[static_cast<std::size_t>(node)])];
                joint.BindTranslation = ToKernel(joint.BindLocal.Translation);
                nodeToJoint[static_cast<std::size_t>(node)] = static_cast<std::int32_t>(Retarget.size());
                Retarget.push_back(joint);
                if (node == InPelvisNode)
                {
                    placedPelvis = true;
                }
                pending.erase(pending.begin() + static_cast<std::ptrdiff_t>(index));
                progressed = true;
            }
            if (!progressed)
            {
                return false;
            }
        }

        // Target skeleton: pelvis root, world-frame bind rotations, retargeted offsets.
        SkeletonData = Pcmf::Skeleton{};
        SkeletonData.Id = 1U;
        SkeletonData.JointCount = static_cast<std::uint32_t>(Retarget.size());
        SkeletonData.RootJoint = 0U;
        for (std::uint32_t jointIndex{0U}; jointIndex < SkeletonData.JointCount; ++jointIndex)
        {
            const RetargetJoint& joint{Retarget[jointIndex]};
            Pcmf::Joint& out{SkeletonData.Joints[jointIndex]};
            out.Parent = (joint.Parent < 0) ? 0xFFFFFFFFU : static_cast<std::uint32_t>(joint.Parent);
            out.Bind.Rotation = Pcmf::Quaternion{};
            out.Bind.Translation =
                (jointIndex == 0U)
                    ? Pcmf::Vector3{}
                    : Pcmf::Rotate(RetargetFrame(), Pcmf::Rotate(joint.ParentWorld, joint.BindTranslation));
        }

        // Two leg chains by UAL bone names. Bone lengths are Euclidean; the old -Z
        // component read zero for UAL's local bone axes and clamped the IK to 0.1 m.
        const auto jointOfNode = [&](const char* InName) noexcept -> std::uint32_t
        {
            const std::int32_t node{FindNode(Asset, InName)};
            if ((node < 0) || (static_cast<std::size_t>(node) >= nodeToJoint.size()))
            {
                return 0U;
            }
            const std::int32_t joint{nodeToJoint[static_cast<std::size_t>(node)]};
            return (joint >= 0) ? static_cast<std::uint32_t>(joint) : 0U;
        };
        const std::uint32_t hipL{jointOfNode("thigh_l")};
        const std::uint32_t kneeL{jointOfNode("calf_l")};
        const std::uint32_t ankleL{jointOfNode("foot_l")};
        const std::uint32_t toeL{jointOfNode("ball_l")};
        const std::uint32_t hipR{jointOfNode("thigh_r")};
        const std::uint32_t kneeR{jointOfNode("calf_r")};
        const std::uint32_t ankleR{jointOfNode("foot_r")};
        const std::uint32_t toeR{jointOfNode("ball_r")};
        if ((hipL == 0U) || (kneeL == 0U) || (ankleL == 0U) || (hipR == 0U) || (kneeR == 0U) || (ankleR == 0U))
        {
            return false;
        }
        SkeletonData.LimbCount = 2U;
        const std::uint32_t hips[2]{hipL, hipR};
        const std::uint32_t knees[2]{kneeL, kneeR};
        const std::uint32_t ankles[2]{ankleL, ankleR};
        const std::uint32_t toes[2]{toeL, toeR};
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            Pcmf::LimbChain& chain{SkeletonData.Limbs[limb]};
            chain.HipJoint = hips[limb];
            chain.KneeJoint = knees[limb];
            chain.AnkleJoint = ankles[limb];
            chain.ToeJoint = toes[limb];
            chain.ThighLength = std::max(0.10F, Pcmf::Length(Retarget[knees[limb]].BindTranslation));
            chain.ShinLength = std::max(0.10F, Pcmf::Length(Retarget[ankles[limb]].BindTranslation));
            chain.FootLength = std::max(0.05F, Pcmf::Length(Retarget[toes[limb]].BindTranslation));

            // Sole corners in the retargeted ankle frame: the ankle frame's bind world
            // orientation is identity, so the F-rotated world offsets are the local sole
            // points. The toe tip comes from the ball leaf so toe-off is represented.
            const std::int32_t ankleNode{Retarget[ankles[limb]].Node};
            const std::int32_t ballNode{Retarget[toes[limb]].Node};
            const Pcmf::Vector3 ankleWorld{worldPosition[static_cast<std::size_t>(ankleNode)]};
            const Pcmf::Vector3 ballOffset{Pcmf::Rotate(
                RetargetFrame(), Pcmf::Subtract(worldPosition[static_cast<std::size_t>(ballNode)], ankleWorld))};
            const char* leafName{(limb == 0U) ? "ball_leaf_l" : "ball_leaf_r"};
            const std::int32_t leafNode{FindNode(Asset, leafName)};
            Pcmf::Vector3 toeTip{ballOffset};
            if ((leafNode >= 0) && (static_cast<std::size_t>(leafNode) < nodeCount))
            {
                toeTip = Pcmf::Rotate(RetargetFrame(),
                                      Pcmf::Subtract(worldPosition[static_cast<std::size_t>(leafNode)], ankleWorld));
            }
            // 脚局部帧与 L 一致：+X 前、+Y 右、+Z 上。
            const float toeX{std::max(toeTip.X, ballOffset.X)};
            const float soleZ{std::min(ballOffset.Z, toeTip.Z)};
            const float heelX{-0.06F};
            const float lateral{0.045F};
            chain.SolePoints[0] = Pcmf::Vector3{toeX, -lateral, soleZ};
            chain.SolePoints[1] = Pcmf::Vector3{toeX, lateral, soleZ};
            chain.SolePoints[2] = Pcmf::Vector3{heelX, -lateral, soleZ};
            chain.SolePoints[3] = Pcmf::Vector3{heelX, lateral, soleZ};
            FootHeight = std::max(FootHeight, -soleZ);
            // The Studio measures the sole on the skinned mesh, not on the foot bones. Record how
            // far the retarget plane sits above that surface, and calibrate the heel, toe, and toe
            // tip probes exactly as the analysis does: the lowest rear vertex on the foot bone, the
            // lowest front vertex on the toe bone, and the lowest vertex of the forward 2 cm slab.
            const Pcmf::Vector3 toeWorld{worldPosition[static_cast<std::size_t>(ballNode)]};
            const std::vector<Pcmf::Vector3> vertices{CollectFootVertices(Asset, ankleNode, ballNode)};
            if (!vertices.empty())
            {
                float lowestVertex{vertices[0].Z};
                for (const Pcmf::Vector3& vertex : vertices)
                {
                    lowestVertex = std::min(lowestVertex, vertex.Z);
                }
                MeshSoleOffset[limb] = std::max(0.0F, (ankleWorld.Z + soleZ) - lowestVertex);
                Pcmf::Vector3 forward{Pcmf::Subtract(toeWorld, ankleWorld)};
                forward.Z = 0.0F;
                const float span{Pcmf::Length(forward)};
                forward = (span > 1.0e-5F) ? Pcmf::Scale(forward, 1.0F / span) : Pcmf::Vector3{1.0F, 0.0F, 0.0F};
                const float mid{0.5F * Pcmf::Dot(Pcmf::Subtract(toeWorld, ankleWorld), forward)};
                float frontmost{0.0F};
                for (const Pcmf::Vector3& vertex : vertices)
                {
                    frontmost = std::max(frontmost, Pcmf::Dot(Pcmf::Subtract(vertex, ankleWorld), forward));
                }
                Pcmf::Vector3 heel{};
                Pcmf::Vector3 toe{};
                Pcmf::Vector3 tip{};
                bool hasHeel{false};
                bool hasToe{false};
                bool hasTip{false};
                for (const Pcmf::Vector3& vertex : vertices)
                {
                    const float along{Pcmf::Dot(Pcmf::Subtract(vertex, ankleWorld), forward)};
                    if (along <= mid)
                    {
                        if (!hasHeel || (vertex.Z < heel.Z))
                        {
                            heel = vertex;
                            hasHeel = true;
                        }
                    }
                    else if (!hasToe || (vertex.Z < toe.Z))
                    {
                        toe = vertex;
                        hasToe = true;
                    }
                    if ((along >= (frontmost - 0.02F)) && (!hasTip || (vertex.Z < tip.Z)))
                    {
                        tip = vertex;
                        hasTip = true;
                    }
                }
                if (hasHeel && hasToe)
                {
                    Probes[limb].Heel = Pcmf::Rotate(RetargetFrame(), Pcmf::Subtract(heel, ankleWorld));
                    Probes[limb].Toe = Pcmf::Rotate(RetargetFrame(), Pcmf::Subtract(toe, toeWorld));
                    Probes[limb].Tip = Pcmf::Rotate(RetargetFrame(), Pcmf::Subtract(hasTip ? tip : toe, toeWorld));
                    Probes[limb].Valid = true;
                }
            }
            if (limb == 0U)
            {
                const Pcmf::Vector3 pelvisWorld{worldPosition[static_cast<std::size_t>(InPelvisNode)]};
                PelvisHeight = std::max(0.3F, pelvisWorld.Z - (ankleWorld.Z + soleZ));
                PelvisModelOffset = Math::Vec3{pelvisWorld.X, pelvisWorld.Y, pelvisWorld.Z};
            }
        }
        if (SkeletonData.LimbCount == 0U)
        {
            return false;
        }
        return true;
    }

    bool UalPreview::BuildPrimitiveTable() noexcept
    {
        PrimitiveClips.clear();
        PrimitiveInfos.clear();
        ShowcaseClips.clear();
        ShowcaseInfos.clear();
        for (const Preset& preset : Presets)
        {
            const std::int32_t clip{Asset.FindAnimation(preset.Clip)};
            if (clip < 0)
            {
                continue;
            }
            const Asset::AnimationClip& animation{Asset.Animations[static_cast<std::size_t>(clip)]};
            if (!(animation.Duration > 0.0F))
            {
                continue;
            }
            Pcmf::FieldPrimitiveInfo info{};
            info.PrimitiveId = static_cast<std::uint32_t>(ShowcaseInfos.size());
            info.RegimeId = static_cast<std::uint32_t>(preset.Regime);
            info.DirectionId = static_cast<std::uint32_t>(preset.Direction);
            info.TerrainId = 0U;
            info.PhaseKeyCount = Pcmf::MaxFieldPhaseKeys;
            // The speed and velocity are measured from the clip in MeasureClipMotion.
            info.SpeedAnchor = 0.0F;
            info.VelocityX = 0.0F;
            info.VelocityY = 0.0F;
            info.Stride = std::max(0.2F, preset.Stride);
            std::snprintf(info.Name, sizeof(info.Name), "%s", preset.Clip);
            std::snprintf(info.SourceClip, sizeof(info.SourceClip), "%s", preset.Clip);
            ShowcaseClips.push_back(clip);
            ShowcaseInfos.push_back(info);
            if (preset.Field && (PrimitiveClips.size() < Pcmf::MaxFieldPrimitives))
            {
                info.PrimitiveId = static_cast<std::uint32_t>(PrimitiveInfos.size());
                PrimitiveClips.push_back(clip);
                PrimitiveInfos.push_back(info);
            }
        }
        return !PrimitiveClips.empty() && !ShowcaseClips.empty();
    }

    bool UalPreview::BuildField() noexcept
    {
        if (PrimitiveClips.empty() || (PrimitiveClips.size() != PrimitiveInfos.size()))
        {
            return false;
        }
        Pcmf::FieldSettings settings{};
        settings.TopK = 4U;
        settings.Temperature = 0.12F;
        settings.PhaseKeys = Pcmf::MaxFieldPhaseKeys;
        // Twenty primitives are about 0.6 MB; a stack array plus a local field would exceed the default
        // 1 MB Windows stack reserve.
        std::vector<Pcmf::FieldPrimitiveData> primitives(Pcmf::MaxFieldPrimitives);
        const std::uint32_t primitiveCount{static_cast<std::uint32_t>(
            std::min<std::size_t>(PrimitiveClips.size(), Pcmf::MaxFieldPrimitives))};
        for (std::uint32_t primitive{0U}; primitive < primitiveCount; ++primitive)
        {
            const std::int32_t clip{PrimitiveClips[primitive]};
            if ((clip < 0) || (static_cast<std::size_t>(clip) >= Asset.Animations.size()))
            {
                return false;
            }
            const Pcmf::FieldPrimitiveInfo& info{PrimitiveInfos[primitive]};
            Pcmf::FieldPrimitiveData& data{primitives[primitive]};
            data.Info = info;
            data.Info.PrimitiveId = primitive;
            data.Info.PhaseKeyCount = settings.PhaseKeys;
            const auto regime{static_cast<Coupling::ContactRegime>(info.RegimeId)};
            const float normalizedSpeed{Clamp(info.SpeedAnchor / 4.5F, 0.0F, 1.5F)};
            // The measured clip velocity carries the sign and the diagonal split; the discrete
            // pattern direction is only a diagnostic for the field.
            const float signedForward{Clamp(info.VelocityX / 4.5F, -1.5F, 1.5F)};
            const float signedLateral{Clamp(info.VelocityY / 4.5F, -1.5F, 1.5F)};
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::Speed)] = normalizedSpeed;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::ForwardVelocity)] = signedForward;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::LateralVelocity)] =
                signedLateral;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::YawRate)] =
                (regime == Coupling::ContactRegime::Turn) ? Clamp(info.SpeedAnchor * 0.3F, -1.5F, 1.5F) : 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::AimOffset)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::SupportTilt)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::StepHeight)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::LoadAsymmetry)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::PhaseRate)] =
                Clamp((info.SpeedAnchor / data.Info.Stride) / 60.0F / 0.05F, 0.0F, 1.0F);

            data.KeyCount = settings.PhaseKeys;
            for (std::uint32_t key{0U}; key < settings.PhaseKeys; ++key)
            {
                const float phase{static_cast<float>(key) / static_cast<float>(settings.PhaseKeys)};
                if (!SampleClipPose(clip, phase, data.Keys[key]))
                {
                    return false;
                }
            }
        }
        if (!FieldData.Initialize(SkeletonData, settings, primitives.data(), primitiveCount))
        {
            return false;
        }
        return true;
    }

    bool UalPreview::SampleClipPose(std::int32_t InClip,
                                    float InPhase,
                                    Pcmf::Pose& OutPose,
                                    Pcmf::Vector3* OutRootOffset) noexcept
    {
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= Asset.Animations.size()) ||
            (SkeletonData.JointCount == 0U) || Retarget.empty())
        {
            return false;
        }
        const Asset::AnimationClip& animation{Asset.Animations[static_cast<std::size_t>(InClip)]};
        if (!(animation.Duration > 0.0F))
        {
            return false;
        }
        const float wrapped{InPhase - std::floor(InPhase)};
        const Pcmf::Quaternion frame{RetargetFrame()};
        const Pcmf::Quaternion frameInverse{Inverse(frame)};
        Player.SetClip(InClip, true);
        Player.SetTime(wrapped * animation.Duration);
        Player.Evaluate(JointMatrices);

        OutPose.JointCount = SkeletonData.JointCount;
        Asset::NodeTrs rootLocal{};
        Asset::NodeTrs pelvisLocal{};
        (void)Player.GetNodeLocalTransform(RootBoneNode, rootLocal);
        (void)Player.GetNodeLocalTransform(PelvisNode, pelvisLocal);
        const Pcmf::Quaternion rootRotation{ToKernel(rootLocal.Rotation)};
        const Pcmf::Quaternion pelvisRotation{ToKernel(pelvisLocal.Rotation)};
        const Pcmf::Quaternion pelvisBind{Retarget[0].BindWorld};
        // The root bone is folded into the pelvis: world(P) = q_root * q_pelvis.
        const Pcmf::Quaternion composed{
            Pcmf::Multiply(Pcmf::Multiply(rootRotation, pelvisRotation), Inverse(pelvisBind))};
        OutPose.Joints[0].Rotation = Pcmf::Multiply(Pcmf::Multiply(frame, composed), frameInverse);
        OutPose.Joints[0].Translation = Pcmf::Vector3{};
        if (OutRootOffset != nullptr)
        {
            // The pelvis keeps the clip's authored translation: the same bind chain a child
            // joint uses, evaluated at the animated local translation and subtracted from the
            // bind. Dropping the term pins the pelvis and the authored pelvis bob becomes foot
            // float and sink, which is exactly what the ground contact cannot absorb.
            const Pcmf::Vector3 animated{
                Pcmf::Rotate(frame, Pcmf::Rotate(Retarget[0].ParentWorld, ToKernel(pelvisLocal.Translation)))};
            const Pcmf::Vector3 bind{
                Pcmf::Rotate(frame, Pcmf::Rotate(Retarget[0].ParentWorld, Retarget[0].BindTranslation))};
            *OutRootOffset = Pcmf::Subtract(animated, bind);
        }

        for (std::uint32_t joint{1U}; joint < SkeletonData.JointCount; ++joint)
        {
            const RetargetJoint& binding{Retarget[joint]};
            Asset::NodeTrs local{};
            (void)Player.GetNodeLocalTransform(binding.Node, local);
            const Pcmf::Quaternion animated{ToKernel(local.Rotation)};
            const Pcmf::Quaternion translated{
                Pcmf::Multiply(Pcmf::Multiply(binding.ParentWorld, animated), Inverse(binding.BindWorld))};
            OutPose.Joints[joint].Rotation = Pcmf::Multiply(Pcmf::Multiply(frame, translated), frameInverse);
            OutPose.Joints[joint].Translation =
                Pcmf::Rotate(frame, Pcmf::Rotate(binding.ParentWorld, ToKernel(local.Translation)));
        }
        return true;
    }

    std::int32_t UalPreview::GetPrimitiveClip(std::uint32_t InPrimitiveIndex) const noexcept
    {
        return (InPrimitiveIndex < PrimitiveClips.size()) ? PrimitiveClips[InPrimitiveIndex] : -1;
    }

    std::uint32_t UalPreview::GetPrimitiveCount() const noexcept
    {
        return static_cast<std::uint32_t>(PrimitiveInfos.size());
    }

    const Pcmf::FieldPrimitiveInfo& UalPreview::GetPrimitiveInfo(std::uint32_t InPrimitiveIndex) const noexcept
    {
        static const Pcmf::FieldPrimitiveInfo empty{};
        return (InPrimitiveIndex < PrimitiveInfos.size()) ? PrimitiveInfos[InPrimitiveIndex] : empty;
    }

    const std::vector<Pcmf::FieldPrimitiveInfo>& UalPreview::GetPrimitiveInfos() const noexcept
    {
        return PrimitiveInfos;
    }

    std::int32_t UalPreview::GetShowcaseClip(std::uint32_t InShowcaseIndex) const noexcept
    {
        return (InShowcaseIndex < ShowcaseClips.size()) ? ShowcaseClips[InShowcaseIndex] : -1;
    }

    std::uint32_t UalPreview::GetShowcaseCount() const noexcept
    {
        return static_cast<std::uint32_t>(ShowcaseInfos.size());
    }

    const Pcmf::FieldPrimitiveInfo& UalPreview::GetShowcaseInfo(std::uint32_t InShowcaseIndex) const noexcept
    {
        static const Pcmf::FieldPrimitiveInfo empty{};
        return (InShowcaseIndex < ShowcaseInfos.size()) ? ShowcaseInfos[InShowcaseIndex] : empty;
    }

    const std::vector<Pcmf::FieldPrimitiveInfo>& UalPreview::GetShowcaseInfos() const noexcept
    {
        return ShowcaseInfos;
    }

    float UalPreview::GetClipDuration(std::int32_t InClip) const noexcept
    {
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= Asset.Animations.size()))
        {
            return 0.0F;
        }
        return Asset.Animations[static_cast<std::size_t>(InClip)].Duration;
    }

        bool UalPreview::DetectClipContacts(const ContactDetectSettings& InSettings) noexcept
    {
        ClipContacts.assign(Asset.Animations.size(), std::array<std::vector<ClipContact>, 2>{});
        MotionSampleRateHz = static_cast<float>(std::max(InSettings.SampleRateHz, 1U));
        Animation::ClipAnalysisSettings settings{};
        settings.EnterHeightM = InSettings.EnterHeightM;
        settings.ExitFactor = InSettings.ExitFactor;
        settings.MinFrames = InSettings.MinFrames;
        settings.SampleRateHz = InSettings.SampleRateHz;
        settings.ContactOffsetM[0] = InSettings.ContactOffsetM[0];
        settings.ContactOffsetM[1] = InSettings.ContactOffsetM[1];
        settings.BothFeet = InSettings.BothFeet;
        bool ok{true};
        for (std::uint32_t index{0U}; index < ShowcaseInfos.size(); ++index)
        {
            const std::int32_t clip{ShowcaseClips[index]};
            if ((clip < 0) || (static_cast<std::size_t>(clip) >= ClipContacts.size()))
            {
                continue;
            }
            // The Studio classifies contact mode by the clip name, the same _Loop convention the
            // demo uses for the playback and the plant schedule.
            settings.Loop = IsLoopClipName(ShowcaseInfos[index].SourceClip);
            Animation::ClipAnalysisResult result{};
            if (!Animation::AnalyzeClip(Asset, clip, settings, result))
            {
                ok = false;
                continue;
            }
            for (const Animation::ClipContactWindow& window : result.Contacts)
            {
                if (window.Foot < 2U)
                {
                    ClipContacts[static_cast<std::size_t>(clip)][window.Foot].push_back(
                        ClipContact{window.StartS, window.EndS});
                }
            }
            // The analysis runs in the Studio frame (+X forward, +Y right, +Z up). The demo poses
            // the UAL skeleton through a reflection and a 180 degree yaw, so its visible body
            // travels opposite the measured ground with the lateral axis mirrored. The plant
            // windows and the speed magnitude are frame invariant.
            const float velocityX{-result.GroundVelocityX};
            const float velocityY{result.GroundVelocityY};
            // The reference seed is a body velocity in the Studio frame; the demo body is the
            // same body with its lateral axis reflected, so the seed maps (vx, -vy). A missing
            // reference leaves the info invalid and the drive falls back to the shared ground.
            const float referenceVelocityX{result.ReferenceValid ? result.ReferenceVelocityX : 0.0F};
            const float referenceVelocityY{result.ReferenceValid ? -result.ReferenceVelocityY : 0.0F};
            const std::uint8_t referenceValid{result.ReferenceValid ? 1U : 0U};
            ShowcaseInfos[index].SpeedAnchor = result.SpeedMps;
            ShowcaseInfos[index].VelocityX = velocityX;
            ShowcaseInfos[index].VelocityY = velocityY;
            ShowcaseInfos[index].ReferenceVelocityX = referenceVelocityX;
            ShowcaseInfos[index].ReferenceVelocityY = referenceVelocityY;
            ShowcaseInfos[index].ReferenceValid = referenceValid;
            for (Pcmf::FieldPrimitiveInfo& info : PrimitiveInfos)
            {
                if (std::strcmp(info.SourceClip, ShowcaseInfos[index].SourceClip) == 0)
                {
                    info.SpeedAnchor = result.SpeedMps;
                    info.VelocityX = velocityX;
                    info.VelocityY = velocityY;
                    info.ReferenceVelocityX = referenceVelocityX;
                    info.ReferenceVelocityY = referenceVelocityY;
                    info.ReferenceValid = referenceValid;
                }
            }
        }
        return ok;
    }


    bool UalPreview::MeasureClipMotion() noexcept
    {
        struct Motion
        {
            float Speed{0.0F};
            float VelocityX{0.0F};
            float VelocityY{0.0F};
        };
        std::vector<Motion> motions(Asset.Animations.size(), Motion{});
        struct SoleSample
        {
            Pcmf::Vector3 Heel{};
            Pcmf::Vector3 Toe{};
            float HeelZ{0.0F};
            float ToeZ{0.0F};
        };
        const auto soleWorld = [this](std::int32_t InClip, float InTimeS, std::uint32_t InLimb,
                                      SoleSample& OutSample) noexcept -> bool
        {
            const float duration{GetClipDuration(InClip)};
            if (!(duration > 0.0F))
            {
                return false;
            }
            const float phase{std::min(std::max(InTimeS / duration, 0.0F), 1.0F - 1.0e-6F)};
            Pcmf::Pose pose{};
            Pcmf::Vector3 rootOffset{};
            if (!SampleClipPose(InClip, phase, pose, &rootOffset))
            {
                return false;
            }
            pose.Joints[0].Translation =
                Pcmf::Vector3{rootOffset.X, rootOffset.Y, rootOffset.Z + GetSolePlaneHeight()};
            Pcmf::WorldPose world{};
            Pcmf::EvaluateFk(SkeletonData, pose, Pcmf::Vector3{0.0F, 0.0F, PelvisHeight}, 0.0F, world);
            const Pcmf::LimbChain& chain{SkeletonData.Limbs[InLimb]};
            if ((chain.AnkleJoint >= world.JointCount) || (chain.ToeJoint >= world.JointCount))
            {
                return false;
            }
            const Pcmf::Transform& ankle{world.Joints[chain.AnkleJoint]};
            const Pcmf::Transform& ball{world.Joints[chain.ToeJoint]};
            if (Probes[InLimb].Valid)
            {
                OutSample.Heel = Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, Probes[InLimb].Heel));
                OutSample.Toe = Pcmf::Add(ball.Translation, Pcmf::Rotate(ball.Rotation, Probes[InLimb].Toe));
            }
            else
            {
                OutSample.Heel = ankle.Translation;
                OutSample.Toe = ball.Translation;
            }
            OutSample.HeelZ = OutSample.Heel.Z;
            OutSample.ToeZ = OutSample.Toe.Z;
            return true;
        };

        /**
         * @brief Duration-weighted mean sole-centroid speed over one contact window, m/s.
         *
         * A least-median pin follows the fastest part of the heel-to-toe roll and overstates the
         * floor on backward plants. The Studio analysis replaces that pin with the mean of the
         * per-frame sole-centroid speeds, cleaned by a five-sample median, so this measurement
         * uses the same contact mean. The body velocity direction stays the endpoint estimate.
         */
        const auto contactMeanSpeed = [this, &soleWorld](std::int32_t InClip,
                                                         const ClipContact& InWindow,
                                                         std::uint32_t InLimb) -> double
        {
            const double duration{static_cast<double>(InWindow.EndS) - static_cast<double>(InWindow.StartS)};
            if (!(duration > 1.0e-6))
            {
                return 0.0;
            }
            const double rate{std::max(static_cast<double>(MotionSampleRateHz), 1.0)};
            const std::uint32_t sampleCount{static_cast<std::uint32_t>(
                std::max<long>(3L, std::lround(duration * rate) + 1L))};
            std::vector<double> x(sampleCount, 0.0);
            std::vector<double> y(sampleCount, 0.0);
            std::vector<double> times(sampleCount, 0.0);
            for (std::uint32_t index{0U}; index < sampleCount; ++index)
            {
                const double t{static_cast<double>(InWindow.StartS) +
                               (duration * static_cast<double>(index) / static_cast<double>(sampleCount - 1U))};
                SoleSample sample{};
                if (!soleWorld(InClip, static_cast<float>(t), InLimb, sample))
                {
                    return 0.0;
                }
                x[index] = (static_cast<double>(sample.Heel.X) + static_cast<double>(sample.Toe.X)) * 0.5;
                y[index] = (static_cast<double>(sample.Heel.Y) + static_cast<double>(sample.Toe.Y)) * 0.5;
                times[index] = t;
            }
            std::vector<double> speeds{};
            speeds.reserve(sampleCount);
            for (std::uint32_t index{0U}; index < sampleCount; ++index)
            {
                const std::uint32_t before{(index == 0U) ? 0U : (index - 1U)};
                const std::uint32_t after{((index + 1U) < sampleCount) ? (index + 1U) : (sampleCount - 1U)};
                const double span{times[after] - times[before]};
                if (!(span > 1.0e-9))
                {
                    continue;
                }
                speeds.push_back(std::hypot((x[after] - x[before]) / span, (y[after] - y[before]) / span));
            }
            if (speeds.empty())
            {
                return 0.0;
            }
            std::vector<double> window{};
            double total{0.0};
            for (std::size_t index{0U}; index < speeds.size(); ++index)
            {
                const std::size_t first{(index >= 2U) ? (index - 2U) : 0U};
                const std::size_t last{std::min(speeds.size(), index + 3U)};
                window.assign(speeds.begin() + first, speeds.begin() + last);
                std::sort(window.begin(), window.end());
                total += window[window.size() / 2U];
            }
            return total / static_cast<double>(speeds.size());
        };

        for (const std::int32_t clip : ShowcaseClips)
        {
            if ((clip < 0) || (static_cast<std::size_t>(clip) >= ClipContacts.size()))
            {
                continue;
            }
            const bool loop{IsLoopClipName(Asset.Animations[static_cast<std::size_t>(clip)].Name.c_str())};
            const double frameSeconds{static_cast<double>(
                InferSourceFrameSeconds(Asset.Animations[static_cast<std::size_t>(clip)]))};
            double sumX{0.0};
            double sumY{0.0};
            double sumWeight{0.0};
            double refinedSum{0.0};
            double refinedWeight{0.0};
            double maxSpeed{0.0};
            double maxX{0.0};
            double maxY{0.0};
            double firstSpeed{0.0};
            double firstX{0.0};
            double firstY{0.0};
            double firstStart{std::numeric_limits<double>::infinity()};
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                for (const ClipContact& window : ClipContacts[static_cast<std::size_t>(clip)][limb])
                {
                    const double windowSeconds{
                        static_cast<double>(window.EndS) - static_cast<double>(window.StartS)};
                    // Trim the landing and lift-off roll, as the Studio speed profile does: the
                    // ankle's middle-stance translation is the body speed, while the edges carry
                    // heel-to-toe rotation.
                    const double trim{
                        std::min(windowSeconds * 0.25, (frameSeconds > 0.0) ? (4.0 * frameSeconds) : 0.0)};
                    const double startTime{static_cast<double>(window.StartS) + trim};
                    const double endTime{static_cast<double>(window.EndS) - trim};
                    const double delta{endTime - startTime};
                    if (!(delta > 1.0e-4))
                    {
                        continue;
                    }
                    SoleSample start{};
                    SoleSample end{};
                    if (!soleWorld(clip, static_cast<float>(startTime), limb, start) ||
                        !soleWorld(clip, static_cast<float>(endTime), limb, end))
                    {
                        continue;
                    }
                    const double heelVx{-(static_cast<double>(end.Heel.X) - static_cast<double>(start.Heel.X)) / delta};
                    const double heelVy{-(static_cast<double>(end.Heel.Y) - static_cast<double>(start.Heel.Y)) / delta};
                    const double toeVx{-(static_cast<double>(end.Toe.X) - static_cast<double>(start.Toe.X)) / delta};
                    const double toeVy{-(static_cast<double>(end.Toe.Y) - static_cast<double>(start.Toe.Y)) / delta};
                    const bool flat{(std::fabs(static_cast<double>(start.HeelZ) - static_cast<double>(start.ToeZ)) <= 0.02) &&
                                    (std::fabs(static_cast<double>(end.HeelZ) - static_cast<double>(end.ToeZ)) <= 0.02)};
                    const bool heelLower{(start.HeelZ + end.HeelZ) <= (start.ToeZ + end.ToeZ)};
                    const double vx{flat ? ((heelVx + toeVx) * 0.5) : (heelLower ? heelVx : toeVx)};
                    const double vy{flat ? ((heelVy + toeVy) * 0.5) : (heelLower ? heelVy : toeVy)};
                    const double speed{std::sqrt((vx * vx) + (vy * vy))};
                    sumX += vx * delta;
                    sumY += vy * delta;
                    sumWeight += delta;
                    const double meanSpeed{contactMeanSpeed(clip, window, limb)};
                    if (meanSpeed > 0.0)
                    {
                        refinedSum += meanSpeed * windowSeconds;
                        refinedWeight += windowSeconds;
                    }
                    if (speed > maxSpeed)
                    {
                        maxSpeed = speed;
                        maxX = vx;
                        maxY = vy;
                    }
                    if (window.StartS < firstStart)
                    {
                        firstStart = window.StartS;
                        firstSpeed = speed;
                        firstX = vx;
                        firstY = vy;
                    }
                }
            }
            Motion& motion{motions[static_cast<std::size_t>(clip)]};
            if (sumWeight > 0.0)
            {
                double averageX{sumX / sumWeight};
                double averageY{sumY / sumWeight};
                double averageSpeed{std::sqrt((averageX * averageX) + (averageY * averageY))};
                // Backward plants read slow or fast depending on the heel-to-toe roll, so a loop
                // inside the walk band adopts the contact mean at the endpoint direction. The
                // acceptance band keeps a fast jog on its endpoint estimate.
                if (loop && (refinedWeight > 0.0) && (averageSpeed > 0.05) && (averageSpeed <= 2.0))
                {
                    const double refinedSpeed{refinedSum / refinedWeight};
                    const double share{refinedSpeed / averageSpeed};
                    if ((refinedSpeed > 0.05) && (share >= 0.62) && (share <= 1.2))
                    {
                        const double scale{refinedSpeed / averageSpeed};
                        averageX *= scale;
                        averageY *= scale;
                        averageSpeed = refinedSpeed;
                    }
                }
                if (loop)
                {
                    motion.Speed = static_cast<float>(averageSpeed);
                    motion.VelocityX = static_cast<float>(averageX);
                    motion.VelocityY = static_cast<float>(averageY);
                }
                else
                {
                    // A one-shot has no steady speed: report its fastest plant for the input
                    // direction and its first plant for the entry speed.
                    motion.Speed = static_cast<float>(std::max(maxSpeed, firstSpeed));
                    motion.VelocityX = static_cast<float>((maxSpeed > 0.0) ? maxX : firstX);
                    motion.VelocityY = static_cast<float>((maxSpeed > 0.0) ? maxY : firstY);
                }
            }
        }

        for (std::uint32_t index{0U}; index < ShowcaseInfos.size(); ++index)
        {
            const std::int32_t clip{ShowcaseClips[index]};
            if ((clip < 0) || (static_cast<std::size_t>(clip) >= motions.size()))
            {
                continue;
            }
            const Motion& motion{motions[static_cast<std::size_t>(clip)]};
            ShowcaseInfos[index].SpeedAnchor = motion.Speed;
            ShowcaseInfos[index].VelocityX = motion.VelocityX;
            ShowcaseInfos[index].VelocityY = motion.VelocityY;
        }
        for (std::uint32_t index{0U}; index < PrimitiveInfos.size(); ++index)
        {
            const std::int32_t clip{PrimitiveClips[index]};
            if ((clip < 0) || (static_cast<std::size_t>(clip) >= motions.size()))
            {
                continue;
            }
            const Motion& motion{motions[static_cast<std::size_t>(clip)]};
            PrimitiveInfos[index].SpeedAnchor = motion.Speed;
            PrimitiveInfos[index].VelocityX = motion.VelocityX;
            PrimitiveInfos[index].VelocityY = motion.VelocityY;
        }
        return true;
    }


    bool UalPreview::InitializeClips(const char* InModelPath,
                                     const char* InSupplementPath,
                                     const char* InExpandedPath) noexcept
    {
        if (!LoadAssets(InModelPath, InSupplementPath, InExpandedPath))
        {
            return false;
        }
        Player.Initialize(Asset);
        if (!BuildRetargetSkeleton(RootBoneNode, PelvisNode))
        {
            std::fprintf(stderr, "UalPreview: retarget skeleton build failed\n");
            return false;
        }
        if (!BuildPrimitiveTable())
        {
            std::fprintf(stderr, "UalPreview: primitive table build failed\n");
            return false;
        }
        if (!DetectClipContacts(ContactDetectSettings{}))
        {
            std::fprintf(stderr, "UalPreview: clip contact detection failed\n");
            return false;
        }
        Player.SetClip(-1);
        Player.ResetToBindPose();
        Initialized = true;
        return true;
    }

    bool UalPreview::InitializeField(const char* InModelPath,
                                     const char* InSupplementPath,
                                     const char* InExpandedPath) noexcept
    {
        if (!InitializeClips(InModelPath, InSupplementPath, InExpandedPath))
        {
            return false;
        }
        if (!BuildField())
        {
            std::fprintf(stderr, "UalPreview: PCMF field build failed\n");
            return false;
        }
        return true;
    }

    bool UalPreview::Initialize(const char* InModelPath,
                                const char* InSupplementPath,
                                const char* InExpandedPath) noexcept
    {
        if (!InitializeField(InModelPath, InSupplementPath, InExpandedPath))
        {
            return false;
        }
        if (!Model.Initialize(Asset))
        {
            return false;
        }
        ModelReady = true;
        Player.Evaluate(JointMatrices);
        Model.SetJointMatrices(JointMatrices);
        return true;
    }

    bool UalPreview::InitializeClipModel(const char* InModelPath,
                                         const char* InSupplementPath,
                                         const char* InExpandedPath) noexcept
    {
        if (!InitializeClips(InModelPath, InSupplementPath, InExpandedPath))
        {
            return false;
        }
        if (!Model.Initialize(Asset))
        {
            return false;
        }
        ModelReady = true;
        Player.Evaluate(JointMatrices);
        Model.SetJointMatrices(JointMatrices);
        return true;
    }

    bool UalPreview::IsInitialized() const noexcept
    {
        return Initialized;
    }

    bool UalPreview::IsFieldReady() const noexcept
    {
        return Initialized && FieldData.IsInitialized();
    }

    const Pcmf::Skeleton& UalPreview::GetSkeleton() const noexcept
    {
        return SkeletonData;
    }

    Pcmf::Field&& UalPreview::TakeField() noexcept
    {
        return std::move(FieldData);
    }

    void UalPreview::Update(const Pcmf::Pose& InPose) noexcept
    {
        if (!Initialized || (SkeletonData.JointCount == 0U))
        {
            return;
        }
        const Pcmf::Quaternion frame{RetargetFrame()};
        const Pcmf::Quaternion frameInverse{Inverse(frame)};

        Player.ResetToBindPose();
        Player.BeginBatch();
        const std::uint32_t count{std::min(InPose.JointCount, SkeletonData.JointCount)};
        for (std::uint32_t joint{0U}; joint < count; ++joint)
        {
            const RetargetJoint& binding{Retarget[joint]};
            if (joint == 0U)
            {
                // The UAL root keeps its bind frame; the pelvis local removes the bind
                // root rotation from the composed world delta.
                const Pcmf::Quaternion composed{
                    Pcmf::Multiply(Pcmf::Multiply(frameInverse, InPose.Joints[0].Rotation), frame)};
                const Pcmf::Quaternion kernel{
                    Pcmf::Multiply(Pcmf::Multiply(Inverse(binding.ParentWorld), composed), binding.BindWorld)};
                Player.SetNodeLocalRotation(binding.Node, ToUal(kernel), JointMatrices);
                Player.SetNodeLocalTranslation(binding.Node, binding.BindLocal.Translation, JointMatrices);
                continue;
            }
            const Pcmf::Quaternion kernel{
                Pcmf::Multiply(Pcmf::Multiply(Pcmf::Multiply(Pcmf::Multiply(Inverse(binding.ParentWorld), frameInverse),
                                                             InPose.Joints[joint].Rotation),
                                              frame),
                               binding.BindWorld)};
            Player.SetNodeLocalRotation(binding.Node, ToUal(kernel), JointMatrices);
            const Pcmf::Vector3 translation{Pcmf::Rotate(Inverse(binding.ParentWorld),
                                                         Pcmf::Rotate(frameInverse, InPose.Joints[joint].Translation))};
            Player.SetNodeLocalTranslation(binding.Node, FromKernel(translation), JointMatrices);
        }
        Player.EndBatch(JointMatrices);
        if (ModelReady)
        {
            Model.SetJointMatrices(JointMatrices);
        }
    }

    namespace
    {
        [[nodiscard]] Math::Mat4 ModelTransform(const Pcmf::Vector3& InBodyPosition,
                                                float InBodyYaw,
                                                const Math::Vec3& InPelvisOffset) noexcept
        {
            // 渲染帧是 L。头像的节点/网格仍是 glTF Y-up，toLeft 把它带到 L：
            // (x, y, z)_D -> (-z, x, y)_L。之后绕 +Z 偏航，再平移到身体位置。
            const Math::Vec3 body{InBodyPosition.X, InBodyPosition.Y, InBodyPosition.Z};
            // The asset faces +Z in D, which toLeft maps to -X in L; the extra pi turns it to +X.
            const Math::Mat4 orbit{
                glm::rotate(Math::Mat4{1.0F}, InBodyYaw + 3.14159265359F, Math::Vec3{0.0F, 0.0F, 1.0F})};
            const Math::Vec3 offset{Math::Vec3{orbit * Math::Vec4{InPelvisOffset, 0.0F}}};
            Math::Mat4 toLeft{1.0F};
            toLeft[0] = Math::Vec4{0.0F, 1.0F, 0.0F, 0.0F};
            toLeft[1] = Math::Vec4{0.0F, 0.0F, 1.0F, 0.0F};
            toLeft[2] = Math::Vec4{-1.0F, 0.0F, 0.0F, 0.0F};
            return glm::translate(Math::Mat4{1.0F}, body - offset) * orbit * toLeft;
        }
    }  // namespace

    void UalPreview::Render(const Pcmf::Vector3& InBodyPosition,
                            float InBodyYaw,
                            const Math::Mat4& InViewProjection) noexcept
    {
        if (!Initialized || !ModelReady)
        {
            return;
        }
        const Math::Mat4 model{ModelTransform(InBodyPosition, InBodyYaw, PelvisModelOffset)};
        Model.Render(model, InViewProjection);
    }

    const Asset::GltfAsset& UalPreview::GetAsset() const noexcept
    {
        return Asset;
    }

    float UalPreview::GetPelvisHeight() const noexcept
    {
        return PelvisHeight;
    }

    float UalPreview::GetFootHeight() const noexcept
    {
        return FootHeight;
    }

    float UalPreview::GetSolePlaneHeight() const noexcept
    {
        return PelvisModelOffset.z - PelvisHeight;
    }

    const std::vector<ClipContact>& UalPreview::GetClipContacts(std::int32_t InClip,
                                                                std::uint32_t InLimb) const noexcept
    {
        static const std::vector<ClipContact> empty{};
        if ((InClip < 0) || (static_cast<std::size_t>(InClip) >= ClipContacts.size()) || (InLimb >= 2U))
        {
            return empty;
        }
        return ClipContacts[static_cast<std::size_t>(InClip)][InLimb];
    }

    float UalPreview::GetMeshSoleOffset(std::uint32_t InLimb) const noexcept
    {
        return (InLimb < 2U) ? MeshSoleOffset[InLimb] : 0.0F;
    }

    bool UalPreview::GetJointWorldPosition(std::uint32_t InJoint,
                                           const Pcmf::Vector3& InBodyPosition,
                                           float InBodyYaw,
                                           Math::Vec3& OutPosition) const noexcept
    {
        if ((!Initialized) || (InJoint >= Retarget.size()))
        {
            return false;
        }
        const std::int32_t node{Retarget[InJoint].Node};
        const std::vector<Math::Mat4>& globals{Player.GetNodeGlobals()};
        if ((node < 0) || (static_cast<std::size_t>(node) >= globals.size()))
        {
            return false;
        }
        const Math::Mat4 model{ModelTransform(InBodyPosition, InBodyYaw, PelvisModelOffset)};
        OutPosition = Math::Vec3{model * Math::Vec4{Math::Vec3{globals[static_cast<std::size_t>(node)][3]}, 1.0F}};
        return true;
    }

    float UalPreview::MeasureAlignment(const Pcmf::WorldPose& InWorld,
                                       const Pcmf::Vector3& InBodyPosition,
                                       float InBodyYaw,
                                       std::uint32_t& OutWorstJoint) const noexcept
    {
        OutWorstJoint = 0U;
        float worst{0.0F};
        const std::uint32_t count{std::min(InWorld.JointCount, SkeletonData.JointCount)};
        for (std::uint32_t joint{0U}; joint < count; ++joint)
        {
            Math::Vec3 position{};
            if (!GetJointWorldPosition(joint, InBodyPosition, InBodyYaw, position))
            {
                continue;
            }
            const Math::Vec3 expected{InWorld.Joints[joint].Translation.X,
                                      InWorld.Joints[joint].Translation.Y,
                                      InWorld.Joints[joint].Translation.Z};
            const float error{glm::length(position - expected)};
            if (error > worst)
            {
                worst = error;
                OutWorstJoint = joint;
            }
        }
        return worst;
    }
}  // namespace Cbl::Demo::PcmfLab
