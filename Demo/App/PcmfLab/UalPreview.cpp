// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.cpp
 * @brief Sample UAL clips into the PCMF field and drive the UAL skin from the same pose.
 */

#include <Demo/App/PcmfLab/UalPreview.h>

#include <Demo/Asset/GltfLoader.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Demo::PcmfLab
{
    namespace Coupling = Cbl::Kernel::Coupling;

    namespace
    {
        constexpr float HalfSqrt2{0.70710678118F};

        /** Kernel Z-up to demo Y-up; the same convention PcmfLabMain draws with. */
        [[nodiscard]] Math::Vec3 ToDemo(const Pcmf::Vector3& InKernel) noexcept
        {
            return Math::Vec3{InKernel.X, InKernel.Z, -InKernel.Y};
        }

        /** Demo Y-up to kernel Z-up. */
        [[nodiscard]] Pcmf::Vector3 ToKernel(const Math::Vec3& InValue) noexcept
        {
            return Pcmf::Vector3{InValue.x, -InValue.z, InValue.y};
        }

        /** Demo Y-up rotation to kernel Z-up: `q_kernel = R_x(90) q R_x(-90)`. */
        [[nodiscard]] Pcmf::Quaternion ToKernel(const Math::Quat& InValue) noexcept
        {
            const Pcmf::Quaternion q{InValue.x, InValue.y, InValue.z, InValue.w};
            const Pcmf::Quaternion r{HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            const Pcmf::Quaternion rInv{-HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            return Pcmf::Normalize(Pcmf::Multiply(Pcmf::Multiply(r, q), rInv));
        }

        /** Kernel Z-up rotation to demo Y-up. */
        [[nodiscard]] Pcmf::Quaternion FromKernel(const Pcmf::Quaternion& InValue) noexcept
        {
            const Pcmf::Quaternion q{InValue.X, InValue.Y, InValue.Z, InValue.W};
            const Pcmf::Quaternion r{-HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            const Pcmf::Quaternion rInv{HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            return Pcmf::Normalize(Pcmf::Multiply(Pcmf::Multiply(r, q), rInv));
        }

        /** Kernel Z-up vector to demo Y-up. */
        [[nodiscard]] Math::Vec3 FromKernel(const Pcmf::Vector3& InValue) noexcept
        {
            return Math::Vec3{InValue.X, InValue.Z, -InValue.Y};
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

        /** Retarget frame `F`: a 180 degree yaw that turns UAL facing (-Y) into kernel facing (+Y). */
        [[nodiscard]] Pcmf::Quaternion RetargetFrame() noexcept
        {
            return Pcmf::Quaternion{0.0F, 0.0F, 1.0F, 0.0F};
        }

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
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
            const char* Name;
            Coupling::ContactRegime Regime;
            Coupling::GaitDirection Direction;
            float Speed;
            float Stride;
        };

        // Idle and the authored UAL locomotion families. Every entry is also the
        // selectable animation in the pure-physics showcase; missing clips are skipped.
        constexpr std::array<Preset, 12> Presets{{
            {"Idle_Loop", "Idle", Coupling::ContactRegime::Stop, Coupling::GaitDirection::Forward, 0.0F, 1.2F},
            {"Walk_Fwd_Loop", "Walk_Fwd", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Forward, 1.07F, 1.4F},
            {"Walk_Bwd_Loop", "Walk_Bwd", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Back, 0.80F, 1.4F},
            {"Walk_L_Loop", "Walk_L", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeLeft, 0.58F, 1.2F},
            {"Walk_R_Loop", "Walk_R", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeRight, 0.58F, 1.2F},
            {"Jog_Fwd_Loop", "Jog_Fwd", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.80F, 2.6F},
            {"Jog_Bwd_Loop", "Jog_Bwd", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Back, 2.00F, 2.4F},
            {"Jog_Left_Loop", "Jog_L", Coupling::ContactRegime::Jog, Coupling::GaitDirection::StrafeLeft, 2.20F, 2.4F},
            {"Jog_Right_Loop",
             "Jog_R",
             Coupling::ContactRegime::Jog,
             Coupling::GaitDirection::StrafeRight,
             2.20F,
             2.4F},
            {"Jog_Fwd_L_Loop",
             "Jog_Fwd_L",
             Coupling::ContactRegime::Jog,
             Coupling::GaitDirection::Forward,
             2.60F,
             2.6F},
            {"Jog_Fwd_R_Loop",
             "Jog_Fwd_R",
             Coupling::ContactRegime::Jog,
             Coupling::GaitDirection::Forward,
             2.60F,
             2.6F},
            {"Turn90_L", "Turn_L", Coupling::ContactRegime::Turn, Coupling::GaitDirection::AimLeft, 0.0F, 1.2F},
        }};
    }  // namespace

    bool UalPreview::LoadAssets(const char* InModelPath, const char* InSupplementPath) noexcept
    {
        if (!Asset::LoadGltf(InModelPath, Asset))
        {
            return false;
        }
        if ((InSupplementPath != nullptr) && (InSupplementPath[0] != '\0'))
        {
            if (!Asset::LoadAnimationSupplement(InSupplementPath, Asset))
            {
                std::fprintf(stderr, "UalPreview: supplement has no usable animations: %s\n", InSupplementPath);
            }
        }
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
            const float toeY{std::max(toeTip.Y, ballOffset.Y)};
            const float soleZ{std::min(ballOffset.Z, toeTip.Z)};
            const float heelY{-0.06F};
            const float lateral{0.045F};
            chain.SolePoints[0] = Pcmf::Vector3{-lateral, toeY, soleZ};
            chain.SolePoints[1] = Pcmf::Vector3{lateral, toeY, soleZ};
            chain.SolePoints[2] = Pcmf::Vector3{-lateral, heelY, soleZ};
            chain.SolePoints[3] = Pcmf::Vector3{lateral, heelY, soleZ};
            FootHeight = std::max(FootHeight, -soleZ);
            if (limb == 0U)
            {
                const Pcmf::Vector3 pelvisWorld{worldPosition[static_cast<std::size_t>(InPelvisNode)]};
                PelvisHeight = std::max(0.3F, pelvisWorld.Z - (ankleWorld.Z + soleZ));
                PelvisModelOffset = FromKernel(pelvisWorld);
            }
        }
        if (SkeletonData.LimbCount == 0U)
        {
            return false;
        }
        return true;
    }

    bool UalPreview::BuildField() noexcept
    {
        const Pcmf::Quaternion frame{RetargetFrame()};
        const Pcmf::Quaternion frameInverse{Inverse(frame)};

        Pcmf::FieldSettings settings{};
        settings.TopK = 4U;
        settings.Temperature = 0.12F;
        settings.PhaseKeys = Pcmf::MaxFieldPhaseKeys;
        // Twenty primitives are about 0.6 MB; a stack array plus a local field would exceed the default
        // 1 MB Windows stack reserve.
        std::vector<Pcmf::FieldPrimitiveData> primitives(Pcmf::MaxFieldPrimitives);
        std::uint32_t primitiveCount{0U};

        for (const Preset& preset : Presets)
        {
            const std::int32_t clip{Asset.FindAnimation(preset.Clip)};
            if ((clip < 0) || (primitiveCount >= Pcmf::MaxFieldPrimitives))
            {
                continue;
            }
            const Asset::AnimationClip& animation{Asset.Animations[static_cast<std::size_t>(clip)]};
            if (!(animation.Duration > 0.0F))
            {
                continue;
            }
            Pcmf::FieldPrimitiveData& data{primitives[primitiveCount]};
            data.Info.PrimitiveId = primitiveCount;
            data.Info.RegimeId = static_cast<std::uint32_t>(preset.Regime);
            data.Info.DirectionId = static_cast<std::uint32_t>(preset.Direction);
            data.Info.TerrainId = 0U;
            data.Info.SpeedAnchor = preset.Speed;
            data.Info.Stride = std::max(0.2F, preset.Stride);
            data.Info.PhaseKeyCount = settings.PhaseKeys;
            std::snprintf(data.Info.Name, sizeof(data.Info.Name), "%s", preset.Name);
            std::snprintf(data.Info.SourceClip, sizeof(data.Info.SourceClip), "%s", preset.Clip);

            const float normalizedSpeed{Clamp(preset.Speed / 4.5F, 0.0F, 1.5F)};
            const float signedForward{
                (preset.Direction == Coupling::GaitDirection::Forward)
                    ? normalizedSpeed
                    : ((preset.Direction == Coupling::GaitDirection::Back) ? -normalizedSpeed : 0.0F)};
            const float signedLateral{
                (preset.Direction == Coupling::GaitDirection::StrafeLeft)
                    ? -preset.Speed * 0.5F
                    : ((preset.Direction == Coupling::GaitDirection::StrafeRight) ? preset.Speed * 0.5F : 0.0F)};
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::Speed)] = normalizedSpeed;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::ForwardVelocity)] = signedForward;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::LateralVelocity)] =
                Clamp(signedLateral, -1.5F, 1.5F);
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::YawRate)] =
                (preset.Regime == Coupling::ContactRegime::Turn) ? Clamp(preset.Speed * 0.3F, -1.5F, 1.5F) : 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::AimOffset)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::SupportTilt)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::StepHeight)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::LoadAsymmetry)] = 0.0F;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::PhaseRate)] =
                Clamp((preset.Speed / data.Info.Stride) / 60.0F / 0.05F, 0.0F, 1.0F);

            data.KeyCount = settings.PhaseKeys;
            for (std::uint32_t key{0U}; key < settings.PhaseKeys; ++key)
            {
                const float phase{static_cast<float>(key) / static_cast<float>(settings.PhaseKeys)};
                Player.SetClip(clip, true);
                Player.SetTime(phase * animation.Duration);
                Player.Evaluate(JointMatrices);

                Pcmf::Pose& pose{data.Keys[key]};
                pose.JointCount = SkeletonData.JointCount;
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
                pose.Joints[0].Rotation = Pcmf::Multiply(Pcmf::Multiply(frame, composed), frameInverse);
                pose.Joints[0].Translation = Pcmf::Vector3{};

                for (std::uint32_t joint{1U}; joint < SkeletonData.JointCount; ++joint)
                {
                    const RetargetJoint& binding{Retarget[joint]};
                    Asset::NodeTrs local{};
                    (void)Player.GetNodeLocalTransform(binding.Node, local);
                    const Pcmf::Quaternion animated{ToKernel(local.Rotation)};
                    const Pcmf::Quaternion translated{
                        Pcmf::Multiply(Pcmf::Multiply(binding.ParentWorld, animated), Inverse(binding.BindWorld))};
                    pose.Joints[joint].Rotation = Pcmf::Multiply(Pcmf::Multiply(frame, translated), frameInverse);
                    pose.Joints[joint].Translation =
                        Pcmf::Rotate(frame, Pcmf::Rotate(binding.ParentWorld, ToKernel(local.Translation)));
                }
            }
            ++primitiveCount;
        }
        if (primitiveCount == 0U)
        {
            return false;
        }

        if (!FieldData.Initialize(SkeletonData, settings, primitives.data(), primitiveCount))
        {
            return false;
        }
        return true;
    }

    bool UalPreview::InitializeField(const char* InModelPath, const char* InSupplementPath) noexcept
    {
        if (!LoadAssets(InModelPath, InSupplementPath))
        {
            return false;
        }
        Player.Initialize(Asset);
        if (!BuildRetargetSkeleton(RootBoneNode, PelvisNode))
        {
            std::fprintf(stderr, "UalPreview: retarget skeleton build failed\n");
            return false;
        }
        if (!BuildField())
        {
            std::fprintf(stderr, "UalPreview: PCMF field build failed\n");
            return false;
        }
        Player.SetClip(-1);
        Player.ResetToBindPose();
        Initialized = true;
        return true;
    }

    bool UalPreview::Initialize(const char* InModelPath, const char* InSupplementPath) noexcept
    {
        if (!InitializeField(InModelPath, InSupplementPath))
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
            const Math::Vec3 body{ToDemo(InBodyPosition)};
            const Math::Mat4 orbit{
                glm::rotate(Math::Mat4{1.0F}, InBodyYaw + 3.14159265359F, Math::Vec3{0.0F, 1.0F, 0.0F})};
            const Math::Vec3 offset{Math::Vec3{orbit * Math::Vec4{InPelvisOffset, 0.0F}}};
            return glm::translate(Math::Mat4{1.0F}, body - offset) * orbit;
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

    bool UalPreview::GetJointDemoPosition(std::uint32_t InJoint,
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
            if (!GetJointDemoPosition(joint, InBodyPosition, InBodyYaw, position))
            {
                continue;
            }
            const Math::Vec3 expected{ToDemo(InWorld.Joints[joint].Translation)};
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
