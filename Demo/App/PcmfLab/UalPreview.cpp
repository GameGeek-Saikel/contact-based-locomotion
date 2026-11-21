// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file UalPreview.cpp
 * @brief Sample UAL clips into the PCMF field and render the same skeleton.
 */

#include <Demo/App/PcmfLab/UalPreview.h>

#include <Demo/Asset/GltfLoader.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <string>
#include <utility>

namespace Cbl::Demo::PcmfLab
{
    namespace Coupling = Cbl::Kernel::Coupling;

    namespace
    {
        constexpr float HalfSqrt2{0.70710678118F};

        /** glTF/UAL Y-up to PCMF kernel Z-up: (x,y,z) -> (x,-z,y). */
        [[nodiscard]] Pcmf::Vector3 ToKernel(const Math::Vec3& InValue) noexcept
        {
            return Pcmf::Vector3{InValue.x, -InValue.z, InValue.y};
        }

        [[nodiscard]] Pcmf::Quaternion ToKernel(const Math::Quat& InValue) noexcept
        {
            // R = +90 deg around X; q_kernel = R * q * R^-1.
            const Pcmf::Quaternion q{InValue.x, InValue.y, InValue.z, InValue.w};
            const Pcmf::Quaternion r{HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            const Pcmf::Quaternion rInv{-HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            return Pcmf::Normalize(Pcmf::Multiply(Pcmf::Multiply(r, q), rInv));
        }

        [[nodiscard]] Pcmf::Quaternion ToUal(const Pcmf::Quaternion& InValue) noexcept
        {
            const Pcmf::Quaternion q{InValue.X, InValue.Y, InValue.Z, InValue.W};
            const Pcmf::Quaternion r{-HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            const Pcmf::Quaternion rInv{HalfSqrt2, 0.0F, 0.0F, HalfSqrt2};
            return Pcmf::Normalize(Pcmf::Multiply(Pcmf::Multiply(r, q), rInv));
        }

        struct Preset
        {
            const char* Name;
            Coupling::ContactRegime Regime;
            Coupling::GaitDirection Direction;
            float Speed;
        };

        constexpr std::array<Preset, 10> Presets{{
            {"Idle_Loop", Coupling::ContactRegime::Stop, Coupling::GaitDirection::Forward, 0.0F},
            {"Walk_Fwd_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Forward, 1.15F},
            {"Walk_Bwd_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::Back, 0.60F},
            {"Walk_L_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeLeft, 0.90F},
            {"Walk_R_Loop", Coupling::ContactRegime::Walk, Coupling::GaitDirection::StrafeRight, 0.90F},
            {"Jog_Fwd_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Forward, 2.40F},
            {"Jog_Bwd_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::Back, 1.60F},
            {"Jog_Left_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::StrafeLeft, 2.20F},
            {"Jog_Right_Loop", Coupling::ContactRegime::Jog, Coupling::GaitDirection::StrafeRight, 2.20F},
            {"Run_Fwd_Loop", Coupling::ContactRegime::Run, Coupling::GaitDirection::Forward, 4.40F},
        }};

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
    }  // namespace

    bool UalPreview::InitializeField(const char* InModelPath) noexcept
    {
        if (!Asset::LoadGltf(InModelPath, Asset))
        {
            return false;
        }
        Player.Initialize(Asset);
        const std::vector<int32_t>& nodes{Asset.Skin.JointNodes};
        const std::uint32_t jointCount{static_cast<std::uint32_t>(
            std::min<std::size_t>(nodes.size(), static_cast<std::size_t>(Pcmf::MaxSkeletonJoints)))};
        if (jointCount < 8U)
        {
            return false;
        }
        JointToNode.assign(jointCount, -1);
        std::vector<int32_t> nodeToJoint(Asset.NodeNames.size(), -1);
        for (std::uint32_t joint{0U}; joint < jointCount; ++joint)
        {
            JointToNode[joint] = nodes[joint];
            if (nodes[joint] >= 0)
            {
                nodeToJoint[static_cast<std::size_t>(nodes[joint])] = static_cast<std::int32_t>(joint);
            }
        }
        SkeletonData = Pcmf::Skeleton{};
        SkeletonData.Id = 1U;
        SkeletonData.JointCount = jointCount;
        SkeletonData.RootJoint = 0U;
        for (std::uint32_t joint{0U}; joint < jointCount; ++joint)
        {
            const std::int32_t node{JointToNode[joint]};
            std::int32_t parent{static_cast<std::int32_t>(joint)};
            for (std::int32_t parentNode = (node >= 0 ? Asset.NodeParents[node] : -1); parentNode >= 0;
                 parentNode = Asset.NodeParents[parentNode])
            {
                if (nodeToJoint[static_cast<std::size_t>(parentNode)] >= 0)
                {
                    parent = nodeToJoint[static_cast<std::size_t>(parentNode)];
                    break;
                }
            }
            if (parent == static_cast<std::int32_t>(joint))
            {
                SkeletonData.RootJoint = joint;
            }
            Pcmf::Joint& out{SkeletonData.Joints[joint]};
            out.Parent =
                (parent == static_cast<std::int32_t>(joint)) ? 0xFFFFFFFFU : static_cast<std::uint32_t>(parent);
            Asset::NodeTrs local{};
            (void)Player.GetNodeLocalTransform(node, local);
            out.Bind.Translation = ToKernel(local.Translation);
            out.Bind.Rotation = ToKernel(local.Rotation);
        }

        // Two leg chains by UAL bone names.
        const std::int32_t hipL{FindNode(Asset, "thigh_l")};
        const std::int32_t kneeL{FindNode(Asset, "calf_l")};
        const std::int32_t ankleL{FindNode(Asset, "foot_l")};
        const std::int32_t toeL{FindNode(Asset, "ball_l")};
        const std::int32_t hipR{FindNode(Asset, "thigh_r")};
        const std::int32_t kneeR{FindNode(Asset, "calf_r")};
        const std::int32_t ankleR{FindNode(Asset, "foot_r")};
        const std::int32_t toeR{FindNode(Asset, "ball_r")};
        const auto jointOf = [&nodeToJoint](std::int32_t node) noexcept -> std::uint32_t
        {
            if (node < 0)
            {
                return 0U;
            }
            const std::int32_t joint{nodeToJoint[static_cast<std::size_t>(node)]};
            return (joint >= 0) ? static_cast<std::uint32_t>(joint) : 0U;
        };
        SkeletonData.LimbCount = 2U;
        SkeletonData.Limbs[0].HipJoint = jointOf(hipL);
        SkeletonData.Limbs[0].KneeJoint = jointOf(kneeL);
        SkeletonData.Limbs[0].AnkleJoint = jointOf(ankleL);
        SkeletonData.Limbs[0].ToeJoint = jointOf(toeL);
        SkeletonData.Limbs[1].HipJoint = jointOf(hipR);
        SkeletonData.Limbs[1].KneeJoint = jointOf(kneeR);
        SkeletonData.Limbs[1].AnkleJoint = jointOf(ankleR);
        SkeletonData.Limbs[1].ToeJoint = jointOf(toeR);
        for (Pcmf::LimbChain& limb : SkeletonData.Limbs)
        {
            limb.ThighLength = std::max(0.10F, -SkeletonData.Joints[limb.KneeJoint].Bind.Translation.Z);
            limb.ShinLength = std::max(0.10F, -SkeletonData.Joints[limb.AnkleJoint].Bind.Translation.Z);
            limb.FootLength = 0.22F;
            limb.SolePoints[0] = Pcmf::Vector3{0.0F, 0.06F, -0.08F};
            limb.SolePoints[1] = Pcmf::Vector3{0.0F, 0.16F, -0.08F};
        }

        const std::int32_t pelvisRootNode{FindNode(Asset, "pelvis")};
        if ((pelvisRootNode >= 0) && (static_cast<std::size_t>(pelvisRootNode) < nodeToJoint.size()) &&
            (nodeToJoint[static_cast<std::size_t>(pelvisRootNode)] >= 0))
        {
            const std::uint32_t pelvisJoint{
                static_cast<std::uint32_t>(nodeToJoint[static_cast<std::size_t>(pelvisRootNode)])};
            SkeletonData.RootJoint = pelvisJoint;
            SkeletonData.Joints[pelvisJoint].Parent = 0xFFFFFFFFU;
            SkeletonData.Joints[pelvisJoint].Bind.Translation = Pcmf::Vector3{};
        }

        Pcmf::FieldSettings settings{};
        settings.TopK = 4U;
        settings.Temperature = 0.12F;
        settings.PhaseKeys = 8U;
        std::array<Pcmf::FieldPrimitiveData, Pcmf::MaxFieldPrimitives> primitives{};
        std::uint32_t primitiveCount{0U};
        for (const Preset& preset : Presets)
        {
            const std::int32_t clip{Asset.FindAnimation(preset.Name)};
            if ((clip < 0) || (primitiveCount >= Pcmf::MaxFieldPrimitives))
            {
                continue;
            }
            const Asset::AnimationClip& animation{Asset.Animations[static_cast<std::size_t>(clip)]};
            Pcmf::FieldPrimitiveData& data{primitives[primitiveCount]};
            data.Info.PrimitiveId = primitiveCount;
            data.Info.RegimeId = static_cast<std::uint32_t>(preset.Regime);
            data.Info.DirectionId = static_cast<std::uint32_t>(preset.Direction);
            data.Info.TerrainId = 0U;
            data.Info.SpeedAnchor = preset.Speed;
            data.Info.Stride = (preset.Regime == Coupling::ContactRegime::Jog)
                                   ? 2.6F
                                   : ((preset.Regime == Coupling::ContactRegime::Run) ? 3.6F : 1.4F);
            data.Info.PhaseKeyCount = settings.PhaseKeys;
            data.Anchor.Values[static_cast<std::uint32_t>(Pcmf::ControlDimension::Speed)] =
                std::clamp(preset.Speed / 4.5F, -1.0F, 1.0F);
            data.KeyCount = settings.PhaseKeys;
            for (std::uint32_t key{0U}; key < settings.PhaseKeys; ++key)
            {
                const float phase{static_cast<float>(key) / static_cast<float>(settings.PhaseKeys)};
                const float time{phase * std::max(animation.Duration, 0.0F)};
                Player.SetClip(clip, true);
                Player.SetTime(time);
                Player.Evaluate(JointMatrices);
                Pcmf::Pose& pose{data.Keys[key]};
                pose.JointCount = jointCount;
                for (std::uint32_t joint{0U}; joint < jointCount; ++joint)
                {
                    Asset::NodeTrs local{};
                    (void)Player.GetNodeLocalTransform(JointToNode[joint], local);
                    pose.Joints[joint].Translation =
                        (joint == SkeletonData.RootJoint) ? Pcmf::Vector3{} : ToKernel(local.Translation);
                    pose.Joints[joint].Rotation = ToKernel(local.Rotation);
                }
            }
            ++primitiveCount;
        }
        if (primitiveCount == 0U)
        {
            return false;
        }
        Pcmf::Field field{};
        if (!field.Initialize(SkeletonData, settings, primitives.data(), primitiveCount))
        {
            return false;
        }
        FieldData = std::move(field);
        PelvisHeight = 0.0F;
        const std::vector<Math::Mat4>& globals{Player.GetNodeGlobals()};
        const std::int32_t pelvisNode{FindNode(Asset, "pelvis")};
        if ((pelvisNode >= 0) && (static_cast<std::size_t>(pelvisNode) < globals.size()))
        {
            PelvisHeight = std::max(0.0F, glm::vec3(globals[static_cast<std::size_t>(pelvisNode)][3]).y);
        }
        Initialized = true;
        return true;
    }

    bool UalPreview::Initialize(const char* InModelPath) noexcept
    {
        if (!InitializeField(InModelPath))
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

    Pcmf::Field UalPreview::TakeField() noexcept
    {
        return std::move(FieldData);
    }

    void UalPreview::Update(const Pcmf::Pose& InPose) noexcept
    {
        if (!Initialized)
        {
            return;
        }
        Player.BeginBatch();
        const std::uint32_t count{std::min<std::uint32_t>(InPose.JointCount, SkeletonData.JointCount)};
        for (std::uint32_t joint{0U}; joint < count; ++joint)
        {
            const std::int32_t node{JointToNode[joint]};
            if (node < 0)
            {
                continue;
            }
            const Pcmf::Quaternion ual{ToUal(InPose.Joints[joint].Rotation)};
            Player.SetNodeLocalRotation(node, Math::Quat{ual.W, ual.X, ual.Y, ual.Z}, JointMatrices);
        }
        Player.EndBatch(JointMatrices);
        if (ModelReady)
        {
            Model.SetJointMatrices(JointMatrices);
        }
    }

    void UalPreview::Render(const Pcmf::Vector3& InBodyPosition,
                            float InBodyYaw,
                            const Math::Mat4& InViewProjection) noexcept
    {
        if (!Initialized || !ModelReady)
        {
            return;
        }
        const Math::Vec3 origin{InBodyPosition.X, InBodyPosition.Z - PelvisHeight, InBodyPosition.Y};
        const Math::Mat4 model{glm::translate(Math::Mat4{1.0F}, origin) *
                               glm::rotate(Math::Mat4{1.0F}, InBodyYaw + 3.14159265359F, Math::Vec3{0.0F, 1.0F, 0.0F})};
        Model.Render(model, InViewProjection);
    }

    const Asset::GltfAsset& UalPreview::GetAsset() const noexcept
    {
        return Asset;
    }
}  // namespace Cbl::Demo::PcmfLab
