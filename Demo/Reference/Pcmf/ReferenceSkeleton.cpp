// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceSkeleton.cpp
 * @brief Reference biped bind skeleton.
 */

#include <Demo/Reference/Pcmf/ReferenceSkeleton.h>

#include <cstdint>

namespace Cbl::PcmfReference
{
    Pcmf::Skeleton MakeReferenceSkeleton() noexcept
    {
        Pcmf::Skeleton skeleton{};
        skeleton.Id = 1U;
        skeleton.RootJoint = 0U;
        skeleton.JointCount = 18U;
        skeleton.LimbCount = 2U;

        const auto setJoint =
            [&skeleton](std::uint32_t InIndex, std::uint32_t InParent, float InX, float InY, float InZ)
        {
            skeleton.Joints[InIndex].Parent = InParent;
            skeleton.Joints[InIndex].Bind.Translation = Pcmf::Vector3{InX, InY, InZ};
        };

        setJoint(0U, 0xFFFFFFFFU, 0.0F, 0.0F, 0.0F);  // pelvis
        setJoint(1U, 0U, 0.0F, 0.0F, 0.12F);          // spine
        setJoint(2U, 1U, 0.0F, 0.0F, 0.18F);          // chest
        setJoint(3U, 2U, 0.0F, 0.0F, 0.18F);          // neck
        setJoint(4U, 3U, 0.0F, 0.0F, 0.10F);          // head

        // L 帧：+X 前、+Y 右、+Z 上。
        setJoint(5U, 0U, 0.0F, -0.12F, 0.02F);  // left hip
        setJoint(6U, 5U, 0.0F, 0.0F, -0.45F);   // left knee
        setJoint(7U, 6U, 0.0F, 0.0F, -0.45F);   // left ankle
        setJoint(8U, 7U, 0.18F, 0.0F, -0.08F);  // left toe

        setJoint(9U, 0U, 0.0F, 0.12F, 0.02F);     // right hip
        setJoint(10U, 9U, 0.0F, 0.0F, -0.45F);    // right knee
        setJoint(11U, 10U, 0.0F, 0.0F, -0.45F);   // right ankle
        setJoint(12U, 11U, 0.18F, 0.0F, -0.08F);  // right toe

        setJoint(13U, 2U, 0.0F, -0.18F, 0.06F);  // left shoulder
        setJoint(14U, 13U, 0.0F, 0.0F, -0.28F);  // left elbow
        setJoint(15U, 14U, 0.0F, 0.0F, -0.24F);  // left hand

        setJoint(16U, 2U, 0.0F, 0.18F, 0.06F);   // right shoulder
        setJoint(17U, 16U, 0.0F, 0.0F, -0.28F);  // right elbow

        for (std::uint32_t index{0U}; index < skeleton.JointCount; ++index)
        {
            skeleton.Joints[index].Bind.Rotation = Pcmf::Quaternion{};
        }

        const auto setupLimb = [&skeleton](std::uint32_t InLimb,
                                           std::uint32_t InHip,
                                           std::uint32_t InKnee,
                                           std::uint32_t InAnkle,
                                           std::uint32_t InToe)
        {
            Pcmf::LimbChain& limb{skeleton.Limbs[InLimb]};
            limb.HipJoint = InHip;
            limb.KneeJoint = InKnee;
            limb.AnkleJoint = InAnkle;
            limb.ToeJoint = InToe;
            limb.ThighLength = 0.45F;
            limb.ShinLength = 0.45F;
            limb.FootLength = 0.22F;
            // 脚局部帧与 L 一致：+X 前、+Y 右、+Z 上。
            limb.SolePoints[0] = Pcmf::Vector3{0.06F, 0.0F, -0.08F};
            limb.SolePoints[1] = Pcmf::Vector3{0.16F, 0.0F, -0.08F};
            limb.SolePoints[2] = Pcmf::Vector3{0.10F, -0.05F, -0.08F};
            limb.SolePoints[3] = Pcmf::Vector3{0.10F, 0.05F, -0.08F};
        };
        setupLimb(0U, 5U, 6U, 7U, 8U);
        setupLimb(1U, 9U, 10U, 11U, 12U);
        return skeleton;
    }
}  // namespace Cbl::PcmfReference
