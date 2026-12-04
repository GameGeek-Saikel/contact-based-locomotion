// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ReferenceField.cpp
 * @brief Reference biped field: procedural walk, jog, run, turn, and strafe primitives.
 */

#include <Demo/Reference/Pcmf/ReferenceField.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

namespace Cbl::PcmfReference
{
    namespace
    {
        namespace Coupling = Cbl::Kernel::Coupling;

        using Pcmf::Add;
        using Pcmf::ControlDimension;
        using Pcmf::FieldPrimitiveData;
        using Pcmf::FromAxisAngle;
        using Pcmf::LimbChain;
        using Pcmf::MakeBindPose;
        using Pcmf::MaxFieldPhaseKeys;
        using Pcmf::MaxFieldPrimitives;
        using Pcmf::MaxSkeletonLimbs;
        using Pcmf::Multiply;
        using Pcmf::Normalize;
        using Pcmf::Pose;
        using Pcmf::Skeleton;
        using Pcmf::Vector3;

        constexpr float Pi{3.14159265358979323846F};

        constexpr float MetersPerSecondScale{4.5F};

        constexpr float YawRateScale{2.0F};

        constexpr float LateralScale{2.0F};

        constexpr float PhaseRateScale{0.05F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float Fractional(float InValue) noexcept
        {
            return InValue - std::floor(InValue);
        }

        void AddRotation(Pose& InOutPose, std::uint32_t InJoint, const Vector3& InAxis, float InRadians) noexcept
        {
            if (InJoint >= InOutPose.JointCount)
            {
                return;
            }
            InOutPose.Joints[InJoint].Rotation =
                Normalize(Multiply(InOutPose.Joints[InJoint].Rotation, FromAxisAngle(InAxis, InRadians)));
        }

        void AddTranslation(Pose& InOutPose, std::uint32_t InJoint, const Vector3& InDelta) noexcept
        {
            if (InJoint >= InOutPose.JointCount)
            {
                return;
            }
            InOutPose.Joints[InJoint].Translation = Add(InOutPose.Joints[InJoint].Translation, InDelta);
        }

        /** Procedural parameters of one primitive. */
        struct PrimitiveSpec
        {
            Coupling::ContactRegime Regime{Coupling::ContactRegime::Walk};

            Coupling::GaitDirection Direction{Coupling::GaitDirection::Forward};

            Coupling::TerrainClass Terrain{Coupling::TerrainClass::Flat};

            float Speed{1.0F};

            float YawRate{0.0F};

            float Lateral{0.0F};

            float Aim{0.0F};

            float Stride{1.4F};

            float Swing{0.5F};

            float Knee{0.5F};

            float Bob{0.02F};

            float Lean{0.05F};

            float BaseKnee{0.08F};

            float LateralSwing{0.0F};

            float TorsoTwist{0.06F};
        };

        /** Append one primitive; \p InSpeed drives its control anchor. */
        void AppendSpec(PrimitiveSpec (&OutSpecs)[MaxFieldPrimitives],
                        std::uint32_t& InOutCount,
                        Coupling::ContactRegime InRegime,
                        Coupling::GaitDirection InDirection,
                        float InSpeed,
                        float InSwing,
                        float InKnee,
                        float InLateralSwing,
                        float InYawRate,
                        float InAim) noexcept
        {
            if (InOutCount >= MaxFieldPrimitives)
            {
                return;
            }
            PrimitiveSpec& spec{OutSpecs[InOutCount]};
            spec = PrimitiveSpec{};
            spec.Regime = InRegime;
            spec.Direction = InDirection;
            spec.Speed = InSpeed;
            spec.Swing = InSwing;
            spec.Knee = InKnee;
            spec.LateralSwing = InLateralSwing;
            spec.YawRate = InYawRate;
            spec.Aim = InAim;
            switch (InRegime)
            {
                case Coupling::ContactRegime::Walk:
                    spec.Stride = 1.4F;
                    spec.Bob = 0.020F;
                    spec.Lean = 0.05F;
                    spec.BaseKnee = 0.08F;
                    break;
                case Coupling::ContactRegime::Jog:
                    spec.Stride = 2.2F;
                    spec.Bob = 0.035F;
                    spec.Lean = 0.10F;
                    spec.BaseKnee = 0.14F;
                    break;
                case Coupling::ContactRegime::Run:
                    spec.Stride = 2.8F;
                    spec.Bob = 0.050F;
                    spec.Lean = 0.18F;
                    spec.BaseKnee = 0.22F;
                    break;
                case Coupling::ContactRegime::Stop:
                    spec.Stride = 1.0F;
                    spec.Bob = 0.008F;
                    spec.Lean = 0.02F;
                    spec.BaseKnee = 0.18F;
                    spec.Swing = 0.0F;
                    spec.Knee = 0.0F;
                    break;
                case Coupling::ContactRegime::Turn:
                    spec.Stride = 1.2F;
                    spec.Bob = 0.015F;
                    spec.Lean = 0.04F;
                    spec.BaseKnee = 0.16F;
                    break;
                case Coupling::ContactRegime::Flight:
                case Coupling::ContactRegime::Land:
                default:
                    spec.Stride = 2.8F;
                    spec.Bob = 0.030F;
                    spec.Lean = 0.12F;
                    spec.BaseKnee = 0.20F;
                    break;
            }
            if ((InDirection == Coupling::GaitDirection::StrafeLeft) ||
                (InDirection == Coupling::GaitDirection::StrafeRight))
            {
                spec.Stride = 1.0F;
            }
            ++InOutCount;
        }

        /** @return The authored primitive table; at most \c MaxFieldPrimitives entries. */
        [[nodiscard]] std::uint32_t BuildSpecs(PrimitiveSpec (&OutSpecs)[MaxFieldPrimitives]) noexcept
        {
            std::uint32_t count{0U};
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Walk,
                       Coupling::GaitDirection::Forward,
                       0.65F,
                       0.45F,
                       0.45F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Walk,
                       Coupling::GaitDirection::Forward,
                       1.15F,
                       0.60F,
                       0.55F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Walk,
                       Coupling::GaitDirection::Back,
                       0.60F,
                       0.40F,
                       0.45F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Jog,
                       Coupling::GaitDirection::Forward,
                       1.80F,
                       0.75F,
                       0.70F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Jog,
                       Coupling::GaitDirection::Forward,
                       2.40F,
                       0.90F,
                       0.85F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Jog,
                       Coupling::GaitDirection::Back,
                       1.60F,
                       0.65F,
                       0.70F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Run,
                       Coupling::GaitDirection::Forward,
                       3.40F,
                       0.95F,
                       0.95F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Run,
                       Coupling::GaitDirection::Forward,
                       4.40F,
                       1.10F,
                       1.05F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Run,
                       Coupling::GaitDirection::Back,
                       3.00F,
                       0.85F,
                       0.90F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Walk,
                       Coupling::GaitDirection::StrafeLeft,
                       0.70F,
                       0.30F,
                       0.40F,
                       0.22F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Walk,
                       Coupling::GaitDirection::StrafeRight,
                       0.70F,
                       0.30F,
                       0.40F,
                       0.22F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Jog,
                       Coupling::GaitDirection::StrafeLeft,
                       1.80F,
                       0.40F,
                       0.60F,
                       0.28F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Jog,
                       Coupling::GaitDirection::StrafeRight,
                       1.80F,
                       0.40F,
                       0.60F,
                       0.28F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Stop,
                       Coupling::GaitDirection::Forward,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Stop,
                       Coupling::GaitDirection::StrafeLeft,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Stop,
                       Coupling::GaitDirection::StrafeRight,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Stop,
                       Coupling::GaitDirection::Back,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Turn,
                       Coupling::GaitDirection::Forward,
                       0.40F,
                       0.25F,
                       0.50F,
                       0.10F,
                       1.50F,
                       0.0F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Turn,
                       Coupling::GaitDirection::AimLeft,
                       0.30F,
                       0.20F,
                       0.50F,
                       0.08F,
                       1.20F,
                       0.80F);
            AppendSpec(OutSpecs,
                       count,
                       Coupling::ContactRegime::Turn,
                       Coupling::GaitDirection::AimRight,
                       0.30F,
                       0.20F,
                       0.50F,
                       0.08F,
                       1.20F,
                       -0.80F);
            return count;
        }

        /** @return The key pose of \p InSpec at \p InPhase in [0,1). */
        [[nodiscard]] Pose BuildKeyPose(const Skeleton& InSkeleton, const PrimitiveSpec& InSpec, float InPhase) noexcept
        {
            Pose pose{MakeBindPose(InSkeleton)};
            const bool strafing{InSpec.Direction == Coupling::GaitDirection::StrafeLeft ||
                                InSpec.Direction == Coupling::GaitDirection::StrafeRight};
            const bool backward{InSpec.Direction == Coupling::GaitDirection::Back};
            const bool turning{InSpec.Regime == Coupling::ContactRegime::Turn};
            const bool stopping{InSpec.Regime == Coupling::ContactRegime::Stop};
            const float directionSign{backward ? -1.0F : 1.0F};
            const float strafeSign{InSpec.Direction == Coupling::GaitDirection::StrafeLeft ? -1.0F : 1.0F};
            const float cycle{2.0F * Pi * InPhase};
            const float bob{InSpec.Bob * (0.5F - (0.5F * std::cos(2.0F * cycle)))};
            const float pelvisYaw{InSpec.TorsoTwist * std::sin(cycle)};
            const float pelvisRoll{0.02F * std::sin(cycle)};

            AddTranslation(pose, 0U, Vector3{0.0F, 0.0F, -bob});
            AddRotation(pose, 0U, Vector3{0.0F, 1.0F, 0.0F}, pelvisRoll);
            AddRotation(pose, 0U, Vector3{0.0F, 0.0F, 1.0F}, pelvisYaw);
            AddRotation(pose, 1U, Vector3{1.0F, 0.0F, 0.0F}, InSpec.Lean + (0.015F * std::sin(2.0F * cycle)));
            AddRotation(pose, 2U, Vector3{0.0F, 0.0F, 1.0F}, -0.5F * pelvisYaw);
            AddRotation(pose, 3U, Vector3{0.0F, 0.0F, 1.0F}, -0.3F * pelvisYaw);
            AddRotation(pose, 4U, Vector3{0.0F, 0.0F, 1.0F}, -0.2F * pelvisYaw);

            const std::uint32_t limbCount{std::min(InSkeleton.LimbCount, MaxSkeletonLimbs)};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                const LimbChain& chain{InSkeleton.Limbs[limb]};
                const float offset{(limbCount > 1U) ? (static_cast<float>(limb) / static_cast<float>(limbCount))
                                                    : 0.0F};
                const float limbPhase{Fractional(InPhase + offset)};
                const float limbCycle{2.0F * Pi * limbPhase};
                const float swing{std::sin(limbCycle)};
                const float lift{0.5F - (0.5F * std::cos(limbCycle))};
                float hipPitch{InSpec.Swing * swing * directionSign};
                float hipAbduction{0.0F};
                float kneeFlexion{-InSpec.BaseKnee - (InSpec.Knee * lift)};
                if (strafing)
                {
                    hipPitch = 0.20F * InSpec.Swing * swing;
                    hipAbduction = strafeSign * InSpec.LateralSwing * (0.35F + (0.65F * lift));
                    kneeFlexion = -InSpec.BaseKnee - (InSpec.Knee * lift * 1.2F);
                }
                if (stopping)
                {
                    hipPitch = 0.02F * swing;
                    hipAbduction = strafeSign * InSpec.LateralSwing * 0.6F;
                    kneeFlexion = -InSpec.BaseKnee;
                }
                if (turning)
                {
                    hipPitch = InSpec.Swing * swing * 0.4F;
                    hipAbduction = strafeSign * InSpec.LateralSwing * 0.5F;
                }
                const float ankleAngle{-(hipPitch + kneeFlexion) * 0.35F};
                AddRotation(pose, chain.HipJoint, Vector3{1.0F, 0.0F, 0.0F}, hipPitch);
                AddRotation(pose, chain.HipJoint, Vector3{0.0F, 1.0F, 0.0F}, hipAbduction);
                AddRotation(pose, chain.KneeJoint, Vector3{1.0F, 0.0F, 0.0F}, kneeFlexion);
                AddRotation(pose, chain.AnkleJoint, Vector3{1.0F, 0.0F, 0.0F}, ankleAngle);
            }

            // The reference skeleton carries a two-joint arm per side. Other skeletons
            // skip arm motion; the field remains valid for their limb chains.
            if ((InSkeleton.JointCount > 17U) && (InSkeleton.Joints[13U].Parent == 2U) &&
                (InSkeleton.Joints[16U].Parent == 2U))
            {
                const float armSwing{0.35F * InSpec.Swing * std::sin(cycle) * directionSign};
                const float armBend{-0.15F - (0.1F * InSpec.Swing)};
                AddRotation(pose, 13U, Vector3{1.0F, 0.0F, 0.0F}, -armSwing);
                AddRotation(pose, 14U, Vector3{1.0F, 0.0F, 0.0F}, armBend);
                AddRotation(pose, 16U, Vector3{1.0F, 0.0F, 0.0F}, armSwing);
                AddRotation(pose, 17U, Vector3{1.0F, 0.0F, 0.0F}, armBend);
            }
            return pose;
        }
    }  // namespace

    bool BuildReferenceField(const Pcmf::Skeleton& InSkeleton,
                             const Pcmf::FieldSettings& InSettings,
                             Pcmf::Field& OutField) noexcept
    {
        OutField.Reset();
        if ((InSkeleton.JointCount == 0U) || (InSkeleton.JointCount > Pcmf::MaxSkeletonJoints))
        {
            return false;
        }
        const std::uint32_t keyCount{std::clamp(InSettings.PhaseKeys, 2U, Pcmf::MaxFieldPhaseKeys)};
        PrimitiveSpec specs[MaxFieldPrimitives]{};
        const std::uint32_t specCount{BuildSpecs(specs)};
        if (specCount == 0U)
        {
            return false;
        }

        // Twenty primitives are about 0.6 MB. A caller such as a test or the reference loop may already be
        // several hundred KB deep, so keep the array on the heap rather than in this frame.
        auto primitives{std::make_unique<FieldPrimitiveData[]>(MaxFieldPrimitives)};
        for (std::uint32_t primitive{0U}; primitive < specCount; ++primitive)
        {
            const PrimitiveSpec& spec{specs[primitive]};
            FieldPrimitiveData& entry{primitives[primitive]};
            entry.Info.PrimitiveId = primitive;
            entry.Info.RegimeId = static_cast<std::uint32_t>(spec.Regime);
            entry.Info.DirectionId = static_cast<std::uint32_t>(spec.Direction);
            entry.Info.TerrainId = static_cast<std::uint32_t>(spec.Terrain);
            entry.Info.PhaseKeyCount = keyCount;
            entry.Info.SpeedAnchor = spec.Speed;
            entry.Info.Stride = spec.Stride;
            entry.KeyCount = keyCount;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::Speed)] =
                spec.Speed / MetersPerSecondScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::ForwardVelocity)] =
                ((spec.Direction == Coupling::GaitDirection::Forward)
                     ? (spec.Speed / MetersPerSecondScale)
                     : ((spec.Direction == Coupling::GaitDirection::Back) ? (-spec.Speed / MetersPerSecondScale)
                                                                          : 0.0F));
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::YawRate)] = spec.YawRate / YawRateScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::LateralVelocity)] =
                spec.Lateral / LateralScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::AimOffset)] = spec.Aim / Pi;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::SupportTilt)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::StepHeight)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::LoadAsymmetry)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::PhaseRate)] =
                Clamp((spec.Speed / std::max(spec.Stride, 0.1F)) / 60.0F / PhaseRateScale, -1.0F, 1.0F);
            for (std::uint32_t key{0U}; key < keyCount; ++key)
            {
                entry.Keys[key] =
                    BuildKeyPose(InSkeleton, spec, static_cast<float>(key) / static_cast<float>(keyCount));
            }
        }
        return OutField.Initialize(InSkeleton, InSettings, primitives.get(), specCount);
    }
}  // namespace Cbl::PcmfReference
