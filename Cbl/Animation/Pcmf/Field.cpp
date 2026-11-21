// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Field.cpp
 * @brief Procedural compact field: primitives, phase keys, weights, and pose blending.
 */

#include <Cbl/Animation/Pcmf/Field.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        constexpr float Pi{3.14159265358979323846F};

        constexpr float MetersPerSecondScale{4.5F};

        constexpr float YawRateScale{2.0F};

        constexpr float LateralScale{2.0F};

        constexpr float PhaseRateScale{0.05F};

        /** Diagonal metric per control dimension; larger values are stiffer. */
        constexpr float ControlMetric[MaxControlDimensions]{3.0F, 1.4F, 1.2F, 1.0F, 0.6F, 0.5F, 0.3F, 0.8F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float Fractional(float InValue) noexcept
        {
            return InValue - std::floor(InValue);
        }

        [[nodiscard]] float SmoothStep(float InValue) noexcept
        {
            const float clamped{Clamp(InValue, 0.0F, 1.0F)};
            return clamped * clamped * (3.0F - (2.0F * clamped));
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

        /** @return Squared diagonal-metric distance between two control points. */
        [[nodiscard]] float ControlDistance(const ControlPoint& InA, const ControlPoint& InB) noexcept
        {
            float distance{0.0F};
            for (std::uint32_t dimension{0U}; dimension < MaxControlDimensions; ++dimension)
            {
                const float delta{InA.Values[dimension] - InB.Values[dimension]};
                distance += ControlMetric[dimension] * delta * delta;
            }
            return distance;
        }
    }  // namespace

    bool Field::Initialize(const Skeleton& InSkeleton, const FieldSettings& InSettings) noexcept
    {
        Reset();
        if ((InSkeleton.JointCount == 0U) || (InSkeleton.JointCount > MaxSkeletonJoints))
        {
            return false;
        }
        BindSkeleton_ = InSkeleton;
        KeyCount_ = std::clamp(InSettings.PhaseKeys, 2U, MaxFieldPhaseKeys);
        Temperature_ = std::max(InSettings.Temperature, 1.0e-4F);

        PrimitiveSpec specs[MaxFieldPrimitives]{};
        PrimitiveCount_ = BuildSpecs(specs);
        if (PrimitiveCount_ == 0U)
        {
            return false;
        }
        TopK_ = std::clamp(InSettings.TopK, 1U, std::min(MaxFieldBlendWeights, PrimitiveCount_));

        for (std::uint32_t primitive{0U}; primitive < PrimitiveCount_; ++primitive)
        {
            const PrimitiveSpec& spec{specs[primitive]};
            Primitive& entry{Primitives_[primitive]};
            entry = Primitive{};
            entry.Info.PrimitiveId = primitive;
            entry.Info.RegimeId = static_cast<std::uint32_t>(spec.Regime);
            entry.Info.DirectionId = static_cast<std::uint32_t>(spec.Direction);
            entry.Info.TerrainId = static_cast<std::uint32_t>(spec.Terrain);
            entry.Info.PhaseKeyCount = KeyCount_;
            entry.Info.SpeedAnchor = spec.Speed;
            entry.Info.Stride = spec.Stride;
            entry.KeyCount = KeyCount_;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::Speed)] =
                spec.Speed / MetersPerSecondScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::YawRate)] = spec.YawRate / YawRateScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::LateralVelocity)] =
                spec.Lateral / LateralScale;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::AimOffset)] = spec.Aim / Pi;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::SupportTilt)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::StepHeight)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::LoadAsymmetry)] = 0.0F;
            entry.Anchor.Values[static_cast<std::uint32_t>(ControlDimension::PhaseRate)] =
                Clamp((spec.Speed / std::max(spec.Stride, 0.1F)) / 60.0F / PhaseRateScale, -1.0F, 1.0F);
            for (std::uint32_t key{0U}; key < KeyCount_; ++key)
            {
                entry.Keys[key] =
                    BuildKeyPose(InSkeleton, spec, static_cast<float>(key) / static_cast<float>(KeyCount_));
            }
        }
        Initialized_ = 1U;
        return true;
    }

    void Field::Reset() noexcept
    {
        BindSkeleton_ = Skeleton{};
        PrimitiveCount_ = 0U;
        TopK_ = 4U;
        KeyCount_ = MaxFieldPhaseKeys;
        Temperature_ = 0.12F;
        for (Primitive& primitive : Primitives_)
        {
            primitive = Primitive{};
        }
        Initialized_ = 0U;
    }

    bool Field::IsInitialized() const noexcept
    {
        return Initialized_ != 0U;
    }

    std::uint32_t Field::GetPrimitiveCount() const noexcept
    {
        return PrimitiveCount_;
    }

    std::uint32_t Field::GetPhaseKeyCount(std::uint32_t InPrimitiveId) const noexcept
    {
        if (InPrimitiveId >= PrimitiveCount_)
        {
            return 0U;
        }
        return Primitives_[InPrimitiveId].KeyCount;
    }

    FieldPrimitiveInfo Field::GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept
    {
        if (InPrimitiveId >= PrimitiveCount_)
        {
            return FieldPrimitiveInfo{};
        }
        return Primitives_[InPrimitiveId].Info;
    }

    std::uint32_t Field::GetTopK() const noexcept
    {
        return TopK_;
    }

    void Field::EvaluateWeights(const ControlPoint& InControl,
                                std::uint32_t InPatternRegimeId,
                                FieldWeights& OutWeights) const noexcept
    {
        OutWeights = FieldWeights{};
        if (PrimitiveCount_ == 0U)
        {
            return;
        }

        // Family gating keeps the blended pose inside the selected contact regime. A
        // regime with no authored primitive falls back to the whole field.
        bool gate[MaxFieldPrimitives]{};
        std::uint32_t gatedCount{0U};
        for (std::uint32_t primitive{0U}; primitive < PrimitiveCount_; ++primitive)
        {
            gate[primitive] = Primitives_[primitive].Info.RegimeId == InPatternRegimeId;
            if (gate[primitive])
            {
                ++gatedCount;
            }
        }
        const bool useGate{gatedCount > 0U};

        float bestDistance[MaxFieldBlendWeights]{};
        std::uint32_t bestId[MaxFieldBlendWeights]{};
        std::uint32_t count{0U};
        for (std::uint32_t primitive{0U}; primitive < PrimitiveCount_; ++primitive)
        {
            if (useGate && !gate[primitive])
            {
                continue;
            }
            const float distance{ControlDistance(InControl, Primitives_[primitive].Anchor)};
            // Insert in (distance, id) order so ties keep the lower primitive id.
            std::uint32_t position{0U};
            while ((position < count) && ((bestDistance[position] < distance) ||
                                          ((bestDistance[position] == distance) && (bestId[position] < primitive))))
            {
                ++position;
            }
            if (position >= TopK_)
            {
                continue;
            }
            const std::uint32_t newCount{std::min(count + 1U, TopK_)};
            for (std::uint32_t move{newCount - 1U}; move > position; --move)
            {
                bestDistance[move] = bestDistance[move - 1U];
                bestId[move] = bestId[move - 1U];
            }
            bestDistance[position] = distance;
            bestId[position] = primitive;
            count = newCount;
        }
        if (count == 0U)
        {
            return;
        }

        // Softmax over the selected primitives. Subtracting the smallest distance keeps
        // the exponent bounded and does not change the normalized result.
        const float smallest{bestDistance[0]};
        float weightSum{0.0F};
        float rawWeights[MaxFieldBlendWeights]{};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            rawWeights[index] = std::exp(-(bestDistance[index] - smallest) / Temperature_);
            weightSum += rawWeights[index];
        }
        if (weightSum <= 0.0F)
        {
            for (std::uint32_t index{0U}; index < count; ++index)
            {
                rawWeights[index] = 1.0F / static_cast<float>(count);
            }
            weightSum = 1.0F;
        }

        std::uint32_t quantizedSum{0U};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            const float weight{rawWeights[index] / weightSum};
            const auto quantized{
                static_cast<std::uint32_t>(std::lround(weight * static_cast<float>(Coupling::MotionFractionOne)))};
            OutWeights.Entries[index].PrimitiveId = bestId[index];
            OutWeights.Entries[index].Distance = bestDistance[index];
            OutWeights.Entries[index].Weight = static_cast<Coupling::MotionFraction>(quantized);
            quantizedSum += quantized;
        }
        // Fix the rounding remainder on the first (largest) weight so the partition of
        // unity is exact in the Q0.15 domain.
        const std::int32_t remainder{static_cast<std::int32_t>(Coupling::MotionFractionOne) -
                                     static_cast<std::int32_t>(quantizedSum)};
        OutWeights.Entries[0].Weight =
            static_cast<Coupling::MotionFraction>(static_cast<std::int32_t>(OutWeights.Entries[0].Weight) + remainder);
        OutWeights.Count = count;
    }

    void Field::InterpolatePrimitive(const Primitive& InPrimitive, float InPhase, Pose& OutPose) const noexcept
    {
        OutPose = Pose{};
        if ((InPrimitive.KeyCount < 2U) || (InPrimitive.KeyCount > MaxFieldPhaseKeys))
        {
            OutPose = InPrimitive.Keys[0];
            return;
        }
        const float phase{Clamp(InPhase, 0.0F, 1.0F)};
        const float scaled{phase * static_cast<float>(InPrimitive.KeyCount)};
        const auto index{static_cast<std::uint32_t>(std::floor(scaled))};
        const float local{scaled - static_cast<float>(index)};
        const std::uint32_t first{index % InPrimitive.KeyCount};
        const std::uint32_t second{(first + 1U) % InPrimitive.KeyCount};
        BlendPoses(InPrimitive.Keys[first], InPrimitive.Keys[second], SmoothStep(local), OutPose);
    }

    void Field::EvaluatePrimitivePose(std::uint32_t InPrimitiveId, float InPhase, Pose& OutPose) const noexcept
    {
        OutPose = MakeBindPose(BindSkeleton_);
        if ((InPrimitiveId >= PrimitiveCount_) || (PrimitiveCount_ == 0U))
        {
            return;
        }
        InterpolatePrimitive(Primitives_[InPrimitiveId], InPhase, OutPose);
    }

    void Field::EvaluatePose(const ControlPoint& InControl,
                             std::uint32_t InPatternRegimeId,
                             float InPhase,
                             Pose& OutPose,
                             FieldWeights* OutWeights) const noexcept
    {
        FieldWeights weights{};
        EvaluateWeights(InControl, InPatternRegimeId, weights);
        if (OutWeights != nullptr)
        {
            *OutWeights = weights;
        }
        OutPose = MakeBindPose(BindSkeleton_);
        if ((weights.Count == 0U) || (PrimitiveCount_ == 0U))
        {
            return;
        }

        const std::uint32_t jointCount{BindSkeleton_.JointCount};
        float translationX[MaxSkeletonJoints]{};
        float translationY[MaxSkeletonJoints]{};
        float translationZ[MaxSkeletonJoints]{};
        float rotationX[MaxSkeletonJoints]{};
        float rotationY[MaxSkeletonJoints]{};
        float rotationZ[MaxSkeletonJoints]{};
        float rotationW[MaxSkeletonJoints]{};
        float weightSum{0.0F};
        for (std::uint32_t entry{0U}; entry < weights.Count; ++entry)
        {
            const std::uint32_t primitiveId{weights.Entries[entry].PrimitiveId};
            if (primitiveId >= PrimitiveCount_)
            {
                continue;
            }
            Pose primitivePose{};
            InterpolatePrimitive(Primitives_[primitiveId], InPhase, primitivePose);
            const float weight{static_cast<float>(weights.Entries[entry].Weight) /
                               static_cast<float>(Coupling::MotionFractionOne)};
            weightSum += weight;
            for (std::uint32_t joint{0U}; joint < jointCount; ++joint)
            {
                const JointPose& source{primitivePose.Joints[joint]};
                translationX[joint] += source.Translation.X * weight;
                translationY[joint] += source.Translation.Y * weight;
                translationZ[joint] += source.Translation.Z * weight;
                // Hemisphere alignment keeps the accumulated quaternion near the same
                // rotation before normalization.
                const bool flip{((rotationW[joint] * source.Rotation.W) + (rotationX[joint] * source.Rotation.X) +
                                 (rotationY[joint] * source.Rotation.Y) + (rotationZ[joint] * source.Rotation.Z)) <
                                0.0F};
                const float sign{flip ? -1.0F : 1.0F};
                rotationX[joint] += source.Rotation.X * weight * sign;
                rotationY[joint] += source.Rotation.Y * weight * sign;
                rotationZ[joint] += source.Rotation.Z * weight * sign;
                rotationW[joint] += source.Rotation.W * weight * sign;
            }
        }
        if (weightSum <= 0.0F)
        {
            return;
        }
        for (std::uint32_t joint{0U}; joint < jointCount; ++joint)
        {
            OutPose.Joints[joint].Translation = Vector3{
                translationX[joint] / weightSum, translationY[joint] / weightSum, translationZ[joint] / weightSum};
            OutPose.Joints[joint].Rotation =
                Normalize(Quaternion{rotationX[joint], rotationY[joint], rotationZ[joint], rotationW[joint]});
        }
    }
}  // namespace Cbl::Pcmf
