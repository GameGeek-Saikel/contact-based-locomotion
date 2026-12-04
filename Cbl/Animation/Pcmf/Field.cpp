// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Field.cpp
 * @brief Compact field: primitive storage, phase-key blending, and weight evaluation.
 */

#include <Cbl/Animation/Pcmf/Field.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        /** Diagonal metric per control dimension; larger values are stiffer. */
        constexpr float ControlMetric[MaxControlDimensions]{3.0F, 1.4F, 1.2F, 1.0F, 0.6F, 0.5F, 0.3F, 0.8F, 3.0F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float SmoothStep(float InValue) noexcept
        {
            const float clamped{Clamp(InValue, 0.0F, 1.0F)};
            return clamped * clamped * (3.0F - (2.0F * clamped));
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

    bool Field::Initialize(const Skeleton& InSkeleton,
                           const FieldSettings& InSettings,
                           const FieldPrimitiveData* InPrimitives,
                           std::uint32_t InCount) noexcept
    {
        Reset();
        if ((InSkeleton.JointCount == 0U) || (InSkeleton.JointCount > MaxSkeletonJoints) || (InPrimitives == nullptr) ||
            (InCount == 0U) || (InCount > MaxFieldPrimitives))
        {
            return false;
        }
        for (std::uint32_t primitive{0U}; primitive < InCount; ++primitive)
        {
            const std::uint32_t keyCount{InPrimitives[primitive].KeyCount};
            if ((keyCount < 2U) || (keyCount > MaxFieldPhaseKeys))
            {
                return false;
            }
        }

        BindSkeleton_ = InSkeleton;
        PrimitiveCount_ = InCount;
        Temperature_ = std::max(InSettings.Temperature, 1.0e-4F);
        TopK_ = std::clamp(InSettings.TopK, 1U, std::min(MaxFieldBlendWeights, PrimitiveCount_));
        for (std::uint32_t primitive{0U}; primitive < PrimitiveCount_; ++primitive)
        {
            Primitive& entry{Primitives_[primitive]};
            entry = InPrimitives[primitive];
            // Array order is the identity used by weights and diagnostics.
            entry.Info.PrimitiveId = primitive;
            entry.Info.PhaseKeyCount = entry.KeyCount;
        }
        Initialized_ = 1U;
        return true;
    }

    void Field::Reset() noexcept
    {
        BindSkeleton_ = Skeleton{};
        PrimitiveCount_ = 0U;
        TopK_ = 4U;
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
