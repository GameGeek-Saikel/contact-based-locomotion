// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file FootPlanting.cpp
 * @brief Foot probing, stance anchoring, slope tilt, and two-bone IK implementation.
 */

#include <Demo/App/PcmfLab/FootPlanting.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    namespace
    {
        /** Memory lifetime of a support plane when a probe loses its hit, seconds. */
        constexpr float SupportMemorySeconds{0.20F};

        /** Maximum distance from the remembered plane before it is dropped, metres. */
        constexpr float SupportMemoryRange{0.55F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] std::int64_t RawMeters(float InMeters) noexcept
        {
            return static_cast<std::int64_t>(std::llround(static_cast<double>(InMeters) * 16777216.0));
        }

        [[nodiscard]] float Meters(std::int64_t InRaw) noexcept
        {
            return static_cast<float>(static_cast<double>(InRaw) / 16777216.0);
        }

        [[nodiscard]] Pcmf::Vector3 ToVector(const Host::Geometry::KernelRaw3& InRaw) noexcept
        {
            return Pcmf::Vector3{Meters(InRaw.X), Meters(InRaw.Y), Meters(InRaw.Z)};
        }

        [[nodiscard]] Host::Geometry::KernelRaw3 ToRaw(const Pcmf::Vector3& InValue) noexcept
        {
            return Host::Geometry::KernelRaw3{RawMeters(InValue.X), RawMeters(InValue.Y), RawMeters(InValue.Z)};
        }

        [[nodiscard]] Pcmf::Quaternion Inverse(const Pcmf::Quaternion& InValue) noexcept
        {
            return Pcmf::Quaternion{-InValue.X, -InValue.Y, -InValue.Z, InValue.W};
        }

        [[nodiscard]] Pcmf::Quaternion FromToRotation(const Pcmf::Vector3& InFrom, const Pcmf::Vector3& InTo) noexcept
        {
            const Pcmf::Vector3 from{Pcmf::Normalize(InFrom)};
            const Pcmf::Vector3 to{Pcmf::Normalize(InTo)};
            const float cosine{Clamp(Pcmf::Dot(from, to), -1.0F, 1.0F)};
            if (cosine > (1.0F - 1.0e-6F))
            {
                return Pcmf::Quaternion{};
            }
            if (cosine < (-1.0F + 1.0e-6F))
            {
                Pcmf::Vector3 axis{Pcmf::Cross(from, Pcmf::Vector3{1.0F, 0.0F, 0.0F})};
                if (Pcmf::Length(axis) < 1.0e-6F)
                {
                    axis = Pcmf::Cross(from, Pcmf::Vector3{0.0F, 1.0F, 0.0F});
                }
                return Pcmf::FromAxisAngle(axis, 3.14159265358979323846F);
            }
            const Pcmf::Vector3 axis{Pcmf::Cross(from, to)};
            const float scale{1.0F / (1.0F + cosine)};
            return Pcmf::Normalize(Pcmf::Quaternion{axis.X * scale, axis.Y * scale, axis.Z * scale, 1.0F});
        }

        [[nodiscard]] Pcmf::Quaternion Slerp(const Pcmf::Quaternion& InFrom,
                                             const Pcmf::Quaternion& InTo,
                                             float InAlpha) noexcept
        {
            Pcmf::Quaternion to{InTo};
            float cosine{Pcmf::Dot(Pcmf::Vector3{InFrom.X, InFrom.Y, InFrom.Z}, Pcmf::Vector3{to.X, to.Y, to.Z}) +
                         (InFrom.W * to.W)};
            if (cosine < 0.0F)
            {
                to = Pcmf::Quaternion{-to.X, -to.Y, -to.Z, -to.W};
                cosine = -cosine;
            }
            if (cosine > 0.9995F)
            {
                return Pcmf::Normalize(Pcmf::Quaternion{InFrom.X + ((to.X - InFrom.X) * InAlpha),
                                                        InFrom.Y + ((to.Y - InFrom.Y) * InAlpha),
                                                        InFrom.Z + ((to.Z - InFrom.Z) * InAlpha),
                                                        InFrom.W + ((to.W - InFrom.W) * InAlpha)});
            }
            const float theta{std::acos(Clamp(cosine, -1.0F, 1.0F))};
            const float sine{std::sin(theta)};
            const float fromWeight{std::sin((1.0F - InAlpha) * theta) / sine};
            const float toWeight{std::sin(InAlpha * theta) / sine};
            return Pcmf::Normalize(Pcmf::Quaternion{InFrom.X * fromWeight + to.X * toWeight,
                                                    InFrom.Y * fromWeight + to.Y * toWeight,
                                                    InFrom.Z * fromWeight + to.Z * toWeight,
                                                    InFrom.W * fromWeight + to.W * toWeight});
        }

        [[nodiscard]] float QuaternionAngle(const Pcmf::Quaternion& InValue) noexcept
        {
            return 2.0F * std::acos(Clamp(std::fabs(InValue.W), 0.0F, 1.0F));
        }

        [[nodiscard]] float MoveTowards(float InValue, float InTarget, float InMaxDelta) noexcept
        {
            const float delta{InTarget - InValue};
            if (std::fabs(delta) <= InMaxDelta)
            {
                return InTarget;
            }
            return InValue + ((delta > 0.0F) ? InMaxDelta : -InMaxDelta);
        }

        /** One terrain probe result in the kernel world frame. */
        struct TerrainProbe
        {
            bool HasHit{false};
            Pcmf::Vector3 Point{};
            Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

            /** Plane constant: dot(normal, point). */
            float Offset{0.0F};
        };

        /**
         * @brief Sweep a small sphere down from the mesh sole and return the support plane.
         *
         * The remembered plane covers a single failed probe on a triangle seam. It is not
         * a solver state: it only keeps the visible foot from dropping when the probe misses.
         */
        [[nodiscard]] TerrainProbe ProbeTerrain(const Host::Geometry::ReferenceWorld& InWorld,
                                                const Pcmf::Vector3& InOrigin,
                                                const FootPlantConfig& InConfig,
                                                float InDeltaSeconds,
                                                std::uint8_t& InOutHasMemory,
                                                Pcmf::Vector3& InOutMemoryNormal,
                                                float& InOutMemoryOffset,
                                                float& InOutMemoryAge) noexcept
        {
            TerrainProbe probe{};
            if ((InWorld.BoxCount == 0U) && (InWorld.TriangleCount == 0U) && (InWorld.SphereCount == 0U) &&
                (InWorld.CapsuleCount == 0U))
            {
                return probe;
            }
            const Pcmf::Vector3 from{InOrigin.X, InOrigin.Y, InOrigin.Z + InConfig.ProbeUp};
            const Pcmf::Vector3 to{InOrigin.X, InOrigin.Y, InOrigin.Z - InConfig.ProbeDown};
            const Host::Geometry::KernelRaw3 rawFrom{ToRaw(from)};
            const Host::Geometry::KernelRaw3 rawTo{ToRaw(to)};
            const Cbl::Kernel::Contacts::SweepHit hit{
                Host::Geometry::SweepSphere(InWorld, rawFrom, rawTo, RawMeters(InConfig.ProbeRadius))};
            if ((hit.HasHit != 0U) && (hit.NormalZ > 0))
            {
                Pcmf::Vector3 normal{static_cast<float>(hit.NormalX) / 32767.0F,
                                     static_cast<float>(hit.NormalY) / 32767.0F,
                                     static_cast<float>(hit.NormalZ) / 32767.0F};
                normal = Pcmf::Normalize(normal);
                const Pcmf::Vector3 point{ToVector(hit.HitPoint)};
                InOutHasMemory = 1U;
                InOutMemoryNormal = normal;
                InOutMemoryOffset = Pcmf::Dot(normal, point);
                InOutMemoryAge = 0.0F;
                probe.HasHit = true;
                probe.Point = point;
                probe.Normal = normal;
                probe.Offset = InOutMemoryOffset;
                return probe;
            }

            InOutMemoryAge += std::max(0.0F, InDeltaSeconds);
            if ((InOutHasMemory == 0U) || (InOutMemoryAge > SupportMemorySeconds))
            {
                return probe;
            }
            const float distance{Pcmf::Dot(InOutMemoryNormal, InOrigin) - InOutMemoryOffset};
            if (std::fabs(distance) > SupportMemoryRange)
            {
                InOutHasMemory = 0U;
                return probe;
            }
            probe.HasHit = true;
            probe.Normal = InOutMemoryNormal;
            probe.Offset = InOutMemoryOffset;
            probe.Point = Pcmf::Subtract(InOrigin, Pcmf::Scale(probe.Normal, distance));
            return probe;
        }

        /** @return The list of sole points averaged into the local sole centre. */
        [[nodiscard]] Pcmf::Vector3 AverageSoleLocal(const Pcmf::LimbChain& InChain) noexcept
        {
            Pcmf::Vector3 sum{};
            float count{0.0F};
            for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
            {
                sum = Pcmf::Add(sum, InChain.SolePoints[point]);
                count += 1.0F;
            }
            return (count > 0.0F) ? Pcmf::Scale(sum, 1.0F / count) : Pcmf::Vector3{};
        }

        /** @return The toe or heel sole point in the ankle local frame, including sole thickness. */
        [[nodiscard]] Pcmf::Vector3 SoleExtremeLocal(const Pcmf::LimbChain& InChain,
                                                     bool InToe,
                                                     float InSoleThickness) noexcept
        {
            Pcmf::Vector3 best{};
            float bestX{InToe ? -1.0e30F : 1.0e30F};
            bool found{false};
            for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
            {
                const Pcmf::Vector3 candidate{InChain.SolePoints[point]};
                if (!found || (InToe ? (candidate.X > bestX) : (candidate.X < bestX)))
                {
                    best = candidate;
                    bestX = candidate.X;
                    found = true;
                }
            }
            if (!found)
            {
                best = Pcmf::Vector3{InToe ? (InChain.FootLength * 0.5F) : (-InChain.FootLength * 0.5F), 0.0F, 0.0F};
            }
            best.Z -= std::max(0.0F, InSoleThickness);
            return best;
        }

        /** @return True when the chain indices can be used by the IK. */
        [[nodiscard]] bool IsChainValid(const Pcmf::Skeleton& InSkeleton,
                                        const Pcmf::LimbChain& InChain,
                                        const Pcmf::Pose& InPose) noexcept
        {
            return (InChain.HipJoint < InSkeleton.JointCount) && (InChain.KneeJoint < InSkeleton.JointCount) &&
                   (InChain.AnkleJoint < InSkeleton.JointCount) && (InChain.HipJoint < InPose.JointCount) &&
                   (InChain.KneeJoint < InPose.JointCount) && (InChain.AnkleJoint < InPose.JointCount);
        }

        /**
         * @brief Place the ankle at a world target with a two-bone solve.
         *
         * The hip and knee rotations are rebuilt from the current world pose; the ankle
         * local rotation is written so the sole reaches @p InFootRotation.
         *
         * @return false when the chain is invalid or the leg cannot be solved.
         */
        [[nodiscard]] bool SolveLeg(Pcmf::Pose& InOutPose,
                                    const Pcmf::Skeleton& InSkeleton,
                                    const Pcmf::LimbChain& InChain,
                                    const Pcmf::WorldPose& InWorld,
                                    const Pcmf::Vector3& InAnkleTarget,
                                    const Pcmf::Quaternion& InFootRotation,
                                    const Pcmf::Vector3& InPoleHint,
                                    float InMaxReachScale,
                                    bool& OutClamped) noexcept
        {
            if (!IsChainValid(InSkeleton, InChain, InOutPose) || (InChain.AnkleJoint >= InWorld.JointCount) ||
                (InChain.KneeJoint >= InWorld.JointCount) || (InChain.HipJoint >= InWorld.JointCount))
            {
                return false;
            }
            const Pcmf::Transform& hip{InWorld.Joints[InChain.HipJoint]};
            const Pcmf::Transform& knee{InWorld.Joints[InChain.KneeJoint]};
            const Pcmf::Transform& ankle{InWorld.Joints[InChain.AnkleJoint]};
            const Pcmf::Vector3 hipPosition{hip.Translation};
            const float l1{Pcmf::Length(Pcmf::Subtract(knee.Translation, hipPosition))};
            const float l2{Pcmf::Length(Pcmf::Subtract(ankle.Translation, knee.Translation))};
            if (!(l1 > 1.0e-4F) || !(l2 > 1.0e-4F))
            {
                return false;
            }

            Pcmf::Vector3 target{InAnkleTarget};
            Pcmf::Vector3 axis{Pcmf::Subtract(target, hipPosition)};
            float distance{Pcmf::Length(axis)};
            const float minimumDistance{std::max(std::fabs(l1 - l2) + 1.0e-3F, 0.10F * (l1 + l2))};
            const float maximumDistance{(l1 + l2) * Clamp(InMaxReachScale, 0.10F, 0.999F)};
            if (!(distance > 1.0e-5F))
            {
                return false;
            }
            float clampAmount{0.0F};
            if (distance > maximumDistance)
            {
                clampAmount = distance - maximumDistance;
                target = Pcmf::Add(hipPosition, Pcmf::Scale(axis, maximumDistance / distance));
            }
            else if (distance < minimumDistance)
            {
                clampAmount = minimumDistance - distance;
                target = Pcmf::Add(hipPosition, Pcmf::Scale(axis, minimumDistance / distance));
            }
            axis = Pcmf::Subtract(target, hipPosition);
            distance = Pcmf::Length(axis);
            if (!(distance > 1.0e-5F))
            {
                return false;
            }
            const Pcmf::Vector3 axisHat{Pcmf::Scale(axis, 1.0F / distance)};

            // Keep the knee on the travel-forward side. Deriving the pole from the current
            // knee is stable on flat ground, but on a slope the authored knee can sit just
            // behind the hip-ankle line; preserving that side then solves the knee backwards
            // (hyperextension). The caller supplies the travel direction so a diagonal step
            // does not collapse the knee toward body-forward.
            Pcmf::Vector3 pole{Pcmf::Subtract(InPoleHint, Pcmf::Scale(axisHat, Pcmf::Dot(InPoleHint, axisHat)))};
            if (Pcmf::Length(pole) < 1.0e-4F)
            {
                // The leg is nearly parallel to the body forward (a deep reach straight up or
                // down); fall back to the current knee offset, then to the world forward.
                pole = Pcmf::Subtract(knee.Translation, hipPosition);
                pole = Pcmf::Subtract(pole, Pcmf::Scale(axisHat, Pcmf::Dot(pole, axisHat)));
            }
            if (Pcmf::Length(pole) < 1.0e-4F)
            {
                pole = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
                pole = Pcmf::Subtract(pole, Pcmf::Scale(axisHat, Pcmf::Dot(pole, axisHat)));
            }
            const Pcmf::Vector3 poleDir{(Pcmf::Length(pole) > 1.0e-4F) ? Pcmf::Normalize(pole)
                                                                       : Pcmf::Vector3{1.0F, 0.0F, 0.0F}};
            const float along{(l1 * l1 - l2 * l2 + distance * distance) / (2.0F * distance)};
            const float height{std::sqrt(std::max(0.0F, (l1 * l1) - (along * along)))};
            Pcmf::Vector3 kneeTarget{
                Pcmf::Add(hipPosition, Pcmf::Add(Pcmf::Scale(axisHat, along), Pcmf::Scale(poleDir, height)))};

            // Keep the knee in the authored knee plane: its lateral coordinate is locked,
            // while the bend can still change forward and vertically. Solve the circle
            // intersection in (forward, up) after removing the ankle's lateral offset.
            Pcmf::Vector3 kneeForward{InPoleHint.X, InPoleHint.Y, 0.0F};
            if (Pcmf::Length(kneeForward) > 1.0e-4F)
            {
                kneeForward = Pcmf::Normalize(kneeForward);
                const Pcmf::Vector3 up{0.0F, 0.0F, 1.0F};
                const Pcmf::Vector3 right{Pcmf::Cross(up, kneeForward)};
                const Pcmf::Vector3 ankleDelta{Pcmf::Subtract(target, hipPosition)};
                const float aF{Pcmf::Dot(ankleDelta, kneeForward)};
                const float aU{ankleDelta.Z};
                const float aR{Pcmf::Dot(ankleDelta, right)};
                const float normalSquared{(aF * aF) + (aU * aU)};
                if (((l2 * l2) >= (aR * aR)) && (normalSquared > 1.0e-6F))
                {
                    const float c{((l1 * l1) + (distance * distance) - (l2 * l2)) * 0.5F};
                    const float closestSquared{(c * c) / normalSquared};
                    if (closestSquared <= (l1 * l1))
                    {
                        const float halfChord{std::sqrt(std::max(0.0F, (l1 * l1) - closestSquared))};
                        const float invNormal{1.0F / std::sqrt(normalSquared)};
                        const float baseF{c * aF / normalSquared};
                        const float baseU{c * aU / normalSquared};
                        const float perpF{-aU * invNormal};
                        const float perpU{aF * invNormal};
                        const float firstF{baseF + (halfChord * perpF)};
                        const float firstU{baseU + (halfChord * perpU)};
                        const float secondF{baseF - (halfChord * perpF)};
                        const float secondU{baseU - (halfChord * perpU)};
                        const bool firstBetter{(firstF > secondF) || ((firstF == secondF) && (firstU > secondU))};
                        const float kneeF{firstBetter ? firstF : secondF};
                        const float kneeU{firstBetter ? firstU : secondU};
                        kneeTarget =
                            Pcmf::Add(hipPosition, Pcmf::Add(Pcmf::Scale(kneeForward, kneeF), Pcmf::Scale(up, kneeU)));
                    }
                }
            }

            const Pcmf::Vector3 thighNow{Pcmf::Subtract(knee.Translation, hipPosition)};
            const Pcmf::Vector3 thighTarget{Pcmf::Subtract(kneeTarget, hipPosition)};
            const Pcmf::Quaternion deltaThigh{FromToRotation(thighNow, thighTarget)};
            Pcmf::Quaternion hipNew{Pcmf::Normalize(Pcmf::Multiply(deltaThigh, hip.Rotation))};

            // Lock the thigh roll to the pelvis facing. The reference thigh's local +X is
            // forward (its bone runs down local -Z), so the knee cap must keep local +X
            // aimed along the pelvis forward. Rotating around the thigh axis changes that
            // roll without moving the knee or ankle positions.
            const Pcmf::Vector3 thighAxis{Pcmf::Normalize(thighTarget)};
            Pcmf::Vector3 rollForward{InPoleHint.X, InPoleHint.Y, 0.0F};
            if ((Pcmf::Length(rollForward) > 1.0e-4F) && (Pcmf::Length(thighAxis) > 1.0e-4F))
            {
                rollForward = Pcmf::Normalize(rollForward);
                Pcmf::Vector3 currentForward{Pcmf::Rotate(hipNew, Pcmf::Vector3{1.0F, 0.0F, 0.0F})};
                currentForward =
                    Pcmf::Subtract(currentForward, Pcmf::Scale(thighAxis, Pcmf::Dot(currentForward, thighAxis)));
                Pcmf::Vector3 desiredForward{
                    Pcmf::Subtract(rollForward, Pcmf::Scale(thighAxis, Pcmf::Dot(rollForward, thighAxis)))};
                if ((Pcmf::Length(currentForward) > 1.0e-4F) && (Pcmf::Length(desiredForward) > 1.0e-4F))
                {
                    currentForward = Pcmf::Normalize(currentForward);
                    desiredForward = Pcmf::Normalize(desiredForward);
                    const float cosine{Pcmf::Dot(currentForward, desiredForward)};
                    const float sine{Pcmf::Dot(thighAxis, Pcmf::Cross(currentForward, desiredForward))};
                    const float angle{std::atan2(sine, cosine)};
                    hipNew = Pcmf::Normalize(Pcmf::Multiply(Pcmf::FromAxisAngle(thighAxis, angle), hipNew));
                }
            }

            const Pcmf::Quaternion kneeLocal{InOutPose.Joints[InChain.KneeJoint].Rotation};
            const Pcmf::Quaternion kneeBase{Pcmf::Normalize(Pcmf::Multiply(hipNew, kneeLocal))};
            const Pcmf::Vector3 ankleLocal{InOutPose.Joints[InChain.AnkleJoint].Translation};
            const Pcmf::Vector3 kneeToAnkle{Pcmf::Rotate(kneeBase, ankleLocal)};
            const Pcmf::Vector3 shinTarget{Pcmf::Subtract(target, kneeTarget)};
            const Pcmf::Quaternion deltaShin{FromToRotation(kneeToAnkle, shinTarget)};
            const Pcmf::Quaternion kneeNew{Pcmf::Normalize(Pcmf::Multiply(deltaShin, kneeBase))};

            const std::uint32_t hipParent{InSkeleton.Joints[InChain.HipJoint].Parent};
            const Pcmf::Quaternion hipParentRotation{
                (hipParent < InWorld.JointCount) ? InWorld.Joints[hipParent].Rotation : Pcmf::Quaternion{}};
            InOutPose.Joints[InChain.HipJoint].Rotation =
                Pcmf::Normalize(Pcmf::Multiply(Inverse(hipParentRotation), hipNew));
            InOutPose.Joints[InChain.KneeJoint].Rotation = Pcmf::Normalize(Pcmf::Multiply(Inverse(hipNew), kneeNew));
            InOutPose.Joints[InChain.AnkleJoint].Rotation =
                Pcmf::Normalize(Pcmf::Multiply(Inverse(kneeNew), InFootRotation));
            if (clampAmount > 0.010F)
            {
                OutClamped = true;
            }
            return true;
        }
    }  // namespace

    bool FootPlanting::Initialize(const Pcmf::Skeleton& InSkeleton, const FootPlantConfig& InConfig) noexcept
    {
        Skeleton = InSkeleton;
        Config = InConfig;
        LimbCount = std::min<std::uint32_t>(Skeleton.LimbCount, Pcmf::MaxSkeletonLimbs);
        for (std::uint32_t limb{0U}; limb < LimbCount; ++limb)
        {
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            if ((chain.AnkleJoint >= Skeleton.JointCount) || (chain.KneeJoint >= Skeleton.JointCount) ||
                (chain.HipJoint >= Skeleton.JointCount))
            {
                LimbCount = 0U;
                Initialized = 0U;
                return false;
            }
        }
        Initialized = 1U;
        Reset();
        return true;
    }

    void FootPlanting::Reset() noexcept
    {
        for (LimbState& limb : Limbs)
        {
            limb = LimbState{};
        }
        for (FootPlantSample& sample : Samples)
        {
            sample = FootPlantSample{};
        }
    }

    const FootPlantConfig& FootPlanting::GetConfig() const noexcept
    {
        return Config;
    }

    bool FootPlanting::IsInitialized() const noexcept
    {
        return Initialized != 0U;
    }

    bool FootPlanting::IsLimbValid(std::uint32_t InLimb) const noexcept
    {
        return (Initialized != 0U) && (InLimb < LimbCount) && (InLimb < Pcmf::MaxSkeletonLimbs);
    }

    const FootPlantSample& FootPlanting::GetSample(std::uint32_t InLimb) const noexcept
    {
        static const FootPlantSample empty{};
        return IsLimbValid(InLimb) ? Samples[InLimb] : empty;
    }

    Pcmf::Vector3 FootPlanting::GetMeshSoleLocal(std::uint32_t InLimb) const noexcept
    {
        if (!IsLimbValid(InLimb))
        {
            return Pcmf::Vector3{};
        }
        Pcmf::Vector3 sole{AverageSoleLocal(Skeleton.Limbs[InLimb])};
        sole.Z -= std::max(0.0F, Config.SoleThickness[InLimb]);
        return sole;
    }

    Pcmf::Vector3 FootPlanting::GetMeshSoleWorld(std::uint32_t InLimb, const Pcmf::WorldPose& InWorld) const noexcept
    {
        if (!IsLimbValid(InLimb))
        {
            return Pcmf::Vector3{};
        }
        const Pcmf::LimbChain& chain{Skeleton.Limbs[InLimb]};
        if (chain.AnkleJoint >= InWorld.JointCount)
        {
            return Pcmf::Vector3{};
        }
        const Pcmf::Transform& ankle{InWorld.Joints[chain.AnkleJoint]};
        return Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, GetMeshSoleLocal(InLimb)));
    }

    void FootPlanting::Update(Pcmf::Pose& InOutPose,
                              const Pcmf::Vector3& InBodyPosition,
                              float InBodyYaw,
                              const Pcmf::Vector3& InPoleHint,
                              const Host::Geometry::ReferenceWorld& InWorld,
                              std::uint32_t InLoadedMask,
                              float InDeltaSeconds) noexcept
    {
        if ((Initialized == 0U) || (Config.Enabled == 0U) || (LimbCount == 0U))
        {
            return;
        }
        const float delta{std::max(0.0F, InDeltaSeconds)};
        const Pcmf::Vector3 forward{std::cos(InBodyYaw), std::sin(InBodyYaw), 0.0F};
        // The knee must follow the travel direction of the clip, not only the facing
        // direction. A diagonal or lateral step needs its pole in the movement plane;
        // using body-forward there makes the knee solve sideways or behind the ankle.
        Pcmf::Vector3 pole{InPoleHint.X, InPoleHint.Y, 0.0F};
        if (Pcmf::Length(pole) < 1.0e-4F)
        {
            pole = forward;
        }
        else
        {
            pole = Pcmf::Normalize(pole);
        }
        Pcmf::WorldPose world{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, InBodyPosition, InBodyYaw, world);
        if (world.JointCount == 0U)
        {
            return;
        }

        Pcmf::Vector3 probePoint[Pcmf::MaxSkeletonLimbs]{};
        Pcmf::Vector3 probeNormal[Pcmf::MaxSkeletonLimbs]{};
        std::uint8_t hasProbe[Pcmf::MaxSkeletonLimbs]{};
        bool clamped[Pcmf::MaxSkeletonLimbs]{};
        std::uint8_t released[Pcmf::MaxSkeletonLimbs]{};
        bool following[Pcmf::MaxSkeletonLimbs]{};
        for (std::uint32_t limb{0U}; limb < LimbCount; ++limb)
        {
            LimbState& state{Limbs[limb]};
            FootPlantSample& sample{Samples[limb]};
            sample = FootPlantSample{};
            const bool loaded{(InLoadedMask & (1U << limb)) != 0U};
            sample.Loaded = loaded ? 1U : 0U;
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            if ((chain.AnkleJoint >= world.JointCount) || (chain.HipJoint >= world.JointCount) ||
                (chain.KneeJoint >= world.JointCount))
            {
                continue;
            }
            const Pcmf::Quaternion rawHip{InOutPose.Joints[chain.HipJoint].Rotation};
            const Pcmf::Quaternion rawKnee{InOutPose.Joints[chain.KneeJoint].Rotation};
            const Pcmf::Quaternion rawAnkle{InOutPose.Joints[chain.AnkleJoint].Rotation};
            const Pcmf::Transform& ankle{world.Joints[chain.AnkleJoint]};
            const Pcmf::Vector3 meshSole{GetMeshSoleWorld(limb, world)};
            const float rise{(state.HasPreviousRawSole != 0U)
                                 ? (meshSole.Z - state.PreviousRawSole.Z) / std::max(delta, 1.0e-4F)
                                 : 0.0F};
            state.PreviousRawSole = meshSole;
            state.HasPreviousRawSole = 1U;
            const TerrainProbe probe{ProbeTerrain(InWorld,
                                                  meshSole,
                                                  Config,
                                                  delta,
                                                  state.HasMemory,
                                                  state.MemoryNormal,
                                                  state.MemoryOffset,
                                                  state.MemoryAge)};
            const float gap{(probe.HasHit != 0U) ? Pcmf::Dot(probe.Normal, Pcmf::Subtract(meshSole, probe.Point))
                                                 : 0.0F};
            // A foot already at or below the support window is a stance even if the raw
            // pose is moving upward. The rise guard is for a swing foot that is above the
            // surface; using it at a near-zero gap drops the plant and the support load.
            const bool rising{(probe.HasHit == 0U) || ((rise > Config.RiseLimitMps) && (gap > Config.ContactWindow))};
            hasProbe[limb] = probe.HasHit ? 1U : 0U;
            probePoint[limb] = probe.Point;
            probeNormal[limb] = probe.Normal;
            sample.HasGround = probe.HasHit ? 1U : 0U;
            sample.Point = probe.Point;
            sample.Normal = probe.Normal;
            sample.Rise = rise;

            // The stance edge starts and ends with the drive plant. A new stance drops the
            // previous anchor and the overrun release flag.
            if (!loaded)
            {
                if (state.WasLoaded != 0U)
                {
                    const Pcmf::Quaternion outputHip{state.OutputHip};
                    const Pcmf::Quaternion outputKnee{state.OutputKnee};
                    const Pcmf::Quaternion outputAnkle{state.OutputAnkle};
                    const std::uint8_t hasOutput{state.HasOutput};
                    state = LimbState{};
                    state.OutputHip = outputHip;
                    state.OutputKnee = outputKnee;
                    state.OutputAnkle = outputAnkle;
                    state.HasOutput = hasOutput;
                    state.HasMemory = hasProbe[limb];
                    state.MemoryNormal = probeNormal[limb];
                    state.MemoryOffset = probe.Offset;
                    state.MemoryAge = 0.0F;
                }
                state.WasLoaded = 0U;
            }
            else if (state.WasLoaded == 0U)
            {
                state.HasAnchor = 0U;
                state.ReleasedThisStance = 0U;
                state.AlignWeight = 0.0F;
                state.AppliedLift = 0.0F;
                state.WasLoaded = 1U;
            }

            const float targetAlign{(loaded && (probe.HasHit != 0U)) ? 1.0F : 0.0F};
            state.AlignWeight = MoveTowards(state.AlignWeight, targetAlign, Config.AlignRate * delta);

            // Probe the toe and heel on the target sole, not just the centre. A single
            // centre probe can leave half of a boot below a stair edge or a cross-slope.
            const float soleThickness{std::max(0.0F, Config.SoleThickness[limb])};
            const Pcmf::Vector3 toeLocal{SoleExtremeLocal(chain, true, soleThickness)};
            const Pcmf::Vector3 heelLocal{SoleExtremeLocal(chain, false, soleThickness)};

            struct SoleEndProbe
            {
                TerrainProbe Probe{};
                Pcmf::Vector3 Point{};
                float Gap{0.0F};
                std::uint8_t Contact{0U};
            };
            const auto probeSoleEnd = [&](const Pcmf::Vector3& InLocal,
                                          const Pcmf::Vector3& InAnkle,
                                          const Pcmf::Quaternion& InRotation,
                                          bool InToe) noexcept -> SoleEndProbe
            {
                const Pcmf::Vector3 point{Pcmf::Add(InAnkle, Pcmf::Rotate(InRotation, InLocal))};
                std::uint8_t memory{0U};
                Pcmf::Vector3 memoryNormal{};
                float memoryOffset{0.0F};
                float memoryAge{0.0F};
                SoleEndProbe end{};
                end.Probe = ProbeTerrain(InWorld, point, Config, delta, memory, memoryNormal, memoryOffset, memoryAge);
                end.Point = point;
                if (end.Probe.HasHit != 0U)
                {
                    end.Gap = Pcmf::Dot(end.Probe.Normal, Pcmf::Subtract(point, end.Probe.Point));
                    const bool wasContact{(InToe ? state.ToeWasContact : state.HeelWasContact) != 0U};
                    const float window{wasContact ? Config.ContactReleaseWindow : Config.ContactWindow};
                    end.Contact = (end.Gap <= window) ? 1U : 0U;
                }
                return end;
            };
            const SoleEndProbe toeEnd{probeSoleEnd(toeLocal, ankle.Translation, ankle.Rotation, true)};
            const SoleEndProbe heelEnd{probeSoleEnd(heelLocal, ankle.Translation, ankle.Rotation, false)};
            state.ToeWasContact = toeEnd.Contact;
            state.HeelWasContact = heelEnd.Contact;
            // Remember the authored knee facing from the raw pose. The animation already
            // defines which way the knee looks; foot planting must not re-aim it from the
            // pelvis or the travel velocity. The knee may only change height and forward
            // reach, not rotate sideways.
            Pcmf::Vector3 limbPole{pole};
            if (chain.HipJoint < world.JointCount)
            {
                Pcmf::Vector3 authoredKnee{
                    Pcmf::Rotate(world.Joints[chain.HipJoint].Rotation, Pcmf::Vector3{1.0F, 0.0F, 0.0F})};
                authoredKnee.Z = 0.0F;
                if (Pcmf::Length(authoredKnee) > 1.0e-4F)
                {
                    limbPole = Pcmf::Normalize(authoredKnee);
                }
            }
            const bool anyEndContact{(toeEnd.Contact != 0U) || (heelEnd.Contact != 0U)};
            const bool bothEndContact{(toeEnd.Contact != 0U) && (heelEnd.Contact != 0U)};
            sample.ToeGap = toeEnd.Gap;
            sample.HeelGap = heelEnd.Gap;
            sample.ToeContact = toeEnd.Contact;
            sample.HeelContact = heelEnd.Contact;
            float toeHeelLift{0.0F};
            const auto computeToeHeelLift = [&](const Pcmf::Vector3& InAnkle,
                                                const Pcmf::Quaternion& InRotation) noexcept -> float
            {
                const SoleEndProbe toe{probeSoleEnd(toeLocal, InAnkle, InRotation, true)};
                const SoleEndProbe heel{probeSoleEnd(heelLocal, InAnkle, InRotation, false)};
                return std::max(0.0F, -std::min(toe.Gap, heel.Gap));
            };

            // Place the mesh sole on the support plane at (x, y) and tilt it to the normal.
            const auto solveFoot = [&](const TerrainProbe& InProbe,
                                       float InX,
                                       float InY,
                                       const Pcmf::Vector3& InSoleLocal) noexcept -> bool
            {
                if (!InProbe.HasHit || (std::fabs(InProbe.Normal.Z) <= 1.0e-4F))
                {
                    return false;
                }
                const Pcmf::Vector3 currentUp{Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
                const Pcmf::Quaternion full{FromToRotation(currentUp, InProbe.Normal)};
                float weight{state.AlignWeight};
                const float angle{QuaternionAngle(full)};
                if (angle > Config.MaxAlignRadians)
                {
                    weight *= Config.MaxAlignRadians / std::max(angle, 1.0e-5F);
                }
                const Pcmf::Quaternion deltaTilt{Slerp(Pcmf::Quaternion{}, full, weight)};
                const Pcmf::Quaternion footRotation{Pcmf::Normalize(Pcmf::Multiply(deltaTilt, ankle.Rotation))};

                // Keep a stance foot on the plane when the body has moved close to the
                // leg's reach limit. Clamping the ankle straight toward the hip also lifts
                // the sole off the plane, which reads as the foot rising into the air. Shift
                // the sole target horizontally toward the hip instead and solve again; the
                // foot may slide a few millimetres at the end of stance but stays grounded.
                float soleX{InX};
                float soleY{InY};
                Pcmf::Vector3 targetAnkle{};
                const Pcmf::Transform& hip{world.Joints[chain.HipJoint]};
                const Pcmf::Transform& kneeWorld{world.Joints[chain.KneeJoint]};
                const float legLength{Pcmf::Length(Pcmf::Subtract(kneeWorld.Translation, hip.Translation)) +
                                      Pcmf::Length(Pcmf::Subtract(ankle.Translation, kneeWorld.Translation))};
                const float maxReach{legLength * Clamp(Config.MaxReachScale, 0.10F, 0.999F)};
                for (std::uint32_t attempt{0U}; attempt < 3U; ++attempt)
                {
                    const float z{(InProbe.Offset - (InProbe.Normal.X * soleX) - (InProbe.Normal.Y * soleY)) /
                                  InProbe.Normal.Z};
                    const Pcmf::Vector3 meshSole{
                        Pcmf::Add(Pcmf::Vector3{soleX, soleY, z}, Pcmf::Scale(InProbe.Normal, Config.Skin))};
                    targetAnkle = Pcmf::Subtract(meshSole, Pcmf::Rotate(footRotation, InSoleLocal));
                    const Pcmf::Vector3 delta{Pcmf::Subtract(targetAnkle, hip.Translation)};
                    const float horizontal{std::sqrt((delta.X * delta.X) + (delta.Y * delta.Y))};
                    if (horizontal <= 1.0e-5F)
                    {
                        break;
                    }
                    const float vertical{std::fabs(delta.Z)};
                    if (!(maxReach > vertical))
                    {
                        break;
                    }
                    const float allowed{std::sqrt((maxReach * maxReach) - (vertical * vertical))};
                    if (horizontal <= allowed)
                    {
                        break;
                    }
                    const float scale{allowed / horizontal};
                    const Pcmf::Vector3 shiftedAnkle{
                        hip.Translation.X + (delta.X * scale), hip.Translation.Y + (delta.Y * scale), targetAnkle.Z};
                    const Pcmf::Vector3 shiftedSole{Pcmf::Add(shiftedAnkle, Pcmf::Rotate(footRotation, InSoleLocal))};
                    const float slideX{shiftedSole.X - InX};
                    const float slideY{shiftedSole.Y - InY};
                    // Flat ground keeps the foot exactly on its anchor. On a slope a small
                    // slide is acceptable to keep the sole grounded; on flat it reads as
                    // skating, so release and blend out instead of shifting.
                    const float maxSlide{(InProbe.Normal.Z >= 0.999F) ? 0.0F : Config.MaxFootSlide};
                    if (std::sqrt((slideX * slideX) + (slideY * slideY)) > maxSlide)
                    {
                        break;
                    }
                    soleX = shiftedSole.X;
                    soleY = shiftedSole.Y;
                }
                // Clear the longer boot end even when the centre is already on the plane.
                toeHeelLift = computeToeHeelLift(targetAnkle, footRotation);
                targetAnkle.Z += toeHeelLift;
                clamped[limb] = false;
                const bool solved{SolveLeg(InOutPose,
                                           Skeleton,
                                           chain,
                                           world,
                                           targetAnkle,
                                           footRotation,
                                           limbPole,
                                           Config.MaxReachScale,
                                           clamped[limb])};
                // A foot whose target is outside the leg's reach cannot be in contact. Keep
                // the authored pose instead of pulling the leg straight and leaving the boot
                // in the air; the drive load is gated on the same contact flag.
                return solved && !clamped[limb];
            };

            bool applied{false};
            const bool centreContact{(probe.HasHit != 0U) && (gap <= Config.ContactWindow)};
            // A centre-only touch is not a stable plant: the boot can be rocked on its toe or
            // heel. Pin only when both ends are down; otherwise follow the touching end.
            const bool stableContact{bothEndContact};
            if (loaded && (anyEndContact || centreContact) && (state.ReleasedThisStance == 0U) && !rising)
            {
                // Pin only when both ends or the centre are down. A toe-first contact is a
                // real contact, but pinning the centre there pulls the whole foot down and
                // reads as magnetic absorption; follow the contacting end until the heel
                // arrives, then pin.
                if ((state.HasAnchor == 0U) && stableContact && (probe.HasHit != 0U))
                {
                    state.HasAnchor = 1U;
                    state.Anchor = Pcmf::Vector3{meshSole.X, meshSole.Y, probe.Point.Z};
                    state.AnchorSurfaceZ = probe.Point.Z;
                    state.AnchorNormal = probe.Normal;
                    state.AnchorOffset = probe.Offset;
                    state.AppliedLift = 0.0F;
                }
                if (state.HasAnchor != 0U)
                {
                    const Pcmf::Vector3 horizontalDelta{meshSole.X - state.Anchor.X, meshSole.Y - state.Anchor.Y, 0.0F};
                    if (Pcmf::Length(horizontalDelta) > Config.AnchorStretch)
                    {
                        // The body overran the world anchor. Drop the pin and follow the
                        // surface under the animated foot for the rest of that stance.
                        state.HasAnchor = 0U;
                        state.ReleasedThisStance = 1U;
                        released[limb] = 1U;
                    }
                    else
                    {
                        const Pcmf::Vector3 anchorBase{state.Anchor.X, state.Anchor.Y, state.AnchorSurfaceZ};
                        const TerrainProbe anchorProbe{ProbeTerrain(InWorld,
                                                                    anchorBase,
                                                                    Config,
                                                                    delta,
                                                                    state.HasMemory,
                                                                    state.MemoryNormal,
                                                                    state.MemoryOffset,
                                                                    state.MemoryAge)};
                        if (anchorProbe.HasHit != 0U)
                        {
                            state.AnchorSurfaceZ = anchorProbe.Point.Z;
                            state.AnchorNormal = anchorProbe.Normal;
                            state.AnchorOffset = anchorProbe.Offset;
                            applied = solveFoot(anchorProbe, state.Anchor.X, state.Anchor.Y, GetMeshSoleLocal(limb));
                        }
                        else
                        {
                            state.HasAnchor = 0U;
                            state.ReleasedThisStance = 1U;
                            released[limb] = 1U;
                        }
                    }
                }
                if (!applied)
                {
                    // Toe-first and heel-first contacts follow that end only. The centre is
                    // free to stay above the plane, so the foot rotates into the surface
                    // instead of being sucked down by a centre anchor.
                    const bool useToe{toeEnd.Contact != 0U};
                    const SoleEndProbe& end{useToe ? toeEnd : heelEnd};
                    const Pcmf::Vector3& local{useToe ? toeLocal : heelLocal};
                    if ((end.Contact != 0U) && (end.Probe.HasHit != 0U))
                    {
                        applied = solveFoot(end.Probe, end.Point.X, end.Point.Y, local);
                        following[limb] = applied;
                    }
                    else if (centreContact)
                    {
                        applied = solveFoot(probe, meshSole.X, meshSole.Y, GetMeshSoleLocal(limb));
                        following[limb] = applied;
                    }
                }
                // On a slope the follow mode keeps a boot on a changing surface. On flat
                // ground it would slide the boot under the animated foot; there the foot
                // either stays exactly on its anchor or releases into a smooth swing.
                const bool flatSurface{probe.Normal.Z >= 0.999F};
                if (!applied && !rising && (gap <= Config.StanceFollowWindow) && !flatSurface)
                {
                    applied = solveFoot(probe, meshSole.X, meshSole.Y, GetMeshSoleLocal(limb));
                    following[limb] = applied;
                }
            }

            if (applied)
            {
                state.AppliedLift = 0.0F;
            }
            else
            {
                state.HasAnchor = 0U;
            }

            if (!applied)
            {
                // A failed reach probe can leave a clamped IK result in the pose. Restore the
                // authored rotations before the swing correction; otherwise a test that did
                // not become a plant still moves the visible foot. A reach-clamped leg is the
                // exception: its IK still keeps the knee on the anatomical forward pole, while
                // the authored backward clips can hyperextend the knee. Keep the clamped pose.
                if (!clamped[limb])
                {
                    InOutPose.Joints[chain.HipJoint].Rotation = rawHip;
                    InOutPose.Joints[chain.KneeJoint].Rotation = rawKnee;
                    InOutPose.Joints[chain.AnkleJoint].Rotation = rawAnkle;
                }

                // Swing or an unreachable stance: keep the authored pose and only lift a foot
                // that is below the surface. The centre and both boot ends are checked; the
                // correction is applied in this tick when the sole is already buried.
                float targetLift{0.0F};
                if (probe.HasHit != 0U)
                {
                    const float signedGap{Pcmf::Dot(probe.Normal, Pcmf::Subtract(meshSole, probe.Point))};
                    if (signedGap < -Config.PenetrationTolerance)
                    {
                        targetLift = std::min(Config.MaxFootLift, -signedGap + Config.Skin);
                    }
                }
                const float toeHeelSwing{computeToeHeelLift(ankle.Translation, ankle.Rotation)};
                targetLift = std::min(Config.MaxFootLift, std::max(targetLift, toeHeelSwing));
                toeHeelLift = toeHeelSwing;
                if (targetLift > 0.0F)
                {
                    // A sole below the plane is already a visible clip. Apply the clearing
                    // lift in this tick; rate-limiting it lets a fast run stay buried for
                    // several frames.
                    state.AppliedLift = targetLift;
                }
                else
                {
                    state.AppliedLift = MoveTowards(state.AppliedLift, 0.0F, Config.LiftRate * delta);
                }
                if (state.AppliedLift > 1.0e-5F)
                {
                    const Pcmf::Vector3 targetAnkle{
                        Pcmf::Add(ankle.Translation, Pcmf::Vector3{0.0F, 0.0F, state.AppliedLift})};
                    (void)SolveLeg(InOutPose,
                                   Skeleton,
                                   chain,
                                   world,
                                   targetAnkle,
                                   ankle.Rotation,
                                   limbPole,
                                   Config.MaxReachScale,
                                   clamped[limb]);
                }
            }
            // Ease the visible correction in and out instead of pinning the foot in one
            // tick. The drive load stays on the contact window; only the pose is filtered.
            const Pcmf::Quaternion targetHip{InOutPose.Joints[chain.HipJoint].Rotation};
            const Pcmf::Quaternion targetKnee{InOutPose.Joints[chain.KneeJoint].Rotation};
            const Pcmf::Quaternion targetAnkle{InOutPose.Joints[chain.AnkleJoint].Rotation};
            if (state.HasOutput == 0U)
            {
                state.OutputHip = rawHip;
                state.OutputKnee = rawKnee;
                state.OutputAnkle = rawAnkle;
                state.HasOutput = 1U;
            }
            const float blendRate{applied ? Config.BlendInRate : Config.BlendOutRate};
            float blend{(blendRate > 0.0F) ? (1.0F - std::exp(-blendRate * delta)) : 1.0F};
            // A deeply penetrating sole is a hard visual failure, not a transition to
            // smooth. Apply the lift or ground correction in this tick; a fast run can
            // otherwise spend its whole short stance below the slope while the blend
            // catches up.
            const bool penetrating{(probe.HasHit != 0U && (gap < -Config.PenetrationTolerance)) ||
                                   (toeHeelLift > Config.PenetrationTolerance)};
            if (penetrating && (applied || (state.AppliedLift > 1.0e-5F)))
            {
                blend = 1.0F;
            }
            state.OutputHip = Pcmf::Normalize(Slerp(state.OutputHip, targetHip, blend));
            state.OutputKnee = Pcmf::Normalize(Slerp(state.OutputKnee, targetKnee, blend));
            state.OutputAnkle = Pcmf::Normalize(Slerp(state.OutputAnkle, targetAnkle, blend));
            InOutPose.Joints[chain.HipJoint].Rotation = state.OutputHip;
            InOutPose.Joints[chain.KneeJoint].Rotation = state.OutputKnee;
            InOutPose.Joints[chain.AnkleJoint].Rotation = state.OutputAnkle;

            sample.Planted = state.HasAnchor;
            sample.Following = ((state.HasAnchor == 0U) && following[limb]) ? 1U : 0U;
            sample.Anchor = (state.HasAnchor != 0U) ? state.Anchor : Pcmf::Vector3{};
            sample.Released = released[limb];
            sample.Lift = state.AppliedLift;
        }

        Pcmf::WorldPose finalWorld{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, InBodyPosition, InBodyYaw, finalWorld);
        for (std::uint32_t limb{0U}; limb < LimbCount; ++limb)
        {
            LimbState& state{Limbs[limb]};
            FootPlantSample& sample{Samples[limb]};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            if (chain.AnkleJoint >= finalWorld.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& ankle{finalWorld.Joints[chain.AnkleJoint]};
            const Pcmf::Vector3 sole{GetMeshSoleWorld(limb, finalWorld)};
            sample.Sole = sole;
            if (state.HasAnchor != 0U)
            {
                const Pcmf::Vector3 normal{state.AnchorNormal};
                const float gap{Pcmf::Dot(normal, sole) - state.AnchorOffset};
                sample.Gap = gap;
                sample.Point = Pcmf::Subtract(sole, Pcmf::Scale(normal, gap));
                sample.Normal = normal;
            }
            else if (hasProbe[limb] != 0U)
            {
                const Pcmf::Vector3 normal{probeNormal[limb]};
                const float offset{Pcmf::Dot(normal, probePoint[limb])};
                const float gap{Pcmf::Dot(normal, sole) - offset};
                sample.Gap = gap;
                sample.Point = Pcmf::Subtract(sole, Pcmf::Scale(normal, gap));
            }
            const Pcmf::Vector3 normal{Pcmf::Normalize(sample.Normal)};
            const Pcmf::Vector3 up{Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
            sample.Tilt = std::acos(Clamp(Pcmf::Dot(Pcmf::Normalize(up), normal), -1.0F, 1.0F));
            sample.Slope = std::acos(Clamp(normal.Z, 0.0F, 1.0F));
            if ((chain.HipJoint < finalWorld.JointCount) && (chain.KneeJoint < finalWorld.JointCount))
            {
                const Pcmf::Vector3 hip{finalWorld.Joints[chain.HipJoint].Translation};
                const Pcmf::Vector3 knee{finalWorld.Joints[chain.KneeJoint].Translation};
                const Pcmf::Vector3 axis{Pcmf::Normalize(Pcmf::Subtract(ankle.Translation, hip))};
                const Pcmf::Vector3 thigh{Pcmf::Subtract(knee, hip)};
                const Pcmf::Vector3 shin{Pcmf::Subtract(ankle.Translation, knee)};
                const Pcmf::Vector3 bodyRight{-std::sin(InBodyYaw), std::cos(InBodyYaw), 0.0F};
                sample.KneeBend = Pcmf::Dot(Pcmf::Cross(thigh, shin), bodyRight);
            }
            sample.Clamped = clamped[limb] ? 1U : 0U;
            sample.Planted = state.HasAnchor;
            sample.Following = ((state.HasAnchor == 0U) && following[limb]) ? 1U : 0U;
            sample.Contact = ((state.HasAnchor != 0U) || following[limb]) ? 1U : 0U;
            sample.Anchor = (state.HasAnchor != 0U) ? state.Anchor : Pcmf::Vector3{};
        }
    }
}  // namespace Cbl::Demo::PcmfLab
