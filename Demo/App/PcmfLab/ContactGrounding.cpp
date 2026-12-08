// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file ContactGrounding.cpp
 * @brief Continuous plant weights, footbase anchor, landing approach, and body height.
 */

#include <Demo/App/PcmfLab/ContactGrounding.h>

#include <Cbl/Animation/Pcmf/LegIk.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    namespace
    {
        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] Pcmf::Vector3 Lerp(const Pcmf::Vector3& InFrom, const Pcmf::Vector3& InTo, float InAlpha) noexcept
        {
            return Pcmf::Add(InFrom, Pcmf::Scale(Pcmf::Subtract(InTo, InFrom), InAlpha));
        }

        /** @return The component of @p InValue perpendicular to the unit axis @p InAxis. */
        [[nodiscard]] Pcmf::Vector3 Reject(const Pcmf::Vector3& InValue, const Pcmf::Vector3& InAxis) noexcept
        {
            return Pcmf::Subtract(InValue, Pcmf::Scale(InAxis, Pcmf::Dot(InValue, InAxis)));
        }

        /** @return The hermite smoothstep of @p InValue between the two edges. */
        [[nodiscard]] float SmoothStep(float InEdge0, float InEdge1, float InValue) noexcept
        {
            const float span{InEdge1 - InEdge0};
            if (std::fabs(span) < 1.0e-6F)
            {
                return (InValue >= InEdge1) ? 1.0F : 0.0F;
            }
            const float t{Clamp((InValue - InEdge0) / span, 0.0F, 1.0F)};
            return t * t * (3.0F - (2.0F * t));
        }

        /** @return The first-order weight change for one tick at @p InRate per second. */
        [[nodiscard]] float ExpAlpha(float InRate, float InDeltaSeconds) noexcept
        {
            if (!(InRate > 0.0F) || !(InDeltaSeconds > 0.0F))
            {
                return 1.0F;
            }
            return 1.0F - std::exp(-InRate * InDeltaSeconds);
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

        /** Largest knee flexion change allowed in one tick, radians. */
        constexpr float MaxKneeFlexionStepRadians{0.150F};

        /** Support-normal height above which a plane is treated as level ground. */
        constexpr float LevelGroundNormalZ{0.999F};

        /** @return The knee flexion for a hip-ankle distance, radians. */
        [[nodiscard]] float FlexionForReach(float InReach, float InThigh, float InShin) noexcept
        {
            const float cosine{(InThigh * InThigh + InShin * InShin - InReach * InReach) /
                               std::max(2.0F * InThigh * InShin, 1.0e-6F)};
            return std::acos(Clamp(cosine, -1.0F, 1.0F));
        }

        /**
         * @brief Keep the knee's flexion change within one tick's budget.
         *
         * Flexion is a function of the hip-ankle distance alone, so a large body or target step
         * near full extension becomes a large knee swing. Pulling the target's radius toward the
         * hip bounds that swing; the foot then lags its target by a few millimetres for a tick
         * instead of the knee snapping tens of degrees. The direction and the sole plane hold.
         */
        void LimitKneeFlexionStep(const Pcmf::Vector3& InHip,
                                  const Pcmf::Vector3& InDrawnAnkle,
                                  float InThigh,
                                  float InShin,
                                  float InBaselineFlexion,
                                  Pcmf::Vector3& InOutTarget) noexcept
        {
            if ((InThigh <= 1.0e-4F) || (InShin <= 1.0e-4F))
            {
                return;
            }
            const Pcmf::Vector3 toDrawn{Pcmf::Subtract(InDrawnAnkle, InHip)};
            const Pcmf::Vector3 toTarget{Pcmf::Subtract(InOutTarget, InHip)};
            const float drawnReach{Pcmf::Length(toDrawn)};
            const float targetReach{Pcmf::Length(toTarget)};
            if ((drawnReach <= 1.0e-5F) || (targetReach <= 1.0e-5F))
            {
                return;
            }
            const float drawnFlexion{(InBaselineFlexion > 0.0F) ? InBaselineFlexion
                                                                : FlexionForReach(drawnReach, InThigh, InShin)};
            const float targetFlexion{FlexionForReach(targetReach, InThigh, InShin)};
            const float delta{targetFlexion - drawnFlexion};
            if (std::fabs(delta) <= MaxKneeFlexionStepRadians)
            {
                return;
            }
            const float allowed{Clamp(
                drawnFlexion + ((delta > 0.0F) ? MaxKneeFlexionStepRadians : -MaxKneeFlexionStepRadians), 0.05F, 3.0F)};
            const float allowedReach{std::sqrt(std::max(
                0.0F, (InThigh * InThigh) + (InShin * InShin) - (2.0F * InThigh * InShin * std::cos(allowed))))};
            InOutTarget = Pcmf::Add(InHip, Pcmf::Scale(toTarget, allowedReach / targetReach));
        }

        [[nodiscard]] Pcmf::Quaternion AlignBoneRoll(const Pcmf::Quaternion& InWorld,
                                                     const Pcmf::Vector3& InAxis,
                                                     const Pcmf::Vector3& InHinge) noexcept
        {
            const Pcmf::Vector3 axis{Pcmf::Normalize(InAxis)};
            if (Pcmf::Length(axis) < 1.0e-5F)
            {
                return InWorld;
            }
            const Pcmf::Vector3 current{Pcmf::Rotate(InWorld, Pcmf::Vector3{0.0F, 1.0F, 0.0F})};
            const Pcmf::Vector3 currentFlat{Pcmf::Subtract(current, Pcmf::Scale(axis, Pcmf::Dot(current, axis)))};
            const Pcmf::Vector3 desiredFlat{Pcmf::Subtract(InHinge, Pcmf::Scale(axis, Pcmf::Dot(InHinge, axis)))};
            if ((Pcmf::Length(currentFlat) < 1.0e-5F) || (Pcmf::Length(desiredFlat) < 1.0e-5F))
            {
                return InWorld;
            }
            const Pcmf::Vector3 from{Pcmf::Normalize(currentFlat)};
            const Pcmf::Vector3 to{Pcmf::Normalize(desiredFlat)};
            const float cosine{Clamp(Pcmf::Dot(from, to), -1.0F, 1.0F)};
            const float sine{Pcmf::Dot(axis, Pcmf::Cross(from, to))};
            const float angle{std::atan2(sine, cosine)};
            if (std::fabs(angle) < 1.0e-6F)
            {
                return InWorld;
            }
            return Pcmf::Normalize(Pcmf::Multiply(Pcmf::FromAxisAngle(axis, angle), InWorld));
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

        /** @return True when a sole outline point carries a calibrated offset. */
        [[nodiscard]] bool IsSolePointValid(const Pcmf::Vector3& InPoint) noexcept
        {
            return (std::fabs(InPoint.X) + std::fabs(InPoint.Y) + std::fabs(InPoint.Z)) > 1.0e-3F;
        }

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
                if (!IsSolePointValid(candidate))
                {
                    continue;
                }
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

        /** @return True when the limb publishes a calibrated sole outline. */
        [[nodiscard]] bool HasSoleOutline(const Pcmf::LimbChain& InChain) noexcept
        {
            for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
            {
                const Pcmf::Vector3& candidate{InChain.SolePoints[point]};
                if ((std::fabs(candidate.X) + std::fabs(candidate.Y) + std::fabs(candidate.Z)) > 1.0e-3F)
                {
                    return true;
                }
            }
            return false;
        }

        /**
         * @return The sole contact point of one limb, rotated into the ankle frame.
         *
         * The foot rests on its contact patch, so this is the point the plane must meet. The
         * horizontal offset matters on a sloped plane, so the height alone is not enough.
         *
         * A flat sole has several corners at the same height. Selecting one by a floating-point
         * comparison flips the contact point between the heel and the toe by the whole foot
         * length between two ticks, which the ankle target and the leg solve then turn into a
         * visible pop. Blend the near-lowest corners by height instead: a rolled boot still
         * reports its single lowest corner, while a flat boot reports the patch centre.
         */
        [[nodiscard]] Pcmf::Vector3 LowestSoleOffset(const Pcmf::LimbChain& InChain,
                                                     const Pcmf::Quaternion& InFoot,
                                                     float InSoleThickness) noexcept
        {
            const float thickness{std::max(0.0F, InSoleThickness)};
            Pcmf::Vector3 points[Pcmf::MaxSolePoints]{};
            std::uint32_t pointCount{0U};
            const auto consider = [&points, &pointCount, &InFoot](const Pcmf::Vector3& InLocal) noexcept
            {
                if (pointCount < Pcmf::MaxSolePoints)
                {
                    points[pointCount] = Pcmf::Rotate(InFoot, InLocal);
                    ++pointCount;
                }
            };
            if (HasSoleOutline(InChain))
            {
                for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
                {
                    Pcmf::Vector3 local{InChain.SolePoints[point]};
                    local.Z -= thickness;
                    consider(local);
                }
            }
            else
            {
                consider(SoleExtremeLocal(InChain, false, thickness));
                consider(SoleExtremeLocal(InChain, true, thickness));
            }
            if (pointCount == 0U)
            {
                return Pcmf::Vector3{0.0F, 0.0F, -thickness};
            }
            float lowestZ{points[0].Z};
            for (std::uint32_t point{1U}; point < pointCount; ++point)
            {
                lowestZ = std::min(lowestZ, points[point].Z);
            }
            constexpr float BlendHeightM{0.004F};
            Pcmf::Vector3 blended{};
            float weightSum{0.0F};
            for (std::uint32_t point{0U}; point < pointCount; ++point)
            {
                const float weight{std::exp(-(points[point].Z - lowestZ) / BlendHeightM)};
                blended = Pcmf::Add(blended, Pcmf::Scale(points[point], weight));
                weightSum += weight;
            }
            if (!(weightSum > 1.0e-6F))
            {
                return points[0];
            }
            const Pcmf::Vector3 centre{Pcmf::Scale(blended, 1.0F / weightSum)};
            return Pcmf::Vector3{centre.X, centre.Y, lowestZ};
        }

        /** @return The plane height at one horizontal position, metres. */
        /** @return The deepest overlap of a skinned-foot AABB with the world, metres. */
        [[nodiscard]] float MeasureFootBoxPenetration(const Host::Geometry::ReferenceWorld& InWorld,
                                                      const Pcmf::LimbChain& InChain,
                                                      const Pcmf::Transform& InAnkle,
                                                      Pcmf::Vector3* OutNormal = nullptr) noexcept
        {
            if ((InChain.FootBoxValid == 0U) || (InChain.FootBoxHalfExtents.X <= 1.0e-4F) ||
                (InChain.FootBoxHalfExtents.Y <= 1.0e-4F) || (InChain.FootBoxHalfExtents.Z <= 1.0e-4F))
            {
                return 0.0F;
            }
            constexpr double RawScale{16777216.0};
            const auto raw = [](float InMeters) noexcept
            { return static_cast<std::int64_t>(std::llround(static_cast<double>(InMeters) * RawScale)); };
            const Pcmf::Vector3 centre{
                Pcmf::Add(InAnkle.Translation, Pcmf::Rotate(InAnkle.Rotation, InChain.FootBoxCenter))};
            Cbl::Host::Geometry::RefOrientedBox box{};
            box.Center = Cbl::Host::Geometry::KernelRaw3{raw(centre.X), raw(centre.Y), raw(centre.Z)};
            box.HalfExtents = Cbl::Host::Geometry::KernelRaw3{raw(InChain.FootBoxHalfExtents.X),
                                                              raw(InChain.FootBoxHalfExtents.Y),
                                                              raw(InChain.FootBoxHalfExtents.Z)};
            box.OrientationX =
                static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.X) * 32767.0));
            box.OrientationY =
                static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.Y) * 32767.0));
            box.OrientationZ =
                static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.Z) * 32767.0));
            box.OrientationW =
                static_cast<std::int16_t>(std::lround(static_cast<double>(InAnkle.Rotation.W) * 32767.0));
            Cbl::Host::Geometry::RefContactBuffer contacts{};
            Cbl::Host::Geometry::OverlapOrientedBox(InWorld, box, contacts);
            float deepest{0.0F};
            const Cbl::Host::Geometry::RefContact* deepestContact{nullptr};
            for (std::uint32_t index{0U}; index < contacts.Count; ++index)
            {
                const float penetration{
                    static_cast<float>(static_cast<double>(contacts.Contacts[index].Penetration) / RawScale)};
                if (penetration > deepest)
                {
                    deepest = penetration;
                    deepestContact = &contacts.Contacts[index];
                }
            }
            if ((OutNormal != nullptr) && (deepestContact != nullptr))
            {
                *OutNormal = Pcmf::Normalize(Pcmf::Vector3{static_cast<float>(deepestContact->NormalX) / 32767.0F,
                                                           static_cast<float>(deepestContact->NormalY) / 32767.0F,
                                                           static_cast<float>(deepestContact->NormalZ) / 32767.0F});
            }
            return deepest;
        }

        [[nodiscard]] float PlaneHeightAt(const Pcmf::Vector3& InPoint,
                                          const Pcmf::Vector3& InNormal,
                                          float InX,
                                          float InY) noexcept
        {
            const float normalZ{(std::fabs(InNormal.Z) > 1.0e-4F) ? InNormal.Z : 1.0e-4F};
            return InPoint.Z - (((InX - InPoint.X) * InNormal.X) + ((InY - InPoint.Y) * InNormal.Y)) / normalZ;
        }

        /**
         * @brief Find the walkable surface nearest a sole point.
         *
         * Phase 1 reports each probe's hit and grouped plane. A free foot uses the surface
         * nearest its sole, which is the tread the boot would meet; a landing prediction wants
         * the same surface, because the authored foot is above it and must descend to it.
         *
         * @param InContact Phase-1 limb evidence.
         * @param InSole Lowest sole point of the drawn foot, world, metres.
         * @param OutPoint A point on the chosen surface, world, metres.
         * @param OutNormal The chosen surface normal, unit.
         * @return True when a walkable surface was found near the sole.
         */
        [[nodiscard]] bool FindLocalGroundPlane(const GroundLimbContact& InContact,
                                                const Pcmf::Vector3& InSole,
                                                Pcmf::Vector3& OutPoint,
                                                Pcmf::Vector3& OutNormal) noexcept
        {
            float bestDistance{1.0e30F};
            bool found{false};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const GroundProbeSample& sample{InContact.Probes[probe]};
                if ((sample.Hit == 0U) || (sample.Walkable == 0U))
                {
                    continue;
                }
                Pcmf::Vector3 point{sample.Point};
                Pcmf::Vector3 normal{sample.Normal};
                if ((sample.Plane >= 0) && (static_cast<std::uint32_t>(sample.Plane) < InContact.PlaneCount))
                {
                    point = InContact.PlaneCentre[static_cast<std::uint32_t>(sample.Plane)];
                    normal = InContact.PlaneNormal[static_cast<std::uint32_t>(sample.Plane)];
                }
                const float planeZ{PlaneHeightAt(point, normal, InSole.X, InSole.Y)};
                if ((planeZ < (InSole.Z - 0.45F)) || (planeZ > (InSole.Z + 0.25F)))
                {
                    continue;
                }
                // A nosing hit is a transient face, not the surface a boot rests on: prefer a
                // more horizontal plane when two candidates are close to the sole.
                const float distance{std::fabs(planeZ - InSole.Z) + (0.250F * (1.0F - normal.Z))};
                if (!found || (distance < bestDistance))
                {
                    bestDistance = distance;
                    OutPoint = point;
                    OutNormal = normal;
                    found = true;
                }
            }
            return found;
        }

        /** @return The foot rotation with its local up aligned to the support normal. */
        [[nodiscard]] Pcmf::Quaternion AlignFootToPlane(const Pcmf::Quaternion& InFoot,
                                                        const Pcmf::Vector3& InNormal,
                                                        float InMaxRadians) noexcept
        {
            const Pcmf::Vector3 up{Pcmf::Rotate(InFoot, Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
            Pcmf::Quaternion tilt{FromToRotation(up, InNormal)};
            const float angle{QuaternionAngle(tilt)};
            const float limit{std::max(0.0F, InMaxRadians)};
            if ((angle > limit) && (angle > 1.0e-5F))
            {
                tilt = Slerp(Pcmf::Quaternion{}, tilt, limit / angle);
            }
            return Pcmf::Normalize(Pcmf::Multiply(tilt, InFoot));
        }

        /**
         * @brief Whether the clip schedule has a stance within a short horizon.
         *
         * The demo body height is the reverse-solved pose height, so it must hold through a run's
         * flight phase rather than falling under the kernel gravity channel. The schedule is the
         * data: it says how soon the next loaded window starts.
         */
        [[nodiscard]] bool StanceWithinHorizon(const ContactLimbData* InData, float InHorizonSeconds) noexcept
        {
            if (InData == nullptr)
            {
                return false;
            }
            for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
            {
                if (InData[limb].HasSchedule == 0U)
                {
                    continue;
                }
                if ((InData[limb].StanceWeight > 0.01F) || (InData[limb].SecondsToStance <= InHorizonSeconds))
                {
                    return true;
                }
            }
            return false;
        }
        /** @return True when a probe's support is within the walkable cone. */
        [[nodiscard]] bool IsWalkableNormal(const Pcmf::Vector3& InNormal, float InWalkableCos) noexcept
        {
            return Pcmf::Dot(InNormal, Pcmf::Vector3{0.0F, 0.0F, 1.0F}) >= InWalkableCos;
        }

        [[nodiscard]] bool SolveLeg(Pcmf::Pose& InOutPose,
                                    const Pcmf::Skeleton& InSkeleton,
                                    const Pcmf::LimbChain& InChain,
                                    const Pcmf::WorldPose& InWorld,
                                    const Pcmf::Vector3& InAnkleTarget,
                                    const Pcmf::Quaternion& InFootRotation,
                                    const Pcmf::Vector3& InPole,
                                    const Pcmf::Vector3& InSideLock,
                                    const Pcmf::Vector3& InFallbackSide,
                                    float InMaxReachScale,
                                    float& OutClampM) noexcept
        {
            OutClampM = 0.0F;
            if ((InChain.HipJoint >= InSkeleton.JointCount) || (InChain.KneeJoint >= InSkeleton.JointCount) ||
                (InChain.AnkleJoint >= InSkeleton.JointCount) || (InChain.HipJoint >= InWorld.JointCount) ||
                (InChain.KneeJoint >= InWorld.JointCount) || (InChain.AnkleJoint >= InWorld.JointCount))
            {
                return false;
            }
            const Pcmf::Transform& hip{InWorld.Joints[InChain.HipJoint]};
            const Pcmf::Transform& knee{InWorld.Joints[InChain.KneeJoint]};
            const Pcmf::Transform& ankle{InWorld.Joints[InChain.AnkleJoint]};
            Pcmf::LegIkInput input{};
            input.Hip = hip.Translation;
            input.AnkleTarget = InAnkleTarget;
            input.HingeAxis = Pcmf::Rotate(hip.Rotation, Pcmf::Vector3{0.0F, 1.0F, 0.0F});
            input.ThighLength = Pcmf::Length(Pcmf::Subtract(knee.Translation, hip.Translation));
            input.ShinLength = Pcmf::Length(Pcmf::Subtract(ankle.Translation, knee.Translation));
            input.AuthoredKnee = Pcmf::Subtract(knee.Translation, hip.Translation);
            // A foot below the hip must bend the knee downward. The authored pole can point up
            // after a stair clearance lift or a fast swing; using it then puts the knee above
            // the hip, which is the visible fold. Project the pole to the horizontal plane for
            // that target, and fall back to the character forward when the projection vanishes.
            Pcmf::Vector3 pole{InPole};
            if ((InAnkleTarget.Z < (hip.Translation.Z - 0.05F)) && (pole.Z > 0.0F))
            {
                pole.Z = 0.0F;
                if (Pcmf::Length(pole) < 0.02F)
                {
                    pole = InFallbackSide;
                }
            }
            input.Pole = pole;
            input.SideLock = InSideLock;
            input.FallbackSide = InFallbackSide;
            input.ReachScale = InMaxReachScale;
            Pcmf::LegIkResult result{};
            if (!Pcmf::SolveLegIk(input, result))
            {
                return false;
            }
            const std::uint32_t hipParent{InSkeleton.Joints[InChain.HipJoint].Parent};
            const Pcmf::Quaternion hipParentRotation{
                (hipParent < InWorld.JointCount) ? InWorld.Joints[hipParent].Rotation : Pcmf::Quaternion{}};
            const Pcmf::Vector3 kneeLocal{InOutPose.Joints[InChain.KneeJoint].Translation};
            const Pcmf::Vector3 ankleLocal{InOutPose.Joints[InChain.AnkleJoint].Translation};
            const Pcmf::Vector3 thighCurrent{Pcmf::Rotate(hip.Rotation, kneeLocal)};
            const Pcmf::Vector3 thighDesired{Pcmf::Subtract(result.Knee, hip.Translation)};
            const Pcmf::Vector3 shinRest{Pcmf::Subtract(result.Ankle, result.Knee)};
            Pcmf::Vector3 hinge{Pcmf::Cross(thighDesired, shinRest)};
            const bool hasHinge{Pcmf::Length(hinge) > 1.0e-6F};
            if (hasHinge)
            {
                hinge = Pcmf::Normalize(hinge);
                if (Pcmf::Dot(hinge, Pcmf::Rotate(result.ThighRotation, Pcmf::Vector3{0.0F, 1.0F, 0.0F})) < 0.0F)
                {
                    hinge = Pcmf::Scale(hinge, -1.0F);
                }
            }
            else
            {
                hinge = Pcmf::Vector3{0.0F, 1.0F, 0.0F};
            }
            Pcmf::Quaternion thighWorld{
                Pcmf::Normalize(Pcmf::Multiply(FromToRotation(thighCurrent, thighDesired), hip.Rotation))};
            if (hasHinge)
            {
                thighWorld = AlignBoneRoll(thighWorld, thighDesired, hinge);
            }
            InOutPose.Joints[InChain.HipJoint].Rotation =
                Pcmf::Normalize(Pcmf::Multiply(Inverse(hipParentRotation), thighWorld));
            const Pcmf::Vector3 kneePosition{Pcmf::Add(hip.Translation, Pcmf::Rotate(thighWorld, kneeLocal))};
            const Pcmf::Vector3 shinCurrent{Pcmf::Rotate(knee.Rotation, ankleLocal)};
            const Pcmf::Vector3 shinDesired{Pcmf::Subtract(result.Ankle, kneePosition)};
            Pcmf::Quaternion shinWorld{
                Pcmf::Normalize(Pcmf::Multiply(FromToRotation(shinCurrent, shinDesired), knee.Rotation))};
            if (hasHinge)
            {
                shinWorld =
                    AlignBoneRoll(shinWorld, shinDesired, Pcmf::Rotate(thighWorld, Pcmf::Vector3{0.0F, 1.0F, 0.0F}));
            }
            InOutPose.Joints[InChain.KneeJoint].Rotation =
                Pcmf::Normalize(Pcmf::Multiply(Inverse(thighWorld), shinWorld));
            InOutPose.Joints[InChain.AnkleJoint].Rotation =
                Pcmf::Normalize(Pcmf::Multiply(Inverse(shinWorld), InFootRotation));
            const float maximumReach{(input.ThighLength + input.ShinLength) *
                                     std::clamp(InMaxReachScale, 0.10F, 0.999F)};
            const float targetDistance{Pcmf::Length(Pcmf::Subtract(InAnkleTarget, hip.Translation))};
            OutClampM = (targetDistance > maximumReach) ? result.ClampAmount : 0.0F;
            return true;
        }
    }  // namespace

    bool ContactGrounding::Initialize(const Pcmf::Skeleton& InSkeleton, const ContactGroundingConfig& InConfig) noexcept
    {
        Skeleton = InSkeleton;
        Config = InConfig;
        ReferenceNormal = InConfig.ReferenceNormal;
        ReferenceOffset = InConfig.ReferenceOffset;
        UseReferencePlane = InConfig.UseReferencePlane;
        {
            const float length{Pcmf::Length(ReferenceNormal)};
            if ((UseReferencePlane == 0U) || !(length > 1.0e-5F) || !std::isfinite(length) ||
                !std::isfinite(ReferenceOffset) || !(ReferenceNormal.Z > 1.0e-4F))
            {
                ReferenceNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                ReferenceOffset = 0.0F;
                UseReferencePlane = 0U;
            }
            else
            {
                ReferenceNormal = Pcmf::Scale(ReferenceNormal, 1.0F / length);
                ReferenceOffset /= length;
            }
        }
        Initialized = 0U;
        HasHeld = 0U;
        HeldBodyZ = 0.0F;
        HeldBodyRate = 0.0F;
        FilteredBodyZ = 0.0F;
        HasFilteredBodyZ = 0U;
        CalibratedStand = 0.0F;
        for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
        {
            LimbValid[limb] = 0U;
            LegLength[limb] = 0.0F;
            Limbs[limb] = LimbState{};
        }
        if ((Skeleton.JointCount == 0U) || (Skeleton.LimbCount == 0U))
        {
            return false;
        }
        Pcmf::WorldPose bindWorld{};
        Pcmf::EvaluateFk(Skeleton, Pcmf::MakeBindPose(Skeleton), Pcmf::Vector3{}, 0.0F, bindWorld);
        const std::uint32_t limbCount{std::min<std::uint32_t>(Skeleton.LimbCount, GroundProbeLimbCount)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            if ((chain.AnkleJoint >= bindWorld.JointCount) || (chain.ToeJoint >= bindWorld.JointCount) ||
                (chain.HipJoint >= bindWorld.JointCount) || (chain.KneeJoint >= bindWorld.JointCount))
            {
                continue;
            }
            LimbValid[limb] = 1U;
            Initialized = 1U;
            LegLength[limb] = Pcmf::Length(Pcmf::Subtract(bindWorld.Joints[chain.KneeJoint].Translation,
                                                          bindWorld.Joints[chain.HipJoint].Translation)) +
                              Pcmf::Length(Pcmf::Subtract(bindWorld.Joints[chain.AnkleJoint].Translation,
                                                          bindWorld.Joints[chain.KneeJoint].Translation));
        }
        // The bind pose stands on straight legs, so it leaves no horizontal reach. Keep a fixed
        // fraction of it as the stand height: the pelvis is then low enough for the stance leg
        // to travel over the planted foot without hitting the reach clamp.
        const std::uint32_t rootJoint{Skeleton.RootJoint};
        float calibrated{0.0F};
        if ((rootJoint < bindWorld.JointCount) && (Initialized != 0U))
        {
            const float pelvisZ{bindWorld.Joints[rootJoint].Translation.Z};
            bool found{false};
            float lowestSole{0.0F};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if (LimbValid[limb] == 0U)
                {
                    continue;
                }
                const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
                const Pcmf::Transform& ankle{bindWorld.Joints[chain.AnkleJoint]};
                const float thickness{std::max(0.0F, Config.SoleThickness[limb])};
                float limbLowest{0.0F};
                bool limbFound{false};
                const auto consider = [&ankle, &limbFound, &limbLowest](const Pcmf::Vector3& InLocal) noexcept
                {
                    const float soleZ{Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, InLocal)).Z};
                    if (!limbFound || (soleZ < limbLowest))
                    {
                        limbLowest = soleZ;
                        limbFound = true;
                    }
                };
                if (HasSoleOutline(chain))
                {
                    for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
                    {
                        if (!IsSolePointValid(chain.SolePoints[point]))
                        {
                            continue;
                        }
                        Pcmf::Vector3 local{chain.SolePoints[point]};
                        local.Z -= thickness;
                        consider(local);
                    }
                }
                else
                {
                    consider(SoleExtremeLocal(chain, false, thickness));
                    consider(SoleExtremeLocal(chain, true, thickness));
                }
                if (!limbFound)
                {
                    continue;
                }
                // The farthest this limb can hold the pelvis above its own sole. A planted boot
                // caps the body height: rising past it would drag the stance foot off its plane.
                StraightReach[limb] = std::max(0.0F, pelvisZ - limbLowest);
                if (!found || (limbLowest < lowestSole))
                {
                    lowestSole = limbLowest;
                    found = true;
                }
            }
            if (found)
            {
                const float straight{std::max(0.0F, pelvisZ - lowestSole)};
                calibrated = straight * Clamp(Config.StandReachScale, 0.80F, 1.0F);
            }
        }
        CalibratedStand = std::max(0.0F, calibrated);
        return Initialized != 0U;
    }

    void ContactGrounding::Reset() noexcept
    {
        for (LimbState& limb : Limbs)
        {
            limb = LimbState{};
        }
        HeldBodyZ = 0.0F;
        HeldBodyRate = 0.0F;
        HasHeld = 0U;
        FilteredBodyZ = 0.0F;
        HasFilteredBodyZ = 0U;
        FlightActive = 0U;
        FlightVelocityZ = 0.0F;
        FlightTargetZ = -1.0F;
        FlightSeconds = 0.0F;
    }

    void ContactGrounding::Update(Pcmf::Pose& InOutPose,
                                  const Pcmf::Vector3& InBodyPosition,
                                  float InBodyYaw,
                                  const GroundContactSample& InGround,
                                  std::uint32_t InLoadedMask,
                                  float InDeltaSeconds,
                                  float InBodyHeightOverride,
                                  ContactGroundingResult& OutResult,
                                  const ContactLimbData* InData,
                                  std::uint8_t InHasContactSchedule,
                                  std::uint8_t InFlightEnabled,
                                  const Host::Geometry::ReferenceWorld* InWorld,
                                  Pcmf::Vector3 InBodyVelocity) noexcept
    {
        OutResult = ContactGroundingResult{};
        OutResult.BodyZ = InBodyPosition.Z;
        OutResult.SupportZ = InBodyPosition.Z;
        if ((Initialized == 0U) || (InOutPose.JointCount == 0U))
        {
            return;
        }
        if ((UseReferencePlane != 0U) && (InHasContactSchedule != 0U))
        {
            UpdateStairs(InOutPose,
                         InBodyPosition,
                         InBodyYaw,
                         InGround,
                         InLoadedMask,
                         InDeltaSeconds,
                         InBodyHeightOverride,
                         OutResult,
                         InData,
                         InWorld,
                         InBodyVelocity);
            return;
        }
        const float delta{std::max(0.0F, InDeltaSeconds)};
        const bool hasData{InData != nullptr};
        Pcmf::WorldPose authored{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, InBodyPosition, InBodyYaw, authored);
        if (authored.JointCount == 0U)
        {
            return;
        }
        const std::uint32_t limbCount{std::min<std::uint32_t>(Skeleton.LimbCount, GroundProbeLimbCount)};
        const Pcmf::Vector3 forwardSide{std::cos(InBodyYaw), std::sin(InBodyYaw), 0.0F};

        // ===== 1. Evidence: per-probe plant weights, footbase point, anchor, and planes. =====
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            ContactLimbResult& result{OutResult.Limbs[limb]};
            state.Plan = FootContactPlan{};
            state.Observation = FootObservation{};
            state.Decision = FootContactDecision{};
            result.Loaded = ((InLoadedMask & (1U << limb)) != 0U) ? 1U : 0U;
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            if (ankleJoint >= authored.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& ankle{authored.Joints[ankleJoint]};
            const Pcmf::Vector3 anklePosition{ankle.Translation};
            const Pcmf::Vector3 soleLocal{LowestSoleOffset(chain, ankle.Rotation, Config.SoleThickness[limb])};
            // LowestSoleOffset already rotates the outline point into the ankle frame; rotating it
            // again would move the contact point by a foot length whenever the boot pitches.
            const Pcmf::Vector3 authoredSole{Pcmf::Add(anklePosition, soleLocal)};

            // The clip schedule is the primary stance signal; the drive load is the fallback
            // when the host has no clip data (the reference skeleton).
            float stanceWeight{0.0F};
            float toStance{1.0e3F};
            if (hasData && (InData[limb].HasSchedule != 0U))
            {
                stanceWeight = Clamp(InData[limb].StanceWeight, 0.0F, 1.0F);
                toStance = std::max(0.0F, InData[limb].SecondsToStance);
            }
            else
            {
                stanceWeight = (result.Loaded != 0U) ? 1.0F : 0.0F;
                toStance = (result.Loaded != 0U) ? 0.0F : 1.0e3F;
            }
            state.StanceWeight = stanceWeight;
            state.ToStance = toStance;

            // Authored sole velocity, used by the landing prediction. The clip schedules the
            // moment; the foot's own world motion supplies where, and the rule is direction free.
            if ((state.HasPrevAuthoredSole != 0U) && (delta > 1.0e-6F))
            {
                Pcmf::Vector3 velocity{Pcmf::Scale(Pcmf::Subtract(authoredSole, state.PrevAuthoredSole), 1.0F / delta)};
                velocity.X = Clamp(velocity.X, -6.0F, 6.0F);
                velocity.Y = Clamp(velocity.Y, -6.0F, 6.0F);
                velocity.Z = Clamp(velocity.Z, -6.0F, 6.0F);
                state.FootVelocity = Lerp(state.FootVelocity, velocity, ExpAlpha(24.0F, delta));
            }
            else
            {
                state.FootVelocity = Pcmf::Vector3{};
            }
            state.PrevAuthoredSole = authoredSole;
            state.HasPrevAuthoredSole = 1U;

            // Probe evidence: the gap is measured along the probe's own plane normal, so a
            // slope never changes what 'near the ground' means, and a moving foot cannot
            // borrow the world-space height of the body.
            const GroundLimbContact& contact{InGround.Limbs[limb]};
            float probeWeight[GroundProbeCount]{};
            Pcmf::Vector3 probePoint[GroundProbeCount]{};
            Pcmf::Vector3 probeNormal[GroundProbeCount]{};
            float weightSum{0.0F};
            std::uint32_t strongest{0U};
            float strongestWeight{0.0F};
            std::int32_t strongestProbe{-1};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const GroundProbeSample& sample{contact.Probes[probe]};
                if ((sample.Hit == 0U) || (sample.Walkable == 0U))
                {
                    continue;
                }
                Pcmf::Vector3 point{sample.Point};
                Pcmf::Vector3 normal{sample.Normal};
                if ((sample.Plane >= 0) && (static_cast<std::uint32_t>(sample.Plane) < contact.PlaneCount))
                {
                    point = contact.PlaneCentre[static_cast<std::uint32_t>(sample.Plane)];
                    normal = contact.PlaneNormal[static_cast<std::uint32_t>(sample.Plane)];
                }
                if (!IsWalkableNormal(normal, Config.WalkableCos))
                {
                    continue;
                }
                const float gap{Pcmf::Dot(normal, Pcmf::Subtract(sample.Origin, point))};
                if (gap < -Config.MaxPenetrationM)
                {
                    continue;
                }
                const float weight{1.0F - SmoothStep(Config.ContactFullGapM, Config.ContactZeroGapM, gap)};
                if (!(weight > 0.0F))
                {
                    continue;
                }
                probeWeight[probe] = weight;
                probePoint[probe] = point;
                probeNormal[probe] = normal;
                weightSum += weight;
                if (weight > strongestWeight)
                {
                    strongestWeight = weight;
                    strongest = probe;
                    strongestProbe = static_cast<std::int32_t>(probe);
                }
            }

            // The support plane is the surface under the drawn sole. The boot column cannot
            // straddle an edge and sits under the boot's own contact patch, so it is the first
            // choice; its sweep is shallow, so it can miss when the boot is high. The fallback is
            // the highest contacting probe group: the grouping already separates the two treads of
            // a straddled edge, so that group is a real surface instead of an average through the
            // riser. The ankle column is last, because its sweep sits behind the boot's nose and
            // on a staircase reports the tread the boot is leaving, one riser low.
            //
            // A nosing hit keeps its height and loses its tilt: a rounded stair corner's normal is
            // nowhere on the terrain, and extrapolating it to the sole would lift and bank the boot.
            const Pcmf::Vector3 planeSample{(state.HasLastSole != 0U) ? state.LastSole : authoredSole};
            Pcmf::Vector3 nextSupportPoint{};
            Pcmf::Vector3 nextSupportNormal{0.0F, 0.0F, 1.0F};
            Pcmf::Vector3 nextFootPoint{};
            Pcmf::Vector3 nextFootNormal{0.0F, 0.0F, 1.0F};
            bool haveSupportPlane{false};
            bool haveProbePlane{false};
            float probePlaneError{1.0e30F};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                if (!(probeWeight[probe] > 0.0F))
                {
                    continue;
                }
                Pcmf::Vector3 normal{probeNormal[probe]};
                if (normal.Z < Config.BodyNormalCos)
                {
                    normal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                }
                const float planeZ{PlaneHeightAt(probePoint[probe], normal, planeSample.X, planeSample.Y)};
                // The nearest surface to the sole, not the highest: a contacting toe whose tread is
                // one riser above the boot is a riser the boot stands beside, and taking that tread
                // would lift the whole boot onto it.
                const float error{std::fabs(planeZ - planeSample.Z)};
                if (!haveProbePlane || (error < probePlaneError))
                {
                    haveProbePlane = true;
                    probePlaneError = error;
                    nextSupportPoint = probePoint[probe];
                    nextSupportNormal = normal;
                }
            }
            const bool walkableSupport{(contact.SupportHit != 0U) &&
                                       IsWalkableNormal(contact.SupportNormal, Config.WalkableCos)};
            // The boot column is the first choice, but only when the sole stands on it. A boot at
            // a stair edge has its lowest point over the *next* tread's area while still a riser
            // below it, so the column reports a surface above the sole; the tread the boot is
            // actually on is the one behind it, which is exactly what the ankle column samples.
            const bool bootValid{(contact.BootHit != 0U) && IsWalkableNormal(contact.BootNormal, Config.WalkableCos) &&
                                 (contact.BootGap > -Config.Skin)};
            // Two or more contacting probes that share one fitted plane are stronger evidence than
            // the single lowest sole point: the fitted plane is the mean of the whole contact patch
            // and does not walk backward as the foot rolls. Keep the boot column for the mixed
            // (toe on the next tread) and single-probe cases.
            const bool groupedPlane{(contact.ContactCount >= 2U) && (contact.SamePlane != 0U) &&
                                    (contact.PlaneCount <= 1U) && (contact.Normal.Z >= Config.WalkableCos)};
            if (groupedPlane)
            {
                haveSupportPlane = true;
                nextSupportPoint = contact.PlanePoint;
                nextSupportNormal = contact.Normal;
                nextFootPoint = bootValid ? contact.BootPoint : contact.PlanePoint;
                nextFootNormal = contact.Normal;
            }
            else if (bootValid)
            {
                // The column under the drawn sole is the tread the boot rests on: it cannot
                // straddle an edge, and it sits under the boot instead of behind its nose.
                haveSupportPlane = true;
                nextSupportPoint = contact.BootPoint;
                nextSupportNormal = contact.BootNormal;
            }
            else if (haveProbePlane)
            {
                haveSupportPlane = true;
            }
            else if (walkableSupport)
            {
                haveSupportPlane = true;
                nextSupportPoint = contact.SupportPoint;
                nextSupportNormal = (contact.SupportNormal.Z >= Config.BodyNormalCos) ? contact.SupportNormal
                                                                                      : Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            }
            if (!groupedPlane && haveSupportPlane)
            {
                nextFootPoint = nextSupportPoint;
                nextFootNormal = nextSupportNormal;
            }
            if (haveSupportPlane)
            {
                if (state.HasSupportPlane == 0U)
                {
                    state.SupportPoint = nextSupportPoint;
                    state.SupportNormal = nextSupportNormal;
                }
                else
                {
                    // The plane is the foot's contact frame. While the plant is open the boot is
                    // locked to it, so re-deriving it from a column that stepped onto the next
                    // tread would walk the pelvis up and down a riser tick by tick. A free foot
                    // follows its probes at full rate.
                    const float follow{(state.PlantWeight > 0.05F) ? (ExpAlpha(Config.SupportPlaneRate, delta) *
                                                                      (1.0F - Clamp(state.PlantWeight, 0.0F, 1.0F)))
                                                                   : 1.0F};
                    state.SupportPoint = Lerp(state.SupportPoint, nextSupportPoint, follow);
                    const Pcmf::Vector3 blended{Pcmf::Normalize(Lerp(state.SupportNormal, nextSupportNormal, follow))};
                    state.SupportNormal = IsWalkableNormal(blended, Config.WalkableCos) ? blended : nextSupportNormal;
                }
                state.HasSupportPlane = 1U;
                // The foot's own contact frame freezes once the plant weight reaches half, before
                // the 0.90 onset latch and the lock capture. The freeze is a contact fact: the
                // plane must not keep following a boot column that rolls onto the next surface.
                // Stairs use UpdateStairs and keep their tread plan; this path covers flat, slope,
                // and the reference skeleton. The display pass re-solves the leg from the blended
                // target, so the freeze is not left as an output-space per-frame step.
                const bool footPlaneFrozen{(state.PlantLatched != 0U) || (state.PlantWeight >= 0.5F)};
                if ((state.HasFootPlane == 0U) || !footPlaneFrozen || (state.PlantWeight < 0.05F))
                {
                    state.FootPoint = nextFootPoint;
                    state.FootNormal = nextFootNormal;
                    state.HasFootPlane = 1U;
                }
                // The landing plane is the toe column when the host reports one: the leading
                // edge decides where a step lands, so a staircase's next tread is known before
                // the ankle crosses the edge.
                const bool hasLeading{(contact.LeadingHit != 0U) &&
                                      IsWalkableNormal(contact.LeadingNormal, Config.WalkableCos)};
                // A walkable contact that sits a riser above the support plane is a riser inside
                // the boot's footprint: the toe has crossed onto the next tread while the sole
                // stands on this one. The boot is balanced on the edge, so the landing must be the
                // tread under the sole, and the foothold moves back off the edge; otherwise the
                // landing approach pulls the boot up onto the tread it only grazes, and the plant
                // never opens because the boot never reaches its surface.
                float straddleRise{0.0F};
                Pcmf::Vector3 straddleAway{};
                Pcmf::Vector3 straddleSource{};
                for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
                {
                    const GroundProbeSample& sample{contact.Probes[probe]};
                    if ((sample.Hit == 0U) || (sample.Walkable == 0U))
                    {
                        continue;
                    }
                    const float lift{Pcmf::Dot(state.FootNormal, Pcmf::Subtract(sample.Point, state.FootPoint))};
                    if (lift > straddleRise)
                    {
                        straddleRise = lift;
                        straddleSource = sample.Origin;
                    }
                }
                const float riseLimit{std::max(Config.MaxStepM, 1.0e-3F) *
                                      Clamp(Config.StraddleRiseScale, 0.05F, 1.0F)};
                const std::uint8_t straddled{(straddleRise > riseLimit) ? 1U : 0U};
                const Pcmf::Vector3 away{Pcmf::Subtract(state.FootPoint, straddleSource)};
                const Pcmf::Vector3 awayFlat{away.X, away.Y, 0.0F};
                const float awayLength{Pcmf::Length(awayFlat)};
                Pcmf::Vector3 shift{};
                if ((straddled != 0U) && (awayLength > 1.0e-4F))
                {
                    shift = Pcmf::Scale(awayFlat, Config.StraddleShiftM / awayLength);
                }
                state.Straddled = straddled;
                state.StraddleShift = Lerp(state.StraddleShift, shift, ExpAlpha(Config.StraddleShiftRate, delta));
                const bool leadingLanding{(hasLeading != 0) && (straddled == 0U)};
                state.LandingPoint = leadingLanding ? contact.LeadingPoint : state.FootPoint;
                state.LandingNormal = leadingLanding ? contact.LeadingNormal : state.FootNormal;
                state.HasLandingPlane = 1U;
                state.LandingGap =
                    Pcmf::Dot(state.LandingNormal, Pcmf::Subtract(authoredSole, state.LandingPoint)) - Config.Skin;
                result.PlanePoint = state.FootPoint;
                result.Normal = state.FootNormal;
                result.PlaneHeight =
                    PlaneHeightAt(state.FootPoint, state.FootNormal, InBodyPosition.X, InBodyPosition.Y);
            }
            else
            {
                state.HasSupportPlane = 0U;
                state.HasFootPlane = 0U;
                state.HasLandingPlane = 0U;
                state.LandingGap = 0.0F;
            }
            // Flatness is a contact fact: both ends of the sole must be on the plane before the
            // foot tilts to it. The absolute gap is handled by the anchor, so a rolling foot keeps
            // its authored pitch even after the body rises.
            float heelGap{0.0F};
            float toeGap{0.0F};
            bool hasHeelTilt{false};
            {
                const GroundProbeSample& heel{contact.Probes[0]};
                const GroundProbeSample& toe{contact.Probes[2]};
                if ((heel.Hit != 0U) && (toe.Hit != 0U) && (heel.Walkable != 0U) && (toe.Walkable != 0U))
                {
                    heelGap = Pcmf::Dot(state.FootNormal, Pcmf::Subtract(heel.Origin, state.FootPoint));
                    toeGap = Pcmf::Dot(state.FootNormal, Pcmf::Subtract(toe.Origin, state.FootPoint));
                    hasHeelTilt = true;
                }
            }
            // Flatness is a contact fact, not a height fact: both ends of the sole must be on the
            // plane. An equal pair of gaps says nothing while the whole boot is in the air, and a
            // rolling boot has one end up, so aligning to the plane there would flatten the
            // authored heel-strike and toe-off and the guard would then lift the whole boot.
            float flatness{0.0F};
            if (hasHeelTilt)
            {
                const float heelWeight{
                    1.0F - SmoothStep(Config.ContactFullGapM, Config.ContactZeroGapM, std::max(heelGap, 0.0F))};
                const float toeWeight{
                    1.0F - SmoothStep(Config.ContactFullGapM, Config.ContactZeroGapM, std::max(toeGap, 0.0F))};
                flatness = std::min(heelWeight, toeWeight);
            }
            state.Flatness = flatness;

            if (InHasContactSchedule != 0U)
            {
                // The clip curve owns the contact timing, but a stance that opens while the boot
                // is still a hand's width above the surface would slam it down and report contact
                // the geometry does not have. Gate the onset on the drawn boot and latch once the
                // plant is open: an ungated onset is the phantom step, and a gate that re-reads
                // the boot without a latch chatters, because the drawn boot is a function of the
                // plant weight. With the latch the loop has one fixed point: the boot is down, so
                // the plant opens and stays open for the rest of the stance.
                if (stanceWeight < 0.05F)
                {
                    if (state.SuctionLatched != 0U)
                    {
                        state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::StanceEnd);
                    }
                    state.PlantLatched = 0U;
                    state.SuctionLatched = 0U;
                    state.LockTarget = 0.0F;
                    state.LockReleased = 0U;
                    state.HasPlantSoleLocal = 0U;
                    state.LockSlipM = 0.0F;
                    state.LockSlipTangent = 0.0F;
                    state.LockSlipNormal = 0.0F;
                }
                else if (state.PlantWeight > 0.90F)
                {
                    state.PlantLatched = 1U;
                }
                float gate{1.0F};
                if ((state.PlantLatched == 0U) && (state.HasFootPlane != 0U))
                {
                    const Pcmf::Vector3 gateSole{(state.HasLastSole != 0U) ? state.LastSole : authoredSole};
                    const float clearance{Pcmf::Dot(state.FootNormal, Pcmf::Subtract(gateSole, state.FootPoint)) -
                                          Config.Skin};
                    const float clearanceGate{
                        1.0F - SmoothStep(Config.PlantOpenGapM, Config.PlantClosedGapM, std::max(clearance, 0.0F))};
                    // A boot that is already coming down fast is a landing, not a phantom step: a
                    // short stance window (a run) starts before the boot arrives, and holding that
                    // plant back would leave the whole window unsupported. The descent is a rate,
                    // not a position, so it cannot feed the plant-weight loop.
                    const float descent{(state.FootVelocity.Z < 0.0F) ? -state.FootVelocity.Z : 0.0F};
                    // A boot balanced on a stair edge never bites: the straddle is a riser inside
                    // the sole, so the plant would put the whole boot in the air on one contact.
                    gate = (state.Straddled != 0U) ? 0.0F : std::max(clearanceGate, SmoothStep(0.40F, 1.10F, descent));
                }
                state.PlantWeight = Clamp(stanceWeight * gate, 0.0F, 1.0F);
            }
            else
            {
                // The reference skeleton has no clip schedule; its probes alone decide the plant.
                const float plantTarget{strongestWeight};
                const float plantRate{(plantTarget > state.PlantWeight) ? Config.PlantRiseRate : Config.PlantFallRate};
                state.PlantWeight = Clamp(
                    state.PlantWeight + ((plantTarget - state.PlantWeight) * ExpAlpha(plantRate, delta)), 0.0F, 1.0F);
            }

            // The plant point is the lowest point of the sole, not a fixed point inside the foot.
            // The boot rolls over its contact patch, so the point that has to stay on the plane is
            // the one touching it; pinning a weighted point inside the foot lets the lowest edge
            // lift several centimetres as the clip pitches the boot for toe-off and heel-strike.
            if (weightSum > 1.0e-4F)
            {
                state.HasPlantPoint = 1U;
            }

            // Plan and observation are continuous facts, not a side effect of a probe hit. The
            // plan is the authored sole projected on its own support/landing plane; the observed
            // contact weight blends the probe band with the sole's own gap to that plane, so a
            // boot resting on its tread stays a contact when one discrete probe falls outside the
            // band. The probes remain the plane measurement; they are not the only contact sensor.
            Pcmf::Vector3 planFoothold{Pcmf::Add(authoredSole, state.StraddleShift)};
            if (state.HasFootPlane != 0U)
            {
                const float clearance{Pcmf::Dot(state.FootNormal, Pcmf::Subtract(planFoothold, state.FootPoint))};
                planFoothold = Pcmf::Subtract(planFoothold, Pcmf::Scale(state.FootNormal, clearance - Config.Skin));
            }
            else if (state.HasLandingPlane != 0U)
            {
                const float clearance{Pcmf::Dot(state.LandingNormal, Pcmf::Subtract(planFoothold, state.LandingPoint))};
                planFoothold = Pcmf::Subtract(planFoothold, Pcmf::Scale(state.LandingNormal, clearance - Config.Skin));
            }
            const bool hasPlanPlane{(state.HasFootPlane != 0U) || (state.HasLandingPlane != 0U)};
            const bool planWindow{(InHasContactSchedule == 0U) || (stanceWeight > 0.01F) ||
                                  (state.PredictWeight > 0.01F)};
            if (hasPlanPlane && planWindow)
            {
                const Pcmf::Vector3& planNormal{(state.HasFootPlane != 0U) ? state.FootNormal : state.LandingNormal};
                const Pcmf::Vector3& planPlane{(state.HasFootPlane != 0U) ? state.FootPoint : state.LandingPoint};
                state.Plan.Valid = 1U;
                state.Plan.Tread = -1;
                state.Plan.Normal = planNormal;
                state.Plan.Foothold = planFoothold;
                state.Plan.PlantPhase = 0.0F;
                state.Plan.LiftPhase = ((InData != nullptr) && (InData[limb].HasSchedule != 0U))
                                           ? std::max(0.05F, InData[limb].LiftPhase)
                                           : 1.0F;
                state.Plan.PreloadLead = std::max(0.0F, Config.PreloadLeadSeconds);
                state.Plan.ReleaseLag = std::max(0.0F, Config.ReleaseLagSeconds);
                state.Plan.SupportToleranceM = std::max(0.0F, Config.SupportToleranceM);
                state.Observation.Normal = planNormal;
                state.Observation.Point =
                    Pcmf::Vector3{authoredSole.X,
                                  authoredSole.Y,
                                  PlaneHeightAt(planPlane, planNormal, authoredSole.X, authoredSole.Y)};
                state.Observation.Tread = -1;
                state.Observation.GapM =
                    Pcmf::Dot(planNormal, Pcmf::Subtract(authoredSole, state.Plan.Foothold)) - Config.Skin;
                state.Observation.Phase =
                    ((InData != nullptr) && (InData[limb].HasSchedule != 0U)) ? InData[limb].Phase : 0.0F;
                const float soleWeight{1.0F - SmoothStep(Config.ContactFullGapM,
                                                         Config.ContactZeroGapM,
                                                         std::max(state.Observation.GapM, 0.0F))};
                state.Observation.ContactWeight = std::max(strongestWeight, soleWeight);
                state.Observation.HasContact = ((state.Observation.ContactWeight > Config.ContactWeightFloor) ||
                                                (state.Observation.GapM <= Config.PreloadGapM))
                                                   ? 1U
                                                   : 0U;
                state.Decision = ArbitrateFootContact(state.Plan, state.Observation);
            }
            if (state.HasPlantPoint != 0U)
            {
                // A straddled boot lands on the tread under its sole, so its foothold moves off
                // the edge: the anchor follows the shifted placement, or the lock would drag the
                // boot back onto the edge it just left.
                const Pcmf::Vector3& authoredPlantWorld{planFoothold};
                if (state.HasAnchor == 0U)
                {
                    state.Anchor = authoredPlantWorld;
                    state.HasAnchor = 1U;
                }

                const auto footReachable = [&](const Pcmf::Vector3& InAnchor) noexcept
                {
                    if ((LegLength[limb] < 1.0e-3F) || (chain.HipJoint >= authored.JointCount) ||
                        (chain.AnkleJoint >= authored.JointCount))
                    {
                        return true;
                    }
                    const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                    const Pcmf::Vector3 targetAnkle{Pcmf::Subtract(InAnchor, lowest)};
                    const Pcmf::Vector3 hip{authored.Joints[chain.HipJoint].Translation};
                    const float reach{LegLength[limb] * Config.MaxReachScale};
                    return Pcmf::Length(Pcmf::Subtract(targetAnkle, hip)) <= reach;
                };

                bool captured{false};
                if (InHasContactSchedule == 0U)
                {
                    // The reference path has no clip schedule; its probe weight is the anchor weight.
                    state.LockWeight = state.PlantWeight;
                    state.LockTarget = state.PlantWeight;
                    state.SuctionLatched = (state.PlantWeight > 0.5F) ? 1U : 0U;
                }
                else if (state.SuctionLatched != 0U)
                {
                    // The latch is binary; the pose weight ramps after the evidence block so a
                    // captured anchor cannot snap the boot in the capture tick.
                    state.LockTarget = 1.0F;
                    if ((state.HasPlantSoleLocal != 0U) && (state.HasLastFootDraw != 0U) &&
                        (state.HasLastAnkleWorld != 0U))
                    {
                        const Pcmf::Vector3 noRoll{
                            Pcmf::Add(state.LastAnkleWorld, Pcmf::Rotate(state.LastFootDraw, state.PlantSoleLocal))};
                        const Pcmf::Vector3 slip{Pcmf::Subtract(noRoll, state.Anchor)};
                        const Pcmf::Vector3 normal{(state.HasFootPlane != 0U) ? state.FootNormal
                                                                              : Pcmf::Vector3{0.0F, 0.0F, 1.0F}};
                        state.LockSlipM = Pcmf::Length(slip);
                        state.LockSlipNormal = Pcmf::Dot(slip, normal);
                        state.LockSlipTangent =
                            Pcmf::Length(Pcmf::Subtract(slip, Pcmf::Scale(normal, state.LockSlipNormal)));
                    }
                    const bool lost{(state.Straddled != 0U) || (state.HasFootPlane == 0U) ||
                                    (state.HasPlantPoint == 0U)};
                    const bool slipped{state.LockSlipTangent > Config.MaxLockSlipM};
                    const bool unreachable{!footReachable(state.Anchor)};
                    if (lost || slipped || unreachable)
                    {
                        bool lockKept{false};
                        bool poseReleased{false};
                        // A rolling boot moves its lowest sole point by the authored heel-to-toe
                        // roll. That is not a slide, and dropping the lock for it makes the target
                        // jump back to the clip pose at toe-off; on a flat floor the roll is largest,
                        // so the release is most likely there. Re-anchor to the current contact
                        // point and keep the lock instead. A real slide still falls through when the
                        // new point is unreachable or the support/contact fact is gone.
                        Pcmf::Vector3 reanchor{authoredPlantWorld};
                        if ((contact.BootHit != 0U) && IsWalkableNormal(contact.BootNormal, Config.WalkableCos))
                        {
                            reanchor = Pcmf::Add(contact.BootPoint, Pcmf::Scale(contact.BootNormal, Config.Skin));
                        }
                        else if (state.HasLastSole != 0U)
                        {
                            const float clearance{
                                Pcmf::Dot(state.FootNormal, Pcmf::Subtract(state.LastSole, state.FootPoint))};
                            reanchor =
                                Pcmf::Subtract(state.LastSole, Pcmf::Scale(state.FootNormal, clearance - Config.Skin));
                        }
                        // A host that opts into the pose-lock fade releases a translational slip
                        // instead of re-anchoring to the current sole. Re-anchoring keeps the
                        // lock but moves the anchor with the body; on a downhill gait whose body
                        // outruns the clip, that turns the planted boot into a skate. An uphill
                        // support keeps the anchor: fading there only shortens the climb. The
                        // test is the body's downhill component along the support normal, not a
                        // terrain label or a support-normal flatness.
                        const float downhill{InBodyVelocity.X * state.FootNormal.X +
                                             InBodyVelocity.Y * state.FootNormal.Y};
                        const bool poseLockFade{(Config.ReleaseUnreachablePoseLock != 0U) &&
                                                ((state.FootNormal.Z >= 0.99F) || (downhill > 0.0F))};
                        const bool reanchorUnreachable{unreachable && !poseLockFade};
                        if (!lost && !poseLockFade && (slipped || reanchorUnreachable) && footReachable(reanchor))
                        {
                            state.Anchor = reanchor;
                            state.HasAnchor = 1U;
                            if ((state.HasLastFootDraw != 0U) && (state.HasLastAnkleWorld != 0U) &&
                                (state.HasLastSole != 0U))
                            {
                                state.PlantSoleLocal = Pcmf::Rotate(
                                    Inverse(state.LastFootDraw), Pcmf::Subtract(state.LastSole, state.LastAnkleWorld));
                                state.HasPlantSoleLocal = 1U;
                            }
                            else if (chain.AnkleJoint < authored.JointCount)
                            {
                                const Pcmf::Transform& authoredAnkle{authored.Joints[chain.AnkleJoint]};
                                state.PlantSoleLocal =
                                    Pcmf::Rotate(Inverse(authoredAnkle.Rotation),
                                                 Pcmf::Subtract(authoredSole, authoredAnkle.Translation));
                                state.HasPlantSoleLocal = 1U;
                            }
                            state.LockSlipM = 0.0F;
                            state.LockSlipTangent = 0.0F;
                            state.LockSlipNormal = 0.0F;
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::None);
                            state.LockReleased = 0U;
                            state.SuctionLatched = 1U;
                            state.LockTarget = 1.0F;
                            state.PredictWeight = 0.0F;
                            captured = true;
                            lockKept = true;
                        }
                        else if (slipped)
                        {
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::Slip);
                        }
                        else if (state.Straddled != 0U)
                        {
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::Straddle);
                        }
                        else if (state.HasFootPlane == 0U)
                        {
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::SupportLost);
                        }
                        else if (state.HasPlantPoint == 0U)
                        {
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::ContactLost);
                        }
                        else if (poseLockFade)
                        {
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::Unreachable);
                            poseReleased = true;
                        }
                        else
                        {
                            // The reference rigs keep the anchor and let the reach clamp own the
                            // limb. Only a host that opts in (the retargeted UAL rig) fades the
                            // pose lock; its authored stance leg reaches full extension mid-stance
                            // and the clamp would otherwise slide the planted boot.
                            state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::None);
                            state.LockReleased = 0U;
                            state.SuctionLatched = 1U;
                            state.LockTarget = 1.0F;
                            lockKept = true;
                        }
                        if (!lockKept)
                        {
                            // The pose lock and the contact lock are different facts. A leg at its
                            // reach limit gives up the pose anchor: the boot follows the authored
                            // swing instead of being dragged back, which the reach clamp would
                            // otherwise turn into a hand's-width slide in one tick. The plant and
                            // its support plane stay, so the drive and the slope load keep their
                            // normal; only the correction weight ramps out.
                            state.LockTarget = 0.0F;
                            if (!poseReleased)
                            {
                                state.SuctionLatched = 0U;
                                state.LockReleased = 1U;
                            }
                        }
                    }
                }
                else if ((state.PlantLatched != 0U) && (state.Straddled == 0U) && (state.HasFootPlane != 0U) &&
                         (state.LockReleased == 0U) && (state.Decision.CanAnchor != 0U))
                {
                    Pcmf::Vector3 lockPoint{authoredPlantWorld};
                    if ((contact.BootHit != 0U) && IsWalkableNormal(contact.BootNormal, Config.WalkableCos))
                    {
                        lockPoint = Pcmf::Add(contact.BootPoint, Pcmf::Scale(contact.BootNormal, Config.Skin));
                    }
                    else if (state.HasLastSole != 0U)
                    {
                        const float clearance{
                            Pcmf::Dot(state.FootNormal, Pcmf::Subtract(state.LastSole, state.FootPoint))};
                        lockPoint =
                            Pcmf::Subtract(state.LastSole, Pcmf::Scale(state.FootNormal, clearance - Config.Skin));
                    }
                    if (footReachable(lockPoint))
                    {
                        state.Anchor = lockPoint;
                        state.HasAnchor = 1U;
                        state.SuctionLatched = 1U;
                        state.LockTarget = 1.0F;
                        state.LockReleased = 0U;
                        state.LockReleaseReason = static_cast<std::uint8_t>(LockReleaseReason::None);
                        state.LockSlipM = 0.0F;
                        state.LockSlipTangent = 0.0F;
                        state.LockSlipNormal = 0.0F;
                        state.PredictWeight = 0.0F;
                        if ((state.HasLastFootDraw != 0U) && (state.HasLastAnkleWorld != 0U) &&
                            (state.HasLastSole != 0U))
                        {
                            state.PlantSoleLocal = Pcmf::Rotate(Inverse(state.LastFootDraw),
                                                                Pcmf::Subtract(state.LastSole, state.LastAnkleWorld));
                            state.HasPlantSoleLocal = 1U;
                        }
                        else if (chain.AnkleJoint < authored.JointCount)
                        {
                            const Pcmf::Transform& authoredAnkle{authored.Joints[chain.AnkleJoint]};
                            state.PlantSoleLocal =
                                Pcmf::Rotate(Inverse(authoredAnkle.Rotation),
                                             Pcmf::Subtract(authoredSole, authoredAnkle.Translation));
                            state.HasPlantSoleLocal = 1U;
                        }
                        captured = true;
                    }
                }
                else
                {
                    state.LockTarget = 0.0F;
                }
                if ((state.SuctionLatched == 0U) && !captured)
                {
                    // The free anchor keeps following the authored foot; the lock capture above
                    // overrides it at the plant, so the foot starts at the actual contact point.
                    // After a slip/reach/straddle release the clip still says stance. Letting the
                    // anchor walk back to the authored foot during that stance slides a boot that is
                    // still on its tread backward, and the target then floats above the stair. Hold
                    // the last actual anchor until the clip actually leaves the stance.
                    const bool stanceHold{(state.LockReleased != 0U) && (state.StanceWeight > 0.5F)};
                    if (!stanceHold)
                    {
                        const float follow{(1.0F - state.LockWeight) * ExpAlpha(Config.AnchorFollowRate, delta)};
                        state.Anchor = Lerp(state.Anchor, authoredPlantWorld, follow);
                    }
                }
                result.LockWeight = state.LockWeight;
                result.Suction = state.SuctionLatched;
                result.LockSlipM = state.LockSlipM;
                result.LockSlipTangent = state.LockSlipTangent;
                result.LockSlipNormal = state.LockSlipNormal;
                result.Straddled = state.Straddled;
                result.LockReleaseReason = state.LockReleaseReason;
            }
            if (InHasContactSchedule != 0U)
            {
                state.LockWeight = Clamp(
                    state.LockWeight + ((state.LockTarget - state.LockWeight) * ExpAlpha(Config.LockRampRate, delta)),
                    0.0F,
                    1.0F);
            }
            result.LockWeight = state.LockWeight;

            // Landing approach: the clip data says when the next stance starts, the authored
            // sole velocity says where it is heading, and the phase-1 plane says how high it is.
            // The lead grows with the height the foot still has to lose: on stairs the landing
            // is a riser away, so the descent starts earlier than a flat-ground approach needs.
            const float gapLead{
                std::min(0.25F, std::max(0.0F, state.LandingGap) / std::max(1.0F, Config.MaxFootSpeedMps * 0.60F))};
            const float approachLead{std::max(Config.LandingLookaheadSeconds, Config.LandingFullSeconds + gapLead)};
            const float timeRamp{1.0F - SmoothStep(Config.LandingFullSeconds, approachLead, toStance)};
            // The height is the other landing signal. A boot already hanging a few centimetres
            // above its surface descends to it whatever the clip clock says; without this a
            // backward stride holds the boot in the air until the trailing plant releases, and the
            // foot then drops late and slowly.
            const float heightRamp{
                1.0F - SmoothStep(Config.LandingNearM, Config.LandingFarM, std::max(state.LandingGap, 0.0F))};
            const float approachRamp{std::max(timeRamp, heightRamp)};
            const float predictTarget{(1.0F - state.PlantWeight) * Clamp(approachRamp, 0.0F, 1.0F)};
            state.PredictWeight = Clamp(
                state.PredictWeight + ((predictTarget - state.PredictWeight) * ExpAlpha(Config.PredictRate, delta)),
                0.0F,
                1.0F);

            result.StanceWeight = stanceWeight;
            result.PredictWeight = state.PredictWeight;
            result.Blend = state.PlantWeight;
            result.Probe = static_cast<std::int8_t>(strongestProbe);
            result.Contact = (strongestProbe >= 0) ? 1U : 0U;
            result.Normal = state.HasFootPlane != 0U ? state.FootNormal : state.LandingNormal;
            result.AuthoredSole = authoredSole;
            result.ContactRole = static_cast<std::uint8_t>(state.Decision.Role);
            result.RejectMask = state.Decision.RejectMask;
            const GroundLimbContact& probeContact{InGround.Limbs[limb]};
            result.ContactProbes = static_cast<std::uint8_t>(std::min(probeContact.ContactCount, GroundProbeCount));
            result.SupportProbes = (probeContact.PlaneCount > 0U) ? probeContact.PlaneSize[probeContact.PrimaryPlane]
                                                                  : static_cast<std::uint8_t>(0U);
            result.CanAnchor = state.Decision.CanAnchor;
            result.CanLoad = state.Decision.CanLoad;
            result.SupportWeight = state.Decision.SupportWeight;
            result.ObservedTread = state.Observation.Tread;
            result.ContactGapM = state.Observation.GapM;
            result.ContactStrength = state.Observation.ContactWeight;
            result.ContactCorridorM = (state.Plan.Valid != 0U)
                                          ? Pcmf::Length(Pcmf::Subtract(state.Observation.Point, state.Plan.Foothold))
                                          : 0.0F;
            result.SupportToleranceM = state.Plan.SupportToleranceM;
        }

        // ===== 2. Body height: support-weighted average of the support planes. =====
        // The stand height is per clip when the host measured the animation's own stance reach:
        // a walk and a run do not sit at the same pelvis height, and forcing the walk value on a
        // run folds its authored leg extension into a crouch.
        // The stand height is per clip when the host baked the animation's own stance reach: a
        // walk and a run do not sit at the same pelvis height, and forcing the walk value on a
        // run folds the authored leg extension into a crouch.
        float stand{(Config.StandHeight > 0.0F) ? Config.StandHeight : CalibratedStand};
        if ((InHasContactSchedule != 0U) && (InData != nullptr))
        {
            for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
            {
                if ((InData[limb].HasSchedule != 0U) && (InData[limb].StanceReachM > 0.0F))
                {
                    stand = std::max(stand, InData[limb].StanceReachM);
                }
            }
        }
        bool haveSupport{false};
        float supportSum{0.0F};
        float supportPlaneSum{0.0F};
        Pcmf::Vector3 supportPointSum{};
        Pcmf::Vector3 supportNormalSum{};
        float bodyCapZ{1.0e30F};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            const LimbState& state{Limbs[limb]};
            const bool hasPlane{(state.HasSupportPlane != 0U) || (state.HasLandingPlane != 0U)};
            if (!hasPlane)
            {
                continue;
            }
            // A scheduled stance pulls the body toward its plane even before the boot reaches
            // it, so a foot that is already in its stance window but still above a lower tread
            // brings the pelvis down with it. A mid-swing foot never moves the body.
            const float weight{std::max(state.PlantWeight, state.StanceWeight * state.PredictWeight)};
            if (!(weight > 1.0e-4F))
            {
                continue;
            }
            const Pcmf::Vector3& point{(state.HasSupportPlane != 0U) ? state.SupportPoint : state.LandingPoint};
            const Pcmf::Vector3& supportNormal{(state.HasSupportPlane != 0U) ? state.SupportNormal
                                                                             : state.LandingNormal};
            if (supportNormal.Z < Config.BodyNormalCos)
            {
                // A nosing or a riser face is a fact for the foot, not a support plane for the
                // pelvis: extrapolating it to the body position would put the pelvis in the air.
                continue;
            }
            const Pcmf::Vector3& normal{(UseReferencePlane != 0U) ? ReferenceNormal : supportNormal};
            const float planeZ{(UseReferencePlane != 0U)
                                   ? ((ReferenceOffset - (ReferenceNormal.X * InBodyPosition.X) -
                                       (ReferenceNormal.Y * InBodyPosition.Y)) /
                                      ReferenceNormal.Z)
                                   : PlaneHeightAt(point, supportNormal, InBodyPosition.X, InBodyPosition.Y)};
            // On a continuous surface the authored stance foot is the body-height fact: the
            // clip's own pelvis bob and stance-leg length say where the pelvis has to be for
            // that boot to meet its plane. The constant stand is only the maximum the clip
            // reaches at its lowest sole, so using it everywhere leaves the body one or two
            // centimetres high at the other phases; the leg solve then clamps and lifts the
            // boot. Stairs keep the stand: there the support plane is one tread per foot and
            // following the authored sole walks the pelvis up and down a riser.
            float targetZ{planeZ + stand};
            if ((InHasContactSchedule != 0U) && (InData != nullptr) && (Config.UseBodyColumnHeight != 0U) &&
                (normal.Z > LevelGroundNormalZ) && (state.PlantWeight > 0.25F) && (state.HasPlantPoint != 0U))
            {
                const float idealLift{Pcmf::Dot(normal, Pcmf::Subtract(OutResult.Limbs[limb].AuthoredSole, point))};
                targetZ = InBodyPosition.Z - Clamp(idealLift, -0.200F, 0.200F);
            }
            supportSum += weight;
            supportPlaneSum += weight * targetZ;
            supportPointSum = Pcmf::Add(supportPointSum, Pcmf::Scale(point, weight));
            supportNormalSum = Pcmf::Add(supportNormalSum, Pcmf::Scale(normal, weight));
            // A planted leg cannot hold the pelvis above its own extension. The stair path
            // applies that cap per tread. Here, on continuous terrain, the support plane under
            // the body is the target and already rises smoothly; a constant cap from a trailing
            // anchor held the pelvis at one height for a whole stance and then jumped a step at
            // the transfer, which is the slope walk stall. Keep the cap only for a path that
            // explicitly installs a reference plane (the reference skeleton).
            if ((Config.UseReferencePlane != 0U) && (state.PlantWeight > 0.25F) && (state.HasSupportPlane != 0U) &&
                (StraightReach[limb] > 1.0e-3F))
            {
                const Pcmf::Vector3 footPoint{(state.HasAnchor != 0U) ? state.Anchor : point};
                const float reach{StraightReach[limb] * Clamp(Config.BodyReachScale, 0.60F, 1.05F)};
                bodyCapZ = std::min(bodyCapZ, footPoint.Z + reach);
            }
            haveSupport = true;
        }
        const bool forcedHeight{InBodyHeightOverride >= 0.0F};
        bool ballistic{false};
        float supportZ{InBodyPosition.Z};
        float supportTargetZ{InBodyPosition.Z};
        const bool justLanded{haveSupport && (FlightActive != 0U)};
        if (haveSupport)
        {
            supportTargetZ = supportPlaneSum / std::max(supportSum, 1.0e-4F);
            supportTargetZ = std::min(supportTargetZ, bodyCapZ);
            supportZ = supportTargetZ - stand;
            HeldSupportZ = supportZ;
            HeldSupportSeconds = Config.SupportHoldSeconds;
            HasHeldSupport = 1U;
            const float inverseSum{1.0F / std::max(supportSum, 1.0e-4F)};
            HeldSupportPoint = Pcmf::Scale(supportPointSum, inverseSum);
            const Pcmf::Vector3 heldNormal{Pcmf::Scale(supportNormalSum, inverseSum)};
            if ((heldNormal.X * heldNormal.X) + (heldNormal.Y * heldNormal.Y) + (heldNormal.Z * heldNormal.Z) > 1.0e-6F)
            {
                HeldSupportNormal = Pcmf::Normalize(heldNormal);
                HasHeldSupportPlane = 1U;
            }
            FlightActive = 0U;
            FlightVelocityZ = 0.0F;
            FlightTargetZ = -1.0F;
            FlightSeconds = 0.0F;
            // A body-centre column is the exact continuous-surface fact. A foot column on a
            // backward gait can sit uphill and hoist the pelvis above the slope, so cap the
            // support-weighted target at the surface under the body. Stairs opt out: there the
            // tread under the body is not the tread the stance foot climbs to.
            if ((Config.UseBodyColumnHeight != 0U) && (InGround.BodySupportHit != 0U) &&
                IsWalkableNormal(InGround.BodySupportNormal, Config.BodyNormalCos))
            {
                const float bodyPlaneZ{PlaneHeightAt(
                    InGround.BodySupportPoint, InGround.BodySupportNormal, InBodyPosition.X, InBodyPosition.Y)};
                const float bodyTargetZ{bodyPlaneZ + stand};
                if (supportTargetZ > bodyTargetZ)
                {
                    supportTargetZ = bodyTargetZ;
                    supportZ = bodyPlaneZ;
                }
            }
        }
        else if (InHasContactSchedule &&
                 ((HasHeld == 0U) || StanceWithinHorizon(InData, Config.StanceHoldHorizonSeconds)))
        {
            if (InFlightEnabled != 0U)
            {
                // Real flight: the pure-physics stage owns the body height, so the kernel must
                // not freeze it. The arc launches toward the next stance's swept surface, then
                // integrates gravity until it lands or hits that surface. With no landing data
                // it falls from rest: a body with no contact falls; nothing holds it in the air.
                // The landing plane is the phase-1 toe column under the foot that is about to
                // stand: it is local to the character, so the tread judgement is already in it
                // and the arc does not guess a surface metres ahead of the body.
                float targetZ{-1.0e30F};
                float targetSeconds{1.0e30F};
                if (hasData && (InHasContactSchedule != 0U))
                {
                    for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
                    {
                        const LimbState& limbState{Limbs[limb]};
                        if (InData[limb].HasSchedule == 0U)
                        {
                            continue;
                        }
                        const float toStance{InData[limb].SecondsToStance};
                        if (toStance >= targetSeconds)
                        {
                            continue;
                        }
                        // The support (ankle) column is the tread the boot will stand on; the
                        // leading column is the fallback when the ankle line missed.
                        if (limbState.HasSupportPlane != 0U)
                        {
                            targetSeconds = toStance;
                            targetZ = PlaneHeightAt(limbState.SupportPoint,
                                                    limbState.SupportNormal,
                                                    InBodyPosition.X,
                                                    InBodyPosition.Y) +
                                      stand;
                        }
                        else if (limbState.HasLandingPlane != 0U)
                        {
                            targetSeconds = toStance;
                            targetZ = PlaneHeightAt(limbState.LandingPoint,
                                                    limbState.LandingNormal,
                                                    InBodyPosition.X,
                                                    InBodyPosition.Y) +
                                      stand;
                        }
                    }
                }
                if ((targetZ < -1.0e29F) && (InGround.BodySupportHit != 0U))
                {
                    targetZ =
                        PlaneHeightAt(
                            InGround.BodySupportPoint, InGround.BodySupportNormal, InBodyPosition.X, InBodyPosition.Y) +
                        stand;
                    targetSeconds = 0.0F;
                }
                const bool hasTarget{(targetZ > -1.0e29F) && (targetSeconds > (2.0F * delta)) &&
                                     (targetSeconds < 1.0F) && (Config.GravityMps2 > 0.0F)};
                if (hasTarget)
                {
                    // Receding-horizon launch: solve the vertical speed that lands on the current
                    // tread at the current time-to-stance. With a fixed target this reproduces the
                    // exact ballistic arc; when the phase-1 column finds the real landing tread
                    // during the fall, the arc adjusts to it instead of committing to a guess.
                    FlightActive = 1U;
                    FlightTargetZ = targetZ;
                    FlightSeconds = targetSeconds;
                    const float gravity{Config.GravityMps2};
                    const float remaining{std::max(targetSeconds, 2.0F * delta)};
                    const float wanted{(targetZ - InBodyPosition.Z + (0.5F * gravity * remaining * remaining)) /
                                       remaining};
                    FlightVelocityZ =
                        Clamp(wanted, -Config.FlightMaxVerticalSpeedMps, Config.FlightMaxVerticalSpeedMps);
                }
                else if (FlightActive == 0U)
                {
                    // No landing data: start a free fall. A body with no contact always falls.
                    FlightActive = 1U;
                    FlightTargetZ = -1.0e30F;
                    FlightSeconds = 0.0F;
                    FlightVelocityZ = 0.0F;
                }
                if (!hasTarget)
                {
                    FlightVelocityZ =
                        std::max(FlightVelocityZ - (Config.GravityMps2 * delta), -Config.FlightMaxVerticalSpeedMps);
                }
                float nextZ{InBodyPosition.Z + (FlightVelocityZ * delta)};
                // A foot column ahead of a descending body can hold the arc above the surface the
                // body is passing over; the body-centre column bounds that offset. The cap is
                // relative to the local surface, so a body that runs off a real edge still falls.
                if ((Config.MaxAirborneHeightM > 0.0F) && (InGround.BodySupportHit != 0U) &&
                    IsWalkableNormal(InGround.BodySupportNormal, Config.BodyNormalCos))
                {
                    const float bodySurfaceZ{PlaneHeightAt(
                        InGround.BodySupportPoint, InGround.BodySupportNormal, InBodyPosition.X, InBodyPosition.Y)};
                    const float ceiling{bodySurfaceZ + stand + Config.MaxAirborneHeightM};
                    if (nextZ > ceiling)
                    {
                        nextZ = ceiling;
                        FlightVelocityZ = std::min(FlightVelocityZ, 0.0F);
                    }
                }
                if ((FlightTargetZ > -1.0e29F) && (FlightVelocityZ < 0.0F) && (nextZ <= FlightTargetZ))
                {
                    nextZ = FlightTargetZ;
                    FlightActive = 0U;
                    FlightVelocityZ = 0.0F;
                }
                supportTargetZ = nextZ;
                supportZ = nextZ - stand;
                haveSupport = true;
                ballistic = true;
            }
            else
            {
                // Reference/testing hold: keep the body on the body column or the last plane.
                bool heldSurface{false};
                if (InGround.BodySupportHit != 0U)
                {
                    const float planeZ{PlaneHeightAt(
                        InGround.BodySupportPoint, InGround.BodySupportNormal, InBodyPosition.X, InBodyPosition.Y)};
                    supportTargetZ = planeZ + stand;
                    supportZ = supportTargetZ - stand;
                    heldSurface = true;
                }
                if (!heldSurface && (HasHeldSupportPlane != 0U))
                {
                    supportTargetZ =
                        PlaneHeightAt(HeldSupportPoint, HeldSupportNormal, InBodyPosition.X, InBodyPosition.Y) + stand;
                    supportZ = supportTargetZ - stand;
                    heldSurface = true;
                }
                if (!heldSurface)
                {
                    supportTargetZ = HeldBodyZ;
                    supportZ = supportTargetZ - stand;
                }
                haveSupport = true;
            }
        }
        else if (!InHasContactSchedule && (HasHeldSupport != 0U))
        {
            // The reference skeleton has no clip contact program; it keeps the last support
            // between its internal plants instead of falling off the test terrain.
            supportZ = HeldSupportZ;
            supportTargetZ = supportZ + stand;
            haveSupport = true;
        }
        else if ((InFlightEnabled == 0U) && (HasHeldSupport != 0U) && (HeldSupportSeconds > 0.0F))
        {
            // Bridge a short gap between two scheduled plants so the pelvis does not jump while
            // the kernel fallback changes owner. The pure-physics path opts out: no contact and
            // no landing target means gravity owns the body on this tick, not a stale plane.
            supportZ = HeldSupportZ;
            supportTargetZ = supportZ + stand;
            haveSupport = true;
            HeldSupportSeconds = std::max(0.0F, HeldSupportSeconds - delta);
        }
        // On continuous ground the clip's own root translation is the pelvis bob. The authored
        // stance height also follows that bob so the sole stays on its plane; adding it to the
        // root doubles the vertical travel. Filter the stance offset from the support plane to
        // its mean and let the clip carry the bob. The support plane itself is passed through, so
        // a slope is not lagged. A stair or reference plane keeps the instantaneous tread height.
        if (haveSupport && !forcedHeight && !ballistic && (Config.StanceHeightFilterSeconds > 0.0F))
        {
            const float filterReferenceZ{
                (HasHeldSupportPlane != 0U)
                    ? PlaneHeightAt(HeldSupportPoint, HeldSupportNormal, InBodyPosition.X, InBodyPosition.Y)
                    : 0.0F};
            const float stanceOffset{supportTargetZ - filterReferenceZ};
            if (HasFilteredBodyZ == 0U)
            {
                FilteredBodyZ = stanceOffset;
                HasFilteredBodyZ = 1U;
            }
            else
            {
                const float filterRate{1.0F / std::max(Config.StanceHeightFilterSeconds, 1.0e-3F)};
                FilteredBodyZ += (stanceOffset - FilteredBodyZ) * ExpAlpha(filterRate, delta);
            }
            supportTargetZ = filterReferenceZ + FilteredBodyZ;
            supportZ = supportTargetZ - stand;
        }
        const bool ownsHeight{haveSupport || forcedHeight};
        if (ownsHeight)
        {
            float targetZ{forcedHeight ? InBodyHeightOverride : supportTargetZ};
            if (forcedHeight)
            {
                supportZ = InBodyPosition.Z;
            }
            if (justLanded && !forcedHeight)
            {
                // Touchdown: the first tick of support aligns the body with the plane it landed
                // on instead of walking the residual mismatch out at the correction rate, which
                // on a short stance window would leave the boot hovering for the whole window.
                HeldBodyZ = Clamp(
                    targetZ, InBodyPosition.Z - Config.MaxLandingStepM, InBodyPosition.Z + Config.MaxLandingStepM);
                HeldBodyRate = 0.0F;
                HasHeld = 1U;
            }
            else if (ballistic)
            {
                // A flight arc is not a rate-limited correction: it carries its own gravity and
                // the step cap only prevents a teleport when the predicted landing surface moves.
                HeldBodyZ =
                    Clamp(targetZ, InBodyPosition.Z - Config.FlightMaxStepM, InBodyPosition.Z + Config.FlightMaxStepM);
                HeldBodyRate = FlightVelocityZ;
                HasHeld = 1U;
            }
            else if (HasHeld == 0U)
            {
                HeldBodyZ = InBodyPosition.Z;
                HeldBodyRate = 0.0F;
                HasHeld = 1U;
            }
            else if (delta <= 1.0e-5F)
            {
                HeldBodyZ = targetZ;
            }
            else
            {
                // Decelerate into the target: never ask for a rate that could not be braked
                // before the target, so a support change settles without overshoot.
                const float error{targetZ - HeldBodyZ};
                const float stopRate{std::sqrt(2.0F * Config.MaxHeightAccelerationMps2 * std::fabs(error))};
                const float limit{std::min(Config.MaxHeightRateMps, stopRate)};
                const float wanted{Clamp(error / delta, -limit, limit)};
                const float maxChange{Config.MaxHeightAccelerationMps2 * delta};
                HeldBodyRate = Clamp(HeldBodyRate + Clamp(wanted - HeldBodyRate, -maxChange, maxChange),
                                     -Config.MaxHeightRateMps,
                                     Config.MaxHeightRateMps);
                float next{HeldBodyZ + (HeldBodyRate * delta)};
                if (std::fabs(targetZ - next) < 1.0e-3F)
                {
                    next = targetZ;
                    HeldBodyRate = 0.0F;
                }
                HeldBodyZ = next;
            }
            HeldBodyZ =
                Clamp(HeldBodyZ, InBodyPosition.Z - Config.MaxBodyStepM, InBodyPosition.Z + Config.MaxBodyStepM);
            OutResult.BodyZ = HeldBodyZ;
            OutResult.RootRebase = OutResult.BodyZ - InBodyPosition.Z;
            OutResult.Support = 1U;
            OutResult.SupportZ = supportZ;
            OutResult.VerticalVelocity = ballistic ? FlightVelocityZ : 0.0F;
        }
        else
        {
            // No support fact: phase 2 leaves the height to the kernel instead of inventing a
            // plane that would freeze the body in the air.
            OutResult.Support = 0U;
            OutResult.SupportZ = InBodyPosition.Z;
            OutResult.BodyZ = InBodyPosition.Z;
            OutResult.RootRebase = 0.0F;
            OutResult.VerticalVelocity = (FlightActive != 0U) ? FlightVelocityZ : 0.0F;
            HeldBodyZ = InBodyPosition.Z;
            HeldBodyRate = 0.0F;
            HasHeld = 0U;
            HasHeldSupport = 0U;
        }

        // ===== 3. Foot targets: weighted correction of the authored pose, then the leg solve. =====
        const Pcmf::Vector3 bodyAfter{InBodyPosition.X, InBodyPosition.Y, OutResult.BodyZ};
        const float bodyShift{OutResult.BodyZ - InBodyPosition.Z};
        Pcmf::WorldPose world{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, world);
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            ContactLimbResult& result{OutResult.Limbs[limb]};
            // Capture the previous target and its validity before section 3 sets HasTarget. A
            // primitive switch resets the limb state; without this snapshot the final speed cap
            // would compare the new target with the reset zero vector and drag the boot to the
            // world origin on the switch tick, folding both legs under the body.
            const bool hadTarget{state.HasTarget != 0U};
            const Pcmf::Vector3 previousTarget{state.TargetAnkle};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            if (ankleJoint >= authored.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& authoredAnkle{authored.Joints[ankleJoint]};
            const Pcmf::Vector3 authoredPos{
                authoredAnkle.Translation.X, authoredAnkle.Translation.Y, authoredAnkle.Translation.Z + bodyShift};
            const Pcmf::Vector3 authoredBase{authoredAnkle.Translation};
            const Pcmf::Quaternion authoredFoot{authoredAnkle.Rotation};
            const Pcmf::Vector3 soleLocal{LowestSoleOffset(chain, authoredFoot, Config.SoleThickness[limb])};
            const Pcmf::Vector3 authoredSole{Pcmf::Add(authoredPos, soleLocal)};

            // The foot tilts to the plane only while the whole sole lies on it; a rolling foot
            // keeps the authored pitch, so toe-off and heel-strike are not flattened.
            Pcmf::Quaternion desiredFoot{authoredFoot};
            if ((state.HasFootPlane != 0U) && (state.PlantWeight * state.Flatness > 1.0e-4F))
            {
                const Pcmf::Quaternion aligned{
                    AlignFootToPlane(authoredFoot, state.FootNormal, Config.MaxAlignRadians)};
                desiredFoot = Slerp(authoredFoot, aligned, Clamp(state.PlantWeight * state.Flatness, 0.0F, 1.0F));
            }
            if (state.HasTarget == 0U)
            {
                state.TargetFoot = desiredFoot;
            }
            else
            {
                const float footAngle{
                    QuaternionAngle(Pcmf::Normalize(Pcmf::Multiply(Inverse(state.TargetFoot), desiredFoot)))};
                // Flattening the boot from its authored pitch is a large rotation on a tread. A
                // slower stair slew keeps the sole and knee from stepping a whole foot length in
                // one tick while the two-probe gate waits for the foot to settle.
                const float angleScale{(state.HasFoothold != 0U) ? 0.35F : 1.0F};
                const float maxAngle{Config.MaxFootAngularRateRadPerSec * delta * angleScale};
                const float alpha{((maxAngle > 0.0F) && (footAngle > maxAngle)) ? (maxAngle / footAngle) : 1.0F};
                state.TargetFoot = Slerp(state.TargetFoot, desiredFoot, alpha);
            }

            // The plant correction is an offset from the authored ankle, so the authored pose
            // stays the reference and the correction cannot exceed the anti-fight cap.
            // A boot balanced on a stair edge moves off it while it is free, so both the reference
            // and the lock use the shifted placement and the boot never snaps back onto the edge.
            const Pcmf::Vector3 authoredTarget{((state.Straddled != 0U) && (state.PlantWeight < 0.5F))
                                                   ? Pcmf::Add(authoredPos, state.StraddleShift)
                                                   : authoredPos};
            // The free target follows the clip: authored pose, foothold snap, landing approach,
            // and the target-side floor guard. The pose slew below applies only to the anchor
            // correction, so a jog's fast swing is not capped by the contact rate.
            Pcmf::Vector3 freeAnkle{authoredTarget};
            // Foothold snap: a level-ground clip lands its boot wherever its stride reaches, which
            // on a staircase is often a tread rim with half the sole past the riser. The tread
            // under the boot's centre is the tread it stands on, so clamp the sole outline inside
            // that tread, against its forward boundary: the boot lands wholly on one tread and as
            // far in as that tread allows.
            if ((Config.TreadPitchM > 1.0e-3F) && (state.PlantWeight < 0.5F))
            {
                float frontX{-1.0e30F};
                float backX{1.0e30F};
                for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
                {
                    const GroundProbeSample& sample{InGround.Limbs[limb].Probes[probe]};
                    if (sample.Hit == 0U)
                    {
                        continue;
                    }
                    frontX = std::max(frontX, sample.Origin.X);
                    backX = std::min(backX, sample.Origin.X);
                }
                if (frontX > backX)
                {
                    const float pitch{Config.TreadPitchM};
                    const float centreX{0.5F * (frontX + backX)};
                    const float rear{pitch * std::floor(centreX / pitch)};
                    const float front{rear + pitch};
                    const float margin{std::max(0.0F, Config.TreadMarginM)};
                    float shiftX{0.0F};
                    if (frontX > (front - margin))
                    {
                        shiftX = (front - margin) - frontX;
                    }
                    else if (backX < (rear + margin))
                    {
                        shiftX = (rear + margin) - backX;
                    }
                    freeAnkle.X += shiftX;
                }
            }
            // Landing approach: a weighted move from the authored foot toward the predicted
            // landing sole. The lead is direction free: it uses the foot's own world velocity.
            if ((state.PredictWeight > 0.0F) && (state.HasLandingPlane != 0U))
            {
                // The landing owns Z only. The free target already carries the authored swing and
                // the foothold snap; re-adding the foot velocity here made the horizontal snap and
                // the landing height land on the same tick, which reads as a diagonal edge grab.
                const float predictedX{freeAnkle.X};
                const float predictedY{freeAnkle.Y};
                const float predictedZ{PlaneHeightAt(state.LandingPoint, state.LandingNormal, predictedX, predictedY) +
                                       Config.Skin};
                const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                // The landing approach owns Z only. The authored swing keeps its horizontal
                // position; subtracting the whole sole offset also moved the ankle by the foot's
                // pitched sole offset (up to half a foot length), which shortened the forward
                // stride on flat ground. Only the vertical part of the offset applies.
                float predictedAnkleZ{predictedZ - lowest.Z};
                // A descending landing target can leave the leg's reach at the forward end of a
                // stride. The horizontal reach clamp would then pull the boot back and shorten the
                // step. Keep the authored horizontal and raise the descent to the reachable ankle
                // height instead; the clip still brings the boot down before its stance.
                const Pcmf::Vector3& landingHip{world.Joints[chain.HipJoint].Translation};
                const float landingLegLength{LegLength[limb]};
                if (landingLegLength > 1.0e-3F)
                {
                    const float landingReach{landingLegLength * Config.MaxReachScale * 0.995F};
                    const float landingDx{predictedX - landingHip.X};
                    const float landingDy{predictedY - landingHip.Y};
                    const float landingHorizontalSquared{(landingDx * landingDx) + (landingDy * landingDy)};
                    const float reachableDropSquared{(landingReach * landingReach) - landingHorizontalSquared};
                    if (reachableDropSquared > 0.0F)
                    {
                        const float reachableAnkleZ{landingHip.Z - std::sqrt(reachableDropSquared)};
                        predictedAnkleZ = std::max(predictedAnkleZ, reachableAnkleZ);
                    }
                }
                const Pcmf::Vector3 predictedAnkle{predictedX, predictedY, predictedAnkleZ};
                freeAnkle = Lerp(freeAnkle, predictedAnkle, state.PredictWeight);
            }
            // Target-side floor guard: the drawn sole is the solved target, so keep it out of
            // the surface even before the leg solve.
            {
                bool hasGuardPlane{false};
                Pcmf::Vector3 guardPoint{};
                Pcmf::Vector3 guardNormal{0.0F, 0.0F, 1.0F};
                if ((state.PlantWeight > 0.5F) && (state.HasFootPlane != 0U))
                {
                    hasGuardPlane = true;
                    guardPoint = state.FootPoint;
                    guardNormal = state.FootNormal;
                }
                else if (state.HasLandingPlane != 0U)
                {
                    hasGuardPlane = true;
                    guardPoint = state.LandingPoint;
                    guardNormal = state.LandingNormal;
                }
                if (hasGuardPlane)
                {
                    const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                    const Pcmf::Vector3 sole{Pcmf::Add(freeAnkle, lowest)};
                    const float clearance{Pcmf::Dot(guardNormal, Pcmf::Subtract(sole, guardPoint))};
                    if (clearance < Config.Skin)
                    {
                        freeAnkle = Pcmf::Add(freeAnkle, Pcmf::Scale(guardNormal, Config.Skin - clearance));
                    }
                }
            }
            // The anchor correction is the only part the pose slew limits. The free target is the
            // clip motion; the target is free + smoothed correction, so the lock can release
            // without a one-tick pop and a free swing is not rate-limited.
            const float stanceHold{((state.LockReleased != 0U) && (state.StanceWeight > 0.05F))
                                       ? SmoothStep(0.05F, 0.95F, state.StanceWeight)
                                       : 0.0F};
            const float correctionWeight{std::max(state.LockWeight, stanceHold)};
            Pcmf::Vector3 correctionTarget{Pcmf::Subtract(freeAnkle, authoredBase)};
            if ((state.HasPlantPoint != 0U) && (state.HasAnchor != 0U))
            {
                // The anchor is a world contact point, so the ankle that puts the lowest sole point
                // on it is the anchor minus the sole offset at the current foot rotation. The
                // offset moves with the roll, which is what lets the boot pivot on its contact
                // patch instead of floating over it.
                const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                Pcmf::Vector3 locked{Pcmf::Subtract(state.Anchor, lowest)};
                const Pcmf::Vector3 offset{Pcmf::Subtract(locked, authoredTarget)};
                const Pcmf::Vector3 normal{(state.HasFootPlane != 0U) ? state.FootNormal
                                                                      : Pcmf::Vector3{0.0F, 0.0F, 1.0F}};
                const float normalPart{Pcmf::Dot(offset, normal)};
                Pcmf::Vector3 clamped{Pcmf::Subtract(offset, Pcmf::Scale(normal, normalPart))};
                const float tangentLength{Pcmf::Length(clamped)};
                if (tangentLength > Config.MaxTangentOffsetM)
                {
                    clamped = Pcmf::Scale(clamped, Config.MaxTangentOffsetM / tangentLength);
                }
                const float clampedNormal{Clamp(normalPart, -Config.MaxNormalOffsetM, Config.MaxNormalOffsetM)};
                clamped = Pcmf::Add(clamped, Pcmf::Scale(normal, clampedNormal));
                const float length{Pcmf::Length(clamped)};
                if (length > Config.MaxOffsetM)
                {
                    clamped = Pcmf::Scale(clamped, Config.MaxOffsetM / length);
                }
                locked = Pcmf::Add(authoredTarget, clamped);
                correctionTarget =
                    Pcmf::Add(correctionTarget, Pcmf::Scale(Pcmf::Subtract(locked, freeAnkle), correctionWeight));
            }
            const Pcmf::Vector3 desiredAnkle{Pcmf::Add(authoredBase, correctionTarget)};
            const float authoredFootSpeed{Pcmf::Length(state.FootVelocity)};
            const float footSpeedLimit{std::max(Config.MaxFootSpeedMps, std::min(authoredFootSpeed * 1.25F, 8.0F))};
            const float maxStepPerTick{footSpeedLimit * delta};
            result.DesiredAnkle = desiredAnkle;
            result.SlewLimitMps = footSpeedLimit;
            if (state.HasTarget == 0U)
            {
                state.Correction = correctionTarget;
                state.HasCorrection = 1U;
                state.TargetAnkle = desiredAnkle;
            }
            else
            {
                if (state.HasCorrection == 0U)
                {
                    state.Correction = correctionTarget;
                    state.HasCorrection = 1U;
                }
                else
                {
                    const Pcmf::Vector3 offset{Pcmf::Subtract(correctionTarget, state.Correction)};
                    const float length{Pcmf::Length(offset)};
                    if ((maxStepPerTick > 0.0F) && (length > maxStepPerTick))
                    {
                        result.SlewLimited = 1U;
                        result.SlewExcessM = length - maxStepPerTick;
                        state.Correction = Pcmf::Add(state.Correction, Pcmf::Scale(offset, maxStepPerTick / length));
                    }
                    else
                    {
                        state.Correction = correctionTarget;
                    }
                }
                state.TargetAnkle = Pcmf::Add(authoredBase, state.Correction);
            }
            state.HasTarget = 1U;
            // Penetration is corrected in the drawn target itself, not blended in: the visible
            // boot must not stay inside a tread while the rate limiter walks toward it.
            {
                bool hasGuardPlane{false};
                Pcmf::Vector3 guardPoint{};
                Pcmf::Vector3 guardNormal{0.0F, 0.0F, 1.0F};
                if ((state.PlantWeight > 0.01F) && (state.HasFootPlane != 0U))
                {
                    hasGuardPlane = true;
                    guardPoint = state.FootPoint;
                    guardNormal = state.FootNormal;
                }
                else if (state.HasLandingPlane != 0U)
                {
                    hasGuardPlane = true;
                    guardPoint = state.LandingPoint;
                    guardNormal = state.LandingNormal;
                }
                if (hasGuardPlane)
                {
                    const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                    const Pcmf::Vector3 sole{Pcmf::Add(state.TargetAnkle, lowest)};
                    const float clearance{Pcmf::Dot(guardNormal, Pcmf::Subtract(sole, guardPoint))};
                    if (clearance < Config.Skin)
                    {
                        state.TargetAnkle =
                            Pcmf::Add(state.TargetAnkle, Pcmf::Scale(guardNormal, Config.Skin - clearance));
                    }
                }
            }
            Pcmf::Vector3 target{state.TargetAnkle};
            // Keep the target inside the leg's reach by sliding it horizontally, not by
            // letting the IK saturate: a saturated leg lifts the foot out of contact.
            {
                const Pcmf::Vector3& hip{world.Joints[chain.HipJoint].Translation};
                const float legLength{(LegLength[limb] > 1.0e-3F)
                                          ? LegLength[limb]
                                          : (Pcmf::Length(Pcmf::Subtract(world.Joints[chain.KneeJoint].Translation,
                                                                         world.Joints[chain.HipJoint].Translation)) +
                                             Pcmf::Length(Pcmf::Subtract(world.Joints[chain.AnkleJoint].Translation,
                                                                         world.Joints[chain.KneeJoint].Translation)))};
                const float reachLimit{legLength * Config.MaxReachScale * 0.995F};
                const float drop{target.Z - hip.Z};
                const float horizontalLimitSquared{(reachLimit * reachLimit) - (drop * drop)};
                const float offsetX{target.X - hip.X};
                const float offsetY{target.Y - hip.Y};
                const float horizontalSquared{(offsetX * offsetX) + (offsetY * offsetY)};
                if ((horizontalLimitSquared > 0.0F) && (horizontalSquared > horizontalLimitSquared))
                {
                    const float scale{std::sqrt(horizontalLimitSquared / horizontalSquared)};
                    target.X = hip.X + (offsetX * scale);
                    target.Y = hip.Y + (offsetY * scale);
                    if ((state.PlantWeight > 0.01F) && (state.HasFootPlane != 0U))
                    {
                        const Pcmf::Vector3 lowest{
                            LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                        const Pcmf::Vector3 sole{Pcmf::Add(target, lowest)};
                        const float clearance{Pcmf::Dot(state.FootNormal, Pcmf::Subtract(sole, state.FootPoint))};
                        if (clearance < Config.Skin)
                        {
                            target = Pcmf::Add(target, Pcmf::Scale(state.FootNormal, Config.Skin - clearance));
                        }
                    }
                }
            }
            const Pcmf::Vector3 currentHip{world.Joints[chain.HipJoint].Translation};
            // The pole is the authored knee's side of the leg, not the authored knee position.
            // A position includes the along-axis component; when the foot correction moves the
            // target sideways, projecting that position off the new hip-ankle line rotates the
            // knee plane with it. The side offset is the fact the knee plane needs.
            const Pcmf::Vector3 authoredReach{Pcmf::Subtract(world.Joints[chain.AnkleJoint].Translation, currentHip)};
            const float authoredReachLength{Pcmf::Length(authoredReach)};
            Pcmf::Vector3 pole{};
            if (authoredReachLength > 1.0e-5F)
            {
                const Pcmf::Vector3 authoredSide{
                    Reject(Pcmf::Subtract(world.Joints[chain.KneeJoint].Translation, currentHip),
                           Pcmf::Scale(authoredReach, 1.0F / authoredReachLength))};
                const float authoredLength{Pcmf::Length(authoredSide)};
                if (authoredLength > 1.0e-4F)
                {
                    const Pcmf::Vector3 authoredDir{Pcmf::Scale(authoredSide, 1.0F / authoredLength)};
                    if (state.HasPole == 0U)
                    {
                        state.PoleDir = authoredDir;
                        state.HasPole = 1U;
                    }
                    else
                    {
                        const float cosine{Clamp(Pcmf::Dot(state.PoleDir, authoredDir), -1.0F, 1.0F)};
                        if (cosine >= 0.0F)
                        {
                            const float angle{std::acos(cosine)};
                            const float maxAngle{Config.MaxKneePoleRateRadPerSec * delta};
                            const float alpha{((maxAngle > 0.0F) && (angle > maxAngle)) ? (maxAngle / angle) : 1.0F};
                            state.PoleDir = Pcmf::Normalize(
                                Pcmf::Add(Pcmf::Scale(state.PoleDir, 1.0F - alpha), Pcmf::Scale(authoredDir, alpha)));
                        }
                    }
                    pole = Pcmf::Scale(state.PoleDir, std::max(authoredLength, 1.0e-3F));
                }
            }
            const Pcmf::Vector3 drawnAnkle{
                (state.HasLastAnkleWorld != 0U) ? state.LastAnkleWorld : world.Joints[chain.AnkleJoint].Translation};
            // The budget protects a foot that is being re-placed: it keeps the knee from snapping
            // tens of degrees in one tick. A planted foot follows its anchor, which moves smoothly,
            // so the budget there only fights the anchor and drags the boot off its plane; a
            // near-straight stance leg turns a millimetre of ankle motion into a large flexion
            // change, and the clamp lifts the whole boot.
            if (state.PlantWeight < 0.5F)
            {
                LimitKneeFlexionStep(
                    currentHip,
                    drawnAnkle,
                    Pcmf::Length(Pcmf::Subtract(world.Joints[chain.KneeJoint].Translation, currentHip)),
                    Pcmf::Length(Pcmf::Subtract(world.Joints[chain.AnkleJoint].Translation,
                                                world.Joints[chain.KneeJoint].Translation)),
                    (state.HasLastFlexion != 0U) ? state.LastFlexionRad : 0.0F,
                    target);
            }
            // Penetration wins over the knee budget: a boot that is already inside a tread is
            // lifted in this tick instead of being walked out over several frames.
            {
                bool hasEscapePlane{false};
                Pcmf::Vector3 escapePoint{};
                Pcmf::Vector3 escapeNormal{0.0F, 0.0F, 1.0F};
                if ((state.PlantWeight > 0.5F) && (state.HasFootPlane != 0U))
                {
                    hasEscapePlane = true;
                    escapePoint = state.FootPoint;
                    escapeNormal = state.FootNormal;
                }
                else if (state.HasLandingPlane != 0U)
                {
                    hasEscapePlane = true;
                    escapePoint = state.LandingPoint;
                    escapeNormal = state.LandingNormal;
                }
                if (hasEscapePlane)
                {
                    const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, Config.SoleThickness[limb])};
                    const Pcmf::Vector3 sole{Pcmf::Add(target, lowest)};
                    const float clearance{Pcmf::Dot(escapeNormal, Pcmf::Subtract(sole, escapePoint))};
                    if (clearance < Config.Skin)
                    {
                        target = Pcmf::Add(target, Pcmf::Scale(escapeNormal, Config.Skin - clearance));
                    }
                }
            }
            // The correction slew above cannot see the reach/escape offset that is applied after
            // it. When a released lock is still in its stance, clamp the final IK target to the
            // previous target so a boot cannot jump sideways onto the stair edge in one tick.
            const bool finalStanceHold{(state.LockReleased != 0U) || (state.Straddled != 0U)};
            if ((state.HasTarget != 0U) && finalStanceHold && (state.PlantWeight > 0.5F))
            {
                const Pcmf::Vector3 offset{Pcmf::Subtract(target, state.TargetAnkle)};
                const float length{Pcmf::Length(offset)};
                if ((maxStepPerTick > 0.0F) && (length > maxStepPerTick))
                {
                    target = Pcmf::Add(state.TargetAnkle, Pcmf::Scale(offset, maxStepPerTick / length));
                    result.SlewLimited = 1U;
                    result.SlewExcessM = std::max(result.SlewExcessM, length - maxStepPerTick);
                }
            }
            // The authored clip can step the ankle faster than a leg can move at a contact seam.
            // Cap the final target itself, not only the anchor correction: the free target is
            // the authored swing, so a clip-frame step otherwise passes straight through to the
            // boot. The cap keeps the foot at a walkable speed and lets the next ticks catch up.
            if (hadTarget && (Config.MaxTargetSpeedMps > 0.0F) && (delta > 1.0e-6F))
            {
                const Pcmf::Vector3 step{Pcmf::Subtract(target, previousTarget)};
                const float length{Pcmf::Length(step)};
                const float maxStep{Config.MaxTargetSpeedMps * delta};
                if ((length > maxStep) && (maxStep > 0.0F))
                {
                    target = Pcmf::Add(previousTarget, Pcmf::Scale(step, maxStep / length));
                    result.SlewLimited = 1U;
                    result.SlewExcessM = std::max(result.SlewExcessM, length - maxStep);
                }
            }
            state.TargetAnkle = target;
            state.Correction = Pcmf::Subtract(target, authoredBase);
            float clampM{0.0F};
            // The side fallback is the previous knee offset, not the previous knee position. The
            // hip moves every tick, so subtracting it from a world knee would rotate the plane.
            const Pcmf::Vector3 sideLock{(state.HasKneeSide != 0U) ? state.KneeSide : Pcmf::Vector3{}};
            result.Pole = pole;
            result.SideLock = sideLock;
            if (!SolveLeg(InOutPose,
                          Skeleton,
                          chain,
                          world,
                          target,
                          state.TargetFoot,
                          pole,
                          sideLock,
                          forwardSide,
                          Config.MaxReachScale,
                          clampM))
            {
                if (state.HasLastSolve != 0U)
                {
                    InOutPose.Joints[chain.HipJoint].Rotation = state.LastHip;
                    InOutPose.Joints[chain.KneeJoint].Rotation = state.LastKnee;
                    InOutPose.Joints[chain.AnkleJoint].Rotation = state.LastAnkle;
                }
                state.PlantWeight =
                    Clamp(state.PlantWeight * (1.0F - ExpAlpha(Config.ReachFadeRate, delta)), 0.0F, 1.0F);
                state.SuctionLatched = 0U;
                state.LockWeight = 0.0F;
                state.LockTarget = 0.0F;
                result.Anchored = 0U;
                result.Contact = 0U;
                result.Swing = 1U;
                result.Blend = state.PlantWeight;
                result.LockWeight = 0.0F;
                result.Suction = 0U;
                result.TargetAnkle = state.TargetAnkle;
                result.PredictWeight = state.PredictWeight;
                result.StanceWeight = state.StanceWeight;
                result.AuthoredSole = authoredSole;
                continue;
            }
            state.LastHip = InOutPose.Joints[chain.HipJoint].Rotation;
            state.LastKnee = InOutPose.Joints[chain.KneeJoint].Rotation;
            state.LastAnkle = InOutPose.Joints[chain.AnkleJoint].Rotation;
            state.HasLastSolve = 1U;
            if (clampM > Config.MaxReachClampM)
            {
                // An unreachable plant must give up smoothly instead of pulling the leg apart.
                state.PlantWeight =
                    Clamp(state.PlantWeight * (1.0F - ExpAlpha(Config.ReachFadeRate, delta)), 0.0F, 1.0F);
            }
            result.Clamped = (clampM > 0.010F) ? 1U : 0U;
            result.Anchored = ((state.LockWeight > 0.5F) && (state.Decision.CanAnchor != 0U)) ? 1U : 0U;
            result.Swing = (result.Anchored != 0U) ? 0U : 1U;
            result.Blend = state.PlantWeight;
            result.LockWeight = state.LockWeight;
            result.Suction = state.SuctionLatched;
            result.Straddled = state.Straddled;
            result.LockReleaseReason = state.LockReleaseReason;
            result.TargetAnkle = target;
            result.PredictWeight = state.PredictWeight;
            result.StanceWeight = state.StanceWeight;
            result.AuthoredSole = authoredSole;
        }

        // ===== 4. Last-resort guard: no drawn boot ends a tick inside a probed surface. =====
        // The target-side guards run before the IK and the knee budget, so a boot can still end
        // up a few centimetres into a surface when the two disagree. Contact is the strict
        // contract here: the corrected foot is re-solved from the drawn pose, without the knee
        // blend, and the target is re-anchored to what was drawn.
        Pcmf::WorldPose finalWorld{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, finalWorld);
        bool correctedFoot{false};
        if (InHasContactSchedule != 0U)
        {
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if (LimbValid[limb] == 0U)
                {
                    continue;
                }
                LimbState& state{Limbs[limb]};
                const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
                const std::uint32_t ankleJoint{chain.AnkleJoint};
                if ((ankleJoint >= finalWorld.JointCount) || (chain.HipJoint >= finalWorld.JointCount) ||
                    (chain.KneeJoint >= finalWorld.JointCount))
                {
                    continue;
                }
                const Pcmf::Transform& ankle{finalWorld.Joints[ankleJoint]};
                const Pcmf::Vector3 sole{
                    Pcmf::Add(ankle.Translation, LowestSoleOffset(chain, ankle.Rotation, Config.SoleThickness[limb]))};
                // The support plane is the foot's own contact frame, so it is the surface the
                // boot must clear. The probe hits are evidence, not clearance references: a probe
                // sphere that grazes the nosing of the next tread reports a corner eighteen
                // centimetres up, and lifting the boot onto it reads as the foot popping a step.
                if (state.HasFootPlane == 0U)
                {
                    continue;
                }
                const float clearance{Pcmf::Dot(state.FootNormal, Pcmf::Subtract(sole, state.FootPoint))};
                if (!(clearance < Config.Skin))
                {
                    continue;
                }
                const Pcmf::Vector3 corrected{
                    Pcmf::Add(ankle.Translation, Pcmf::Scale(state.FootNormal, Config.Skin - clearance))};
                const Pcmf::Vector3 guardHip{finalWorld.Joints[chain.HipJoint].Translation};
                const Pcmf::Vector3 guardReach{
                    Pcmf::Subtract(finalWorld.Joints[chain.AnkleJoint].Translation, guardHip)};
                const float guardReachLength{Pcmf::Length(guardReach)};
                const Pcmf::Vector3 pole{
                    (guardReachLength > 1.0e-5F)
                        ? Reject(Pcmf::Subtract(finalWorld.Joints[chain.KneeJoint].Translation, guardHip),
                                 Pcmf::Scale(guardReach, 1.0F / guardReachLength))
                        : Pcmf::Vector3{}};
                const Pcmf::Vector3 sideLock{(state.HasKneeSide != 0U) ? state.KneeSide : pole};
                float clampM{0.0F};
                if (SolveLeg(InOutPose,
                             Skeleton,
                             chain,
                             finalWorld,
                             corrected,
                             ankle.Rotation,
                             pole,
                             sideLock,
                             forwardSide,
                             Config.MaxReachScale,
                             clampM))
                {
                    state.TargetAnkle = corrected;
                    state.TargetFoot = ankle.Rotation;
                    correctedFoot = true;
                }
            }
        }
        if (correctedFoot)
        {
            Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, finalWorld);
        }
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            ContactLimbResult& result{OutResult.Limbs[limb]};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            result.Blend = state.PlantWeight;
            result.LockWeight = state.LockWeight;
            result.Suction = state.SuctionLatched;
            result.StanceReach = stand;
            result.Anchored = ((state.LockWeight > 0.5F) && (state.Decision.CanAnchor != 0U)) ? 1U : 0U;
            result.Swing = (result.Anchored != 0U) ? 0U : 1U;
            result.PredictWeight = state.PredictWeight;
            result.StanceWeight = state.StanceWeight;
            result.Foot = state.TargetFoot;
            result.TargetAnkle = state.TargetAnkle;
            if (state.HasAnchor != 0U)
            {
                result.Anchor = state.Anchor;
            }
            if (ankleJoint < finalWorld.JointCount)
            {
                const Pcmf::Transform& ankle{finalWorld.Joints[ankleJoint]};
                result.Ankle = ankle.Translation;
                result.FootDraw = ankle.Rotation;
                state.LastFootDraw = ankle.Rotation;
                state.HasLastFootDraw = 1U;
                result.Sole =
                    Pcmf::Add(ankle.Translation, LowestSoleOffset(chain, ankle.Rotation, Config.SoleThickness[limb]));
                state.LastAnkleWorld = ankle.Translation;
                state.HasLastAnkleWorld = 1U;
                state.LastSole = result.Sole;
                state.HasLastSole = 1U;
                result.SoleOffset = Pcmf::Subtract(result.Sole, ankle.Translation);
                Pcmf::Vector3 diagnosticNormal{0.0F, 0.0F, 1.0F};
                if (state.HasFootPlane != 0U)
                {
                    diagnosticNormal = state.FootNormal;
                }
                else if (state.HasLandingPlane != 0U)
                {
                    diagnosticNormal = state.LandingNormal;
                }
                if (state.HasAnchor != 0U)
                {
                    const Pcmf::Vector3 slip{Pcmf::Subtract(result.Sole, state.Anchor)};
                    result.AnchorSlipM = Pcmf::Length(slip);
                    result.AnchorSlipNormal = Pcmf::Dot(slip, diagnosticNormal);
                    result.AnchorSlipTangent =
                        Pcmf::Length(Pcmf::Subtract(slip, Pcmf::Scale(diagnosticNormal, result.AnchorSlipNormal)));
                }
                const Pcmf::Vector3 footUp{Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.0F, 0.0F, 1.0F})};
                result.FootPitch = std::acos(Clamp(Pcmf::Dot(footUp, diagnosticNormal), -1.0F, 1.0F));
                if ((chain.KneeJoint < finalWorld.JointCount) && (chain.HipJoint < finalWorld.JointCount))
                {
                    const Pcmf::Vector3 drawnHip{finalWorld.Joints[chain.HipJoint].Translation};
                    const Pcmf::Vector3 drawnKnee{finalWorld.Joints[chain.KneeJoint].Translation};
                    const Pcmf::Vector3 drawnReach{Pcmf::Subtract(ankle.Translation, drawnHip)};
                    const float drawnReachLength{Pcmf::Length(drawnReach)};
                    Pcmf::Vector3 drawnSide{};
                    float drawnSideLength{0.0F};
                    if (drawnReachLength > 1.0e-5F)
                    {
                        const Pcmf::Vector3 drawnAxis{Pcmf::Scale(drawnReach, 1.0F / drawnReachLength)};
                        drawnSide = Reject(Pcmf::Subtract(drawnKnee, drawnHip), drawnAxis);
                        drawnSideLength = Pcmf::Length(drawnSide);
                        // Keep the offset, not the position: the next tick projects this offset
                        // off its own hip-ankle line, so a moving hip cannot rotate the knee plane.
                        if (drawnSideLength > 0.005F)
                        {
                            state.KneeSide = drawnSide;
                            state.HasKneeSide = 1U;
                        }
                    }
                    if ((drawnSideLength > 0.005F) && (chain.KneeJoint < authored.JointCount) &&
                        (chain.HipJoint < authored.JointCount) && (chain.AnkleJoint < authored.JointCount))
                    {
                        const Pcmf::Vector3 authoredHip{authored.Joints[chain.HipJoint].Translation};
                        const Pcmf::Vector3 authoredReach{
                            Pcmf::Subtract(authored.Joints[chain.AnkleJoint].Translation, authoredHip)};
                        const float authoredReachLength{Pcmf::Length(authoredReach)};
                        if (authoredReachLength > 1.0e-5F)
                        {
                            const Pcmf::Vector3 authoredAxis{Pcmf::Scale(authoredReach, 1.0F / authoredReachLength)};
                            const Pcmf::Vector3 authoredSide{
                                Reject(Pcmf::Subtract(authored.Joints[chain.KneeJoint].Translation, authoredHip),
                                       authoredAxis)};
                            const float authoredSideLength{Pcmf::Length(authoredSide)};
                            // A straight authored knee has no side to compare against. Requiring
                            // two centimetres keeps the report a pose fact instead of noise.
                            if (authoredSideLength > 0.020F)
                            {
                                const float cosine{
                                    Clamp(Pcmf::Dot(Pcmf::Scale(drawnSide, 1.0F / drawnSideLength),
                                                    Pcmf::Scale(authoredSide, 1.0F / authoredSideLength)),
                                          -1.0F,
                                          1.0F)};
                                result.KneeSideError = std::acos(cosine);
                                result.KneeSwapped = (cosine < 0.0F) ? 1U : 0U;
                            }
                        }
                    }
                    result.KneeAboveHip =
                        ((ankle.Translation.Z < (drawnHip.Z - 0.02F)) && (drawnKnee.Z > (drawnHip.Z + 0.01F))) ? 1U
                                                                                                               : 0U;
                    state.LastFlexionRad = FlexionForReach(Pcmf::Length(Pcmf::Subtract(ankle.Translation, drawnHip)),
                                                           Pcmf::Length(Pcmf::Subtract(drawnKnee, drawnHip)),
                                                           Pcmf::Length(Pcmf::Subtract(ankle.Translation, drawnKnee)));
                    state.HasLastFlexion = 1U;
                }
            }
            // Report the clearance of the drawn sole against the surface it belongs to. The
            // support plane is the boot's own contact frame, so this is the floating distance the
            // acceptance audit gates on, whether or not the schedule opened the plant yet.
            if (state.HasFootPlane != 0U)
            {
                result.Gap = Pcmf::Dot(state.FootNormal, Pcmf::Subtract(result.Sole, state.FootPoint)) - Config.Skin;
            }
            else if (state.HasLandingPlane != 0U)
            {
                result.Gap =
                    Pcmf::Dot(state.LandingNormal, Pcmf::Subtract(result.Sole, state.LandingPoint)) - Config.Skin;
            }
            else
            {
                result.Gap = 0.0F;
            }
            if (state.HasFootPlane != 0U)
            {
                result.AuthoredClearance =
                    Pcmf::Dot(state.FootNormal, Pcmf::Subtract(result.AuthoredSole, state.FootPoint)) - Config.Skin;
            }
            else if (state.HasLandingPlane != 0U)
            {
                result.AuthoredClearance =
                    Pcmf::Dot(state.LandingNormal, Pcmf::Subtract(result.AuthoredSole, state.LandingPoint)) -
                    Config.Skin;
            }
            else
            {
                result.AuthoredClearance = 0.0F;
            }
            // The strict no-penetration metric: the smallest clearance of the boot's own contact
            // probes to the surfaces they rest on. It is measured per probe, not from the lowest
            // sole point to every nearby surface: a probe at the toe and the lowest sole point at
            // the heel are two different facts, and on a pitched boot the second reading invents a
            // penetration of a whole foot length.
            float worstClearance{1.0e30F};
            bool foundProbeSurface{false};
            const GroundLimbContact& reportContact{InGround.Limbs[limb]};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const GroundProbeSample& sample{reportContact.Probes[probe]};
                if ((sample.Hit == 0U) || (sample.Walkable == 0U) || (sample.Contact == 0U))
                {
                    continue;
                }
                const float clearance{sample.Gap - Config.Skin};
                worstClearance = foundProbeSurface ? std::min(worstClearance, clearance) : clearance;
                foundProbeSurface = true;
            }
            result.ProbeClearance = foundProbeSurface ? worstClearance : 0.0F;
        }
    }

    bool ContactGrounding::SolveVisualLeg(Pcmf::Pose& InOutPose,
                                          const Pcmf::Skeleton& InSkeleton,
                                          std::uint32_t InLimb,
                                          const Pcmf::WorldPose& InWorld,
                                          const Pcmf::Vector3& InTargetAnkle,
                                          const Pcmf::Quaternion& InTargetFoot,
                                          const Pcmf::Vector3& InPole,
                                          const Pcmf::Vector3& InSideLock,
                                          const Pcmf::Vector3& InFallbackSide,
                                          float InMaxReachScale,
                                          float& OutClampM) noexcept
    {
        OutClampM = 0.0F;
        if ((InLimb >= InSkeleton.LimbCount) || (InLimb >= GroundProbeLimbCount))
        {
            return false;
        }
        const Pcmf::LimbChain& chain{InSkeleton.Limbs[InLimb]};
        if ((chain.HipJoint >= InWorld.JointCount) || (chain.KneeJoint >= InWorld.JointCount) ||
            (chain.AnkleJoint >= InWorld.JointCount))
        {
            return false;
        }
        Pcmf::Vector3 pole{InPole};
        if (Pcmf::Length(pole) < 1.0e-5F)
        {
            const Pcmf::Transform& hip{InWorld.Joints[chain.HipJoint]};
            const Pcmf::Vector3 reach{Pcmf::Subtract(InWorld.Joints[chain.AnkleJoint].Translation, hip.Translation)};
            const float reachLength{Pcmf::Length(reach)};
            if (reachLength > 1.0e-5F)
            {
                pole = Reject(Pcmf::Subtract(InWorld.Joints[chain.KneeJoint].Translation, hip.Translation),
                              Pcmf::Scale(reach, 1.0F / reachLength));
            }
        }
        Pcmf::Vector3 sideLock{InSideLock};
        if (Pcmf::Length(sideLock) < 1.0e-5F)
        {
            sideLock = pole;
        }
        return SolveLeg(InOutPose,
                        InSkeleton,
                        chain,
                        InWorld,
                        InTargetAnkle,
                        InTargetFoot,
                        pole,
                        sideLock,
                        InFallbackSide,
                        InMaxReachScale,
                        OutClampM);
    }

    void ContactGrounding::UpdateStairs(Pcmf::Pose& InOutPose,
                                        const Pcmf::Vector3& InBodyPosition,
                                        float InBodyYaw,
                                        const GroundContactSample& InGround,
                                        std::uint32_t InLoadedMask,
                                        float InDeltaSeconds,
                                        float InBodyHeightOverride,
                                        ContactGroundingResult& OutResult,
                                        const ContactLimbData* InData,
                                        const Host::Geometry::ReferenceWorld* InWorld,
                                        const Pcmf::Vector3& InBodyVelocity) noexcept
    {
        OutResult = ContactGroundingResult{};
        OutResult.BodyZ = InBodyPosition.Z;
        OutResult.SupportZ = InBodyPosition.Z;
        const float delta{std::max(0.0F, InDeltaSeconds)};
        if ((Initialized == 0U) || (InOutPose.JointCount == 0U))
        {
            return;
        }

        Pcmf::WorldPose authored{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, InBodyPosition, InBodyYaw, authored);
        if (authored.JointCount == 0U)
        {
            return;
        }

        const std::uint32_t limbCount{std::min<std::uint32_t>(Skeleton.LimbCount, GroundProbeLimbCount)};
        const float stanceReachScale{Clamp(Config.StairStanceReachScale, 0.80F, 1.0F)};
        float stand{(Config.StandHeight > 0.0F) ? Config.StandHeight : CalibratedStand};
        if (InData != nullptr)
        {
            for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
            {
                if ((InData[limb].HasSchedule != 0U) && (InData[limb].StanceReachM > 0.0F))
                {
                    stand = std::max(stand, InData[limb].StanceReachM * stanceReachScale);
                }
            }
        }
        // The stair axis is world X. A lateral or stationary stance must not force a step: the
        // reference velocity is the intent, so its X component selects forward/back, and a
        // near-zero X leaves the current tread alone.
        constexpr float AxisThresholdMps{0.05F};
        constexpr float AxisAlignedRatio{1.25F};
        const float velocityMagnitude{
            std::sqrt((InBodyVelocity.X * InBodyVelocity.X) + (InBodyVelocity.Y * InBodyVelocity.Y))};
        const float axisSpeed{std::fabs(InBodyVelocity.X)};
        const float lateralSpeed{std::fabs(InBodyVelocity.Y)};
        // The discrete tread plan is an axis-aligned traversal. A diagonal walk (for example
        // Walk_Bwd_L_Loop) has a lateral component comparable to the stair axis; forcing one
        // tread per step then places the two boots on incompatible treads, crouches the body to
        // keep the trailing boot reachable, and folds the free knee. Treat it as a lateral
        // stance: the macro plane owns the height and the authored pose owns the feet.
        const bool axisAligned{(axisSpeed > AxisThresholdMps) && (axisSpeed > (AxisAlignedRatio * lateralSpeed))};
        if (axisAligned)
        {
            StepDirection = (InBodyVelocity.X > 0.0F) ? 1 : -1;
        }
        else if (velocityMagnitude > 1.0e-4F)
        {
            StepDirection = 0;
        }
        else if (HasLastPlanBody != 0U)
        {
            const float travelX{InBodyPosition.X - LastPlanBody.X};
            const float travelY{InBodyPosition.Y - LastPlanBody.Y};
            if ((std::fabs(travelX) > AxisThresholdMps) &&
                (std::fabs(travelX) > (AxisAlignedRatio * std::fabs(travelY))))
            {
                StepDirection = (travelX > 0.0F) ? 1 : -1;
            }
            else
            {
                StepDirection = 0;
            }
        }
        else
        {
            StepDirection = 0;
        }
        LastPlanBody = InBodyPosition;
        HasLastPlanBody = 1U;
        OutResult.StepDirection = StepDirection;
        // A diagonal gait is not an axis-aligned stair traversal. Keep the macro body plane
        // and the probe planes, but do not invent a discrete tread foothold: the authored
        // feet are already on two different treads, and a one-tread plan folds the swing leg.
        const bool diagonalStairStance{(StepDirection == 0) && (axisSpeed > AxisThresholdMps) &&
                                       (lateralSpeed > AxisThresholdMps)};
        // A discrete tread is a useful foothold only while the gait's step lands within one
        // tread. A fast gait crosses several treads per step; snapping its front boot to a single
        // tread centre folds the knee because the body has already passed the tread. Treat the
        // staircase as its macro nosing plane for foot placement in that regime, and leave the
        // discrete treads to the slow walk where the snap is exact.
        const bool stairReference{(UseReferencePlane != 0U) && (std::fabs(ReferenceNormal.Z) > 1.0e-4F)};
        const float groundSpeed{
            std::sqrt((InBodyVelocity.X * InBodyVelocity.X) + (InBodyVelocity.Y * InBodyVelocity.Y))};
        const float treadRate{groundSpeed / std::max(Config.TreadPitchM, 1.0e-3F)};
        const bool macroFoot{stairReference && (treadRate > 4.0F)};
        // The landing lookahead is a time constant tuned for a walk. At 5.9 m/s it covers
        // 0.9 m and starts pulling the boot toward the foothold while it is still swinging,
        // which is the front-leg compression. Scale the anticipation by the gait speed so its
        // distance stays near the walk's 0.15 m.
        const float landingTimeScale{Clamp(1.0F / std::max(1.0F, groundSpeed), 0.20F, 1.0F)};

        struct LimbEval
        {
            float Stance{0.0F};
            float ToStance{1.0e3F};
            float Contact{0.0F};
            float Plant{0.0F};
            float Pre{0.0F};
            float Lock{0.0F};
            float LandingGap{0.0F};
            Pcmf::Vector3 AuthoredSole{};
            Pcmf::Vector3 SupportPoint{};
            Pcmf::Vector3 SupportNormal{0.0F, 0.0F, 1.0F};
            Pcmf::Vector3 FootPoint{};
            Pcmf::Vector3 FootNormal{0.0F, 0.0F, 1.0F};
            Pcmf::Vector3 LandingPoint{};
            Pcmf::Vector3 LandingNormal{0.0F, 0.0F, 1.0F};
            Pcmf::Vector3 FreeAnkle{};
            Pcmf::Vector3 TargetAnkle{};
            Pcmf::Quaternion TargetFoot{};
            std::uint8_t HasPlane{0U};
            std::uint8_t HasLanding{0U};
            std::uint8_t SupportProbes{0U};
            std::uint8_t ContactProbes{0U};
            std::int8_t Strongest{-1};
        };
        LimbEval eval[GroundProbeLimbCount]{};

        // ===== 1. Continuous evidence: clip curve x probe contact x plane hypotheses. ===== H2
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            if (ankleJoint >= authored.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& ankle{authored.Joints[ankleJoint]};
            const float thickness{std::max(0.0F, Config.SoleThickness[limb])};
            const Pcmf::Vector3 soleLocal{LowestSoleOffset(chain, ankle.Rotation, thickness)};
            const Pcmf::Vector3 authoredSole{Pcmf::Add(ankle.Translation, soleLocal)};
            eval[limb].AuthoredSole = authoredSole;
            // The stair plan anticipates the next tread from the authored swing motion, so it
            // needs the same authored sole velocity the continuous path uses. Without this the
            // plan is the boot's current tread instead of the tread it is heading for, and a
            // backward step-down plans a tread above the boot.
            if ((state.HasPrevAuthoredSole != 0U) && (delta > 1.0e-6F))
            {
                Pcmf::Vector3 authoredVelocity{
                    Pcmf::Scale(Pcmf::Subtract(authoredSole, state.PrevAuthoredSole), 1.0F / delta)};
                authoredVelocity.X = Clamp(authoredVelocity.X, -6.0F, 6.0F);
                authoredVelocity.Y = Clamp(authoredVelocity.Y, -6.0F, 6.0F);
                authoredVelocity.Z = Clamp(authoredVelocity.Z, -6.0F, 6.0F);
                state.FootVelocity = Lerp(state.FootVelocity, authoredVelocity, ExpAlpha(24.0F, delta));
            }
            else
            {
                state.FootVelocity = Pcmf::Vector3{};
            }
            state.PrevAuthoredSole = authoredSole;
            state.HasPrevAuthoredSole = 1U;
            Pcmf::Vector3 soleCentreLocal{};
            float soleHalfSpanX{0.0F};
            std::uint32_t solePointCount{0U};
            for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
            {
                if (IsSolePointValid(chain.SolePoints[point]))
                {
                    soleCentreLocal = Pcmf::Add(soleCentreLocal, chain.SolePoints[point]);
                    ++solePointCount;
                }
            }
            Pcmf::Vector3 soleCentre{ankle.Translation};
            if (solePointCount > 0U)
            {
                soleCentreLocal = Pcmf::Scale(soleCentreLocal, 1.0F / static_cast<float>(solePointCount));
                const Pcmf::Vector3 centred{Pcmf::Rotate(ankle.Rotation, soleCentreLocal)};
                soleCentre = Pcmf::Add(ankle.Translation, centred);
                for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
                {
                    if (!IsSolePointValid(chain.SolePoints[point]))
                    {
                        continue;
                    }
                    const Pcmf::Vector3 offset{
                        Pcmf::Subtract(Pcmf::Rotate(ankle.Rotation, chain.SolePoints[point]), centred)};
                    soleHalfSpanX = std::max(soleHalfSpanX, std::fabs(offset.X));
                }
            }

            float stance{0.0F};
            float toStance{1.0e3F};
            if ((InData != nullptr) && (InData[limb].HasSchedule != 0U))
            {
                stance = Clamp(InData[limb].StanceWeight, 0.0F, 1.0F);
                toStance = std::max(0.0F, InData[limb].SecondsToStance);
            }
            else
            {
                stance = ((InLoadedMask & (1U << limb)) != 0U) ? 1.0F : 0.0F;
                toStance = (stance > 0.5F) ? 0.0F : 1.0e3F;
            }
            eval[limb].Stance = stance;
            eval[limb].ToStance = toStance;

            const GroundLimbContact& contact{InGround.Limbs[limb]};
            float contactWeight{0.0F};
            std::int32_t strongest{-1};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const GroundProbeSample& sample{contact.Probes[probe]};
                if ((sample.Hit == 0U) || (sample.Walkable == 0U) || (sample.Gap < -Config.MaxPenetrationM))
                {
                    continue;
                }
                const float weight{1.0F - SmoothStep(Config.ContactFullGapM, Config.ContactZeroGapM, sample.Gap)};
                if (weight > contactWeight)
                {
                    contactWeight = weight;
                    strongest = static_cast<std::int32_t>(probe);
                }
            }
            eval[limb].Contact = Clamp(contactWeight, 0.0F, 1.0F);
            eval[limb].Strongest = static_cast<std::uint8_t>(std::max<std::int32_t>(strongest, -1));

            struct Candidate
            {
                Pcmf::Vector3 Point{};
                Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};
                float Weight{0.0F};
            };
            Candidate support[8]{};
            std::uint32_t supportCount{0U};
            Candidate landing[4]{};
            std::uint32_t landingCount{0U};
            const auto addCandidate = [](Candidate* InOut,
                                         std::uint32_t& InOutCount,
                                         std::uint32_t InCapacity,
                                         const Pcmf::Vector3& InPoint,
                                         const Pcmf::Vector3& InNormal,
                                         float InWeight) noexcept
            {
                if ((InWeight <= 1.0e-4F) || (InOutCount >= InCapacity) || !IsWalkableNormal(InNormal, 0.707107F))
                {
                    return;
                }
                InOut[InOutCount] = Candidate{InPoint, InNormal, InWeight};
                ++InOutCount;
            };
            for (std::uint32_t plane{0U}; (plane < contact.PlaneCount) && (plane < GroundProbeCount); ++plane)
            {
                if ((contact.PlaneSize[plane] == 0U) ||
                    !IsWalkableNormal(contact.PlaneNormal[plane], Config.WalkableCos))
                {
                    continue;
                }
                addCandidate(support,
                             supportCount,
                             8U,
                             contact.PlaneCentre[plane],
                             contact.PlaneNormal[plane],
                             static_cast<float>(contact.PlaneSize[plane]) * eval[limb].Contact);
            }
            if ((contact.BootHit != 0U) && IsWalkableNormal(contact.BootNormal, Config.WalkableCos))
            {
                const float clearance{std::max(0.0F, contact.BootGap)};
                addCandidate(support,
                             supportCount,
                             8U,
                             contact.BootPoint,
                             contact.BootNormal,
                             eval[limb].Contact * (1.0F - SmoothStep(0.0F, 0.20F, clearance)));
            }
            if ((contact.SupportHit != 0U) && IsWalkableNormal(contact.SupportNormal, Config.WalkableCos))
            {
                const float clearance{std::max(
                    0.0F, Pcmf::Dot(contact.SupportNormal, Pcmf::Subtract(authoredSole, contact.SupportPoint)))};
                addCandidate(support,
                             supportCount,
                             8U,
                             contact.SupportPoint,
                             contact.SupportNormal,
                             eval[limb].Contact * (1.0F - SmoothStep(0.0F, 0.20F, clearance)));
            }
            if ((contact.LeadingHit != 0U) && IsWalkableNormal(contact.LeadingNormal, Config.WalkableCos))
            {
                const float clearance{std::max(
                    0.0F, Pcmf::Dot(contact.LeadingNormal, Pcmf::Subtract(authoredSole, contact.LeadingPoint)))};
                addCandidate(landing,
                             landingCount,
                             4U,
                             contact.LeadingPoint,
                             contact.LeadingNormal,
                             (1.0F - stance) * (1.0F - SmoothStep(0.0F, 0.20F, clearance)));
            }
            if (supportCount == 0U)
            {
                if ((contact.PlaneCount > 0U) && (contact.PlaneSize[0] > 0U))
                {
                    addCandidate(support,
                                 supportCount,
                                 8U,
                                 contact.PlaneCentre[0],
                                 contact.PlaneNormal[0],
                                 std::max(0.25F, eval[limb].Contact));
                }
                else if ((contact.SupportHit != 0U) && IsWalkableNormal(contact.SupportNormal, Config.WalkableCos))
                {
                    addCandidate(support, supportCount, 8U, contact.SupportPoint, contact.SupportNormal, 0.25F);
                }
            }
            Pcmf::Vector3 pointSum{};
            Pcmf::Vector3 normalSum{};
            float weightSum{0.0F};
            for (std::uint32_t index{0U}; index < supportCount; ++index)
            {
                pointSum = Pcmf::Add(pointSum, Pcmf::Scale(support[index].Point, support[index].Weight));
                normalSum = Pcmf::Add(normalSum, Pcmf::Scale(support[index].Normal, support[index].Weight));
                weightSum += support[index].Weight;
            }
            if ((weightSum > 1.0e-4F) && (Pcmf::Length(normalSum) > 1.0e-5F))
            {
                eval[limb].SupportPoint = Pcmf::Scale(pointSum, 1.0F / weightSum);
                eval[limb].SupportNormal = Pcmf::Normalize(normalSum);
                eval[limb].FootPoint = eval[limb].SupportPoint;
                eval[limb].FootNormal = eval[limb].SupportNormal;
                eval[limb].HasPlane = 1U;
            }
            if (landingCount > 0U)
            {
                Pcmf::Vector3 landingPointSum{};
                Pcmf::Vector3 landingNormalSum{};
                float landingWeightSum{0.0F};
                for (std::uint32_t index{0U}; index < landingCount; ++index)
                {
                    landingPointSum =
                        Pcmf::Add(landingPointSum, Pcmf::Scale(landing[index].Point, landing[index].Weight));
                    landingNormalSum =
                        Pcmf::Add(landingNormalSum, Pcmf::Scale(landing[index].Normal, landing[index].Weight));
                    landingWeightSum += landing[index].Weight;
                }
                if ((landingWeightSum > 1.0e-4F) && (Pcmf::Length(landingNormalSum) > 1.0e-5F))
                {
                    eval[limb].LandingPoint = Pcmf::Scale(landingPointSum, 1.0F / landingWeightSum);
                    eval[limb].LandingNormal = Pcmf::Normalize(landingNormalSum);
                    eval[limb].HasLanding = 1U;
                }
            }
            if (eval[limb].HasLanding == 0U)
            {
                eval[limb].LandingPoint = eval[limb].FootPoint;
                eval[limb].LandingNormal = eval[limb].FootNormal;
                eval[limb].HasLanding = eval[limb].HasPlane;
            }
            // A fast stair gait crosses several treads per swing. The probe landing plane then
            // jumps between the tread under the toe and the next nosing, and the landing gap
            // oscillates with the tread it happens to see; the pre-weight follows that jump and
            // the free leg shakes. The macro nosing plane is the same continuous reference the
            // body and the foothold already use, so the swing descent reads one plane for the
            // whole step.
            if ((macroFoot != 0U) && (UseReferencePlane != 0U) && (std::fabs(ReferenceNormal.Z) > 1.0e-4F))
            {
                const float macroLandingZ{
                    (ReferenceOffset - (ReferenceNormal.X * authoredSole.X) - (ReferenceNormal.Y * authoredSole.Y)) /
                    ReferenceNormal.Z};
                eval[limb].LandingPoint = Pcmf::Vector3{authoredSole.X, authoredSole.Y, macroLandingZ};
                eval[limb].LandingNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                eval[limb].HasLanding = 1U;
            }
            if (eval[limb].HasLanding != 0U)
            {
                eval[limb].LandingGap =
                    Pcmf::Dot(eval[limb].LandingNormal, Pcmf::Subtract(authoredSole, eval[limb].LandingPoint)) -
                    Config.Skin;
                // The probe tread under a fast swing flips at every nosing. Filter the height
                // signal so the approach weight does not chase those flips frame by frame.
                state.LandingGapFiltered += (eval[limb].LandingGap - state.LandingGapFiltered) * ExpAlpha(8.0F, delta);
            }
            // The clip contact program owns support timing; the probe contact weight owns the
            // anchor and the pose correction. A scheduled stance that is still descending must
            // keep the body supported, or the foot can never reach its plane.
            const float plantTarget{Clamp(stance, 0.0F, 1.0F)};
            state.PlantWeight = plantTarget;
            eval[limb].Plant = plantTarget;
            // The descent to a lower tread is data: the authored sole is a riser above its
            // landing, so the approach starts earlier by the time needed to lose that gap. The
            // height itself is also a signal: a boot already near its surface descends to it
            // during the swing, not after the clip's stance opens. Without the height ramp the
            // foot keeps the flat-ground swing height, the stance window opens in the air, and
            // the correction has to add a visible post-stance hover.
            // The pelvis, not the foot, is the slow channel on a stair descent: a plan that
            // starts 0.15 s before the stance cannot lose a full riser when the body height is
            // limited to MaxHeightRateMps. Lead by the body's own descent time plus a small margin.
            const float gapLead{std::min(
                0.35F, (std::max(0.0F, eval[limb].LandingGap) / std::max(0.5F, Config.MaxHeightRateMps)) + 0.03F)};
            const float approachLead{std::max(Config.LandingLookaheadSeconds * landingTimeScale,
                                              (Config.LandingFullSeconds * landingTimeScale) + gapLead)};
            const float timeRamp{1.0F -
                                 SmoothStep(Config.LandingFullSeconds * landingTimeScale, approachLead, toStance)};
            const float rampGap{macroFoot ? state.LandingGapFiltered : eval[limb].LandingGap};
            const float heightRamp{1.0F - SmoothStep(Config.LandingNearM, Config.LandingFarM, std::max(0.0F, rampGap))};
            // A fast stair swing crosses a tread every few ticks. The clip-clock ramp then fights
            // the authored lift: it pulls the boot toward the macro landing plane while the clip
            // is still raising it, and the pre-weight oscillates every frame. On the macro path
            // the height gap owns the approach; the slow walk keeps the time ramp so a tread can
            // still be caught when the clip clock is the only signal.
            // A fast swing must stay free for most of its arc; the landing approach belongs to
            // the last third of a second before the stance. Without this time gate the height
            // ramp can engage while the clip is still lifting the boot, and the pre-weight
            // oscillates between "plant" and "lift" every few frames.
            // The macro swing uses one monotonic time ramp for the last third of a second.
            // toStance itself is sampled from the clip contact schedule and can step back a
            // frame when the schedule window flips; latching its smallest value in this swing
            // makes the ramp non-decreasing, so the pre-weight cannot buzz between plant and
            // lift while the boot is still descending.
            if (eval[limb].Stance > 0.5F)
            {
                state.ToStanceLatch = 1.0e9F;
            }
            else
            {
                state.ToStanceLatch = std::min(state.ToStanceLatch, std::max(0.0F, toStance));
            }
            const float macroRamp{1.0F - SmoothStep(0.02F, 0.30F, (macroFoot ? state.ToStanceLatch : toStance))};
            // In a running flight phase neither foot is loaded. The landing correction has
            // nothing to stand on and no support to hand the body to; letting it pull the free
            // boot toward the macro plane is what makes the swing leg buzz in mid-air. Hold the
            // authored swing until a foot enters its preload/stance, then arm the approach.
            const bool flightPhase{(macroFoot != 0U) && (eval[0].Contact <= 0.05F) && (eval[1].Contact <= 0.05F) &&
                                   (eval[0].Stance <= 0.5F) && (eval[1].Stance <= 0.5F)};
            const float landingRamp{flightPhase ? 0.0F : (macroFoot ? macroRamp : std::max(timeRamp, heightRamp))};
            float preTarget{0.0F};
            if (stance < 0.5F)
            {
                preTarget = landingRamp;
            }
            else if (eval[limb].Contact < 0.5F)
            {
                // The clip says stance and a support plane exists, but the drawn boot is still
                // above it. This is a descent, not a swing: the boot must reach its plane before
                // its contact weight can open, or a backward gait hovers for the whole window.
                preTarget = 1.0F;
            }
            const float preWeightTarget{Clamp(preTarget * (1.0F - eval[limb].Contact), 0.0F, 1.0F)};
            state.PredictWeight += (preWeightTarget - state.PredictWeight) * ExpAlpha(20.0F, delta);
            eval[limb].Pre = Clamp(state.PredictWeight, 0.0F, 1.0F);

            if (diagonalStairStance)
            {
                state.HasFoothold = 0U;
                state.HasAnchor = 0U;
                state.SuctionLatched = 0U;
                state.LockTarget = 0.0F;
                state.LockWeight = 0.0F;
                state.PredictWeight = 0.0F;
                state.Plan = FootContactPlan{};
                state.Observation = FootObservation{};
                state.Decision = FootContactDecision{};
                eval[limb].Pre = 0.0F;
            }

            if (!diagonalStairStance)
            {
                // The foothold is a plan, not a support fact. It is created before the visible
                // stance so the boot can descend to the planned tread while it is still swinging,
                // and it survives the whole stance. The contact arbiter below decides whether the
                // measured contact may anchor or load; hitting a riser must not.
                const bool planningFoothold{(stance >= 0.01F) ||
                                            (toStance <= (Config.LandingLookaheadSeconds * landingTimeScale))};
                if (!planningFoothold)
                {
                    state.HasFoothold = 0U;
                }
                if (macroFoot && (Config.TreadPitchM > 1.0e-3F) && planningFoothold && (state.HasFoothold == 0U))
                {
                    Pcmf::Vector3 planCentre{soleCentre};
                    if (chain.FootBoxValid != 0U)
                    {
                        planCentre = Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, chain.FootBoxCenter));
                    }
                    const float planeZ{
                        (ReferenceOffset - (ReferenceNormal.X * planCentre.X) - (ReferenceNormal.Y * planCentre.Y)) /
                        ReferenceNormal.Z};
                    const Pcmf::Vector3 centre{planCentre.X, planCentre.Y, planeZ + Config.Skin};
                    state.FootholdTread = -1;
                    state.FootholdPoint = Pcmf::Vector3{centre.X, centre.Y, planeZ};
                    state.FootholdNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                    state.FootholdAnchor = Pcmf::Subtract(
                        centre,
                        chain.FootBoxValid != 0U ? Pcmf::Rotate(ankle.Rotation, chain.FootBoxCenter) : Pcmf::Vector3{});
                    state.HasFoothold = 1U;
                }
                if ((Config.TreadPitchM > 1.0e-3F) && (Config.TreadRiseM > 1.0e-4F) && !macroFoot && planningFoothold &&
                    (state.HasFoothold == 0U))
                {
                    Pcmf::Vector3 planCentre{soleCentre};
                    Pcmf::Vector3 planOffset{Pcmf::Subtract(soleCentre, ankle.Translation)};
                    float planHalfX{soleHalfSpanX};
                    if (chain.FootBoxValid != 0U)
                    {
                        planOffset = Pcmf::Rotate(ankle.Rotation, chain.FootBoxCenter);
                        planCentre = Pcmf::Add(ankle.Translation, planOffset);
                        planHalfX = chain.FootBoxHalfExtents.X;
                    }
                    const float pitch{Config.TreadPitchM};
                    // During swing the boot is behind its landing. Lead the plan by the authored
                    // sole velocity so the tread is the one the boot is heading for.
                    const float planX{(stance < 0.5F)
                                          ? (planCentre.X + (state.FootVelocity.X * Config.LandingLeadSeconds))
                                          : planCentre.X};
                    float tread{std::floor(planX / pitch)};
                    const std::uint32_t otherLimb{1U - limb};
                    // Only a settled stance foot constrains the next tread. A fast gait can travel
                    // several treads in one step; forcing the other foot's tread plus one would pull
                    // the swing boot metres behind its authored landing and fold the front leg. The
                    // two-probe condition is the evidence that the other foot has actually settled.
                    if ((Limbs[otherLimb].HasFoothold != 0U) && (Limbs[otherLimb].ContactProbes >= 2U) &&
                        (StepDirection != 0))
                    {
                        const float otherTread{static_cast<float>(Limbs[otherLimb].FootholdTread)};
                        if (((StepDirection > 0) && (tread <= otherTread)) ||
                            ((StepDirection < 0) && (tread >= otherTread)))
                        {
                            tread = otherTread + static_cast<float>(StepDirection);
                        }
                    }
                    const float planeZ{tread * Config.TreadRiseM};
                    const float rear{tread * pitch};
                    const float front{rear + pitch};
                    const float halfSpan{planHalfX + std::max(0.0F, Config.TreadMarginM)};
                    const float low{rear + halfSpan};
                    const float high{front - halfSpan};
                    float centreX{(low <= high) ? Clamp(planX, low, high) : (rear + (0.5F * pitch))};
                    if (low <= high)
                    {
                        // Centre the whole boot on the tread. The old travel-side bias put the toe on
                        // the nosing and left only a single leaf contact; a two-probe stance needs the
                        // sole outline inside the tread.
                        centreX = Clamp((0.5F * (low + high)), low, high);
                    }
                    const Pcmf::Vector3 centre{centreX, planCentre.Y, planeZ + Config.Skin};
                    state.FootholdTread = static_cast<std::int32_t>(tread);
                    state.FootholdPoint = Pcmf::Vector3{centreX, planCentre.Y, planeZ};
                    state.FootholdNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                    // The foothold is the footbox centre on the tread, so the ankle that puts the
                    // footbox there is the centre minus the footbox offset. Store that ankle as the
                    // diagnostic anchor; the target recomputes it from the current foot rotation so
                    // the boot can roll without the target following the lowest-sole argmin.
                    state.FootholdAnchor = Pcmf::Subtract(
                        centre,
                        chain.FootBoxValid != 0U ? Pcmf::Rotate(ankle.Rotation, chain.FootBoxCenter) : Pcmf::Vector3{});
                    state.HasFoothold = 1U;
                }

                state.Plan = FootContactPlan{};
                state.Observation = FootObservation{};
                state.Decision = FootContactDecision{};
                float planSoleGap{0.0F};
                if (state.HasFoothold != 0U)
                {
                    state.Plan.Valid = 1U;
                    state.Plan.Tread = state.FootholdTread;
                    state.Plan.Foothold = state.FootholdPoint;
                    state.Plan.Normal = state.FootholdNormal;
                    state.Plan.PlantPhase = 0.0F;
                    state.Plan.LiftPhase = ((InData != nullptr) && (InData[limb].HasSchedule != 0U))
                                               ? std::max(0.05F, InData[limb].LiftPhase)
                                               : 1.0F;
                    state.Plan.PreloadLead = std::max(0.0F, Config.PreloadLeadSeconds);
                    state.Plan.ReleaseLag = std::max(0.0F, Config.ReleaseLagSeconds);
                    // A stair foothold is a tread region, not a point. The 80 mm point corridor
                    // belongs to continuous terrain; on a tread the data boundary is the tread
                    // itself, so the foot may stand anywhere inside it and still be support.
                    state.Plan.SupportToleranceM =
                        std::max(std::max(0.0F, Config.SupportToleranceM),
                                 (0.6F * std::max(0.0F, Config.TreadPitchM)) + std::max(0.0F, Config.TreadMarginM));
                    state.Plan.RequireTwoProbes = 1U;
                    // A backward step-down lands toe-first on the lower tread; the strong single
                    // toe contact is the support witness there. A forward climb keeps the two-probe
                    // rule so the step cadence and the leading boot stay authored.
                    state.Plan.AllowStrongSingle = ((StepDirection <= 0) || macroFoot) ? 1U : 0U;

                    Pcmf::Vector3 observedPoint{state.FootholdPoint};
                    Pcmf::Vector3 observedNormal{state.FootholdNormal};
                    float observedContactWeight{0.0F};
                    std::int32_t observedTread{state.FootholdTread};
                    std::uint8_t supportProbes{0U};
                    int32_t supportPlane{-1};
                    for (std::uint32_t plane{0U}; (plane < contact.PlaneCount) && (plane < GroundProbeCount); ++plane)
                    {
                        if ((contact.PlaneSize[plane] >= 2U) &&
                            IsWalkableNormal(contact.PlaneNormal[plane], Config.WalkableCos) &&
                            ((supportPlane < 0) || (contact.PlaneSize[plane] > supportProbes)))
                        {
                            supportPlane = static_cast<int32_t>(plane);
                            supportProbes = contact.PlaneSize[plane];
                        }
                    }
                    if (supportPlane >= 0)
                    {
                        const std::uint32_t plane{static_cast<std::uint32_t>(supportPlane)};
                        observedPoint = contact.PlaneCentre[plane];
                        observedNormal = contact.PlaneNormal[plane];
                        observedContactWeight = eval[limb].Contact;
                        if (Config.TreadPitchM > 1.0e-3F)
                        {
                            observedTread = static_cast<std::int32_t>(
                                std::floor(contact.PlaneCentre[plane].X / Config.TreadPitchM));
                        }
                    }
                    else if (eval[limb].Strongest >= 0)
                    {
                        const GroundProbeSample& observedProbe{
                            contact.Probes[static_cast<std::uint32_t>(eval[limb].Strongest)]};
                        observedNormal = observedProbe.Normal;
                        observedContactWeight = eval[limb].Contact;
                        if (Config.TreadPitchM > 1.0e-3F)
                        {
                            observedTread =
                                static_cast<std::int32_t>(std::floor(observedProbe.Point.X / Config.TreadPitchM));
                        }
                        // Measure the corridor on the observed plane under the drawn sole. The raw
                        // probe point sits under the heel or toe, so comparing it with a foothold at
                        // the boot centre would reject a valid tread by foot length alone. A riser
                        // still fails on its normal, and a wrong tread on the height at the same XY.
                        if (observedNormal.Z > 0.7F)
                        {
                            observedPoint = Pcmf::Vector3{
                                authoredSole.X,
                                authoredSole.Y,
                                PlaneHeightAt(observedProbe.Point, observedNormal, authoredSole.X, authoredSole.Y)};
                        }
                        else
                        {
                            observedPoint = observedProbe.Point;
                        }
                        supportProbes = (contact.PlaneCount > 0U) ? contact.PlaneSize[contact.PrimaryPlane] : 0U;
                    }
                    else if ((contact.BootHit != 0U) && IsWalkableNormal(contact.BootNormal, Config.WalkableCos))
                    {
                        observedPoint = contact.BootPoint;
                        observedNormal = contact.BootNormal;
                        observedContactWeight = 0.0F;
                        if (Config.TreadPitchM > 1.0e-3F)
                        {
                            observedTread =
                                static_cast<std::int32_t>(std::floor(contact.BootPoint.X / Config.TreadPitchM));
                        }
                        supportProbes = 1U;
                    }

                    // When the boot lands on the neighbouring tread, adopt that tread for this stance;
                    // the next swing still plans one step ahead. This is a data correction (the foot's
                    // actual contact), not a forced support.
                    const std::int32_t treadDelta{observedTread - state.FootholdTread};
                    if (!macroFoot && (state.StanceWeight > 0.5F) && ((treadDelta == 1) || (treadDelta == -1)) &&
                        (Config.TreadPitchM > 1.0e-3F))
                    {
                        state.FootholdTread = observedTread;
                        state.FootholdPoint =
                            Pcmf::Vector3{observedPoint.X, observedPoint.Y, observedTread * Config.TreadRiseM};
                        state.FootholdNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                        state.FootholdAnchor = state.FootholdPoint;
                        state.Plan.Tread = observedTread;
                        state.Plan.Foothold = state.FootholdPoint;
                        state.Plan.Normal = state.FootholdNormal;
                    }
                    planSoleGap =
                        Pcmf::Dot(state.Plan.Normal, Pcmf::Subtract(authoredSole, state.Plan.Foothold)) - Config.Skin;
                    state.Observation.Point = observedPoint;
                    state.Observation.Normal = observedNormal;
                    state.Observation.Tread = observedTread;
                    state.Observation.SupportProbes = supportProbes;
                    state.Observation.ContactProbes =
                        static_cast<std::uint8_t>(std::min(contact.ContactCount, GroundProbeCount));
                    // The boot column is a second, independent contact measurement. A fast toe or
                    // ball plant can be the only probe that reaches the tread; the column confirms the
                    // boot is standing on it instead of grazing a nosing.
                    state.Observation.BootConfirmed =
                        ((contact.BootHit != 0U) && (contact.BootGap <= Config.ContactZeroGapM)) ? 1U : 0U;
                    state.Observation.GapM = planSoleGap;
                    state.Observation.Phase = ((InData != nullptr) && (InData[limb].HasSchedule != 0U))
                                                  ? InData[limb].Phase
                                                  : ((stance > 0.5F) ? 0.5F : -1.0e3F);
                    state.Observation.ContactWeight = observedContactWeight;
                    state.Observation.HasContact =
                        ((observedContactWeight > Config.ContactWeightFloor) || (planSoleGap <= Config.PreloadGapM))
                            ? 1U
                            : 0U;
                    eval[limb].SupportProbes = supportProbes;
                    eval[limb].ContactProbes =
                        static_cast<std::uint8_t>(std::min(contact.ContactCount, GroundProbeCount));
                    state.ContactProbes = eval[limb].ContactProbes;
                    state.Decision = ArbitrateFootContact(state.Plan, state.Observation);

                    // The plan owns the target and the body-height plane. Only the arbiter may turn
                    // it into a support fact: a support role anchors and loads; a preload descends;
                    // a swing blocker only reports the collision.
                    eval[limb].SupportPoint = state.FootholdPoint;
                    eval[limb].SupportNormal = state.FootholdNormal;
                    eval[limb].FootPoint = state.FootholdPoint;
                    eval[limb].FootNormal = state.FootholdNormal;
                    eval[limb].HasPlane = 1U;
                    eval[limb].LandingPoint = state.FootholdPoint;
                    eval[limb].LandingNormal = state.FootholdNormal;
                    eval[limb].HasLanding = 1U;
                    eval[limb].LandingGap = planSoleGap;
                    if (state.Decision.CanAnchor != 0U)
                    {
                        eval[limb].Contact = std::max(eval[limb].Contact, 0.5F);
                        eval[limb].Pre = 0.0F;
                        state.PredictWeight = 0.0F;
                        state.Anchor = state.FootholdAnchor;
                        state.HasAnchor = 1U;
                        state.SuctionLatched = 1U;
                        state.HasSupportPlane = 1U;
                        state.HasFootPlane = 1U;
                    }
                    else
                    {
                        state.SuctionLatched = 0U;
                        state.HasAnchor = 0U;
                    }
                }
            }
            // A foot that has left the ground must release its anchor. The stair lock is
            // suction-driven, and a suction latch left over from the previous stance keeps
            // pulling a free boot toward its old anchor (the HUD shows lock=0.24 on a swing foot).
            // The clip is swinging that leg; the residual anchor is what makes the free knee and
            // ankle buzz at toe-off. Clear the latch as soon as the foot is free of contact.
            const bool freeSwing{(eval[limb].Contact <= 0.05F) && (eval[limb].Stance <= 0.5F)};
            if (freeSwing)
            {
                state.SuctionLatched = 0U;
                state.LockTarget = 0.0F;
            }
            const float lockTarget{(state.SuctionLatched != 0U) ? 1.0F : 0.0F};
            state.LockWeight += (lockTarget - state.LockWeight) * ExpAlpha(24.0F, delta);
            eval[limb].Lock = Clamp(state.LockWeight, 0.0F, 1.0F);

            // Contact planes are noisy at a nosing. A first-order follow is a measurement filter,
            // not a mode: the data still sets the target, and the foot/body never switch a plane.
            const float planeFollow{ExpAlpha(12.0F, delta)};
            if ((state.HasSupportPlane != 0U) && (eval[limb].HasPlane != 0U))
            {
                // A stair plan is a discrete tread, not a noisy continuous surface: follow it
                // directly so the body height cannot spend a frame on the previous riser.
                const float follow{(state.HasFoothold != 0U) ? 1.0F : planeFollow};
                state.SupportPoint = Lerp(state.SupportPoint, eval[limb].SupportPoint, follow);
                const Pcmf::Vector3 blendedNormal{
                    Pcmf::Normalize(Lerp(state.SupportNormal, eval[limb].SupportNormal, follow))};
                state.SupportNormal =
                    IsWalkableNormal(blendedNormal, Config.WalkableCos) ? blendedNormal : eval[limb].SupportNormal;
                state.FootPoint = state.SupportPoint;
                state.FootNormal = state.SupportNormal;
            }
            else
            {
                state.SupportPoint = eval[limb].SupportPoint;
                state.SupportNormal = eval[limb].SupportNormal;
                state.FootPoint = eval[limb].FootPoint;
                state.FootNormal = eval[limb].FootNormal;
            }
            eval[limb].SupportPoint = state.SupportPoint;
            eval[limb].SupportNormal = state.SupportNormal;
            eval[limb].FootPoint = state.FootPoint;
            eval[limb].FootNormal = state.FootNormal;
            state.StanceWeight = stance;
            state.ToStance = toStance;
            state.ContactWeight = eval[limb].Contact;
            state.PlantWeight = eval[limb].Plant;
            state.PredictWeight = eval[limb].Pre;
            state.LockWeight = eval[limb].Lock;
            state.HasPlantPoint = (eval[limb].Contact > 0.05F) ? 1U : 0U;
            state.HasSupportPlane = eval[limb].HasPlane;
            state.HasFootPlane = eval[limb].HasPlane;
            state.HasLandingPlane = eval[limb].HasLanding;
            state.LandingPoint = eval[limb].LandingPoint;
            state.LandingNormal = eval[limb].LandingNormal;
            state.LandingGap = eval[limb].LandingGap;
            state.Straddled = 0U;
        }

        // A diagonal stance keeps the authored feet on their probe planes and uses the fixed
        // nosing plane as the support fact. A discrete tread foothold would place one boot on a
        // tread it is crossing, and the body-height cap would crouch to keep both reaches valid.
        // The macro plane is continuous across the flight, so it is the correct support for a
        // stance that is not aligned with the stair axis. The drive still receives a load for the
        // scheduled stance; the feet are not anchored, so the authored foot motion stays intact.
        if (diagonalStairStance && (UseReferencePlane != 0U) && (std::fabs(ReferenceNormal.Z) > 1.0e-4F))
        {
            const float macroBodyZ{
                (ReferenceOffset - (ReferenceNormal.X * InBodyPosition.X) - (ReferenceNormal.Y * InBodyPosition.Y)) /
                ReferenceNormal.Z};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if (LimbValid[limb] == 0U)
                {
                    continue;
                }
                LimbState& state{Limbs[limb]};
                const float stance{Clamp(eval[limb].Stance, 0.0F, 1.0F)};
                const Pcmf::Vector3 sole{eval[limb].AuthoredSole};
                const float solePlaneZ{(ReferenceOffset - (ReferenceNormal.X * sole.X) - (ReferenceNormal.Y * sole.Y)) /
                                       ReferenceNormal.Z};
                const Pcmf::Vector3 footPoint{sole.X, sole.Y, solePlaneZ};
                eval[limb].SupportPoint = Pcmf::Vector3{InBodyPosition.X, InBodyPosition.Y, macroBodyZ};
                eval[limb].SupportNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                eval[limb].FootPoint = footPoint;
                eval[limb].FootNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                eval[limb].HasPlane = 1U;
                eval[limb].LandingPoint = footPoint;
                eval[limb].LandingNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                eval[limb].HasLanding = 1U;
                eval[limb].LandingGap = sole.Z - solePlaneZ - Config.Skin;
                eval[limb].Contact = std::max(eval[limb].Contact, stance);
                state.HasFoothold = 0U;
                state.HasAnchor = 0U;
                state.SuctionLatched = 0U;
                state.HasSupportPlane = 1U;
                state.HasFootPlane = 1U;
                state.HasLandingPlane = 1U;
                state.SupportPoint = eval[limb].SupportPoint;
                state.SupportNormal = eval[limb].SupportNormal;
                state.FootPoint = eval[limb].FootPoint;
                state.FootNormal = eval[limb].FootNormal;
                state.LandingPoint = eval[limb].LandingPoint;
                state.LandingNormal = eval[limb].LandingNormal;
                state.LandingGap = eval[limb].LandingGap;
                state.PlantWeight = stance;
                state.PredictWeight = 0.0F;
                state.LockWeight = 0.0F;
                state.LockTarget = 0.0F;
                eval[limb].Lock = 0.0F;
                state.Plan = FootContactPlan{};
                state.Decision = FootContactDecision{};
                if (stance > 0.5F)
                {
                    state.Decision.Role = FootContactRole::Support;
                    state.Decision.CanLoad = 1U;
                    state.Decision.SupportWeight = 1.0F;
                }
            }
        }

        // A foothold the clip schedules is also a reach fact for the body. The pelvis cannot stay
        // at a height where the planned tread is below the leg's span: the reach clamp would then
        // either drag the boot up a riser or pull it back along the stride. Cap the body height at
        // the highest value that keeps the planned foothold inside the leg's reach. This is
        // direction free: a step down lowers the body before the boot lands, and a step up leaves
        // the height to the tread support.
        const bool forwardClimb{StepDirection > 0};
        float plannedReachBodyCap{1.0e30F};
        float forwardCapMax{-1.0e30F};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            const LimbState& state{Limbs[limb]};
            // A contact always constrains the pelvis. A planned-only foothold anticipates only
            // on a step-down; a forward climb must not be pulled down by the trailing lower
            // tread before that boot is carrying load.
            const bool plannedStepDown{(StepDirection < 0) &&
                                       ((eval[limb].Stance > 0.5F) || (state.PredictWeight > 0.05F))};
            if ((state.HasFoothold == 0U) || ((eval[limb].Contact <= 0.05F) && !plannedStepDown))
            {
                continue;
            }
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            if ((chain.HipJoint >= authored.JointCount) || (chain.AnkleJoint >= authored.JointCount) ||
                !(LegLength[limb] > 1.0e-3F))
            {
                continue;
            }
            const float thickness{std::max(0.0F, Config.SoleThickness[limb])};
            const Pcmf::Quaternion footRotation{(state.HasTarget != 0U) ? state.TargetFoot
                                                                        : authored.Joints[chain.AnkleJoint].Rotation};
            // The reach cap must keep the lowest sole on the plane, not the footbox centre: a
            // pitched boot puts its heel or toe below the centre, and a cap that ignores that
            // lets the anchored boot lift a hand's width off its tread.
            const Pcmf::Vector3 footOffset{LowestSoleOffset(chain, footRotation, thickness)};
            const float ankleZ{state.FootholdPoint.Z + Config.Skin - footOffset.Z};
            const float ankleX{state.FootholdPoint.X - footOffset.X};
            const float ankleY{state.FootholdPoint.Y - footOffset.Y};
            const Pcmf::Vector3& hip{authored.Joints[chain.HipJoint].Translation};
            const float offsetX{ankleX - hip.X};
            const float offsetY{ankleY - hip.Y};
            const float reach{LegLength[limb] * Config.MaxReachScale};
            const float horizontalSquared{(offsetX * offsetX) + (offsetY * offsetY)};
            if ((reach > 0.0F) && (horizontalSquared < (reach * reach)))
            {
                const float vertical{std::sqrt((reach * reach) - horizontalSquared)};
                const float bodyCap{ankleZ + vertical - (hip.Z - InBodyPosition.Z)};
                // A backward step-down is capped by the lowest trailing foot so the boot can
                // reach it. A forward climb averages the contacts: the trailing boot may toe
                // off, but it still bounds the pelvis, so the body does not jump onto the
                // leading stand height and drive the trailing sole through the tread.
                if (forwardClimb)
                {
                    forwardCapMax = std::max(forwardCapMax, bodyCap);
                }
                else
                {
                    plannedReachBodyCap = std::min(plannedReachBodyCap, bodyCap);
                }
            }
        }
        if (forwardClimb && (forwardCapMax > (-1.0e29F)))
        {
            plannedReachBodyCap = forwardCapMax;
        }

        // ===== 2. Body height: softmin over the current support facts. ===== H2
        // A staircase is a discretised slope for the body. Its fixed reference plane through the
        // nosings is the continuous height authority: a tread boundary is a foot fact, not a
        // body-target jump. The plane also sets the climb rate the rate limiter must allow, or a
        // jog sinks a whole flight into the staircase while its feet stay on the treads.
        const bool hasReferencePlane{(UseReferencePlane != 0U) && (std::fabs(ReferenceNormal.Z) > 1.0e-4F)};
        float macroBodyZ{InBodyPosition.Z};
        float stairGrade{0.0F};
        if (hasReferencePlane)
        {
            macroBodyZ =
                (ReferenceOffset - (ReferenceNormal.X * InBodyPosition.X) - (ReferenceNormal.Y * InBodyPosition.Y)) /
                ReferenceNormal.Z;
            stairGrade = std::sqrt((ReferenceNormal.X * ReferenceNormal.X) + (ReferenceNormal.Y * ReferenceNormal.Y)) /
                         std::fabs(ReferenceNormal.Z);
        }
        const float horizontalSpeed{
            std::sqrt((InBodyVelocity.X * InBodyVelocity.X) + (InBodyVelocity.Y * InBodyVelocity.Y))};
        const float stairClimbDemand{hasReferencePlane ? (horizontalSpeed * stairGrade * 1.25F) : 0.0F};
        // A walk's climb is inside the height-rate budget, so its per-tread plan is the more
        // accurate support fact. A jog crosses a riser faster than the limiter can follow, and
        // the discrete plan would sink the pelvis a whole flight; there the nosing plane is the
        // body authority.
        const bool useMacroBodyPlane{hasReferencePlane && (stairClimbDemand > Config.MaxHeightRateMps)};
        float height[GroundProbeLimbCount]{};
        float heightWeight[GroundProbeLimbCount]{};
        bool hasHeight[GroundProbeLimbCount]{};
        bool hasSupport{false};
        bool hasBodyColumn{false};
        float bodyColumnHeight{0.0F};
        if ((InGround.BodySupportHit != 0U) && IsWalkableNormal(InGround.BodySupportNormal, Config.BodyNormalCos))
        {
            hasBodyColumn = true;
            bodyColumnHeight =
                PlaneHeightAt(
                    InGround.BodySupportPoint, InGround.BodySupportNormal, InBodyPosition.X, InBodyPosition.Y) +
                stand;
        }
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            // The body height is a kinematic support fact, not the drive load: a scheduled stance
            // with a planned tread or a single leaf on it can hold the pelvis even when the
            // two-probe arbiter refuses to load that foot. Requiring two probes here let gravity
            // own the height for most of a staircase stance and sank the body tick by tick.
            if ((eval[limb].HasPlane == 0U) || (eval[limb].Contact <= 0.05F))
            {
                continue;
            }
            if (eval[limb].SupportNormal.Z < Config.BodyNormalCos)
            {
                continue;
            }
            float limbStand{stand};
            if ((InData != nullptr) && (InData[limb].HasSchedule != 0U) && (InData[limb].StanceReachM > 0.0F))
            {
                limbStand = InData[limb].StanceReachM * stanceReachScale;
            }
            height[limb] =
                (useMacroBodyPlane
                     ? (macroBodyZ + limbStand)
                     : (PlaneHeightAt(
                            eval[limb].SupportPoint, eval[limb].SupportNormal, InBodyPosition.X, InBodyPosition.Y) +
                        limbStand));
            if ((Limbs[limb].SuctionLatched != 0U) && (Limbs[limb].HasAnchor != 0U))
            {
                // The captured contact point is the foot's actual plant. The pelvis cannot sit
                // above that contact plus the stance reach; otherwise the IK lifts the anchored
                // boot off its own plane.
                const float reach{(StraightReach[limb] > 1.0e-3F)
                                      ? (StraightReach[limb] * Clamp(Config.BodyReachScale, 0.60F, 1.05F))
                                      : limbStand};
                height[limb] = std::min(height[limb], Limbs[limb].Anchor.Z + reach);
            }
            float reachWeight{1.0F};
            const std::uint32_t hipJoint{Skeleton.Limbs[limb].HipJoint};
            if ((LegLength[limb] > 1.0e-3F) && (hipJoint < authored.JointCount) &&
                (Skeleton.Limbs[limb].AnkleJoint < authored.JointCount))
            {
                const float reach{
                    Pcmf::Length(Pcmf::Subtract(authored.Joints[Skeleton.Limbs[limb].AnkleJoint].Translation,
                                                authored.Joints[hipJoint].Translation))};
                reachWeight = 1.0F - SmoothStep(0.96F, 1.01F, reach / LegLength[limb]);
            }
            heightWeight[limb] = eval[limb].Contact * Clamp(reachWeight, 0.0F, 1.0F);
            if (heightWeight[limb] > 1.0e-4F)
            {
                hasHeight[limb] = true;
                hasSupport = true;
            }
        }
        if (hasSupport)
        {
            // The body target is the highest contact-owned stand height, capped by the most
            // restrictive contact's leg reach. The old soft-min chose the lower tread and sank;
            // the old max ignored the lower foot's reach and floated it. The reach cap is the
            // missing constraint: the lower contact may bend its knee, but it may not be pulled
            // off its tread. This is symmetric in forward and backward.
            float desiredBody{-1.0e30F};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if (hasHeight[limb])
                {
                    desiredBody = std::max(desiredBody, height[limb]);
                }
            }
            if (useMacroBodyPlane)
            {
                desiredBody = macroBodyZ + stand;
            }
            float bodyTarget{std::min(desiredBody, plannedReachBodyCap)};
            if (StepDirection > 0)
            {
                // A small forward pelvis lift carries the trailing boot's toe-off without the
                // old jump onto the leading stand height. 30 mm keeps the stance boot in
                // contact and only reduces the crouch read.
                constexpr float ForwardPelvisLiftM{0.010F};
                bodyTarget += ForwardPelvisLiftM;
            }
            if (InBodyHeightOverride >= 0.0F)
            {
                bodyTarget = InBodyHeightOverride;
            }
            const float maxStep{std::max(0.001F, Config.MaxBodyStepM)};
            if (HasHeld == 0U)
            {
                HeldBodyZ = bodyTarget;
                HeldBodyRate = 0.0F;
                HasHeld = 1U;
            }
            else
            {
                // The macro nosing plane is a continuous reference, not a noisy support reading.
                // Filtering it adds a first-order lag of |v| * grade / 12 s, which at a jog's
                // 3.8 m/s climb is about 0.3 m and folds the front leg. Follow it directly and let
                // the rate and step limits do the transient shaping.
                const float smoothTarget{
                    useMacroBodyPlane ? bodyTarget : (HeldBodyZ + ((bodyTarget - HeldBodyZ) * ExpAlpha(12.0F, delta)))};
                const float targetStep{smoothTarget - HeldBodyZ};
                float heightRate{useMacroBodyPlane ? std::max(Config.MaxHeightRateMps, stairClimbDemand)
                                                   : Config.MaxHeightRateMps};
                if (HeldBodyZ > bodyTarget)
                {
                    // A planned lower foothold needs the pelvis out of the way before the boot
                    // arrives. The normal climb rate is a walk cadence, not a crouch response;
                    // a 150 ms reach demand lets the trailing leg descend with its authored
                    // motion instead of waiting for a post-stance body drop, and avoids a
                    // one-frame pelvis snap.
                    heightRate = std::max(heightRate, std::min(2.5F, (HeldBodyZ - bodyTarget) / 0.150F));
                }
                const float rateStep{heightRate * delta};
                HeldBodyZ += Clamp(targetStep, -std::min(maxStep, rateStep), std::min(maxStep, rateStep));
            }
            HeldBodyZ =
                Clamp(HeldBodyZ, InBodyPosition.Z - Config.MaxBodyStepM, InBodyPosition.Z + Config.MaxBodyStepM);
            OutResult.BodyZ = HeldBodyZ;
            OutResult.RootRebase = OutResult.BodyZ - InBodyPosition.Z;
            OutResult.Support = 1U;
            OutResult.SupportZ = bodyTarget - stand;
            OutResult.VerticalVelocity = 0.0F;
        }
        else if (hasBodyColumn)
        {
            float bodyTarget{InBodyHeightOverride >= 0.0F
                                 ? InBodyHeightOverride
                                 : (useMacroBodyPlane ? (macroBodyZ + stand) : bodyColumnHeight)};
            bodyTarget = std::min(bodyTarget, plannedReachBodyCap);
            if (HasHeld == 0U)
            {
                HeldBodyZ = bodyTarget;
                HasHeld = 1U;
            }
            else
            {
                const float smoothTarget{
                    useMacroBodyPlane ? bodyTarget : (HeldBodyZ + ((bodyTarget - HeldBodyZ) * ExpAlpha(12.0F, delta)))};
                const float maxBodyStep{useMacroBodyPlane ? std::max(0.001F, Config.MaxBodyStepM)
                                                          : std::min(Config.MaxBodyStepM, 0.025F)};
                HeldBodyZ += Clamp(smoothTarget - HeldBodyZ, -maxBodyStep, maxBodyStep);
            }
            OutResult.BodyZ = HeldBodyZ;
            OutResult.RootRebase = OutResult.BodyZ - InBodyPosition.Z;
            OutResult.Support = 1U;
            OutResult.SupportZ = HeldBodyZ - stand;
            OutResult.VerticalVelocity = 0.0F;
        }
        else
        {
            OutResult.BodyZ = InBodyPosition.Z;
            OutResult.Support = 0U;
            OutResult.SupportZ = InBodyPosition.Z;
            HeldBodyZ = InBodyPosition.Z;
            HasHeld = 0U;
        }
        // ===== 3. Foot targets: weighted blend of authored, anchor, and landing. ===== H2
        const Pcmf::Vector3 bodyAfter{InBodyPosition.X, InBodyPosition.Y, OutResult.BodyZ};
        const float bodyShift{OutResult.BodyZ - InBodyPosition.Z};
        Pcmf::WorldPose world{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, world);
        const Pcmf::Vector3 forwardSide{std::cos(InBodyYaw), std::sin(InBodyYaw), 0.0F};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            if (ankleJoint >= authored.JointCount)
            {
                continue;
            }
            const Pcmf::Transform& authoredAnkle{authored.Joints[ankleJoint]};
            const float thickness{std::max(0.0F, Config.SoleThickness[limb])};
            Pcmf::Vector3 freeAnkle{authoredAnkle.Translation};
            freeAnkle.Z += bodyShift;
            eval[limb].FreeAnkle = freeAnkle;
            Pcmf::Quaternion desiredFoot{authoredAnkle.Rotation};
            const bool alignForStep{(eval[limb].Stance > 0.5F) || (eval[limb].Plant > 0.05F) ||
                                    (eval[limb].Pre > 0.05F)};
            if ((eval[limb].HasPlane != 0U) && alignForStep)
            {
                const Pcmf::Quaternion aligned{
                    AlignFootToPlane(authoredAnkle.Rotation, eval[limb].FootNormal, Config.MaxAlignRadians)};
                desiredFoot = Slerp(authoredAnkle.Rotation, aligned, Clamp(eval[limb].Plant, 0.0F, 1.0F));
            }
            const bool hadTarget{state.HasTarget != 0U};
            const bool freeSwingFoot{(eval[limb].Stance <= 0.5F) && (eval[limb].Contact <= 0.05F) &&
                                     (eval[limb].Lock <= 0.05F) && (eval[limb].Pre <= 0.05F)};
            if (!hadTarget)
            {
                // Start from the authored boot, then slew to the aligned target. Jumping directly
                // to the flat target on the first frame is a whole sole-height pop.
                state.TargetFoot = authoredAnkle.Rotation;
                state.TargetAnkle = freeAnkle;
            }
            else if (freeSwingFoot)
            {
                // The jog toe-off rolls the authored foot fast enough to step the sole more than
                // a hand's width per tick. A free foot has no plane authority; low-pass its
                // rotation so the boot does not flip between frame pairs and drive the knee.
                state.TargetFoot = Slerp(state.TargetFoot, desiredFoot, ExpAlpha(10.0F, delta));
            }
            else
            {
                const float angle{
                    QuaternionAngle(Pcmf::Normalize(Pcmf::Multiply(Inverse(state.TargetFoot), desiredFoot)))};
                const float maxAngle{Config.MaxFootAngularRateRadPerSec * delta};
                const float alpha{((maxAngle > 0.0F) && (angle > maxAngle)) ? (maxAngle / angle) : 1.0F};
                state.TargetFoot = Slerp(state.TargetFoot, desiredFoot, alpha);
            }
            state.HasTarget = 1U;
            const Pcmf::Vector3 lowest{LowestSoleOffset(chain, state.TargetFoot, thickness)};
            Pcmf::Vector3 target{freeAnkle};
            float lockWeight{eval[limb].Lock};
            float preWeight{eval[limb].Pre};
            const float weightTotal{lockWeight + preWeight};
            if (weightTotal > 1.0F)
            {
                lockWeight /= weightTotal;
                preWeight /= weightTotal;
            }
            if ((lockWeight > 0.0F) && (state.HasAnchor != 0U))
            {
                // The foothold is a footbox centre on the tread. Recompute the ankle from the
                // current foot rotation: the fixed local footbox offset carries the boot's roll,
                // while the lowest sole point is an argmin that switches heel-to-toe and would
                // move the ankle a whole foot length in one tick.
                Pcmf::Vector3 anchorTarget{
                    state.FootholdPoint.X, state.FootholdPoint.Y, state.FootholdPoint.Z + Config.Skin};
                if (chain.FootBoxValid != 0U)
                {
                    anchorTarget = Pcmf::Subtract(anchorTarget, Pcmf::Rotate(state.TargetFoot, chain.FootBoxCenter));
                }
                target = Pcmf::Add(target, Pcmf::Scale(Pcmf::Subtract(anchorTarget, target), lockWeight));
            }
            if ((preWeight > 0.0F) && (eval[limb].HasLanding != 0U))
            {
                const bool stanceDescent{(eval[limb].Stance > 0.5F) && (eval[limb].Plant < 0.25F) &&
                                         (eval[limb].HasPlane != 0U)};
                const Pcmf::Vector3& planePoint{stanceDescent ? eval[limb].FootPoint : eval[limb].LandingPoint};
                const Pcmf::Vector3& planeNormal{stanceDescent ? eval[limb].FootNormal : eval[limb].LandingNormal};
                const float landingZ{PlaneHeightAt(planePoint, planeNormal, freeAnkle.X, freeAnkle.Y) + Config.Skin};
                // The approach owns Z only. Subtracting the full sole offset also moved the ankle
                // by the boot's pitch, so the horizontal target jumped when the lowest sole point
                // changed from heel to toe.
                const Pcmf::Vector3 landingTarget{freeAnkle.X, freeAnkle.Y, landingZ - lowest.Z};
                target = Pcmf::Add(target, Pcmf::Scale(Pcmf::Subtract(landingTarget, target), preWeight));
            }
            target = Lerp(state.TargetAnkle, target, ExpAlpha(18.0F, delta));
            // A free swing foot has no contact or landing authority; its target is the authored
            // ankle. The jog clip's toe-off rolls the foot so fast that the authored ankle jumps
            // ~0.3 m in one tick (the sole moves only a few centimetres, so this is a foot-roll
            // pop, not a landing). The leg follows that jump and visibly buzzes. Limit the free
            // target speed; stance, preload, and landing keep their exact targets.
            const bool freeSwingTarget{(eval[limb].Stance <= 0.5F) && (eval[limb].Contact <= 0.05F) &&
                                       (eval[limb].Lock <= 0.05F) && (eval[limb].Pre <= 0.05F)};
            if (freeSwingTarget)
            {
                constexpr float FreeSwingVerticalSpeedMps{5.0F};
                const float maxVerticalStep{FreeSwingVerticalSpeedMps * delta};
                const float verticalDelta{target.Z - state.TargetAnkle.Z};
                if ((std::fabs(verticalDelta) > maxVerticalStep) && (maxVerticalStep > 0.0F))
                {
                    target.Z = state.TargetAnkle.Z + ((verticalDelta > 0.0F) ? maxVerticalStep : -maxVerticalStep);
                }
            }
            // The fast macro path must not hand the leg solve an unreachable target, because the
            // macro body can be a riser above a swing tread. The slow discrete walk deliberately
            // lets the authored descent reach the lower tread; clamping it there is what removed
            // the trailing leg's sink-to-ground and added a post-stance hover.
            if ((macroFoot || (StepDirection > 0)) && (chain.HipJoint < world.JointCount) &&
                (LegLength[limb] > 1.0e-3F))
            {
                const Pcmf::Vector3& hip{world.Joints[chain.HipJoint].Translation};
                const float reach{LegLength[limb] * Config.MaxReachScale * 0.995F};
                const float offsetX{target.X - hip.X};
                const float offsetY{target.Y - hip.Y};
                const float horizontalSquared{(offsetX * offsetX) + (offsetY * offsetY)};
                if (horizontalSquared < (reach * reach))
                {
                    const float lowestReachableZ{hip.Z - std::sqrt((reach * reach) - horizontalSquared)};
                    target.Z = std::max(target.Z, lowestReachableZ);
                }
            }

            if (((state.HasFoothold == 0U) || (state.Decision.Role == FootContactRole::SwingBlocker)) &&
                (Config.TreadPitchM > 1.0e-3F) && (Config.TreadRiseM > 1.0e-4F))
            {
                float swingLift{0.0F};
                for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
                {
                    if (!IsSolePointValid(chain.SolePoints[point]))
                    {
                        continue;
                    }
                    Pcmf::Vector3 local{chain.SolePoints[point]};
                    local.Z -= thickness;
                    const Pcmf::Vector3 corner{Pcmf::Add(target, Pcmf::Rotate(state.TargetFoot, local))};
                    const float tread{std::floor(corner.X / Config.TreadPitchM)};
                    const float treadZ{tread * Config.TreadRiseM};
                    swingLift = std::max(swingLift, (treadZ + Config.Skin) - corner.Z);
                }
                if (swingLift > 0.0F)
                {
                    // A swing foot must clear the riser, but one tick of full clearance reads as a
                    // pop. Lift at the same bounded rate the foot target uses elsewhere.
                    const float maxLiftStep{std::max(0.01F, 0.5F * Config.MaxFootSpeedMps * delta)};
                    target.Z += std::min(swingLift, maxLiftStep);
                }
                if (InWorld != nullptr)
                {
                    Pcmf::Transform targetAnkle{};
                    targetAnkle.Translation = target;
                    targetAnkle.Rotation = state.TargetFoot;
                    const float boxLift{MeasureFootBoxPenetration(*InWorld, chain, targetAnkle)};
                    if (boxLift > 0.0F)
                    {
                        target.Z += boxLift;
                    }
                }
            }
            if (eval[limb].HasPlane != 0U)
            {
                const Pcmf::Vector3 sole{Pcmf::Add(target, lowest)};
                const float clearance{Pcmf::Dot(eval[limb].FootNormal, Pcmf::Subtract(sole, eval[limb].FootPoint))};
                if (clearance < Config.Skin)
                {
                    target = Pcmf::Add(target, Pcmf::Scale(eval[limb].FootNormal, Config.Skin - clearance));
                }
            }
            // A free boot may clear a riser, but its sole must not be raised above the clip's
            // own measured lift. A stair plan or clearance guard can otherwise lift a swing
            // boot half a metre above the authored arc, which puts the knee above the hip and
            // folds the leg. The cap applies only to an unanchored, unplanted foot; a stance or
            // a landing approach keeps its exact target. The final box correction below still
            // runs, so this cap cannot leave the skinned foot inside a riser.
            if ((InData != nullptr) && (InData[limb].HasSchedule != 0U) && (InData[limb].FootLiftM > 0.0F) &&
                (lockWeight <= 0.05F) && (eval[limb].Stance <= 0.5F) && (eval[limb].Pre <= 0.50F))
            {
                const float maxSoleZ{freeAnkle.Z + lowest.Z + InData[limb].FootLiftM + Config.Skin};
                const float liftedSoleZ{target.Z + lowest.Z};
                if (liftedSoleZ > maxSoleZ)
                {
                    target.Z -= (liftedSoleZ - maxSoleZ);
                }
            }
            if (InWorld != nullptr)
            {
                Pcmf::Transform targetAnkle{};
                targetAnkle.Translation = target;
                targetAnkle.Rotation = state.TargetFoot;
                const float boxLift{MeasureFootBoxPenetration(*InWorld, chain, targetAnkle)};
                if (boxLift > 0.0F)
                {
                    target.Z += boxLift;
                }
            }
            const std::uint32_t hipJoint{chain.HipJoint};
            if (hipJoint < world.JointCount)
            {
                const Pcmf::Vector3 hip{world.Joints[hipJoint].Translation};
                const float legLength{(LegLength[limb] > 1.0e-3F) ? LegLength[limb] : 0.9F};
                const float reachLimit{legLength * Config.MaxReachScale * 0.995F};
                const float drop{target.Z - hip.Z};
                const float horizontalLimitSquared{(reachLimit * reachLimit) - (drop * drop)};
                const float offsetX{target.X - hip.X};
                const float offsetY{target.Y - hip.Y};
                const float horizontalSquared{(offsetX * offsetX) + (offsetY * offsetY)};
                if ((horizontalLimitSquared > 0.0F) && (horizontalSquared > horizontalLimitSquared))
                {
                    const float scale{std::sqrt(horizontalLimitSquared / horizontalSquared)};
                    target.X = hip.X + (offsetX * scale);
                    target.Y = hip.Y + (offsetY * scale);
                }
            }
            Pcmf::Vector3 pole{};
            const Pcmf::Vector3 drawnHip{(chain.HipJoint < world.JointCount) ? world.Joints[chain.HipJoint].Translation
                                                                             : Pcmf::Vector3{}};
            const Pcmf::Vector3 drawnKnee{
                (chain.KneeJoint < world.JointCount) ? world.Joints[chain.KneeJoint].Translation : drawnHip};
            const Pcmf::Vector3 drawnAnkle{(ankleJoint < world.JointCount) ? world.Joints[ankleJoint].Translation
                                                                           : drawnKnee};
            const Pcmf::Vector3 reach{Pcmf::Subtract(drawnAnkle, drawnHip)};
            const float reachLength{Pcmf::Length(reach)};
            if (reachLength > 1.0e-5F)
            {
                pole = Reject(Pcmf::Subtract(drawnKnee, drawnHip), Pcmf::Scale(reach, 1.0F / reachLength));
            }
            const Pcmf::Vector3 sideLock{(state.HasKneeSide != 0U) ? state.KneeSide : pole};
            float clampM{0.0F};
            if (!SolveLeg(InOutPose,
                          Skeleton,
                          chain,
                          world,
                          target,
                          state.TargetFoot,
                          pole,
                          sideLock,
                          forwardSide,
                          Config.MaxReachScale,
                          clampM))
            {
                eval[limb].TargetAnkle = target;
                continue;
            }
            eval[limb].TargetAnkle = target;
            state.TargetAnkle = target;
            state.Correction = Pcmf::Subtract(target, authoredAnkle.Translation);
            state.HasLastSolve = 1U;
            if ((chain.KneeJoint < world.JointCount) && (chain.HipJoint < world.JointCount))
            {
                const Pcmf::Vector3 drawnSide{Pcmf::Subtract(world.Joints[chain.KneeJoint].Translation,
                                                             world.Joints[chain.HipJoint].Translation)};
                const Pcmf::Vector3 axis{
                    Pcmf::Subtract(world.Joints[ankleJoint].Translation, world.Joints[chain.HipJoint].Translation)};
                const float axisLength{Pcmf::Length(axis)};
                if ((axisLength > 1.0e-5F) && (Pcmf::Length(drawnSide) > 0.005F))
                {
                    state.KneeSide = Reject(drawnSide, Pcmf::Scale(axis, 1.0F / axisLength));
                    state.HasKneeSide = 1U;
                }
            }
        }

        // ===== 4. Report the drawn pose after the leg solves. ===== H2
        // ===== 3b. Whole-foot OBB correction: the leg solve can push the skinned foot
        // volume into a riser even when the sole points are clear. Re-query the drawn foot and
        // lift the ankle target until the full box is outside the stair.
        if (InWorld != nullptr)
        {
            for (std::uint32_t pass{0U}; pass < 4U; ++pass)
            {
                Pcmf::WorldPose boxWorld{};
                Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, boxWorld);
                bool corrected{false};
                for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
                {
                    if (LimbValid[limb] == 0U)
                    {
                        continue;
                    }
                    LimbState& state{Limbs[limb]};
                    const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
                    const std::uint32_t ankleJoint{chain.AnkleJoint};
                    if (ankleJoint >= boxWorld.JointCount)
                    {
                        continue;
                    }
                    const Pcmf::Transform& ankle{boxWorld.Joints[ankleJoint]};
                    Pcmf::Vector3 normal{0.0F, 0.0F, 1.0F};
                    const float penetration{MeasureFootBoxPenetration(*InWorld, chain, ankle, &normal)};
                    // Sub-millimetre overlap is a query tolerance, not a visible clip. Keep the
                    // correction from chasing it with a per-tick solve.
                    if (!(penetration > 0.0015F))
                    {
                        continue;
                    }
                    const Pcmf::Vector3 target{Pcmf::Add(ankle.Translation, Pcmf::Scale(normal, penetration + 0.002F))};
                    const Pcmf::Vector3 hip{(chain.HipJoint < boxWorld.JointCount)
                                                ? boxWorld.Joints[chain.HipJoint].Translation
                                                : Pcmf::Vector3{}};
                    const Pcmf::Vector3 knee{
                        (chain.KneeJoint < boxWorld.JointCount) ? boxWorld.Joints[chain.KneeJoint].Translation : hip};
                    const Pcmf::Vector3 reach{Pcmf::Subtract(ankle.Translation, hip)};
                    const float reachLength{Pcmf::Length(reach)};
                    Pcmf::Vector3 pole{};
                    if (reachLength > 1.0e-5F)
                    {
                        pole = Reject(Pcmf::Subtract(knee, hip), Pcmf::Scale(reach, 1.0F / reachLength));
                    }
                    const Pcmf::Vector3 sideLock{(state.HasKneeSide != 0U) ? state.KneeSide : pole};
                    float clampM{0.0F};
                    if (SolveLeg(InOutPose,
                                 Skeleton,
                                 chain,
                                 boxWorld,
                                 target,
                                 state.TargetFoot,
                                 pole,
                                 sideLock,
                                 forwardSide,
                                 Config.MaxReachScale,
                                 clampM))
                    {
                        state.TargetAnkle = target;
                        state.HasTarget = 1U;
                        corrected = true;
                    }
                }
                if (!corrected)
                {
                    break;
                }
            }
        }

        Pcmf::WorldPose finalWorld{};
        Pcmf::EvaluateFk(Skeleton, InOutPose, bodyAfter, InBodyYaw, finalWorld);
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            LimbState& state{Limbs[limb]};
            ContactLimbResult& result{OutResult.Limbs[limb]};
            const Pcmf::LimbChain& chain{Skeleton.Limbs[limb]};
            const std::uint32_t ankleJoint{chain.AnkleJoint};
            result.Loaded = ((InLoadedMask & (1U << limb)) != 0U) ? 1U : 0U;
            result.Contact = (eval[limb].Contact > 0.5F) ? 1U : 0U;
            result.Blend = eval[limb].Plant;
            result.LockWeight = eval[limb].Lock;
            result.PredictWeight = eval[limb].Pre;
            result.StanceWeight = eval[limb].Stance;
            result.StanceReach = stand;
            result.BootConfirmed = state.Observation.BootConfirmed;
            result.Anchored = ((eval[limb].Lock > 0.5F) && (state.Decision.CanAnchor != 0U)) ? 1U : 0U;
            result.Swing = (result.Anchored != 0U) ? 0U : 1U;
            result.Suction = (state.SuctionLatched != 0U) ? 1U : 0U;
            result.ContactRole = static_cast<std::uint8_t>(state.Decision.Role);
            result.RejectMask = state.Decision.RejectMask;
            const GroundLimbContact& probeContact{InGround.Limbs[limb]};
            result.ContactProbes = static_cast<std::uint8_t>(std::min(probeContact.ContactCount, GroundProbeCount));
            result.SupportProbes = (probeContact.PlaneCount > 0U) ? probeContact.PlaneSize[probeContact.PrimaryPlane]
                                                                  : static_cast<std::uint8_t>(0U);
            result.CanAnchor = state.Decision.CanAnchor;
            result.CanLoad = state.Decision.CanLoad;
            result.SupportWeight = state.Decision.SupportWeight;
            result.ObservedTread = state.Observation.Tread;
            result.ContactGapM = state.Observation.GapM;
            result.ContactStrength = state.Observation.ContactWeight;
            result.ContactCorridorM = (state.Plan.Valid != 0U)
                                          ? Pcmf::Length(Pcmf::Subtract(state.Observation.Point, state.Plan.Foothold))
                                          : 0.0F;
            result.SupportToleranceM = state.Plan.SupportToleranceM;
            result.Straddled = 0U;
            result.Probe = eval[limb].Strongest;
            result.PlanePoint = eval[limb].FootPoint;
            result.Normal = eval[limb].FootNormal;
            result.PlaneHeight =
                PlaneHeightAt(eval[limb].FootPoint, eval[limb].FootNormal, InBodyPosition.X, InBodyPosition.Y);
            result.Anchor = state.Anchor;
            result.TargetAnkle = eval[limb].TargetAnkle;
            result.DesiredAnkle = eval[limb].TargetAnkle;
            result.AuthoredSole = eval[limb].AuthoredSole;
            if (ankleJoint < finalWorld.JointCount)
            {
                const Pcmf::Transform& ankle{finalWorld.Joints[ankleJoint]};
                const Pcmf::Vector3 sole{
                    Pcmf::Add(ankle.Translation,
                              LowestSoleOffset(chain, ankle.Rotation, std::max(0.0F, Config.SoleThickness[limb])))};
                result.Ankle = ankle.Translation;
                result.Sole = sole;
                result.SoleOffset = Pcmf::Subtract(sole, ankle.Translation);
                result.Foot = state.TargetFoot;
                result.FootDraw = ankle.Rotation;
                if ((chain.HipJoint < finalWorld.JointCount) && (chain.KneeJoint < finalWorld.JointCount))
                {
                    const Pcmf::Vector3 hip{finalWorld.Joints[chain.HipJoint].Translation};
                    const Pcmf::Vector3 knee{finalWorld.Joints[chain.KneeJoint].Translation};
                    result.KneeAboveHip =
                        ((ankle.Translation.Z < (hip.Z - 0.02F)) && (knee.Z > (hip.Z + 0.01F))) ? 1U : 0U;
                }
                result.FootholdTread = (state.HasFoothold != 0U) ? state.FootholdTread : 0;
                if ((Config.TreadPitchM > 1.0e-3F) && (Config.TreadRiseM > 1.0e-4F))
                {
                    float penetration{0.0F};
                    for (std::uint32_t point{0U}; point < Pcmf::MaxSolePoints; ++point)
                    {
                        if (!IsSolePointValid(chain.SolePoints[point]))
                        {
                            continue;
                        }
                        Pcmf::Vector3 local{chain.SolePoints[point]};
                        local.Z -= std::max(0.0F, Config.SoleThickness[limb]);
                        const Pcmf::Vector3 cornerWorld{
                            Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, local))};
                        const float tread = std::floor(cornerWorld.X / Config.TreadPitchM);
                        const float treadZ{tread * Config.TreadRiseM};
                        penetration = std::max(penetration, (treadZ + Config.Skin) - cornerWorld.Z);
                    }
                    result.FootPenetrationM = std::max(0.0F, penetration);
                }
                if (InWorld != nullptr)
                {
                    result.FootBoxPenetrationM = MeasureFootBoxPenetration(*InWorld, chain, ankle);
                }
                result.Gap =
                    eval[limb].HasPlane != 0U
                        ? (Pcmf::Dot(eval[limb].FootNormal, Pcmf::Subtract(sole, eval[limb].FootPoint)) - Config.Skin)
                        : 0.0F;
                if (state.HasAnchor != 0U)
                {
                    const Pcmf::Vector3 slip{Pcmf::Subtract(sole, state.Anchor)};
                    result.AnchorSlipM = Pcmf::Length(slip);
                    result.AnchorSlipNormal = Pcmf::Dot(slip, eval[limb].FootNormal);
                    result.AnchorSlipTangent =
                        Pcmf::Length(Pcmf::Subtract(slip, Pcmf::Scale(eval[limb].FootNormal, result.AnchorSlipNormal)));
                }
                result.FootPitch = std::acos(Clamp(
                    Pcmf::Dot(Pcmf::Rotate(ankle.Rotation, Pcmf::Vector3{0.0F, 0.0F, 1.0F}), eval[limb].FootNormal),
                    -1.0F,
                    1.0F));
                state.LastAnkleWorld = ankle.Translation;
                state.HasLastAnkleWorld = 1U;
                state.LastFootDraw = ankle.Rotation;
                state.HasLastFootDraw = 1U;
                state.LastSole = sole;
                state.HasLastSole = 1U;
            }
            float worstClearance{1.0e30F};
            bool foundProbe{false};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const GroundProbeSample& sample{InGround.Limbs[limb].Probes[probe]};
                if ((sample.Hit == 0U) || (sample.Walkable == 0U) || (sample.Contact == 0U))
                {
                    continue;
                }
                worstClearance =
                    foundProbe ? std::min(worstClearance, sample.Gap - Config.Skin) : sample.Gap - Config.Skin;
                foundProbe = true;
            }
            result.ProbeClearance = foundProbe ? worstClearance : 0.0F;
            result.Clamped = 0U;
            result.SlewLimited = 0U;
            result.SlewLimitMps = Config.MaxFootSpeedMps;
            result.LockSlipM = 0.0F;
            result.LockSlipTangent = 0.0F;
            result.LockSlipNormal = 0.0F;
        }
    }

    bool ContactGrounding::IsInitialized() const noexcept
    {
        return Initialized != 0U;
    }

    float ContactGrounding::GetStandHeight() const noexcept
    {
        return (Config.StandHeight > 0.0F) ? Config.StandHeight : CalibratedStand;
    }

    const ContactGroundingConfig& ContactGrounding::GetConfig() const noexcept
    {
        return Config;
    }

    void ContactGrounding::SetGravityMps2(float InGravity) noexcept
    {
        Config.GravityMps2 = std::isfinite(InGravity) ? InGravity : 0.0F;
    }

    void ContactGrounding::SetTargetSpeedCap(float InMetersPerSecond) noexcept
    {
        Config.MaxTargetSpeedMps =
            (std::isfinite(InMetersPerSecond) && (InMetersPerSecond > 0.0F)) ? InMetersPerSecond : 0.0F;
    }

    void ContactGrounding::SetBodyColumnHeight(std::uint8_t InEnabled) noexcept
    {
        Config.UseBodyColumnHeight = (InEnabled != 0U) ? 1U : 0U;
    }

    void ContactGrounding::SetTreadGeometry(float InTreadPitchM, float InTreadRiseM) noexcept
    {
        Config.TreadPitchM = (std::isfinite(InTreadPitchM) && (InTreadPitchM > 1.0e-3F)) ? InTreadPitchM : 0.0F;
        Config.TreadRiseM =
            (Config.TreadPitchM > 0.0F) && std::isfinite(InTreadRiseM) && (InTreadRiseM > 0.0F) ? InTreadRiseM : 0.0F;
    }

    void ContactGrounding::SetStanceHeightFilterSeconds(float InSeconds) noexcept
    {
        Config.StanceHeightFilterSeconds = (std::isfinite(InSeconds) && (InSeconds > 0.0F)) ? InSeconds : 0.0F;
    }

    void ContactGrounding::SetReferencePlane(const Pcmf::Vector3& InNormal,
                                             float InOffset,
                                             std::uint8_t InEnabled) noexcept
    {
        const float length{Pcmf::Length(InNormal)};
        if ((InEnabled == 0U) || !(length > 1.0e-5F) || !std::isfinite(length) || !std::isfinite(InOffset) ||
            !(InNormal.Z > 1.0e-4F))
        {
            ReferenceNormal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            ReferenceOffset = 0.0F;
            UseReferencePlane = 0U;
            return;
        }
        ReferenceNormal = Pcmf::Scale(InNormal, 1.0F / length);
        ReferenceOffset = InOffset / length;
        UseReferencePlane = 1U;
    }
}  // namespace Cbl::Demo::PcmfLab
