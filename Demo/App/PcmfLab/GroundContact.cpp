// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file GroundContact.cpp
 * @brief Bone-anchored ground probes and support-plane grouping implementation.
 */

#include <Demo/App/PcmfLab/GroundContact.h>

#include <Demo/Reference/Host/Geometry/ReferenceGeometry.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    namespace
    {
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

        /** @return True when a sole outline point carries a calibrated offset. */
        [[nodiscard]] bool IsSolePointValid(const Pcmf::Vector3& InPoint) noexcept
        {
            return (std::fabs(InPoint.X) + std::fabs(InPoint.Y) + std::fabs(InPoint.Z)) > 1.0e-3F;
        }

        /** @return The toe or heel sole point in the ankle local frame, including the mesh offset. */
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
                // An uncalibrated outline is zero padded. Skipping those points keeps the
                // fallback reachable instead of silently anchoring the probe at the ankle.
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

        /** One support plane while the probes are grouped. */
        struct PlaneGroup
        {
            Pcmf::Vector3 Point{};
            Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};
            std::uint32_t Count{0U};
        };

        /** @return The hit probe with its plane index, or an empty sample on a miss. */
        [[nodiscard]] GroundProbeSample ProbeOne(const Pcmf::Skeleton& InSkeleton,
                                                 const Pcmf::WorldPose& InWorld,
                                                 const Pcmf::Vector3& InLocal,
                                                 std::uint32_t InBone,
                                                 std::uint32_t InJointBone,
                                                 const GroundProbeConfig& InConfig,
                                                 const Host::Geometry::ReferenceWorld& InWorldRef) noexcept
        {
            GroundProbeSample sample{};
            sample.Bone = InBone;
            if ((InBone >= InSkeleton.JointCount) || (InBone >= InWorld.JointCount))
            {
                return sample;
            }
            const Pcmf::Transform& bone{InWorld.Joints[InBone]};
            sample.Joint =
                ((InJointBone < InWorld.JointCount) ? InWorld.Joints[InJointBone].Translation : bone.Translation);
            sample.Origin = Pcmf::Add(bone.Translation, Pcmf::Rotate(bone.Rotation, InLocal));
            const Pcmf::Vector3 from{
                sample.Origin.X, sample.Origin.Y, sample.Origin.Z + std::max(0.0F, InConfig.ProbeUp)};
            const Pcmf::Vector3 to{
                sample.Origin.X, sample.Origin.Y, sample.Origin.Z - std::max(0.0F, InConfig.ProbeDown)};
            const Cbl::Kernel::Contacts::SweepHit hit{
                Host::Geometry::SweepSphere(InWorldRef, ToRaw(from), ToRaw(to), RawMeters(InConfig.ProbeRadius))};
            if ((hit.HasHit == 0U) || (hit.NormalZ <= 0))
            {
                return sample;
            }
            Pcmf::Vector3 normal{static_cast<float>(hit.NormalX) / 32767.0F,
                                 static_cast<float>(hit.NormalY) / 32767.0F,
                                 static_cast<float>(hit.NormalZ) / 32767.0F};
            normal = Pcmf::Normalize(normal);
            sample.Hit = 1U;
            sample.Point = ToVector(hit.HitPoint);
            sample.Normal = normal;
            // The sweep sphere is centred on the sole point, but the reported gap is the sole
            // distance to the hit plane. The radius only widens the sweep; it is not part of the
            // contact band.
            sample.Gap = Pcmf::Dot(normal, Pcmf::Subtract(sample.Origin, sample.Point));
            // A probe sphere that grazes the rounded corner of a stair edge reports that corner's
            // normal. The point is the tread top but the plane is nowhere on the terrain, and its
            // signed distance reads as a deep penetration of the boot beside it. A nosing is not a
            // support fact, so it stays a hit and stops being a contact.
            sample.Walkable = (normal.Z >= InConfig.SupportNormalCos) ? 1U : 0U;
            return sample;
        }
    }  // namespace

    void ClassifyGroundProbes(const GroundProbeSample* InProbes,
                              std::uint32_t InCount,
                              const GroundProbeConfig& InConfig,
                              GroundLimbContact& OutContact) noexcept
    {
        OutContact = GroundLimbContact{};
        const std::uint32_t count{std::min(InCount, GroundProbeCount)};
        const float contactClearance{std::max(0.0F, InConfig.ContactClearanceM)};
        const float penetrationLimit{std::max(0.0F, InConfig.MaxPenetrationM)};
        const float normalCos{std::clamp(InConfig.PlaneNormalCos, -1.0F, 1.0F)};
        const float residual{std::max(0.0F, InConfig.PlaneResidualM)};
        const float maxStep{std::max(0.0F, InConfig.MaxStepM)};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            OutContact.Probes[index] = InProbes[index];
            OutContact.Probes[index].Plane = -1;
            OutContact.Probes[index].PlaneDistance = 0.0F;
            OutContact.Probes[index].Contact = 0U;
        }
        // The contact band is two-sided. A probe above the band is still in the air; a probe
        // buried deeper than the walkable riser is the raw clip pose under the next tread, not a
        // support fact about the surface above it.
        std::uint32_t contacts[GroundProbeCount]{};
        std::uint32_t contactCount{0U};
        bool walkable{true};
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            GroundProbeSample& probe{OutContact.Probes[index]};
            if (probe.Hit == 0U)
            {
                probe.Walkable = 0U;
                continue;
            }
            ++OutContact.HitCount;
            if ((probe.Gap > contactClearance) || (probe.Gap < -penetrationLimit))
            {
                continue;
            }
            probe.Contact = 1U;
            ++OutContact.ContactCount;
            contacts[contactCount++] = index;
            if ((probe.Normal.Z < InConfig.WalkableCos) || (probe.Walkable == 0U))
            {
                walkable = false;
            }
        }

        if (contactCount == 0U)
        {
            OutContact.Normal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            return;
        }

        // Build the pairwise compatibility graph. A pair shares a plane when the normals agree
        // and the hit points lie within the residual of their common normal. The connected
        // components are the planes, so a chain of small undulations merges through its adjacent
        // pairs while a real riser separates. No probe is special, which makes the partition
        // independent of probe order.
        std::uint32_t parent[GroundProbeCount]{};
        for (std::uint32_t index{0U}; index < contactCount; ++index)
        {
            parent[index] = index;
        }
        const auto findRoot = [&parent](std::uint32_t InIndex) noexcept
        {
            std::uint32_t index{InIndex};
            while (parent[index] != index)
            {
                parent[index] = parent[parent[index]];
                index = parent[index];
            }
            return index;
        };
        const auto unite = [&parent, &findRoot](std::uint32_t InA, std::uint32_t InB) noexcept
        {
            const std::uint32_t rootA{findRoot(InA)};
            const std::uint32_t rootB{findRoot(InB)};
            if (rootA == rootB)
            {
                return;
            }
            if (rootA < rootB)
            {
                parent[rootB] = rootA;
            }
            else
            {
                parent[rootA] = rootB;
            }
        };
        for (std::uint32_t first{0U}; first < contactCount; ++first)
        {
            const GroundProbeSample& a{OutContact.Probes[contacts[first]]};
            for (std::uint32_t second{first + 1U}; second < contactCount; ++second)
            {
                const GroundProbeSample& b{OutContact.Probes[contacts[second]]};
                if (Pcmf::Dot(a.Normal, b.Normal) < normalCos)
                {
                    continue;
                }
                const Pcmf::Vector3 normalSum{Pcmf::Add(a.Normal, b.Normal)};
                if (Pcmf::Length(normalSum) <= 1.0e-6F)
                {
                    continue;
                }
                const Pcmf::Vector3 commonNormal{Pcmf::Normalize(normalSum)};
                const float separation{Pcmf::Dot(commonNormal, Pcmf::Subtract(b.Point, a.Point))};
                if (std::fabs(separation) <= residual)
                {
                    unite(first, second);
                }
            }
        }

        PlaneGroup groups[GroundProbeCount]{};
        std::uint32_t componentGroup[GroundProbeCount]{};
        std::uint32_t groupCount{0U};
        for (std::uint32_t index{0U}; index < contactCount; ++index)
        {
            componentGroup[index] = 0xFFFFFFFFU;
        }
        for (std::uint32_t contact{0U}; contact < contactCount; ++contact)
        {
            const std::uint32_t root{findRoot(contact)};
            if (componentGroup[root] == 0xFFFFFFFFU)
            {
                componentGroup[root] = groupCount;
                groups[groupCount] = PlaneGroup{};
                ++groupCount;
            }
            const std::uint32_t group{componentGroup[root]};
            OutContact.Probes[contacts[contact]].Plane = static_cast<std::int8_t>(group);
            ++groups[group].Count;
        }

        const auto fitGroup = [&groups, &OutContact, &contacts, contactCount](std::uint32_t InGroup) noexcept
        {
            Pcmf::Vector3 pointSum{};
            Pcmf::Vector3 normalSum{};
            std::uint32_t members{0U};
            for (std::uint32_t contact{0U}; contact < contactCount; ++contact)
            {
                const GroundProbeSample& probe{OutContact.Probes[contacts[contact]]};
                if (probe.Plane != static_cast<std::int8_t>(InGroup))
                {
                    continue;
                }
                pointSum = Pcmf::Add(pointSum, probe.Point);
                normalSum = Pcmf::Add(normalSum, probe.Normal);
                ++members;
            }
            groups[InGroup].Count = members;
            if (members == 0U)
            {
                return;
            }
            groups[InGroup].Point = Pcmf::Scale(pointSum, 1.0F / static_cast<float>(members));
            if (Pcmf::Length(normalSum) > 1.0e-6F)
            {
                groups[InGroup].Normal = Pcmf::Normalize(normalSum);
            }
        };

        // The connected-component plane is the candidate, not the final answer: a chain can
        // connect points that do not all fit their own mean plane. Split the worst member into a
        // new plane until every member lies inside both tolerances of its fitted plane.
        bool stable{false};
        while (!stable)
        {
            stable = true;
            for (std::uint32_t group{0U}; group < groupCount; ++group)
            {
                fitGroup(group);
            }
            for (std::uint32_t group{0U}; group < groupCount; ++group)
            {
                if (groups[group].Count <= 1U)
                {
                    continue;
                }
                std::uint32_t worstContact{0U};
                float worstDistance{-1.0F};
                bool hasWorst{false};
                for (std::uint32_t contact{0U}; contact < contactCount; ++contact)
                {
                    GroundProbeSample& probe{OutContact.Probes[contacts[contact]]};
                    if (probe.Plane != static_cast<std::int8_t>(group))
                    {
                        continue;
                    }
                    const float distance{
                        std::fabs(Pcmf::Dot(groups[group].Normal, Pcmf::Subtract(probe.Point, groups[group].Point)))};
                    const float alignment{Pcmf::Dot(groups[group].Normal, probe.Normal)};
                    if ((distance > (residual + 1.0e-4F)) || (alignment < (normalCos - 1.0e-4F)))
                    {
                        if (!hasWorst || (distance > worstDistance))
                        {
                            worstContact = contact;
                            worstDistance = distance;
                            hasWorst = true;
                        }
                    }
                }
                if (!hasWorst || (groupCount >= GroundProbeCount))
                {
                    continue;
                }
                OutContact.Probes[contacts[worstContact]].Plane = static_cast<std::int8_t>(groupCount);
                groups[groupCount] = PlaneGroup{};
                groups[groupCount].Count = 1U;
                groups[group].Count -= 1U;
                ++groupCount;
                stable = false;
                break;
            }
        }

        // Fit each plane from all of its members. The plane point is the mean contact point and
        // the normal is the mean surface normal, so the plane height is a property of the contact
        // set instead of the first probe that happened to open the group. The probe origins never
        // enter this step: they differ by design on a rolled foot and must not tilt or lift the
        // plane.
        for (std::uint32_t group{0U}; group < groupCount; ++group)
        {
            fitGroup(group);
        }

        // Every member now measures against the fitted plane. This is the only height a later
        // stage may consume: the three probes of a rolled foot produce three different distances
        // to one plane, never three plane heights.
        for (std::uint32_t index{0U}; index < count; ++index)
        {
            GroundProbeSample& probe{OutContact.Probes[index]};
            if ((probe.Contact == 0U) || (probe.Plane < 0) || (probe.Plane >= static_cast<std::int8_t>(groupCount)))
            {
                continue;
            }
            const PlaneGroup& group{groups[static_cast<std::uint32_t>(probe.Plane)]};
            probe.PlaneDistance = Pcmf::Dot(group.Normal, Pcmf::Subtract(probe.Origin, group.Point));
        }

        OutContact.PlaneCount = groupCount;
        for (std::uint32_t group{0U}; (group < groupCount) && (group < GroundProbeCount); ++group)
        {
            OutContact.PlaneCentre[group] = groups[group].Point;
            OutContact.PlaneNormal[group] = groups[group].Normal;
            OutContact.PlaneSize[group] = static_cast<std::uint8_t>(groups[group].Count);
        }
        OutContact.Walkable = (OutContact.ContactCount > 0U) && walkable ? 1U : 0U;
        OutContact.SamePlane = (OutContact.ContactCount <= 1U) || (groupCount <= 1U) ? 1U : 0U;
        OutContact.Mixed = (groupCount > 1U) ? 1U : 0U;
        if (groupCount == 0U)
        {
            OutContact.Normal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            OutContact.PlanePoint = Pcmf::Vector3{};
            return;
        }
        std::uint32_t primary{0U};
        for (std::uint32_t group{1U}; group < groupCount; ++group)
        {
            const bool larger{groups[group].Count > groups[primary].Count};
            // Break a count tie toward the more upward normal, not toward whichever probe was
            // processed first: a tie break on height would make the reported plane depend on the
            // foot pose again.
            const bool higher{groups[group].Count == groups[primary].Count};
            if (larger || (higher && (groups[group].Normal.Z > (groups[primary].Normal.Z + 1.0e-4F))))
            {
                primary = group;
            }
        }
        OutContact.Normal = groups[primary].Normal;
        OutContact.PlanePoint = groups[primary].Point;
        OutContact.PrimaryPlane = static_cast<std::uint8_t>(primary);
        float stepRise{0.0F};
        for (std::uint32_t group{0U}; group < groupCount; ++group)
        {
            const Pcmf::Vector3 offset{Pcmf::Subtract(groups[group].Point, groups[primary].Point)};
            stepRise = std::max(stepRise, std::fabs(Pcmf::Dot(groups[primary].Normal, offset)));
        }
        OutContact.StepRise = stepRise;
        OutContact.Climbable =
            ((OutContact.Mixed != 0U) && (OutContact.Walkable != 0U) && (stepRise > 1.0e-3F) && (stepRise <= maxStep))
                ? 1U
                : 0U;
    }

    bool GroundContact::Initialize(const Pcmf::Skeleton& InSkeleton, const GroundProbeConfig& InConfig) noexcept
    {
        Skeleton = InSkeleton;
        Config = InConfig;
        Sample = GroundContactSample{};
        Initialized = 0U;
        for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
        {
            LimbValid[limb] = 0U;
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                Anchors[limb][probe] = ProbeAnchor{};
            }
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
            if ((chain.AnkleJoint >= bindWorld.JointCount) || (chain.ToeJoint >= bindWorld.JointCount))
            {
                continue;
            }
            const float thickness{std::max(0.0F, Config.SoleThickness[limb])};
            const Pcmf::Transform& ankle{bindWorld.Joints[chain.AnkleJoint]};
            const Pcmf::Transform& toe{bindWorld.Joints[chain.ToeJoint]};
            if (chain.ContactProbesValid != 0U)
            {
                for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
                {
                    const Pcmf::ContactProbeAnchor& probeAnchor{chain.ContactProbes[probe]};
                    Anchors[limb][probe] = ProbeAnchor{probeAnchor.Bone, probeAnchor.Joint, probeAnchor.Local};
                }
                LimbValid[limb] = 1U;
                Initialized = 1U;
                continue;
            }
            const Pcmf::Vector3 heelLocal{SoleExtremeLocal(chain, false, thickness)};
            const Pcmf::Vector3 toeLocalAnkle{SoleExtremeLocal(chain, true, thickness)};
            const Pcmf::Vector3 heelWorld{Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, heelLocal))};
            const Pcmf::Vector3 toeWorld{Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, toeLocalAnkle))};
            // Fallback for a skeleton without calibrated ContactProbes: the ball sits under the
            // ball joint and follows the ball bone, with the toe sole height. The UAL path uses
            // the A/T-pose anchors instead.
            Pcmf::Vector3 ballWorld{toe.Translation.X, toe.Translation.Y, toeWorld.Z};
            Anchors[limb][0] = ProbeAnchor{chain.AnkleJoint, chain.AnkleJoint, heelLocal};
            Anchors[limb][1] =
                ProbeAnchor{chain.ToeJoint,
                            chain.ToeJoint,
                            Pcmf::Rotate(Inverse(toe.Rotation), Pcmf::Subtract(ballWorld, toe.Translation))};
            Anchors[limb][2] =
                ProbeAnchor{chain.ToeJoint,
                            chain.ToeJoint,
                            Pcmf::Rotate(Inverse(toe.Rotation), Pcmf::Subtract(toeWorld, toe.Translation))};
            LimbValid[limb] = 1U;
            Initialized = 1U;
        }
        return Initialized != 0U;
    }

    void GroundContact::Reset() noexcept
    {
        Sample = GroundContactSample{};
    }

    void GroundContact::Update(const Pcmf::Skeleton& InSkeleton,
                               const Pcmf::Pose& InPose,
                               const Pcmf::Vector3& InBodyPosition,
                               float InBodyYaw,
                               const Host::Geometry::ReferenceWorld& InWorld,
                               std::uint64_t InTick,
                               const Pcmf::Vector3* InBootSoles) noexcept
    {
        Sample = GroundContactSample{};
        Sample.Tick = InTick;
        if ((Initialized == 0U) || (InSkeleton.JointCount == 0U) || (InSkeleton.LimbCount == 0U))
        {
            return;
        }
        Pcmf::WorldPose world{};
        Pcmf::EvaluateFk(InSkeleton, InPose, InBodyPosition, InBodyYaw, world);
        if (world.JointCount == 0U)
        {
            return;
        }
        const std::uint32_t limbCount{std::min<std::uint32_t>(InSkeleton.LimbCount, GroundProbeLimbCount)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            GroundProbeSample probes[GroundProbeCount]{};
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const ProbeAnchor& anchor{Anchors[limb][probe]};
                probes[probe] = ProbeOne(InSkeleton, world, anchor.Local, anchor.Bone, anchor.Joint, Config, InWorld);
            }
            ClassifyGroundProbes(probes, GroundProbeCount, Config, Sample.Limbs[limb]);
            // The support column is one downward sweep at the ankle. The leading (toe) column
            // is swept separately: a boot that straddles a stair edge hits the riser with the
            // ankle line but the toe line already reports the next tread, and that surface is
            // where the boot is heading. The plant and body plane stay the ankle column so a
            // landing foot is not lifted by the tread it is about to stand on.
            GroundLimbContact& contact{Sample.Limbs[limb]};
            const float up{std::max(0.0F, Config.ProbeUp)};
            const float down{std::max(0.0F, Config.ProbeDown)};
            const auto radius{RawMeters(std::max(Config.ProbeRadius, 0.030F))};
            const auto sweepColumn = [&InWorld, up, down, radius, this](const Pcmf::Vector3& InOrigin,
                                                                        Pcmf::Vector3& OutPoint,
                                                                        Pcmf::Vector3& OutNormal) noexcept
            {
                const Cbl::Kernel::Contacts::SweepHit hit{
                    Host::Geometry::SweepSphere(InWorld,
                                                ToRaw(Pcmf::Vector3{InOrigin.X, InOrigin.Y, InOrigin.Z + up}),
                                                ToRaw(Pcmf::Vector3{InOrigin.X, InOrigin.Y, InOrigin.Z - down}),
                                                radius)};
                if ((hit.HasHit == 0U) || (hit.NormalZ <= 0))
                {
                    return false;
                }
                const Pcmf::Vector3 normal{Pcmf::Normalize(Pcmf::Vector3{static_cast<float>(hit.NormalX) / 32767.0F,
                                                                         static_cast<float>(hit.NormalY) / 32767.0F,
                                                                         static_cast<float>(hit.NormalZ) / 32767.0F})};
                if (normal.Z < Config.WalkableCos)
                {
                    return false;
                }
                OutPoint = ToVector(hit.HitPoint);
                // A column that grazes a stair nosing reports the rounded corner's normal, which
                // is nowhere on the terrain. The hit point is still the tread top, so keep the
                // height and drop the tilt: the boot rests on the tread, not on the edge.
                OutNormal = (normal.Z >= Config.SupportNormalCos) ? normal : Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                return true;
            };
            const std::uint32_t ankleJoint{InSkeleton.Limbs[limb].AnkleJoint};
            if (ankleJoint < world.JointCount)
            {
                if (sweepColumn(world.Joints[ankleJoint].Translation, contact.SupportPoint, contact.SupportNormal))
                {
                    contact.SupportHit = 1U;
                }
            }
            if (sweepColumn(probes[2].Origin, contact.LeadingPoint, contact.LeadingNormal))
            {
                contact.LeadingHit = 1U;
            }
            if ((contact.SupportHit == 0U) && (contact.LeadingHit != 0U))
            {
                contact.SupportPoint = contact.LeadingPoint;
                contact.SupportNormal = contact.LeadingNormal;
                contact.SupportHit = 1U;
            }
            // The boot column: one sweep under the drawn sole. The ankle column sits behind the
            // boot's nose and reports the tread the boot is leaving, one riser low on an ascent;
            // the sole point is the boot's own contact patch, so the surface under it is the tread
            // the boot rests on. Its sweep is shallow because it only has to find the surface the
            // boot already stands near.
            if (InBootSoles != nullptr)
            {
                const Pcmf::Vector3& bootSole{InBootSoles[limb]};
                const auto bootRadius{RawMeters(std::max(Config.ProbeRadius, 0.020F))};
                const Cbl::Kernel::Contacts::SweepHit hit{
                    Host::Geometry::SweepSphere(InWorld,
                                                ToRaw(Pcmf::Vector3{bootSole.X, bootSole.Y, bootSole.Z + 0.100F}),
                                                ToRaw(Pcmf::Vector3{bootSole.X, bootSole.Y, bootSole.Z - 0.300F}),
                                                bootRadius)};
                if ((hit.HasHit != 0U) && (hit.NormalZ > 0))
                {
                    const Pcmf::Vector3 normal{
                        Pcmf::Normalize(Pcmf::Vector3{static_cast<float>(hit.NormalX) / 32767.0F,
                                                      static_cast<float>(hit.NormalY) / 32767.0F,
                                                      static_cast<float>(hit.NormalZ) / 32767.0F})};
                    if (normal.Z >= Config.WalkableCos)
                    {
                        contact.BootPoint = ToVector(hit.HitPoint);
                        contact.BootNormal =
                            (normal.Z >= Config.SupportNormalCos) ? normal : Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                        contact.BootHit = 1U;
                        contact.BootGap = Pcmf::Dot(contact.BootNormal, Pcmf::Subtract(bootSole, contact.BootPoint));
                    }
                }
            }
        }
        // The body-centre column is the terrain-following fact while both boots are airborne. It
        // samples a small cross around the body: a single wide sphere catches the next tread at
        // every edge and lifts the body one riser too high, while a single narrow one misses the
        // tread at a nosing. A continuous surface reports one height across the cross; a step
        // reports two, and the lower one is the tread the body is leaving, which keeps the pelvis
        // descending with the staircase instead of floating above it. The column only needs the
        // height below the body, so a diagonal contact is reported as a horizontal plane.
        {
            const float up{std::max(0.0F, Config.ProbeUp)};
            const float down{std::max({std::max(0.0F, Config.ProbeDown), std::max(0.0F, Config.BodyProbeDownM), 0.0F})};
            const float forwardX{std::cos(InBodyYaw)};
            const float forwardY{std::sin(InBodyYaw)};
            const float rightX{-forwardY};
            const float rightY{forwardX};
            constexpr float SampleOffsetM{0.120F};
            const Pcmf::Vector3 offsets[5]{Pcmf::Vector3{0.0F, 0.0F, 0.0F},
                                           Pcmf::Vector3{SampleOffsetM * forwardX, SampleOffsetM * forwardY, 0.0F},
                                           Pcmf::Vector3{-SampleOffsetM * forwardX, -SampleOffsetM * forwardY, 0.0F},
                                           Pcmf::Vector3{SampleOffsetM * rightX, SampleOffsetM * rightY, 0.0F},
                                           Pcmf::Vector3{-SampleOffsetM * rightX, -SampleOffsetM * rightY, 0.0F}};
            Pcmf::Vector3 points[5]{};
            Pcmf::Vector3 normals[5]{};
            bool hits[5]{};
            float lowestHit{1.0e30F};
            float highestHit{-1.0e30F};
            for (std::uint32_t sample{0U}; sample < 5U; ++sample)
            {
                const Pcmf::Vector3 origin{
                    InBodyPosition.X + offsets[sample].X, InBodyPosition.Y + offsets[sample].Y, InBodyPosition.Z + up};
                const Cbl::Kernel::Contacts::SweepHit hit{
                    Host::Geometry::SweepSphere(InWorld,
                                                ToRaw(origin),
                                                ToRaw(Pcmf::Vector3{origin.X, origin.Y, origin.Z - up - down}),
                                                RawMeters(std::max(Config.ProbeRadius, 0.030F)))};
                if ((hit.HasHit == 0U) || (hit.NormalZ <= 0))
                {
                    continue;
                }
                Pcmf::Vector3 normal{Pcmf::Normalize(Pcmf::Vector3{static_cast<float>(hit.NormalX) / 32767.0F,
                                                                   static_cast<float>(hit.NormalY) / 32767.0F,
                                                                   static_cast<float>(hit.NormalZ) / 32767.0F})};
                if (normal.Z < Config.SupportNormalCos)
                {
                    normal = Pcmf::Vector3{0.0F, 0.0F, 1.0F};
                }
                points[sample] = ToVector(hit.HitPoint);
                normals[sample] = normal;
                hits[sample] = true;
                lowestHit = std::min(lowestHit, points[sample].Z);
                highestHit = std::max(highestHit, points[sample].Z);
            }
            if (lowestHit <= highestHit)
            {
                const bool stepped{(highestHit - lowestHit) > 0.100F};
                std::uint32_t chosen{5U};
                for (std::uint32_t sample{0U}; sample < 5U; ++sample)
                {
                    if (!hits[sample])
                    {
                        continue;
                    }
                    if (chosen == 5U)
                    {
                        chosen = sample;
                        continue;
                    }
                    const bool better =
                        stepped ? (points[sample].Z < points[chosen].Z) : (points[sample].Z > points[chosen].Z);
                    if (better)
                    {
                        chosen = sample;
                    }
                }
                if (chosen < 5U)
                {
                    Sample.BodySupportPoint = points[chosen];
                    Sample.BodySupportNormal = normals[chosen];
                    Sample.BodySupportHit = 1U;
                }
            }
        }
    }

    bool GroundContact::IsInitialized() const noexcept
    {
        return Initialized != 0U;
    }

    const GroundContactSample& GroundContact::GetSample() const noexcept
    {
        return Sample;
    }

    bool GroundContact::EvaluateProbes(const Pcmf::WorldPose& InWorld,
                                       GroundProbePose (&Out)[GroundProbeLimbCount][GroundProbeCount]) const noexcept
    {
        bool any{false};
        for (std::uint32_t limb{0U}; limb < GroundProbeLimbCount; ++limb)
        {
            if (LimbValid[limb] == 0U)
            {
                continue;
            }
            for (std::uint32_t probe{0U}; probe < GroundProbeCount; ++probe)
            {
                const ProbeAnchor& anchor{Anchors[limb][probe]};
                if (anchor.Bone >= InWorld.JointCount)
                {
                    continue;
                }
                const Pcmf::Transform& bone{InWorld.Joints[anchor.Bone]};
                Out[limb][probe].Origin = Pcmf::Add(bone.Translation, Pcmf::Rotate(bone.Rotation, anchor.Local));
                Out[limb][probe].Joint =
                    (anchor.Joint < InWorld.JointCount) ? InWorld.Joints[anchor.Joint].Translation : bone.Translation;
                any = true;
            }
        }
        return any;
    }
}  // namespace Cbl::Demo::PcmfLab
