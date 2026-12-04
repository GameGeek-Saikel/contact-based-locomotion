// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Solve.cpp
 * @brief Two-bone contact solve, anchor lifecycle, force feedback, aim split, and display.
 */

#include <Cbl/Animation/Pcmf/Solve.h>

#include <algorithm>
#include <cmath>

namespace Cbl::Pcmf
{
    namespace
    {
        constexpr float Pi{3.14159265358979323846F};

        constexpr float PositionQuantum{4096.0F};

        constexpr float AngleQuantum{65536.0F};

        constexpr float FractionOne{32767.0F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float MetersFromRaw(Coupling::MotionPosition InRaw) noexcept
        {
            return static_cast<float>(InRaw) / PositionQuantum;
        }

        [[nodiscard]] Coupling::MotionPosition RawFromMeters(float InMeters) noexcept
        {
            return static_cast<Coupling::MotionPosition>(
                std::lround(Clamp(InMeters, -128.0F, 127.0F) * PositionQuantum));
        }

        [[nodiscard]] Coupling::MotionAngle RawFromRadians(float InRadians) noexcept
        {
            return static_cast<Coupling::MotionAngle>(std::lround(InRadians * AngleQuantum));
        }

        [[nodiscard]] Quaternion Inverse(const Quaternion& InValue) noexcept
        {
            return Quaternion{-InValue.X, -InValue.Y, -InValue.Z, InValue.W};
        }

        /** @return Unit quaternion rotating \p InFrom onto \p InTo. */
        [[nodiscard]] Quaternion FromTo(const Vector3& InFrom,
                                        const Vector3& InTo,
                                        const Vector3& InFallbackAxis) noexcept
        {
            const Vector3 from{Normalize(InFrom)};
            const Vector3 to{Normalize(InTo)};
            if ((Length(from) <= 1.0e-5F) || (Length(to) <= 1.0e-5F))
            {
                return Quaternion{};
            }
            const float alignment{Clamp(Dot(from, to), -1.0F, 1.0F)};
            if (alignment > 0.99999F)
            {
                return Quaternion{};
            }
            if (alignment < -0.99999F)
            {
                return FromAxisAngle(InFallbackAxis, Pi);
            }
            const Vector3 axis{Cross(from, to)};
            return Normalize(Quaternion{axis.X, axis.Y, axis.Z, 1.0F + alignment});
        }

        /** @return A rotation whose local X/Y/Z map to right/forward/up. */
        [[nodiscard]] Quaternion FromBasis(const Vector3& InRight,
                                           const Vector3& InForward,
                                           const Vector3& InUp) noexcept
        {
            const Vector3 right{Normalize(InRight)};
            const Vector3 forward{Normalize(InForward)};
            const Vector3 up{Normalize(InUp)};
            const float m00{right.X};
            const float m01{forward.X};
            const float m02{up.X};
            const float m10{right.Y};
            const float m11{forward.Y};
            const float m12{up.Y};
            const float m20{right.Z};
            const float m21{forward.Z};
            const float m22{up.Z};
            const float trace{m00 + m11 + m22};
            Quaternion result{};
            if (trace > 0.0F)
            {
                const float scale{std::sqrt(trace + 1.0F) * 2.0F};
                result = Quaternion{(m21 - m12) / scale, (m02 - m20) / scale, (m10 - m01) / scale, 0.25F * scale};
            }
            else if ((m00 > m11) && (m00 > m22))
            {
                const float scale{std::sqrt(1.0F + m00 - m11 - m22) * 2.0F};
                result = Quaternion{0.25F * scale, (m01 + m10) / scale, (m02 + m20) / scale, (m21 - m12) / scale};
            }
            else if (m11 > m22)
            {
                const float scale{std::sqrt(1.0F + m11 - m00 - m22) * 2.0F};
                result = Quaternion{(m01 + m10) / scale, 0.25F * scale, (m12 + m21) / scale, (m02 - m20) / scale};
            }
            else
            {
                const float scale{std::sqrt(1.0F + m22 - m00 - m11) * 2.0F};
                result = Quaternion{(m02 + m20) / scale, (m12 + m21) / scale, 0.25F * scale, (m10 - m01) / scale};
            }
            return Normalize(result);
        }

        void AddLocalRotation(Pose& InOutPose, std::uint32_t InJoint, const Vector3& InAxis, float InRadians) noexcept
        {
            if (InJoint >= InOutPose.JointCount)
            {
                return;
            }
            InOutPose.Joints[InJoint].Rotation =
                Normalize(Multiply(InOutPose.Joints[InJoint].Rotation, FromAxisAngle(InAxis, InRadians)));
        }

        [[nodiscard]] bool IsFiniteVector(const Vector3& InValue) noexcept
        {
            return std::isfinite(InValue.X) && std::isfinite(InValue.Y) && std::isfinite(InValue.Z);
        }

        [[nodiscard]] bool IsFiniteQuaternion(const Quaternion& InValue) noexcept
        {
            return std::isfinite(InValue.X) && std::isfinite(InValue.Y) && std::isfinite(InValue.Z) &&
                   std::isfinite(InValue.W);
        }

        [[nodiscard]] Vector3 BodyForward(const Coupling::MotionQuery& InQuery) noexcept
        {
            const Vector3 facing{static_cast<float>(InQuery.BodyFacing.X) / FractionOne,
                                 static_cast<float>(InQuery.BodyFacing.Y) / FractionOne,
                                 0.0F};
            const Vector3 normalized{Normalize(facing)};
            if (Length(normalized) <= 1.0e-5F)
            {
                return Vector3{1.0F, 0.0F, 0.0F};
            }
            return normalized;
        }

        [[nodiscard]] Vector3 BodyRight(const Coupling::MotionQuery& InQuery) noexcept
        {
            const Vector3 forward{BodyForward(InQuery)};
            return Vector3{-forward.Y, forward.X, 0.0F};
        }

        [[nodiscard]] float BodyYaw(const Coupling::MotionQuery& InQuery) noexcept
        {
            const Vector3 forward{BodyForward(InQuery)};
            return std::atan2(forward.Y, forward.X);
        }

        [[nodiscard]] std::uint32_t FindSupportIndex(const Coupling::MotionQuery& InQuery,
                                                     std::uint32_t InLimb) noexcept
        {
            const std::uint32_t supportCount{std::min(InQuery.MotionSupportCount, Coupling::MaxMotionSupports)};
            if (supportCount == 0U)
            {
                return 0xFFFFFFFFU;
            }
            for (std::uint32_t index{0U}; index < supportCount; ++index)
            {
                if (InQuery.MotionSupports[index].Channel == InLimb)
                {
                    return index;
                }
            }
            return (InLimb < supportCount) ? InLimb : 0U;
        }

        [[nodiscard]] bool FindSupportFrame(const Coupling::MotionQuery& InQuery,
                                            std::uint32_t InLimb,
                                            Vector3& OutPoint,
                                            Vector3& OutNormal) noexcept
        {
            const std::uint32_t index{FindSupportIndex(InQuery, InLimb)};
            if (index == 0xFFFFFFFFU)
            {
                return false;
            }
            const Coupling::MotionSupport& support{InQuery.MotionSupports[index]};
            OutPoint =
                Vector3{MetersFromRaw(support.Point.X), MetersFromRaw(support.Point.Y), MetersFromRaw(support.Point.Z)};
            const Vector3 normal{static_cast<float>(support.Normal.X) / FractionOne,
                                 static_cast<float>(support.Normal.Y) / FractionOne,
                                 static_cast<float>(support.Normal.Z) / FractionOne};
            const Vector3 normalized{Normalize(normal)};
            OutNormal = (Length(normalized) <= 1.0e-5F) ? Vector3{0.0F, 0.0F, 1.0F} : normalized;
            return true;
        }

        /** @return The lowest loaded contact point for \p InLimb; false when none. */
        [[nodiscard]] bool FindContactPoint(const Coupling::MotionQuery& InQuery,
                                            std::uint32_t InLimb,
                                            Vector3& OutPoint) noexcept
        {
            const std::uint32_t pointCount{std::min(InQuery.ContactPointCount, Coupling::MaxContactPoints)};
            bool found{false};
            float lowest{0.0F};
            for (std::uint32_t index{0U}; index < pointCount; ++index)
            {
                const Coupling::MotionContactPoint& point{InQuery.ContactPoints[index]};
                if ((point.LimbId != InLimb) || (point.Loaded == 0U))
                {
                    continue;
                }
                const Vector3 candidate{
                    MetersFromRaw(point.Point.X), MetersFromRaw(point.Point.Y), MetersFromRaw(point.Point.Z)};
                if (!found || (candidate.Z < lowest))
                {
                    lowest = candidate.Z;
                    OutPoint = candidate;
                    found = true;
                }
            }
            return found;
        }

        /** @return The foot world rotation from the support normal and body facing. */
        [[nodiscard]] Quaternion FootRotation(const Vector3& InNormal,
                                              const Vector3& InBodyForward,
                                              float InPitch,
                                              float InRoll) noexcept
        {
            const Vector3 up{Normalize(InNormal)};
            const Vector3 flatForward{Subtract(InBodyForward, Scale(up, Dot(InBodyForward, up)))};
            Vector3 forward{Normalize(flatForward)};
            if (Length(forward) <= 1.0e-5F)
            {
                forward = Vector3{1.0F, 0.0F, 0.0F};
            }
            // L 帧的脚局部基是 (前, 右, 上)，行列式 +1；右向 = 代数叉积(上, 前)。
            const Vector3 right{Normalize(Cross(up, forward))};
            Quaternion rotation{FromBasis(forward, right, up)};
            // 局部 X 是前向、Y 是右向：pitch 绕右轴（Y），roll 绕前轴（X）。
            rotation = Normalize(Multiply(rotation, FromAxisAngle(Vector3{0.0F, 1.0F, 0.0F}, InPitch)));
            rotation = Normalize(Multiply(rotation, FromAxisAngle(Vector3{1.0F, 0.0F, 0.0F}, InRoll)));
            return rotation;
        }

        /** One two-bone IK result. */
        struct IkResult
        {
            Quaternion ThighWorld{};

            Quaternion ShinWorld{};

            Quaternion HipLocal{};

            Quaternion KneeLocal{};

            Quaternion AnkleLocal{};

            Vector3 KneeWorld{};

            Vector3 AnkleWorld{};

            std::uint8_t Clamped{0U};
        };

        /** Analytic two-bone IK with a hard reach clamp. */
        void SolveTwoBone(const Vector3& InHip,
                          const Quaternion& InPelvisWorldRotation,
                          const Vector3& InAnkleTarget,
                          const Quaternion& InFootWorldRotation,
                          float InThighLength,
                          float InShinLength,
                          float InReachScale,
                          const Vector3& InPole,
                          IkResult& OutResult) noexcept
        {
            const Vector3 toTarget{Subtract(InAnkleTarget, InHip)};
            const float distance{Length(toTarget)};
            const Vector3 direction{(distance > 1.0e-5F) ? Scale(toTarget, 1.0F / distance)
                                                         : Vector3{0.0F, 0.0F, -1.0F}};
            const float minimumReach{std::max(std::abs(InThighLength - InShinLength) + 0.005F, 0.02F)};
            const float maximumReach{(InThighLength + InShinLength) * InReachScale};
            OutResult.Clamped = ((distance > (maximumReach + 1.0e-4F)) || (distance < minimumReach)) ? 1U : 0U;
            const float reach{Clamp(distance, minimumReach, maximumReach)};
            const float along{(InThighLength * InThighLength - InShinLength * InShinLength + reach * reach) /
                              (2.0F * std::max(reach, 1.0e-5F))};
            const float heightSquared{std::max((InThighLength * InThighLength) - (along * along), 0.0F)};
            const float height{std::sqrt(heightSquared)};
            Vector3 pole{Subtract(InPole, Scale(direction, Dot(InPole, direction)))};
            if (Length(pole) <= 1.0e-5F)
            {
                pole = Subtract(Vector3{0.0F, 0.0F, 1.0F}, Scale(direction, Dot(Vector3{0.0F, 0.0F, 1.0F}, direction)));
            }
            if (Length(pole) <= 1.0e-5F)
            {
                pole = Subtract(Vector3{1.0F, 0.0F, 0.0F}, Scale(direction, Dot(Vector3{1.0F, 0.0F, 0.0F}, direction)));
            }
            pole = Normalize(pole);
            OutResult.KneeWorld = Add(InHip, Add(Scale(direction, along), Scale(pole, height)));
            OutResult.AnkleWorld = Add(InHip, Scale(direction, reach));
            const Vector3 thighDirection{Normalize(Subtract(OutResult.KneeWorld, InHip))};
            const Vector3 shinDirection{Normalize(Subtract(OutResult.AnkleWorld, OutResult.KneeWorld))};
            OutResult.ThighWorld = FromTo(Vector3{0.0F, 0.0F, -1.0F}, thighDirection, InPole);
            OutResult.ShinWorld = FromTo(Vector3{0.0F, 0.0F, -1.0F}, shinDirection, InPole);
            OutResult.HipLocal = Normalize(Multiply(Inverse(InPelvisWorldRotation), OutResult.ThighWorld));
            OutResult.KneeLocal = Normalize(Multiply(Inverse(OutResult.ThighWorld), OutResult.ShinWorld));
            OutResult.AnkleLocal = Normalize(Multiply(Inverse(OutResult.ShinWorld), InFootWorldRotation));
        }

        /** @return The lowest sole point of \p InChain in world space. */
        [[nodiscard]] Vector3 LowestSolePoint(const LimbChain& InChain, const WorldPose& InWorld) noexcept
        {
            Vector3 lowest{};
            bool found{false};
            if (InChain.AnkleJoint >= InWorld.JointCount)
            {
                return lowest;
            }
            const Transform& ankle{InWorld.Joints[InChain.AnkleJoint]};
            for (std::uint32_t point{0U}; point < MaxSolePoints; ++point)
            {
                const Vector3 local{InChain.SolePoints[point]};
                if ((local.X == 0.0F) && (local.Y == 0.0F) && (local.Z == 0.0F))
                {
                    continue;
                }
                const Vector3 world{Add(ankle.Translation, Rotate(ankle.Rotation, local))};
                if (!found || (world.Z < lowest.Z))
                {
                    lowest = world;
                    found = true;
                }
            }
            if (!found)
            {
                lowest = ankle.Translation;
            }
            return lowest;
        }

    }  // namespace

    void ContactSolver::Release(AnchorSlot& InOutSlot, Coupling::AnchorReleaseReason InReason) noexcept
    {
        InOutSlot.Valid = 0U;
        InOutSlot.ReleaseReason = static_cast<std::uint8_t>(InReason);
    }

    void ContactSolver::Reset() noexcept
    {
        for (AnchorSlot& anchor : Anchors_)
        {
            anchor = AnchorSlot{};
        }
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            FilteredNormal_[limb] = 0.0F;
            FilteredTangential_[limb] = 0.0F;
        }
        PreviousRootHeight_ = 0.0F;
        DisplayResidualZ_ = 0.0F;
        PlantDisplayLedgerZ_ = 0.0F;
        Initialized_ = 0U;
    }

    void ContactSolver::Solve(const SolveInput& InInput,
                              const SolveSettings& InSettings,
                              SolveOutput& OutOutput) noexcept
    {
        OutOutput = SolveOutput{};
        if ((InInput.SkeletonData == nullptr) || (InInput.Query == nullptr) || (InInput.Pattern == nullptr) ||
            (InInput.Phase == nullptr) || (InInput.BasePose == nullptr))
        {
            return;
        }
        const Skeleton& skeleton{*InInput.SkeletonData};
        const Coupling::MotionQuery& query{*InInput.Query};
        const PhaseEstimate& phase{*InInput.Phase};
        const Pose& basePose{*InInput.BasePose};
        const std::uint32_t limbCount{
            std::min(std::min(query.LimbCount, skeleton.LimbCount), Coupling::MaxMotionLimbs)};
        const float massKg{(query.MassGrams > 0U) ? (static_cast<float>(query.MassGrams) / 1000.0F)
                                                  : InSettings.DefaultMassKg};
        const float bodyWeight{std::max(massKg * InSettings.Gravity, 1.0F)};
        const Vector3 bodyForward{BodyForward(query)};
        const Vector3 bodyRight{BodyRight(query)};
        const float rootYaw{BodyYaw(query)};

        Pose pose{basePose};
        if ((pose.JointCount == 0U) || (pose.JointCount > MaxSkeletonJoints))
        {
            pose = MakeBindPose(skeleton);
        }
        pose.JointCount = skeleton.JointCount;

        // Force feedback: filter, deadband, and clamp the kernel's per-limb drive channels.
        // A drive impulse is an impulse, not a force; dividing by the tick length and the body
        // weight gives the same normalized scale the pose response is authored against.
        const float deltaSeconds{
            (query.DeltaMicroseconds > 0U) ? (static_cast<float>(query.DeltaMicroseconds) * 1.0e-6F) : (1.0F / 60.0F)};
        const float weightImpulse{std::max(bodyWeight * deltaSeconds, 1.0e-6F)};
        constexpr float impulseQuantum{65536.0F};
        const float slipLimit{std::max(InSettings.SlipLimit, 1.0e-3F)};
        float filteredNormal[Coupling::MaxMotionLimbs]{};
        float filteredTangential[Coupling::MaxMotionLimbs]{};
        float normalizedSlip[Coupling::MaxMotionLimbs]{};
        float loadSum{0.0F};
        float phaseRateResponse{0.0F};
        bool forceClamped{false};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const Coupling::MotionLimb& data{query.Limbs[limb]};
            // The drive block is the only per-limb physical channel; the pose response reads it
            // directly instead of inventing a force.
            const float normal{static_cast<float>(data.NormalLoad) / 1024.0F / bodyWeight};
            const float tangential{std::abs(static_cast<float>(data.DeliveredImpulse) / impulseQuantum) /
                                   weightImpulse};
            const float slip{Clamp((static_cast<float>(data.Slip) / PositionQuantum) / slipLimit, 0.0F, 2.0F)};
            const float alpha{Clamp(InSettings.ForceFilterAlpha, 0.0F, 1.0F)};
            FilteredNormal_[limb] += (normal - FilteredNormal_[limb]) * alpha;
            FilteredTangential_[limb] += (tangential - FilteredTangential_[limb]) * alpha;
            float effectiveNormal{FilteredNormal_[limb]};
            if (std::abs(effectiveNormal) < InSettings.ForceDeadband)
            {
                effectiveNormal = 0.0F;
            }
            filteredNormal[limb] = Clamp(effectiveNormal, -2.0F, 2.0F);
            filteredTangential[limb] = Clamp(FilteredTangential_[limb], 0.0F, 2.0F);
            normalizedSlip[limb] = Clamp(slip, 0.0F, 2.0F);
            if ((effectiveNormal != FilteredNormal_[limb]) || (filteredTangential[limb] != FilteredTangential_[limb]))
            {
                forceClamped = true;
            }
            loadSum += std::max(filteredNormal[limb], 0.0F);
        }
        const float loadedCount{static_cast<float>(std::max(limbCount, 1U))};
        const float averageLoad{loadSum / loadedCount};
        const float crouch{Clamp(0.5F * InSettings.MaxCrouch * averageLoad, 0.0F, InSettings.MaxCrouch)};
        const float asymmetry{Clamp((filteredNormal[0]) - ((limbCount > 1U) ? filteredNormal[1] : 0.0F), -2.0F, 2.0F)};
        const float lateralLocal{Clamp(
            -0.5F * InSettings.MaxPelvisShift * asymmetry, -InSettings.MaxPelvisShift, InSettings.MaxPelvisShift)};
        const float torsoLean{Clamp(0.10F * averageLoad, 0.0F, InSettings.MaxTorsoLean)};
        const float swingKneeFlexion{Clamp(0.20F * averageLoad, 0.0F, 0.30F)};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const float sideSign{(limb == 0U) ? -1.0F : 1.0F};
            const float pitch{Clamp((0.20F * filteredNormal[limb]) + (0.30F * filteredTangential[limb]),
                                    -InSettings.MaxForcePitch,
                                    InSettings.MaxForcePitch)};
            const float roll{Clamp((0.15F * asymmetry * sideSign) + (0.25F * normalizedSlip[limb]),
                                   -InSettings.MaxForceRoll,
                                   InSettings.MaxForceRoll)};
            const float rateContribution{
                Clamp(InSettings.ForcePhaseGain * ((0.6F * filteredTangential[limb]) + (0.3F * normalizedSlip[limb])),
                      -InSettings.ForcePhaseGain,
                      InSettings.ForcePhaseGain)};
            phaseRateResponse += rateContribution;
            Coupling::MotionForceResponse& response{OutOutput.ForceResponse[limb]};
            response.PelvisOffset = Coupling::MotionVector{
                RawFromMeters(sideSign * 0.5F * InSettings.MaxPelvisShift * filteredNormal[limb]),
                0,
                RawFromMeters(-0.5F * crouch)};
            response.PoseOffset = Coupling::MotionVector{0, 0, RawFromMeters(-0.25F * crouch)};
            response.PhaseRateResponse = RawFromRadians(rateContribution);
            response.FootPitch = RawFromRadians(pitch);
            response.FootRoll = RawFromRadians(roll);
            response.KneeFlexion = RawFromRadians(-(0.20F * filteredNormal[limb]) - swingKneeFlexion);
            response.TorsoLean = RawFromRadians(-torsoLean);
            response.Flags = forceClamped ? 2U : 1U;
        }
        phaseRateResponse =
            Clamp(phaseRateResponse, -2.0F * InSettings.ForcePhaseGain, 2.0F * InSettings.ForcePhaseGain);
        OutOutput.PhaseRateResponse = phaseRateResponse;
        OutOutput.ForceResponseScale = Clamp(averageLoad, 0.0F, 2.0F);

        // Aim distribution across pelvis, spine, neck, and head, each within its limit.
        const float aimOffset{
            Clamp(static_cast<float>(query.AimYaw) / AngleQuantum, -InSettings.MaxAimYaw, InSettings.MaxAimYaw)};
        const float aimPelvis{
            Clamp(aimOffset * InSettings.AimWeightPelvis, -InSettings.AimLimitPelvis, InSettings.AimLimitPelvis)};
        const float aimSpine{
            Clamp(aimOffset * InSettings.AimWeightSpine, -InSettings.AimLimitSpine, InSettings.AimLimitSpine)};
        const float aimNeck{
            Clamp(aimOffset * InSettings.AimWeightNeck, -InSettings.AimLimitNeck, InSettings.AimLimitNeck)};
        const float aimHead{
            Clamp(aimOffset * InSettings.AimWeightHead, -InSettings.AimLimitHead, InSettings.AimLimitHead)};
        AddLocalRotation(pose, 0U, Vector3{0.0F, 0.0F, 1.0F}, aimPelvis);
        AddLocalRotation(pose, 1U, Vector3{0.0F, 0.0F, 1.0F}, aimSpine);
        AddLocalRotation(pose, 3U, Vector3{0.0F, 0.0F, 1.0F}, aimNeck);
        AddLocalRotation(pose, 4U, Vector3{0.0F, 0.0F, 1.0F}, aimHead);
        // 局部 X 前、Y 右：侧倾绕前轴（X），躯干前倾绕右轴（Y）。
        AddLocalRotation(pose, 0U, Vector3{1.0F, 0.0F, 0.0F}, -lateralLocal * 1.5F);
        AddLocalRotation(pose, 1U, Vector3{0.0F, 1.0F, 0.0F}, -torsoLean);
        OutOutput.AimDistribution[0] = aimPelvis;
        OutOutput.AimDistribution[1] = aimSpine;
        OutOutput.AimDistribution[2] = 0.0F;
        OutOutput.AimDistribution[3] = aimNeck;
        OutOutput.AimDistribution[4] = aimHead;
        OutOutput.AimYawApplied = aimPelvis + aimSpine + aimNeck + aimHead;

        // Gather support geometry and contact evidence.
        Vector3 supportPoint[Coupling::MaxMotionLimbs]{};
        Vector3 supportNormal[Coupling::MaxMotionLimbs]{};
        bool hasSupport[Coupling::MaxMotionLimbs]{};
        bool anySupport{false};
        bool anyContact{false};
        float lowestSupport{0.0F};
        bool hasHeight{false};
        const std::uint32_t supportCount{std::min(query.MotionSupportCount, Coupling::MaxMotionSupports)};
        for (std::uint32_t support{0U}; support < supportCount; ++support)
        {
            const float height{MetersFromRaw(query.MotionSupports[support].Point.Z)};
            if (!hasHeight)
            {
                lowestSupport = height;
                hasHeight = true;
            }
            else
            {
                lowestSupport = std::min(lowestSupport, height);
            }
        }
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            hasSupport[limb] = FindSupportFrame(query, limb, supportPoint[limb], supportNormal[limb]);
            if (!hasSupport[limb])
            {
                supportPoint[limb] = Vector3{};
                supportNormal[limb] = Vector3{0.0F, 0.0F, 1.0F};
            }
            anySupport = anySupport || hasSupport[limb];
            if (FindContactPoint(query, limb, supportPoint[limb]))
            {
                anyContact = true;
            }
        }
        for (std::uint32_t point{0U}; point < std::min(query.ContactPointCount, Coupling::MaxContactPoints); ++point)
        {
            if (query.ContactPoints[point].Loaded == 0U)
            {
                continue;
            }
            const float height{MetersFromRaw(query.ContactPoints[point].Point.Z)};
            if (!hasHeight)
            {
                lowestSupport = height;
                hasHeight = true;
            }
            else
            {
                lowestSupport = std::min(lowestSupport, height);
            }
        }

        // Update anchors and choose the foot target for each limb.
        const std::uint32_t planSupportIndex{
            (InInput.PlanValid != 0U && InInput.AppliedPlan != nullptr &&
             (query.Tick >= InInput.AppliedPlan->PlanValidFrom))
                ? static_cast<std::uint32_t>(query.Tick - InInput.AppliedPlan->PlanValidFrom)
                : 0xFFFFFFFFU};
        Vector3 plannedFoothold[Coupling::MaxMotionLimbs]{};
        bool hasPlannedFoothold[Coupling::MaxMotionLimbs]{};
        if ((planSupportIndex != 0xFFFFFFFFU) && (planSupportIndex < InInput.AppliedPlan->SupportScheduleCount))
        {
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                const bool stance{(InInput.AppliedPlan->SupportSchedule[planSupportIndex] & (1U << limb)) != 0U};
                if (!stance)
                {
                    continue;
                }
                const Coupling::MotionLimbPlan& limbPlan{InInput.AppliedPlan->Limbs[limb]};
                plannedFoothold[limb] = Vector3{MetersFromRaw(limbPlan.Foothold.X),
                                                MetersFromRaw(limbPlan.Foothold.Y),
                                                MetersFromRaw(limbPlan.Foothold.Z)};
                hasPlannedFoothold[limb] = IsFiniteVector(plannedFoothold[limb]);
            }
        }

        Vector3 footTarget[Coupling::MaxMotionLimbs]{};
        bool hasFootTarget[Coupling::MaxMotionLimbs]{};
        bool anchorCaptured{false};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            AnchorSlot& slot{Anchors_[limb]};
            const bool confirmed{query.Limbs[limb].Contact == Coupling::ContactState::Confirmed};
            bool eventReleased{false};
            if (InInput.Teleport != 0U)
            {
                if (slot.Valid != 0U)
                {
                    Release(slot, Coupling::AnchorReleaseReason::Teleport);
                }
                OutOutput.ReleasedAnchorMask |= (1U << limb);
                eventReleased = true;
            }
            else if ((InInput.PlanExpired != 0U) && (slot.Valid != 0U))
            {
                Release(slot, Coupling::AnchorReleaseReason::PlanExpired);
                OutOutput.ReleasedAnchorMask |= (1U << limb);
                eventReleased = true;
            }
            else if (((InInput.PlanChangedLimbs & (1U << limb)) != 0U) && (slot.Valid != 0U))
            {
                Release(slot, Coupling::AnchorReleaseReason::PlanChanged);
                OutOutput.ReleasedAnchorMask |= (1U << limb);
                eventReleased = true;
            }
            else if (((phase.ConflictMask & (1U << limb)) != 0U) && (slot.Valid != 0U))
            {
                Release(slot, Coupling::AnchorReleaseReason::PhaseConflict);
                OutOutput.ReleasedAnchorMask |= (1U << limb);
                eventReleased = true;
            }
            else if ((slot.Valid != 0U) && (query.Limbs[limb].PlantId != 0U) &&
                     (slot.PlantId != query.Limbs[limb].PlantId))
            {
                // The anchor is the animation's view of the kernel plant. A new plant id ends
                // the old anchor; the next confirmed tick captures the new plant.
                Release(slot, Coupling::AnchorReleaseReason::PlantChanged);
                OutOutput.ReleasedAnchorMask |= (1U << limb);
                eventReleased = true;
            }

            Vector3 contactPoint{};
            const bool hasContactPoint{FindContactPoint(query, limb, contactPoint)};
            if (!eventReleased)
            {
                if (confirmed && hasContactPoint)
                {
                    if (slot.Valid != 0U)
                    {
                        const float slip{Length(Subtract(contactPoint, slot.Point))};
                        slot.Slip = slip;
                        // The limb clock belongs to the kernel plant; the anchor echoes it.
                        slot.Age = query.Limbs[limb].LimbClock;
                        slot.PeakSlip = std::max(slot.PeakSlip, slip);
                        if (slot.Age > slot.Grace)
                        {
                            slot.PeakSlipPostGrace = std::max(slot.PeakSlipPostGrace, slip);
                        }
                        if (slip > InSettings.SlipLimit)
                        {
                            Release(slot, Coupling::AnchorReleaseReason::SlipLimit);
                            OutOutput.ReleasedAnchorMask |= (1U << limb);
                        }
                    }
                    else if (InSettings.EnableAnchors != 0U)
                    {
                        slot.Point = contactPoint;
                        slot.Slip = 0.0F;
                        slot.PeakSlip = 0.0F;
                        slot.PeakSlipPostGrace = 0.0F;
                        // The anchor echoes the kernel plant id and limb clock; the solver owns no
                        // plant identity of its own.
                        slot.PlantId = query.Limbs[limb].PlantId;
                        slot.Age = query.Limbs[limb].LimbClock;
                        slot.Grace = InSettings.GraceTicks;
                        slot.Valid = 1U;
                        slot.ReleaseReason = static_cast<std::uint8_t>(Coupling::AnchorReleaseReason::None);
                        anchorCaptured = true;
                    }
                }
                else if (slot.Valid != 0U)
                {
                    Release(slot, Coupling::AnchorReleaseReason::ContactLost);
                    OutOutput.ReleasedAnchorMask |= (1U << limb);
                }
            }

            if (slot.Valid != 0U)
            {
                footTarget[limb] = slot.Point;
                hasFootTarget[limb] = true;
            }
            else if (confirmed && hasContactPoint)
            {
                footTarget[limb] = contactPoint;
                hasFootTarget[limb] = true;
            }
            else if (hasPlannedFoothold[limb])
            {
                footTarget[limb] = plannedFoothold[limb];
                hasFootTarget[limb] = true;
                OutOutput.Feet[limb].Planned = 1U;
            }
            else if (confirmed && hasSupport[limb])
            {
                footTarget[limb] = supportPoint[limb];
                hasFootTarget[limb] = true;
            }
            if (slot.Valid != 0U)
            {
                OutOutput.ValidAnchorMask |= (1U << limb);
            }
            if (confirmed)
            {
                OutOutput.ContactMask |= (1U << limb);
            }
        }

        // Root height from the lowest valid support plus the configured pelvis height.
        const float bodyX{MetersFromRaw(query.BodyPosition.X)};
        const float bodyY{MetersFromRaw(query.BodyPosition.Y)};
        const float bodyZ{MetersFromRaw(query.BodyPosition.Z)};
        float rootZ{hasHeight ? (lowestSupport + InSettings.PelvisHeight - crouch) : (bodyZ - crouch)};
        Vector3 rootPosition{bodyX + (bodyRight.X * lateralLocal), bodyY + (bodyRight.Y * lateralLocal), rootZ};
        OutOutput.LowestSupportHeight = hasHeight ? lowestSupport : bodyZ;

        // Reach-clamp the root height so planted targets do not stretch a limb.
        const auto computeHips = [&skeleton, &pose, &rootPosition, &rootYaw](
                                     Vector3(&OutHips)[Coupling::MaxMotionLimbs], Quaternion& OutPelvisRotation)
        {
            const Transform rootWorld{rootPosition, FromYaw(rootYaw)};
            const Transform pelvisWorld{
                Compose(rootWorld, Transform{pose.Joints[0].Translation, pose.Joints[0].Rotation})};
            OutPelvisRotation = pelvisWorld.Rotation;
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                if (limb >= skeleton.LimbCount)
                {
                    continue;
                }
                const LimbChain& chain{skeleton.Limbs[limb]};
                if (chain.HipJoint >= pose.JointCount)
                {
                    continue;
                }
                OutHips[limb] =
                    Compose(pelvisWorld,
                            Transform{pose.Joints[chain.HipJoint].Translation, pose.Joints[chain.HipJoint].Rotation})
                        .Translation;
            }
        };
        Vector3 hips[Coupling::MaxMotionLimbs]{};
        Quaternion pelvisRotation{};
        computeHips(hips, pelvisRotation);
        bool rootReachClamped{false};
        float appliedDrop{0.0F};
        for (std::uint32_t iteration{0U}; iteration < 2U; ++iteration)
        {
            float neededDrop{0.0F};
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                if (!hasFootTarget[limb])
                {
                    continue;
                }
                const LimbChain& chain{skeleton.Limbs[limb]};
                const Vector3 ankleTarget{Add(footTarget[limb], Scale(supportNormal[limb], InSettings.FootHeight))};
                const float distance{Length(Subtract(ankleTarget, hips[limb]))};
                const float maximumReach{(chain.ThighLength + chain.ShinLength) * InSettings.ReachScale};
                if (distance > maximumReach)
                {
                    neededDrop = std::max(neededDrop, distance - maximumReach);
                }
            }
            if (neededDrop <= 1.0e-4F)
            {
                break;
            }
            const float allowed{std::min(neededDrop, InSettings.MaxRootDrop - appliedDrop)};
            if (allowed <= 0.0F)
            {
                rootReachClamped = true;
                break;
            }
            rootPosition.Z -= allowed;
            appliedDrop += allowed;
            rootReachClamped = true;
            computeHips(hips, pelvisRotation);
        }
        if (rootReachClamped)
        {
            OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::ReachClamped);
        }
        OutOutput.RootPosition = rootPosition;
        OutOutput.RootYaw = rootYaw;
        OutOutput.RootHeight = rootPosition.Z;

        // Per-limb contact solve.
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const LimbChain& chain{skeleton.Limbs[limb]};
            FootSolveState& foot{OutOutput.Feet[limb]};
            OutOutput.HipPosition[limb] = hips[limb];
            if (!hasFootTarget[limb])
            {
                continue;
            }
            foot.HasTarget = 1U;
            foot.Target = footTarget[limb];
            const float pitch{Clamp(static_cast<float>(OutOutput.ForceResponse[limb].FootPitch) / AngleQuantum,
                                    -InSettings.MaxForcePitch,
                                    InSettings.MaxForcePitch)};
            const float roll{Clamp(static_cast<float>(OutOutput.ForceResponse[limb].FootRoll) / AngleQuantum,
                                   -InSettings.MaxForceRoll,
                                   InSettings.MaxForceRoll)};
            const Quaternion footWorldRotation{FootRotation(supportNormal[limb], bodyForward, pitch, roll)};
            const Vector3 ankleTarget{Add(footTarget[limb], Scale(supportNormal[limb], InSettings.FootHeight))};
            foot.ReachDistance = Length(Subtract(ankleTarget, hips[limb]));
            IkResult ik{};
            SolveTwoBone(hips[limb],
                         pelvisRotation,
                         ankleTarget,
                         footWorldRotation,
                         chain.ThighLength,
                         chain.ShinLength,
                         InSettings.ReachScale,
                         bodyForward,
                         ik);
            if (chain.HipJoint < pose.JointCount)
            {
                pose.Joints[chain.HipJoint].Rotation = ik.HipLocal;
            }
            if (chain.KneeJoint < pose.JointCount)
            {
                pose.Joints[chain.KneeJoint].Rotation = ik.KneeLocal;
            }
            if (chain.AnkleJoint < pose.JointCount)
            {
                pose.Joints[chain.AnkleJoint].Rotation = ik.AnkleLocal;
            }
            if (ik.Clamped != 0U)
            {
                foot.Clamped = 1U;
                OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::ReachClamped);
                OutOutput.ReachingLimbs |= (1U << limb);
                if (Anchors_[limb].Valid != 0U)
                {
                    Release(Anchors_[limb], Coupling::AnchorReleaseReason::ReachLimit);
                    OutOutput.ReleasedAnchorMask |= (1U << limb);
                }
            }
        }
        for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
        {
            if (limb >= limbCount)
            {
                continue;
            }
            if (hasFootTarget[limb])
            {
                continue;
            }
            // Swing limbs keep the field pose; the force response shapes the knee and
            // ankle without touching a contact.
            const LimbChain& chain{skeleton.Limbs[limb]};
            const float kneeFlexion{Clamp(static_cast<float>(OutOutput.ForceResponse[limb].KneeFlexion) / AngleQuantum,
                                          -InSettings.MaxTorsoLean,
                                          0.0F)};
            AddLocalRotation(pose, chain.KneeJoint, Vector3{0.0F, 1.0F, 0.0F}, kneeFlexion);
            const float pitch{Clamp(static_cast<float>(OutOutput.ForceResponse[limb].FootPitch) / AngleQuantum,
                                    -InSettings.MaxForcePitch,
                                    InSettings.MaxForcePitch)};
            const float roll{Clamp(static_cast<float>(OutOutput.ForceResponse[limb].FootRoll) / AngleQuantum,
                                   -InSettings.MaxForceRoll,
                                   InSettings.MaxForceRoll)};
            AddLocalRotation(pose, chain.AnkleJoint, Vector3{0.0F, 1.0F, 0.0F}, pitch);
            AddLocalRotation(pose, chain.AnkleJoint, Vector3{1.0F, 0.0F, 0.0F}, roll);
        }

        // Validate and normalize the final local pose before the single full FK pass.
        for (std::uint32_t joint{0U}; joint < pose.JointCount; ++joint)
        {
            if (!IsFiniteVector(pose.Joints[joint].Translation) || !IsFiniteQuaternion(pose.Joints[joint].Rotation))
            {
                pose = MakeBindPose(skeleton);
                OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::SolveFailed);
                rootPosition = Vector3{bodyX, bodyY, bodyZ};
                OutOutput.RootPosition = rootPosition;
                OutOutput.RootHeight = rootPosition.Z;
                break;
            }
            pose.Joints[joint].Rotation = Normalize(pose.Joints[joint].Rotation);
        }
        pose.RootPosition = rootPosition;
        pose.RootYaw = rootYaw;
        OutOutput.PoseOut = pose;
        EvaluateFk(skeleton, pose, rootPosition, rootYaw, OutOutput.World);

        // Per-limb solved sole point and display residual from the foot-ground mismatch.
        float mismatchSum{0.0F};
        std::uint32_t mismatchCount{0U};
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const LimbChain& chain{skeleton.Limbs[limb]};
            const Vector3 sole{LowestSolePoint(chain, OutOutput.World)};
            OutOutput.Feet[limb].Actual = sole;
            if (hasFootTarget[limb])
            {
                mismatchSum += (sole.Z - footTarget[limb].Z);
                ++mismatchCount;
            }
        }
        const float mismatch{(mismatchCount > 0U) ? (mismatchSum / static_cast<float>(mismatchCount)) : 0.0F};
        const float targetResidual{
            Clamp(-0.5F * mismatch, -InSettings.MaxDisplayResidual, InSettings.MaxDisplayResidual)};
        DisplayResidualZ_ += (targetResidual - DisplayResidualZ_) * 0.5F;
        bool displayClamped{false};
        if (std::abs(DisplayResidualZ_) > InSettings.MaxDisplayResidual)
        {
            DisplayResidualZ_ = Clamp(DisplayResidualZ_, -InSettings.MaxDisplayResidual, InSettings.MaxDisplayResidual);
            displayClamped = true;
        }
        // The per-plant display ledger spans one captured plant, so a new capture starts it over.
        if (anchorCaptured)
        {
            PlantDisplayLedgerZ_ = 0.0F;
        }
        PlantDisplayLedgerZ_ += std::abs(DisplayResidualZ_);
        if (PlantDisplayLedgerZ_ > InSettings.MaxPlantResidual)
        {
            PlantDisplayLedgerZ_ = InSettings.MaxPlantResidual;
            displayClamped = true;
        }
        if (displayClamped)
        {
            OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::DisplayClamped);
            OutOutput.Display.Flags = 1U;
        }
        OutOutput.Display.Residual = Coupling::MotionVector{0, 0, RawFromMeters(DisplayResidualZ_)};
        OutOutput.Display.PerTickLedger = Coupling::MotionVector{0, 0, RawFromMeters(std::abs(DisplayResidualZ_))};
        OutOutput.Display.PerPlantLedger = Coupling::MotionVector{0, 0, RawFromMeters(PlantDisplayLedgerZ_)};
        OutOutput.Display.MaxResidual = Coupling::MotionVector{RawFromMeters(InSettings.MaxDisplayResidual),
                                                               RawFromMeters(InSettings.MaxDisplayResidual),
                                                               RawFromMeters(InSettings.MaxDisplayResidual)};
        OutOutput.Display.MaxYaw = 0;
        OutOutput.Display.Yaw = 0;

        // Anchor report in contract layout.
        for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
        {
            const AnchorSlot& slot{Anchors_[limb]};
            Coupling::MotionAnchor& anchor{OutOutput.Anchors[limb]};
            anchor.Point = Coupling::MotionVector{
                RawFromMeters(slot.Point.X), RawFromMeters(slot.Point.Y), RawFromMeters(slot.Point.Z)};
            anchor.Age = slot.Age;
            anchor.PlantId = slot.PlantId;
            anchor.Slip = RawFromMeters(slot.Slip);
            anchor.PeakSlip = RawFromMeters(slot.PeakSlip);
            anchor.PeakSlipPostGrace = RawFromMeters(slot.PeakSlipPostGrace);
            anchor.ReleaseReason = slot.ReleaseReason;
            anchor.Valid = slot.Valid;
            anchor.GraceTicks = static_cast<std::uint16_t>(std::min(slot.Grace, 65535U));
            anchor.Flags = (slot.Valid != 0U) ? 1U : 0U;
        }

        // Plan frame references must be in range; otherwise report a malformed frame.
        if ((InInput.PlanValid != 0U) && (InInput.AppliedPlan != nullptr))
        {
            for (std::uint32_t limb{0U}; limb < limbCount; ++limb)
            {
                const Coupling::MotionLimbPlan& limbPlan{InInput.AppliedPlan->Limbs[limb]};
                if ((limbPlan.ContactFrameCount > 0U) &&
                    ((static_cast<std::uint32_t>(limbPlan.ContactFrameBase) + limbPlan.ContactFrameCount) >
                     std::min(query.ContactFrameCount, Coupling::MaxContactFrames)))
                {
                    OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::FrameInvalid);
                }
            }
        }
        if (!anySupport && !anyContact)
        {
            OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::NoSupport);
        }
        if (forceClamped)
        {
            OutOutput.QualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::ForceClamped);
        }
        OutOutput.PoseRootOffset[0] = static_cast<Coupling::MotionPosition>(
            std::lround(Clamp(rootPosition.X - bodyX, -InSettings.MaxPoseRootOffset, InSettings.MaxPoseRootOffset) *
                        PositionQuantum));
        OutOutput.PoseRootOffset[1] = static_cast<Coupling::MotionPosition>(
            std::lround(Clamp(rootPosition.Y - bodyY, -InSettings.MaxPoseRootOffset, InSettings.MaxPoseRootOffset) *
                        PositionQuantum));
        OutOutput.PoseRootOffset[2] = static_cast<Coupling::MotionPosition>(
            std::lround(Clamp(rootPosition.Z - bodyZ, -InSettings.MaxPoseRootOffset, InSettings.MaxPoseRootOffset) *
                        PositionQuantum));
        OutOutput.PoseCorrection[0] = OutOutput.PoseRootOffset[0];
        OutOutput.PoseCorrection[1] = OutOutput.PoseRootOffset[1];
        OutOutput.PoseCorrection[2] = OutOutput.PoseRootOffset[2];
        OutOutput.PoseCorrectionYaw = 0;
        OutOutput.SolveTicks = 1U;
        PreviousRootHeight_ = rootPosition.Z;
        Initialized_ = 1U;
    }
}  // namespace Cbl::Pcmf
