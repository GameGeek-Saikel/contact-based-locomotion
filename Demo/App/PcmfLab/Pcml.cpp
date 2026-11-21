// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcml.cpp
 * @brief Minimal physics-coupled motion loop implementation.
 */

#include <Demo/App/PcmfLab/Pcml.h>

#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Math/Quantization.h>
#include <Demo/App/Showcase/TerrainWorld.h>
#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>
#include <Demo/Reference/Host/Backend/HostInput.h>
#include <Demo/Reference/Pcmf/PcmfReference.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <utility>

namespace Cbl::Demo::PcmfLab
{
    namespace Kernel = Cbl::Kernel;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Host = Cbl::Host;

    namespace
    {
        using Coupling::ContactPlan;
        using Coupling::ContactState;
        using Coupling::ContractError;
        using Coupling::MotionAngle;
        using Coupling::MotionContactFrame;
        using Coupling::MotionContactPoint;
        using Coupling::MotionDirection;
        using Coupling::MotionForce;
        using Coupling::MotionFraction;
        using Coupling::MotionImpulse;
        using Coupling::MotionLimb;
        using Coupling::MotionPoseBuffer;
        using Coupling::MotionPosition;
        using Coupling::MotionQuery;
        using Coupling::MotionReport;
        using Coupling::MotionSpeed;
        using Coupling::MotionStep;
        using Coupling::MotionSupport;
        using Coupling::MotionTrajectorySample;
        using Coupling::MotionVector;
        using Coupling::PlanTickKind;
        using Coupling::QueryFlag;
        using Coupling::SupportPlane;

        constexpr float GravityMps2{9.81F};
        constexpr float GroundFriction{0.9F};
        constexpr double TwoPi{6.28318530717958647692};

        /** Half distance between the two reported sole points, metres. */
        constexpr float SoleHalfLength{0.08F};

        [[nodiscard]] float Clamp(float InValue, float InMin, float InMax) noexcept
        {
            return std::clamp(InValue, InMin, InMax);
        }

        [[nodiscard]] float WrapYaw(float InYaw) noexcept
        {
            return static_cast<float>(std::remainder(static_cast<double>(InYaw), TwoPi));
        }

        [[nodiscard]] bool IsFinite(float InValue) noexcept
        {
            return std::isfinite(InValue);
        }

        /** @return A 20.12 position, clamped to the contract range. */
        [[nodiscard]] MotionPosition QuantizePosition(float InMeters) noexcept
        {
            const double scaled{std::round(static_cast<double>(InMeters) * 4096.0)};
            if (scaled <= static_cast<double>(Coupling::MotionPositionMin))
            {
                return Coupling::MotionPositionMin;
            }
            if (scaled >= static_cast<double>(Coupling::MotionPositionMax))
            {
                return Coupling::MotionPositionMax;
            }
            return static_cast<MotionPosition>(scaled);
        }

        [[nodiscard]] float DequantizePosition(MotionPosition InRaw) noexcept
        {
            return static_cast<float>(InRaw) / 4096.0F;
        }

        /** @return A 16.16 speed, clamped to the contract range. */
        [[nodiscard]] MotionSpeed QuantizeSpeed(float InMetersPerSecond) noexcept
        {
            const double scaled{std::round(static_cast<double>(InMetersPerSecond) * 65536.0)};
            if (scaled <= static_cast<double>(std::numeric_limits<MotionSpeed>::min()))
            {
                return std::numeric_limits<MotionSpeed>::min();
            }
            if (scaled >= static_cast<double>(std::numeric_limits<MotionSpeed>::max()))
            {
                return std::numeric_limits<MotionSpeed>::max();
            }
            return static_cast<MotionSpeed>(scaled);
        }

        /** @return A 16.16 angle. */
        [[nodiscard]] MotionAngle QuantizeAngle(float InRadians) noexcept
        {
            const double scaled{std::round(static_cast<double>(InRadians) * 65536.0)};
            if (scaled <= static_cast<double>(std::numeric_limits<MotionAngle>::min()))
            {
                return std::numeric_limits<MotionAngle>::min();
            }
            if (scaled >= static_cast<double>(std::numeric_limits<MotionAngle>::max()))
            {
                return std::numeric_limits<MotionAngle>::max();
            }
            return static_cast<MotionAngle>(scaled);
        }

        /** @return A Q0.15 unit component in [-1, 1]. */
        [[nodiscard]] std::int16_t QuantizeUnit(float InValue) noexcept
        {
            const float clamped{Clamp(InValue, -1.0F, 1.0F)};
            return static_cast<std::int16_t>(std::lround(static_cast<double>(clamped) * 32767.0));
        }

        /** @return A Q1.15 fraction in [0, 1]. */
        [[nodiscard]] MotionFraction QuantizeFraction(float InValue) noexcept
        {
            const float clamped{Clamp(InValue, 0.0F, 1.0F)};
            return static_cast<MotionFraction>(std::lround(static_cast<double>(clamped) * 32767.0));
        }

        [[nodiscard]] MotionDirection ToRawDirection(const Pcmf::Vector3& InNormal) noexcept
        {
            return MotionDirection{QuantizeUnit(InNormal.X), QuantizeUnit(InNormal.Y), QuantizeUnit(InNormal.Z)};
        }

        [[nodiscard]] Pcmf::Vector3 ToMeters(const MotionVector& InRaw) noexcept
        {
            return Pcmf::Vector3{DequantizePosition(InRaw.X), DequantizePosition(InRaw.Y), DequantizePosition(InRaw.Z)};
        }

        [[nodiscard]] MotionVector ToRaw(const Pcmf::Vector3& InMeters) noexcept
        {
            return MotionVector{
                QuantizePosition(InMeters.X), QuantizePosition(InMeters.Y), QuantizePosition(InMeters.Z)};
        }

        [[nodiscard]] std::int64_t RawMeters(float InMeters) noexcept
        {
            return static_cast<std::int64_t>(std::llround(static_cast<double>(InMeters) * 16777216.0));
        }

        [[nodiscard]] float MetersFromRaw(std::int64_t InRaw) noexcept
        {
            return static_cast<float>(static_cast<double>(InRaw) / 16777216.0);
        }

        [[nodiscard]] float ComponentQ15(std::int16_t InValue) noexcept
        {
            return static_cast<float>(InValue) / 32767.0F;
        }

        /** @return The body forward in the kernel frame; yaw 0 faces +Y. */
        [[nodiscard]] Pcmf::Vector3 ForwardOf(float InYaw) noexcept
        {
            return Pcmf::Vector3{-std::sin(InYaw), std::cos(InYaw), 0.0F};
        }

        /** @return The body right in the kernel frame; yaw 0 faces +X. */
        [[nodiscard]] Pcmf::Vector3 RightOf(float InYaw) noexcept
        {
            return Pcmf::Vector3{std::cos(InYaw), std::sin(InYaw), 0.0F};
        }

        [[nodiscard]] MotionDirection DirectionOf(const Pcmf::Vector3& InDirection) noexcept
        {
            MotionDirection direction{};
            direction.X = QuantizeUnit(InDirection.X);
            direction.Y = QuantizeUnit(InDirection.Y);
            direction.Z = QuantizeUnit(InDirection.Z);
            return direction;
        }

        [[nodiscard]] MotionDirection FacingOf(float InYaw) noexcept
        {
            return DirectionOf(ForwardOf(InYaw));
        }

        [[nodiscard]] MotionPosition ClampPositionRaw(std::int64_t InRaw) noexcept
        {
            return static_cast<MotionPosition>(
                std::clamp<std::int64_t>(InRaw, Coupling::MotionPositionMin, Coupling::MotionPositionMax));
        }

        /** @return The world-space sole point of one limb at the current body transform. */
        [[nodiscard]] Pcmf::Vector3 SolePointWorld(const Pcmf::Skeleton& InSkeleton,
                                                   const Pcmf::WorldPose& InWorld,
                                                   std::uint32_t InLimb,
                                                   std::uint32_t InSolePoint) noexcept
        {
            if ((InLimb >= InSkeleton.LimbCount) || (InWorld.JointCount == 0U))
            {
                return Pcmf::Vector3{};
            }
            const Pcmf::LimbChain& limb{InSkeleton.Limbs[InLimb]};
            if ((limb.AnkleJoint >= InWorld.JointCount) || (InSolePoint >= Pcmf::MaxSolePoints))
            {
                return InWorld.Joints[std::min(limb.AnkleJoint, InWorld.JointCount - 1U)].Translation;
            }
            const Pcmf::Transform& ankle{InWorld.Joints[limb.AnkleJoint]};
            return Pcmf::Add(ankle.Translation, Pcmf::Rotate(ankle.Rotation, limb.SolePoints[InSolePoint]));
        }

        /** @return A foot centre from the two extreme sole points. */
        [[nodiscard]] Pcmf::Vector3 SoleCentreWorld(const Pcmf::Skeleton& InSkeleton,
                                                    const Pcmf::WorldPose& InWorld,
                                                    std::uint32_t InLimb) noexcept
        {
            const Pcmf::Vector3 toe{SolePointWorld(InSkeleton, InWorld, InLimb, 0U)};
            const Pcmf::Vector3 heel{SolePointWorld(InSkeleton, InWorld, InLimb, 1U)};
            return Pcmf::Scale(Pcmf::Add(toe, heel), 0.5F);
        }

        [[nodiscard]] bool HasRemainingTick(const ContactPlan& InPlan, std::uint32_t InTick) noexcept
        {
            return (InPlan.State == Coupling::PlanState::Committed) && (InPlan.PlanValidFrom <= InTick) &&
                   (InTick < InPlan.PlanValidTo);
        }

        [[nodiscard]] std::uint32_t SupportMaskAt(const ContactPlan& InPlan, std::uint32_t InTick) noexcept
        {
            if (!HasRemainingTick(InPlan, InTick))
            {
                return 0U;
            }
            const std::uint32_t index{InTick - InPlan.PlanValidFrom};
            if (index >= InPlan.SupportScheduleCount)
            {
                return 0U;
            }
            return InPlan.SupportSchedule[index];
        }
    }  // namespace

    struct PcmlLoop::State
    {
        PcmlConfig Config{};

        Pcmf::Skeleton Skeleton{};

        Pcmf::PcmfBackend Backend{};

        Pcmf::NullPoseBackend NullBackend{};

        Coupling::MotionScheduler Scheduler{};

        PcmlInput Input{};

        Pcmf::Vector3 BodyPosition{};

        Pcmf::Vector3 BodyVelocity{};

        float BodyYaw{0.0F};

        float BodyHeight{0.0F};

        float GroundZ{0.0F};

        float Speed{0.0F};

        float WishSpeedMps{0.0F};

        std::uint64_t Tick{0U};

        std::uint32_t StateEpoch{1U};

        MotionPosition RootCorrectionCap{0};

        MotionPosition AppliedRootCorrection[3]{0, 0, 0};

        Pcmf::Vector3 RootCorrection{};

        MotionQuery Query{};

        MotionReport Report{};

        Coupling::MotionLedgerState Ledger{};

        Coupling::PredictedReport Prediction{};

        MotionPoseBuffer Pose{};

        Pcmf::Pose ContactPose{};

        Pcmf::Pose InitialContactPose{};

        Pcmf::WorldPose WorldPose{};

        Pcmf::PcmfObservability Observability{};

        // Kernel body mode. The reference-body path leaves these at zero.
        Showcase::TerrainWorld Terrain{};

        Showcase::ProceduralTrail Procedural{};

        Host::Backend::DemoHostCharacter Character{};

        Host::Backend::DemoHostCharacterConfig HostConfig{};

        Host::Backend::DemoStepInput StepInput{};

        struct KernelFoot
        {
            bool Supported{false};

            Pcmf::Vector3 Point{};

            Pcmf::Vector3 Normal{0.0F, 0.0F, 1.0F};

            float GroundZ{0.0F};

            float NormalForce{0.0F};
        };

        KernelFoot KernelFeet[Coupling::MaxMotionLimbs]{};

        float KernelTotalForce{0.0F};

        float KernelDisplacement{0.0F};

        Pcmf::Vector3 KernelOrigin{};

        float FootSlip[Coupling::MaxMotionLimbs]{};

        PcmlForceTuning ForceTuning{};

        float DriveSeconds{0.0F};

        float FollowThroughRemaining{0.0F};

        float PreviousTargetSpeed{0.0F};

        ContactPlan AppliedPlan{};

        PlanTickKind LastTickKind{PlanTickKind::Replan};

        std::uint32_t ReleasedAnchorMask{0U};

        std::uint8_t Initialized{0U};

        std::uint8_t Failed{0U};

        std::uint8_t NullMode{0U};

        std::uint8_t LastPlanCommitted{0U};

        ContractError LastErrorCode{ContractError::None};

        const char* LastErrorText{""};
    };

    namespace
    {
        /** Seed an observability block before the first backend evaluation. */
        void SeedObservability(Pcmf::PcmfObservability& OutObservation) noexcept
        {
            OutObservation = Pcmf::PcmfObservability{};
            OutObservation.LimbPhase[0] = 0U;
            OutObservation.LimbPhase[1] = 16384U;
            OutObservation.PhaseConfidence[0] = 0U;
            OutObservation.PhaseConfidence[1] = 0U;
        }

        void ResetBody(PcmlLoop::State& InOutState) noexcept
        {
            InOutState.BodyPosition = Pcmf::Vector3{0.0F, 0.0F, InOutState.Config.BodyHeight};
            InOutState.BodyVelocity = Pcmf::Vector3{};
            InOutState.BodyYaw = 0.0F;
            InOutState.BodyHeight = InOutState.Config.BodyHeight;
            InOutState.GroundZ = 0.0F;
            InOutState.Speed = 0.0F;
            InOutState.WishSpeedMps = 0.0F;
            InOutState.RootCorrection = Pcmf::Vector3{};
            InOutState.AppliedRootCorrection[0] = 0;
            InOutState.AppliedRootCorrection[1] = 0;
            InOutState.AppliedRootCorrection[2] = 0;
        }

        void ConfigureKernelProbes(PcmlLoop::State& InOutState) noexcept
        {
            Host::Backend::DemoHostCharacterConfig& config{InOutState.HostConfig};
            config =
                Host::Backend::MakeDemoHostCharacterConfig(static_cast<double>(InOutState.Config.MassGrams) / 1000.0);
            config.ProbeCount = 4U;
            for (std::uint32_t foot{0U}; foot < 2U; ++foot)
            {
                Host::Backend::DemoContactProbe& probe{config.Probes[foot]};
                probe = Host::Backend::DemoContactProbe{};
                probe.ProbeIndex = foot;
                // Foot probes only contact. The containment envelope must not follow the
                // animated feet: their vertical motion would make ground follow track the
                // pose instead of the terrain. A fixed stand probe (below) owns the sole
                // plane used by the envelope.
                probe.Role = Kernel::Contacts::ProbeRole::ContactProbe;
                probe.Kind = Kernel::Contacts::ContactKind::FootToe;
                probe.RadiusRaw = RawMeters(0.055F);
                probe.SkinWidthRaw = 0;
                probe.BoneNode = -1;
                probe.Shape = Kernel::Contacts::ShapeKind::Sphere;
                probe.Offset = Host::Geometry::KernelRaw3{0, 0, 0};
            }
            Host::Backend::DemoContactProbe& torso{config.Probes[2]};
            torso = Host::Backend::DemoContactProbe{};
            torso.ProbeIndex = 2U;
            torso.Role = Kernel::Contacts::ProbeRole::Containment;
            torso.Kind = Kernel::Contacts::ContactKind::Hip;
            torso.RadiusRaw = RawMeters(0.24F);
            torso.CapsuleHalfHeightRaw = RawMeters(0.40F);
            torso.BoneNode = -1;
            torso.Shape = Kernel::Contacts::ShapeKind::Capsule;
            torso.Offset = Host::Geometry::KernelRaw3{0, 0, 0};

            // Fixed sole plane: a small sphere whose bottom sits `BodyHeight` below the
            // body root. The envelope then snaps the body to the terrain without reading
            // the animated pose.
            Host::Backend::DemoContactProbe& stand{config.Probes[3]};
            stand = Host::Backend::DemoContactProbe{};
            stand.ProbeIndex = 3U;
            stand.Role = Kernel::Contacts::ProbeRole::Containment;
            stand.Kind = Kernel::Contacts::ContactKind::FootToe;
            stand.RadiusRaw = RawMeters(0.05F);
            stand.SkinWidthRaw = 0;
            stand.BoneNode = -1;
            stand.Shape = Kernel::Contacts::ShapeKind::Sphere;
            stand.Offset = Host::Geometry::KernelRaw3{0, 0, 0};

            config.Pattern.Alpha = 0.0;
            config.Pattern.MuPattern = 0.9;
            config.PatternFriction = 0.9;
            config.Solve.DeltaSeconds = static_cast<double>(InOutState.Config.FixedDeltaSeconds);
            config.Solve.PowerBudgetWatts = 2000.0;
            config.SupportProbeRangeRaw = Host::Backend::DefaultSupportProbeRangeRaw;
            // The showcase must follow slopes and steps; without ground follow the
            // canonical capsule only gets an unconstrained normal impulse and floats.
            config.Ground.Enabled = true;
            config.Ground.ProjectSupportNormal = true;
            config.Ground.WalkableCosRaw = config.Support.MaxSlopeCosRaw;
            // The animated showcase has no rigid capsule: the fixed stand probe represents
            // the sole plane, so the envelope may need to recover a few centimetres of
            // penetration after a fast boundary frame. Keep the window wider than one
            // stair height while staying below the 0.45 m obstacle wall.
            config.Ground.ProbeUpRaw = RawMeters(0.35F);
            config.Ground.ProbeDownRaw = RawMeters(0.55F);
            config.Thrust = Host::Backend::MakeThrustGrant(2000.0, InOutState.Config.RunSpeed);
        }

        void ResetKernelBody(PcmlLoop::State& InOutState) noexcept
        {
            if (InOutState.Config.UseKernelBody == 0U)
            {
                return;
            }
            Physics::CanonicalStateSpec spec{};
            spec.PositionX = 0.0;
            spec.PositionY = 0.0;
            spec.PositionZ = static_cast<double>(InOutState.Config.BodyHeight);
            spec.Velocity = Physics::VelocityVector{0.0, 0.0, 0.0};
            spec.MassKilograms = static_cast<double>(InOutState.Config.MassGrams) / 1000.0;
            InOutState.Character = Host::Backend::DemoHostCharacter{};
            InOutState.Character.State = Physics::MakeCanonicalState(spec);
            Physics::LoadFromCanonical(InOutState.Character.State, InOutState.Character.Working);
            InOutState.Character.StepIndex = 0U;
            InOutState.StepInput = Host::Backend::DemoStepInput{};
            InOutState.StepInput.World = InOutState.Terrain.World;
            InOutState.KernelOrigin = InOutState.BodyPosition;
            InOutState.KernelDisplacement = 0.0F;
            InOutState.DriveSeconds = 0.0F;
            InOutState.FollowThroughRemaining = 0.0F;
            InOutState.PreviousTargetSpeed = 0.0F;
            InOutState.KernelTotalForce = 0.0F;
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                InOutState.KernelFeet[limb] = PcmlLoop::State::KernelFoot{};
                InOutState.FootSlip[limb] = 0.0F;
            }
        }

        void CollectKernelFeet(PcmlLoop::State& InOutState) noexcept
        {
            InOutState.KernelTotalForce = 0.0F;
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                InOutState.KernelFeet[limb] = PcmlLoop::State::KernelFoot{};
            }
            std::uint32_t planted{0U};
            for (std::uint32_t index{0U}; index < InOutState.Character.SubBodySupport.Count; ++index)
            {
                const Host::Backend::DemoSubBodySupport& entry{InOutState.Character.SubBodySupport.Entries[index]};
                if ((entry.ProbeIndex >= 2U) || (entry.HasSupport == 0U))
                {
                    continue;
                }
                PcmlLoop::State::KernelFoot& foot{InOutState.KernelFeet[entry.ProbeIndex]};
                foot.Supported = true;
                foot.Point = Pcmf::Vector3{
                    MetersFromRaw(entry.Point.X), MetersFromRaw(entry.Point.Y), MetersFromRaw(entry.Point.Z)};
                foot.Normal = Pcmf::Vector3{
                    ComponentQ15(entry.NormalX), ComponentQ15(entry.NormalY), ComponentQ15(entry.NormalZ)};
                foot.GroundZ = MetersFromRaw(entry.SupportZRaw);
                ++planted;
            }
            if (planted == 0U)
            {
                return;
            }
            const float massKg{static_cast<float>(InOutState.Config.MassGrams) / 1000.0F};
            const float budgetForce{(InOutState.Character.Budget.TotalForceRaw > 0)
                                        ? static_cast<float>(InOutState.Character.Budget.TotalForceRaw) / 1024.0F
                                        : (massKg * 9.80665F)};
            InOutState.KernelTotalForce = budgetForce;
            const float forcePerFoot{budgetForce / static_cast<float>(planted)};
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                InOutState.KernelFeet[limb].NormalForce = InOutState.KernelFeet[limb].Supported ? forcePerFoot : 0.0F;
            }
        }

        void SyncBodyFromKernel(PcmlLoop::State& InOutState) noexcept
        {
            const Physics::CanonicalState& state{InOutState.Character.State};
            InOutState.BodyPosition =
                Pcmf::Vector3{static_cast<float>(Kernel::Math::DequantizePosition(state.PositionX)),
                              static_cast<float>(Kernel::Math::DequantizePosition(state.PositionY)),
                              static_cast<float>(Kernel::Math::DequantizePosition(state.PositionZ))};
            const Physics::VelocityVector velocity{Host::Backend::GetDemoHostVelocity(InOutState.Character)};
            InOutState.BodyVelocity = Pcmf::Vector3{
                static_cast<float>(velocity.X), static_cast<float>(velocity.Y), static_cast<float>(velocity.Z)};
            InOutState.BodyHeight = InOutState.BodyPosition.Z;
            InOutState.Speed = std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                         (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y));
            // The body yaw is the intent facing. Deriving it from velocity would turn a
            // backward walk into a 180 degree spin and immediately reverse the drive.
            const float dx{InOutState.BodyPosition.X - InOutState.KernelOrigin.X};
            const float dy{InOutState.BodyPosition.Y - InOutState.KernelOrigin.Y};
            InOutState.KernelDisplacement = std::sqrt((dx * dx) + (dy * dy));
        }

        void ApplyAutoDrive(PcmlLoop::State& InOutState) noexcept
        {
            if (InOutState.Config.AutoDrive == 0U)
            {
                return;
            }
            const auto preset{static_cast<std::uint8_t>(InOutState.Config.AutoDrivePreset)};
            if ((InOutState.Config.ForcedPrimitiveId < 0) && (preset != 0U))
            {
                const float seconds{static_cast<float>(InOutState.Tick) * InOutState.Config.FixedDeltaSeconds};
                InOutState.Input.MoveForward = 0.0F;
                InOutState.Input.MoveRight = 0.0F;
                InOutState.Input.Turn = 0.0F;
                InOutState.Input.Run = 0U;
                InOutState.Input.TargetSpeed = -1.0F;
                if (preset == 1U)
                {
                    // Walk -> Jog speed ramp: the blended field moves its weight from the
                    // Walk family to the Jog family as the target speed rises.
                    const float cycle{0.5F - (0.5F * std::cos((2.0F * 3.14159265F * seconds) / 8.0F))};
                    InOutState.Input.MoveForward = 1.0F;
                    InOutState.Input.TargetSpeed = 0.80F + (2.20F * cycle);
                    InOutState.Input.Run = (InOutState.Input.TargetSpeed > 1.60F) ? 1U : 0U;
                }
                else if (preset == 2U)
                {
                    // Direction sweep: forward -> left -> back -> right, blending the
                    // authored walk direction clips through the field.
                    const float angle{2.0F * 3.14159265F * seconds / 10.0F};
                    InOutState.Input.MoveForward = std::cos(angle);
                    InOutState.Input.MoveRight = std::sin(angle);
                    InOutState.Input.TargetSpeed = 1.60F;
                    InOutState.Input.Run = 1U;
                }
                else
                {
                    // Turn in place: the PCMF keeps the body planted and blends the turn
                    // family against the idle pose.
                    InOutState.Input.Turn = 0.65F;
                    InOutState.Input.TargetSpeed = 0.0F;
                }
                return;
            }
            if (InOutState.Config.ForcedPrimitiveId >= 0)
            {
                const std::uint32_t primitive{static_cast<std::uint32_t>(InOutState.Config.ForcedPrimitiveId)};
                const Pcmf::FieldPrimitiveInfo info{InOutState.Backend.GetPrimitiveInfo(primitive)};
                const auto regime{static_cast<Coupling::ContactRegime>(info.RegimeId)};
                InOutState.Input.MoveForward = 0.0F;
                InOutState.Input.MoveRight = 0.0F;
                if (regime == Coupling::ContactRegime::Stop)
                {
                    // Idle keeps the body planted even though the field direction is Forward.
                }
                else
                {
                    switch (static_cast<Coupling::GaitDirection>(info.DirectionId))
                    {
                        case Coupling::GaitDirection::Forward:
                            InOutState.Input.MoveForward = 1.0F;
                            break;
                        case Coupling::GaitDirection::Back:
                            InOutState.Input.MoveForward = -1.0F;
                            break;
                        case Coupling::GaitDirection::StrafeLeft:
                            InOutState.Input.MoveRight = -1.0F;
                            break;
                        case Coupling::GaitDirection::StrafeRight:
                            InOutState.Input.MoveRight = 1.0F;
                            break;
                        case Coupling::GaitDirection::AimLeft:
                        case Coupling::GaitDirection::AimRight:
                        default:
                            break;
                    }
                }
                InOutState.Input.Run =
                    ((regime == Coupling::ContactRegime::Run) || (regime == Coupling::ContactRegime::Jog)) ? 1U : 0U;
                InOutState.Input.TargetSpeed = info.SpeedAnchor;
            }
            else
            {
                InOutState.Input.MoveForward = 1.0F;
                InOutState.Input.MoveRight = 0.0F;
                InOutState.Input.Run = 1U;
                InOutState.Input.TargetSpeed = InOutState.Config.RunSpeed;
            }
        }

        void StepKernelBody(PcmlLoop::State& InOutState) noexcept
        {
            const PcmlConfig& config{InOutState.Config};
            const PcmlInput& input{InOutState.Input};
            const float dt{config.FixedDeltaSeconds};

            // The probes follow the previous visible pose; the kernel step then resolves contacts.
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                const Pcmf::Vector3 sole{SoleCentreWorld(InOutState.Skeleton, InOutState.WorldPose, limb)};
                const Pcmf::Vector3 offset{Pcmf::Subtract(sole, InOutState.BodyPosition)};
                Host::Backend::DemoProbePosition& pose{InOutState.StepInput.ProbeOffsets[limb]};
                pose = Host::Backend::DemoProbePosition{};
                pose.ProbeIndex = limb;
                pose.Offset = Host::Geometry::KernelRaw3{RawMeters(offset.X), RawMeters(offset.Y), RawMeters(offset.Z)};
            }
            Host::Backend::DemoProbePosition& torso{InOutState.StepInput.ProbeOffsets[2]};
            torso = Host::Backend::DemoProbePosition{};
            torso.ProbeIndex = 2U;
            torso.Offset = Host::Geometry::KernelRaw3{0, 0, 0};
            Host::Backend::DemoProbePosition& stand{InOutState.StepInput.ProbeOffsets[3]};
            stand = Host::Backend::DemoProbePosition{};
            stand.ProbeIndex = 3U;
            stand.Offset = Host::Geometry::KernelRaw3{0, 0, RawMeters(0.05F - InOutState.Config.BodyHeight)};
            InOutState.StepInput.ProbeOffsetCount = 4U;
            InOutState.StepInput.World = InOutState.Terrain.World;

            float forward{Clamp(input.MoveForward, -1.0F, 1.0F)};
            float right{Clamp(input.MoveRight, -1.0F, 1.0F)};
            float magnitude{std::sqrt((forward * forward) + (right * right))};
            if (magnitude > 1.0F)
            {
                forward /= magnitude;
                right /= magnitude;
                magnitude = 1.0F;
            }
            if (magnitude < 0.05F)
            {
                forward = 0.0F;
                right = 0.0F;
                magnitude = 0.0F;
            }
            const bool running{(input.Run != 0U) || (input.Sprint != 0U)};
            const float requestedSpeed{(input.TargetSpeed >= 0.0F)
                                           ? std::min(input.TargetSpeed, std::max(config.WalkSpeed, config.RunSpeed))
                                           : (running ? config.RunSpeed : config.WalkSpeed)};
            float targetSpeed{requestedSpeed * magnitude};
            const Pcmf::Vector3 forwardAxis{ForwardOf(InOutState.BodyYaw)};
            const Pcmf::Vector3 rightAxis{RightOf(InOutState.BodyYaw)};
            Pcmf::Vector3 target{(forwardAxis.X * forward * targetSpeed) + (rightAxis.X * right * targetSpeed),
                                 (forwardAxis.Y * forward * targetSpeed) + (rightAxis.Y * right * targetSpeed),
                                 0.0F};
            const float currentSpeed{InOutState.Speed};

            // MotionForceConfig: the simplified host body maps the authored values as a
            // drive cap/ramp and deceleration scale. Values are per leg; the body has one
            // impulse, so direction and brake use the mean of the authored legs.
            const PcmlForceTuning& tuning{InOutState.ForceTuning};
            const bool tuned{tuning.Active != 0U};
            const auto averageValid = [](const float (&InValues)[2], float InFallback) noexcept
            {
                float sum{0.0F};
                std::uint32_t count{0U};
                for (const float value : InValues)
                {
                    if (value >= 0.0F)
                    {
                        sum += value;
                        ++count;
                    }
                }
                return (count != 0U) ? (sum / static_cast<float>(count)) : InFallback;
            };
            float directionSum{0.0F};
            std::uint32_t directionCount{0U};
            for (const float value : tuning.DirectionDegrees)
            {
                if (std::fabs(value) > 1.0e-3F)
                {
                    directionSum += value;
                    ++directionCount;
                }
            }
            if (tuned && (directionCount != 0U))
            {
                const float radians{(directionSum / static_cast<float>(directionCount)) * 3.14159265358979323846F /
                                    180.0F};
                const float cosine{std::cos(radians)};
                const float sine{std::sin(radians)};
                target = Pcmf::Vector3{
                    (target.X * cosine) - (target.Y * sine), (target.X * sine) + (target.Y * cosine), 0.0F};
            }

            if ((magnitude > 0.05F) && (targetSpeed > 0.0F))
            {
                InOutState.DriveSeconds += dt;
                InOutState.FollowThroughRemaining = 0.0F;
            }
            else
            {
                InOutState.DriveSeconds = 0.0F;
            }
            const float windup{tuned ? averageValid(tuning.WindupSeconds, -1.0F) : -1.0F};
            const float windupScale{(tuned && (windup > 0.0F)) ? Clamp(InOutState.DriveSeconds / windup, 0.0F, 1.0F)
                                                               : 1.0F};

            const float followThrough{tuned ? averageValid(tuning.FollowThroughSeconds, 0.0F) : 0.0F};
            if ((tuned && (followThrough > 0.0F)) && (targetSpeed <= 0.05F) && (InOutState.PreviousTargetSpeed > 0.05F))
            {
                InOutState.FollowThroughRemaining = followThrough;
            }
            if ((tuned && (InOutState.FollowThroughRemaining > 0.0F)) && (targetSpeed <= 0.05F) &&
                (currentSpeed > 0.05F))
            {
                const float fraction{Clamp(InOutState.FollowThroughRemaining / followThrough, 0.0F, 1.0F)};
                const float coastSpeed{currentSpeed * fraction};
                const float inverse{1.0F / currentSpeed};
                target = Pcmf::Vector3{InOutState.BodyVelocity.X * inverse * coastSpeed,
                                       InOutState.BodyVelocity.Y * inverse * coastSpeed,
                                       0.0F};
                targetSpeed = coastSpeed;
                InOutState.FollowThroughRemaining = std::max(0.0F, InOutState.FollowThroughRemaining - dt);
            }

            const float brake{tuned ? averageValid(tuning.BrakeCoefficient, -1.0F) : -1.0F};
            float rate{(targetSpeed < currentSpeed) ? config.Deceleration : config.Acceleration};
            if (tuned && (brake >= 0.0F) && (targetSpeed < currentSpeed))
            {
                rate *= Clamp(brake / 0.70F, 0.2F, 2.0F);
            }
            float maxDelta{rate * dt};
            const double massKg{static_cast<double>(config.MassGrams) / 1000.0};
            float forceSum{0.0F};
            bool hasForce{false};
            if (tuned)
            {
                for (const float force : tuning.ForceNewtons)
                {
                    if (force >= 0.0F)
                    {
                        forceSum += force;
                        hasForce = true;
                    }
                }
            }
            if (hasForce && (massKg > 1.0e-6))
            {
                maxDelta = std::min(maxDelta, static_cast<float>(static_cast<double>(forceSum) / massKg) * dt);
            }

            Pcmf::Vector3 delta{target.X - InOutState.BodyVelocity.X, target.Y - InOutState.BodyVelocity.Y, 0.0F};
            const float deltaLength{std::sqrt((delta.X * delta.X) + (delta.Y * delta.Y))};
            if ((deltaLength > maxDelta) && (deltaLength > 1.0e-6F))
            {
                const float scale{maxDelta / deltaLength};
                delta.X *= scale;
                delta.Y *= scale;
            }
            if ((windupScale < 1.0F) && (targetSpeed > currentSpeed) && (deltaLength > 1.0e-6F))
            {
                delta.X *= windupScale;
                delta.Y *= windupScale;
            }
            InOutState.StepInput.BaseImpulse = Physics::ImpulseVector{
                massKg * static_cast<double>(delta.X), massKg * static_cast<double>(delta.Y), 0.0};
            InOutState.StepInput.PowerBudgetWatts = 2000.0;
            InOutState.StepInput.ProbeOffsetCount = 4U;
            InOutState.StepInput.ChannelImpulseCount = 0U;

            (void)Host::Backend::StepDemoHostCharacter(
                InOutState.Character, InOutState.HostConfig, InOutState.StepInput);
            SyncBodyFromKernel(InOutState);
            CollectKernelFeet(InOutState);
            InOutState.WishSpeedMps = targetSpeed;
            InOutState.PreviousTargetSpeed = targetSpeed;
            InOutState.BodyYaw =
                WrapYaw(InOutState.BodyYaw + (Clamp(input.Turn, -1.0F, 1.0F) * config.TurnRateRadians * dt));
        }
    }  // namespace

    PcmlLoop::~PcmlLoop()
    {
        delete Data;
    }

    bool PcmlLoop::Initialize(const PcmlConfig& InConfig) noexcept
    {
        const Pcmf::Skeleton skeleton{PcmfReference::MakeReferenceSkeleton()};
        // The field is roughly 0.6 MB; keeping it off the stack matters because MSVC frames are capped at
        // the default 1 MB reserve and this function also calls the field builder.
        auto field{std::make_unique<Pcmf::Field>()};
        if (!PcmfReference::BuildReferenceField(skeleton, Pcmf::FieldSettings{}, *field))
        {
            return false;
        }
        return Initialize(InConfig, skeleton, std::move(*field));
    }

    bool PcmlLoop::Initialize(const PcmlConfig& InConfig,
                              const Pcmf::Skeleton& InSkeleton,
                              Pcmf::Field&& InField) noexcept
    {
        delete Data;
        Data = new State{};
        Data->Config = InConfig;

        const PcmlConfig& config{Data->Config};
        const bool validConfig{
            IsFinite(config.FixedDeltaSeconds) && (config.FixedDeltaSeconds > 0.0F) && IsFinite(config.WalkSpeed) &&
            (config.WalkSpeed >= 0.0F) && IsFinite(config.RunSpeed) && (config.RunSpeed > 0.0F) &&
            (config.RunSpeed >= config.WalkSpeed) && IsFinite(config.Acceleration) && (config.Acceleration > 0.0F) &&
            IsFinite(config.Deceleration) && (config.Deceleration > 0.0F) && IsFinite(config.TurnRateRadians) &&
            (config.TurnRateRadians >= 0.0F) && IsFinite(config.BodyHeight) && (config.BodyHeight > 0.0F) &&
            IsFinite(config.MaxRootCorrection) && (config.MaxRootCorrection >= 0.0F) &&
            (config.ReplanIntervalTicks > 0U) && (config.PlanHorizonTicks > 0U) && (config.MassGrams > 0U)};
        if (!validConfig)
        {
            Data->Failed = 1U;
            Data->LastErrorText = "invalid PcmlConfig";
            return false;
        }

        Data->Skeleton = InSkeleton;
        if ((Data->Skeleton.JointCount == 0U) || (Data->Skeleton.LimbCount == 0U))
        {
            Data->Failed = 1U;
            Data->LastErrorText = "host skeleton is empty";
            return false;
        }

        Pcmf::PcmfConfig backendConfig{};
        backendConfig.NominalStride = std::max(0.2F, config.WalkSpeed);
        backendConfig.PlanHorizonTicks = std::min(config.PlanHorizonTicks, Coupling::MaxPlanHorizon);
        backendConfig.MaxPoseRootOffset = config.MaxRootCorrection;
        backendConfig.PelvisHeight = config.BodyHeight;
        backendConfig.FootHeight = config.FootHeight;
        backendConfig.ProducePlanDraft = 1U;
        backendConfig.EnableAnchors = 1U;
        backendConfig.ForcedPrimitiveId = config.ForcedPrimitiveId;
        if (!InField.IsInitialized())
        {
            Data->Failed = 1U;
            Data->LastErrorText = "host PCMF field is not initialized";
            return false;
        }
        Pcmf::Pose initialContactPose{Pcmf::MakeBindPose(Data->Skeleton)};
        if (InField.GetPrimitiveCount() > 0U)
        {
            InField.EvaluatePrimitivePose(0U, 0.0F, initialContactPose);
        }
        if (!Data->Backend.Initialize(Data->Skeleton, std::move(InField), backendConfig))
        {
            Data->Failed = 1U;
            Data->LastErrorText = "PCMF backend initialization failed";
            return false;
        }

        Data->NullMode = (config.UseNullBackend != 0U) ? 1U : 0U;
        if ((Data->NullMode != 0U) && (!Data->NullBackend.Initialize(Data->Skeleton)))
        {
            Data->Failed = 1U;
            Data->LastErrorText = "null backend initialization failed";
            return false;
        }

        Coupling::MotionSchedulerConfig schedulerConfig{};
        schedulerConfig.ReplanIntervalTicks = config.ReplanIntervalTicks;
        schedulerConfig.PlanHorizonTicks = std::min(config.PlanHorizonTicks, Coupling::MaxPlanHorizon);
        schedulerConfig.MaxLeaseTicks = Coupling::MaxPlanHorizon;
        schedulerConfig.MaxPoseCorrection =
            ClampPositionRaw(std::lround(static_cast<double>(config.MaxRootCorrection) * 4096.0));
        schedulerConfig.MaxPoseCorrectionYaw = QuantizeAngle(0.0667F);
        Data->RootCorrectionCap = schedulerConfig.MaxPoseCorrection;
        Data->Scheduler.SetConfig(schedulerConfig);
        Data->Scheduler.Reset();

        Data->Pose = MotionPoseBuffer{};
        Data->Pose.Capacity = Coupling::MaxPoseJoints;
        Data->Pose.SkeletonId = Data->Skeleton.Id;
        Data->InitialContactPose = initialContactPose;
        Data->ContactPose = initialContactPose;
        ResetBody(*Data);
        Pcmf::EvaluateFk(Data->Skeleton, Data->ContactPose, Data->BodyPosition, Data->BodyYaw, Data->WorldPose);
        if (config.UseKernelBody != 0U)
        {
            const std::uint8_t terrainIndex{
                static_cast<std::uint8_t>(std::min<std::uint8_t>(config.Terrain, static_cast<std::uint8_t>(4U)))};
            if (terrainIndex == static_cast<std::uint8_t>(Showcase::TerrainPreset::Procedural))
            {
                Showcase::BuildProceduralTrail(Data->BodyPosition.Y, Data->Procedural);
                Data->Terrain = Data->Procedural.World;
            }
            else
            {
                Showcase::BuildTerrainWorld(static_cast<Showcase::TerrainPreset>(terrainIndex), Data->Terrain);
            }
            ConfigureKernelProbes(*Data);
            ResetKernelBody(*Data);
        }
        SeedObservability(Data->Observability);
        Data->Ledger = Data->Scheduler.GetLedger();
        Data->LastErrorCode = ContractError::None;
        Data->LastErrorText = "";
        Data->LastTickKind = PlanTickKind::Replan;
        Data->Initialized = 1U;
        return true;
    }

    void PcmlLoop::Reset() noexcept
    {
        if ((Data == nullptr) || (Data->Initialized == 0U))
        {
            return;
        }
        Data->Scheduler.Reset();
        Data->Backend.Reset();
        Data->NullBackend.Reset();
        Data->Input = PcmlInput{};
        Data->Query = MotionQuery{};
        Data->Report = MotionReport{};
        Data->Prediction = Coupling::PredictedReport{};
        Data->Ledger = Data->Scheduler.GetLedger();
        Data->Pose = MotionPoseBuffer{};
        Data->Pose.Capacity = Coupling::MaxPoseJoints;
        Data->Pose.SkeletonId = Data->Skeleton.Id;
        Data->ContactPose = Data->InitialContactPose;
        Data->AppliedPlan = ContactPlan{};
        Data->Tick = 0U;
        Data->StateEpoch += 1U;
        ResetBody(*Data);
        if ((Data->Config.Terrain == 4U) && (Data->Config.UseKernelBody != 0U))
        {
            Showcase::BuildProceduralTrail(Data->BodyPosition.Y, Data->Procedural);
            Data->Terrain = Data->Procedural.World;
        }
        Pcmf::EvaluateFk(Data->Skeleton, Data->ContactPose, Data->BodyPosition, Data->BodyYaw, Data->WorldPose);
        ResetKernelBody(*Data);
        SeedObservability(Data->Observability);
        Data->LastTickKind = PlanTickKind::Replan;
        Data->ReleasedAnchorMask = 0U;
        Data->LastPlanCommitted = 0U;
        Data->Failed = 0U;
        Data->LastErrorCode = ContractError::None;
        Data->LastErrorText = "";
    }

    void PcmlLoop::SetInput(const PcmlInput& InInput) noexcept
    {
        if (Data != nullptr)
        {
            Data->Input = InInput;
        }
    }

    namespace
    {
        /** @return Synthetic support height for the animation-only showcase presets. */
        [[nodiscard]] float ReferenceGroundHeight(const PcmlConfig& InConfig, float InX, float InY) noexcept
        {
            if (InConfig.Terrain == 0U)
            {
                return 0.0F;
            }
            if (InConfig.Terrain == 2U)
            {
                // Endless slope: a smooth 2.9 degree incline from y = 2 (the kernel world
                // approximates it with 5 cm AABB steps for contact support).
                return std::clamp(0.05F * (InY - 2.0F), 0.0F, 1.20F);
            }
            if (InConfig.Terrain == 4U)
            {
                return Scene::ProceduralHeight(InY);
            }
            if (InConfig.Terrain == 3U)
            {
                // Stairs: 20 steps along +Y, 0.18 m rise and 0.35 m tread, first riser at y = 1.
                if (InY < 1.0F)
                {
                    return 0.0F;
                }
                const float step{std::floor((InY - 1.0F) / 0.35F) + 1.0F};
                return 0.18F * std::min(step, 20.0F);
            }
            // Course: stair run x in [2, 6.2], y in [-1.5, 1.5].
            if ((InX >= 2.0F) && (InX <= 6.2F) && (InY >= -1.5F) && (InY <= 1.5F))
            {
                const std::uint32_t step{static_cast<std::uint32_t>((InX - 2.0F) / 0.35F) + 1U};
                return 0.18F * static_cast<float>(std::min<std::uint32_t>(step, 12U));
            }
            // Course: ramp x in [-8, -2], y in [-4, 4], rising toward -2.
            if ((InX >= -8.0F) && (InX <= -2.0F) && (InY >= -4.0F) && (InY <= 4.0F))
            {
                return 1.2F * ((InX + 8.0F) / 6.0F);
            }
            return 0.0F;
        }

        /** Integrate the reference body once for the tick; this is the only body writer. */
        void IntegrateBody(PcmlLoop::State& InOutState) noexcept
        {
            const PcmlConfig& config{InOutState.Config};
            const PcmlInput& input{InOutState.Input};
            const float deltaSeconds{config.FixedDeltaSeconds};

            float forward{Clamp(input.MoveForward, -1.0F, 1.0F)};
            float right{Clamp(input.MoveRight, -1.0F, 1.0F)};
            float magnitude{std::sqrt((forward * forward) + (right * right))};
            if (magnitude > 1.0F)
            {
                forward /= magnitude;
                right /= magnitude;
                magnitude = 1.0F;
            }
            if (magnitude < 0.05F)
            {
                forward = 0.0F;
                right = 0.0F;
                magnitude = 0.0F;
            }

            const bool running{(input.Run != 0U) || (input.Sprint != 0U)};
            const float speedLimit{(input.TargetSpeed >= 0.0F)
                                       ? std::min(input.TargetSpeed, std::max(config.WalkSpeed, config.RunSpeed))
                                       : (running ? config.RunSpeed : config.WalkSpeed)};
            const float targetSpeed{speedLimit * magnitude};
            InOutState.WishSpeedMps = targetSpeed;

            const Pcmf::Vector3 forwardAxis{ForwardOf(InOutState.BodyYaw)};
            const Pcmf::Vector3 rightAxis{RightOf(InOutState.BodyYaw)};
            const Pcmf::Vector3 wishDirection{(forwardAxis.X * forward) + (rightAxis.X * right),
                                              (forwardAxis.Y * forward) + (rightAxis.Y * right),
                                              0.0F};

            const Pcmf::Vector3 targetVelocity{wishDirection.X * targetSpeed, wishDirection.Y * targetSpeed, 0.0F};
            const Pcmf::Vector3 delta{
                targetVelocity.X - InOutState.BodyVelocity.X, targetVelocity.Y - InOutState.BodyVelocity.Y, 0.0F};
            const float deltaLength{std::sqrt((delta.X * delta.X) + (delta.Y * delta.Y))};
            const float currentSpeed{std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                               (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y))};
            const float rate{(targetSpeed < currentSpeed) ? config.Deceleration : config.Acceleration};
            const float maxDelta{rate * deltaSeconds};
            if ((deltaLength <= maxDelta) || (deltaLength <= 1.0e-6F))
            {
                InOutState.BodyVelocity = targetVelocity;
            }
            else
            {
                const float scale{maxDelta / deltaLength};
                InOutState.BodyVelocity.X += delta.X * scale;
                InOutState.BodyVelocity.Y += delta.Y * scale;
                InOutState.BodyVelocity.Z = 0.0F;
            }

            const float maxSpeed{std::max(config.WalkSpeed, config.RunSpeed)};
            const float speed{std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                        (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y))};
            if (speed > maxSpeed)
            {
                const float scale{maxSpeed / speed};
                InOutState.BodyVelocity.X *= scale;
                InOutState.BodyVelocity.Y *= scale;
            }

            InOutState.BodyPosition.X += InOutState.BodyVelocity.X * deltaSeconds;
            InOutState.BodyPosition.Y += InOutState.BodyVelocity.Y * deltaSeconds;
            InOutState.GroundZ = ReferenceGroundHeight(config, InOutState.BodyPosition.X, InOutState.BodyPosition.Y);
            InOutState.BodyPosition.Z = InOutState.GroundZ + config.BodyHeight;
            InOutState.BodyYaw =
                WrapYaw(InOutState.BodyYaw + (Clamp(input.Turn, -1.0F, 1.0F) * config.TurnRateRadians * deltaSeconds));
            InOutState.BodyHeight = InOutState.BodyPosition.Z;
            InOutState.Speed = std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                         (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y));
        }

        /**
         * @brief Build the solver-authored query for the current tick.
         *
         * Contact evidence is the applied plan plus the previous report: a support limb
         * is confirmed by the host reference body, and its centre comes from the stable
         * anchor, then the planned foothold, then the current sole position.
         */
        ContractError BuildQuery(PcmlLoop::State& InOutState, std::uint32_t InTick, const MotionStep& InStep) noexcept
        {
            MotionQuery& query{InOutState.Query};
            query = MotionQuery{};
            query.Tick = InTick;
            query.DeltaMicroseconds = static_cast<std::uint32_t>(
                std::max<long>(1L, std::lround(static_cast<double>(InOutState.Config.FixedDeltaSeconds) * 1000000.0)));
            query.Mode = Coupling::AuthorityMode::Kernel;
            query.Gravity = QuantizeSpeed(GravityMps2);
            query.TimeScale = Coupling::UnitFraction;

            const Pcmf::Vector3 facing{ForwardOf(InOutState.BodyYaw)};
            const MotionVector bodyRaw{ToRaw(InOutState.BodyPosition)};
            const MotionVector bodyVelocityRaw{
                QuantizeSpeed(InOutState.BodyVelocity.X), QuantizeSpeed(InOutState.BodyVelocity.Y), 0};
            query.PositionX = Kernel::Math::QuantizePosition(static_cast<double>(InOutState.BodyPosition.X));
            query.PositionY = Kernel::Math::QuantizePosition(static_cast<double>(InOutState.BodyPosition.Y));
            query.PositionZ = Kernel::Math::QuantizePosition(static_cast<double>(InOutState.BodyPosition.Z));
            query.VelocityX = Kernel::Math::QuantizeSpeed(static_cast<double>(InOutState.BodyVelocity.X));
            query.VelocityY = Kernel::Math::QuantizeSpeed(static_cast<double>(InOutState.BodyVelocity.Y));
            query.VelocityZ = Kernel::Math::QuantizeSpeed(0.0);
            query.FacingX = QuantizeUnit(facing.X);
            query.FacingY = QuantizeUnit(facing.Y);
            const float yawRateRadians{Clamp(InOutState.Input.Turn, -1.0F, 1.0F) * InOutState.Config.TurnRateRadians};
            query.YawRate = Kernel::Math::QuantizeAngle(static_cast<double>(yawRateRadians));

            query.BodyPosition = bodyRaw;
            query.BodyVelocity = bodyVelocityRaw;
            query.BodyFacing = FacingOf(InOutState.BodyYaw);
            query.BodyYawRate = QuantizeAngle(yawRateRadians);
            query.BodyHeight = QuantizePosition(InOutState.BodyHeight);
            query.StateEpoch = InOutState.StateEpoch;
            query.ModeEpoch = 1U;
            query.FieldEpoch = 1U;
            query.SkeletonId = InOutState.Skeleton.Id;
            query.SnapshotAge = 0U;
            query.StyleId = 0U;
            query.MassGrams = InOutState.Config.MassGrams;

            const Pcmf::PcmfObservability& observation{InOutState.Observability};
            query.PhaseEpoch = observation.PhaseEpoch;
            query.BodyPhase = observation.BodyPhase;
            query.PhaseRate = observation.PhaseRate;
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                query.LimbPhase[limb] = observation.LimbPhase[limb];
                query.PhaseConfidence[limb] = observation.PhaseConfidence[limb];
            }
            query.PatternId = observation.PatternId;
            query.ContactRegimeId = observation.ContactRegimeId;
            query.DirectionId = observation.DirectionId;
            query.TerrainId = observation.TerrainId;

            query.AppliedPlan = InOutState.Scheduler.GetAppliedPlan();
            query.AppliedPlanId = InStep.AppliedPlanId;
            query.ProposedPlanId = 0U;
            query.PlanLeaseTicks = static_cast<std::uint16_t>(
                std::min<std::uint32_t>(query.AppliedPlan.PlanLeaseTicks, std::numeric_limits<std::uint16_t>::max()));
            query.PlanLeaseRemaining =
                (query.AppliedPlan.PlanValidTo > InTick)
                    ? static_cast<std::uint16_t>(std::min<std::uint32_t>(query.AppliedPlan.PlanValidTo - InTick,
                                                                         std::numeric_limits<std::uint16_t>::max()))
                    : 0U;
            query.TickKind = InStep.TickKind;
            query.PowerBudget = InOutState.Config.PowerBudget;
            query.BrakeAuthority = InOutState.Config.BrakeAuthority;
            query.AimYaw = QuantizeAngle(InOutState.Input.AimYaw);
            query.TorsoYaw = query.AimYaw;
            query.WishSpeed = QuantizeSpeed(InOutState.WishSpeedMps);
            query.WishYaw = QuantizeAngle(InOutState.Input.AimYaw);

            query.LimbCount = std::min(InOutState.Skeleton.LimbCount, Coupling::MaxMotionLimbs);

            Pcmf::WorldPose supportWorld{};
            Pcmf::EvaluateFk(
                InOutState.Skeleton, InOutState.ContactPose, InOutState.BodyPosition, InOutState.BodyYaw, supportWorld);

            const std::uint32_t supportMask{SupportMaskAt(query.AppliedPlan, InTick)};
            const bool planApplied{InStep.PlanApplied != 0U};

            struct LimbEvidence
            {
                bool Planted{false};

                ContactState State{ContactState::Swing};

                Pcmf::Vector3 Centre{};

                std::uint32_t AnchorAge{0U};

                std::uint8_t HasAnchor{0U};
            };

            LimbEvidence evidence[Coupling::MaxMotionLimbs]{};
            std::uint32_t plantedCount{0U};
            std::uint32_t lastPlanted{0U};
            for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
            {
                LimbEvidence& limbEvidence{evidence[limb]};
                const bool kernelContact{(InOutState.Config.UseKernelBody != 0U) &&
                                         InOutState.KernelFeet[limb].Supported};
                if (planApplied)
                {
                    limbEvidence.State =
                        ((supportMask & (1U << limb)) != 0U) ? ContactState::Confirmed : ContactState::Swing;
                }
                else if (InOutState.Config.UseKernelBody != 0U)
                {
                    limbEvidence.State = kernelContact ? ContactState::Confirmed : ContactState::Swing;
                }
                else
                {
                    limbEvidence.State = InOutState.Report.ContactStates[limb];
                }
                limbEvidence.Planted = limbEvidence.State != ContactState::Swing;
                limbEvidence.Centre = kernelContact ? InOutState.KernelFeet[limb].Point
                                                    : SoleCentreWorld(InOutState.Skeleton, supportWorld, limb);
                if (limbEvidence.Planted)
                {
                    ++plantedCount;
                    lastPlanted = limb;
                    const Coupling::MotionAnchor& anchor{InOutState.Report.Anchors[limb]};
                    if (anchor.Valid != 0U)
                    {
                        const Pcmf::Vector3 anchorPoint{ToMeters(anchor.Point)};
                        limbEvidence.Centre.X = anchorPoint.X;
                        limbEvidence.Centre.Y = anchorPoint.Y;
                        if (InOutState.Config.UseKernelBody == 0U)
                        {
                            limbEvidence.Centre.Z = anchorPoint.Z;
                        }
                        limbEvidence.AnchorAge = anchor.Age;
                        limbEvidence.HasAnchor = 1U;
                    }
                    else if ((planApplied) && (query.AppliedPlanId != 0U))
                    {
                        const Pcmf::Vector3 foothold{ToMeters(query.AppliedPlan.Limbs[limb].Foothold)};
                        limbEvidence.Centre.X = foothold.X;
                        limbEvidence.Centre.Y = foothold.Y;
                    }
                }
                if (InOutState.Config.UseKernelBody != 0U)
                {
                    if (kernelContact)
                    {
                        // The kernel body origin is the pelvis in this host. Derive the
                        // support plane from that origin instead of feeding the PCMF
                        // foot height back into the next solve.
                        limbEvidence.Centre.Z = InOutState.BodyPosition.Z - InOutState.Config.BodyHeight;
                    }
                }
                else
                {
                    limbEvidence.Centre.Z = InOutState.GroundZ;
                }
            }

            Pcmf::Vector3 limbNormals[Coupling::MaxMotionLimbs]{};
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                limbNormals[limb] = ((InOutState.Config.UseKernelBody != 0U) && InOutState.KernelFeet[limb].Supported)
                                        ? InOutState.KernelFeet[limb].Normal
                                        : Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            }

            const float massKilograms{static_cast<float>(InOutState.Config.MassGrams) / 1000.0F};
            const std::int64_t weightRaw{
                std::lround(static_cast<double>(massKilograms) * static_cast<double>(GravityMps2) * 1024.0)};
            const std::int64_t forcePerLimb{plantedCount != 0U ? (weightRaw / plantedCount) : 0};
            const std::int64_t impulsePerLimb{std::lround(
                static_cast<double>(forcePerLimb) * static_cast<double>(InOutState.Config.FixedDeltaSeconds) * 64.0)};
            MotionFraction shareBase{0U};
            MotionFraction shareRemainder{0U};
            if (plantedCount != 0U)
            {
                shareBase = static_cast<MotionFraction>(Coupling::MotionFractionOne / plantedCount);
                shareRemainder = static_cast<MotionFraction>(Coupling::MotionFractionOne - (shareBase * plantedCount));
            }

            const MotionFraction friction{QuantizeFraction(GroundFriction)};
            std::uint32_t contactCount{0U};
            for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
            {
                const LimbEvidence& limbEvidence{evidence[limb]};
                MotionFraction share{0U};
                if (limbEvidence.Planted)
                {
                    share = static_cast<MotionFraction>(shareBase + ((limb == lastPlanted) ? shareRemainder : 0U));
                }
                MotionLimb& limbData{query.Limbs[limb]};
                limbData.Phase = observation.LimbPhase[limb];
                limbData.PhaseRate = observation.PhaseRate;
                limbData.Contact = limbEvidence.State;
                limbData.ContactPointBase = static_cast<std::uint8_t>(contactCount);
                limbData.ContactPointCount = limbEvidence.Planted ? 2U : 0U;
                limbData.CoPValid = limbEvidence.Planted ? 1U : 0U;
                limbData.FootVelocitySource = static_cast<std::uint8_t>(Coupling::FootVelocitySource::ContactProgram);
                limbData.NormalForce = static_cast<MotionForce>(forcePerLimb);
                limbData.NormalImpulse = static_cast<MotionImpulse>(impulsePerLimb);
                if ((InOutState.Config.UseKernelBody != 0U) && InOutState.KernelFeet[limb].Supported)
                {
                    limbData.NormalForce = static_cast<MotionForce>(
                        std::lround(static_cast<double>(InOutState.KernelFeet[limb].NormalForce) * 1024.0));
                    limbData.NormalImpulse = static_cast<MotionImpulse>(
                        std::lround(static_cast<double>(InOutState.KernelFeet[limb].NormalForce) *
                                    static_cast<double>(InOutState.Config.FixedDeltaSeconds) * 64.0));
                }
                limbData.TangentialForce = 0;
                limbData.Impulse = 0;
                limbData.LoadShare = share;
                limbData.Traction = limbEvidence.Planted ? friction : 0U;
                limbData.Windup = 0U;
                limbData.Slip = 0U;
                limbData.CoP = ToRaw(limbEvidence.Centre);
                limbData.FootVelocityMin = QuantizeSpeed(-InOutState.Config.RunSpeed);
                limbData.FootVelocityMax = QuantizeSpeed(InOutState.Config.RunSpeed);
                limbData.AuthoredFraction = limbEvidence.Planted ? Coupling::UnitFraction : 0U;
                limbData.Flags = limbEvidence.Planted ? 1U : 0U;

                if (limbEvidence.Planted)
                {
                    // The stable anchor is the sole contact point. Do not rebuild it as
                    // "foot centre + toe offset": that would move the anchor by one sole
                    // half-length every tick and trip the slip release.
                    const Pcmf::Vector3 toe{limbEvidence.HasAnchor != 0U
                                                ? limbEvidence.Centre
                                                : Pcmf::Add(limbEvidence.Centre, Pcmf::Scale(facing, SoleHalfLength))};
                    const Pcmf::Vector3 heel{
                        limbEvidence.HasAnchor != 0U
                            ? Pcmf::Subtract(limbEvidence.Centre, Pcmf::Scale(facing, SoleHalfLength * 2.0F))
                            : Pcmf::Add(limbEvidence.Centre, Pcmf::Scale(facing, -SoleHalfLength))};
                    const Pcmf::Vector3 points[2]{toe, heel};
                    const std::uint32_t base{contactCount};
                    for (std::uint32_t point{0U}; point < 2U; ++point)
                    {
                        if (contactCount >= Coupling::MaxContactPoints)
                        {
                            break;
                        }
                        MotionContactPoint& contact{query.ContactPoints[contactCount]};
                        contact = MotionContactPoint{};
                        contact.LimbId = static_cast<std::uint8_t>(limb);
                        contact.SolePointIndex = static_cast<std::uint8_t>(point);
                        contact.Loaded = 1U;
                        contact.FrameId = static_cast<std::uint16_t>(contactCount);
                        contact.PlaneId = static_cast<std::uint16_t>(limb);
                        contact.Point = ToRaw(points[point]);
                        contact.Normal = ToRawDirection(limbNormals[limb]);
                        contact.GradientX = 0;
                        contact.GradientY = 0;

                        MotionContactFrame& frame{query.ContactFrames[contactCount]};
                        frame = MotionContactFrame{};
                        frame.ContactPointId = static_cast<std::uint8_t>(contactCount);
                        frame.LimbId = static_cast<std::uint8_t>(limb);
                        frame.SolePointIndex = static_cast<std::uint8_t>(point);
                        frame.FrameId = static_cast<std::uint16_t>(contactCount);
                        frame.PlaneId = static_cast<std::uint16_t>(limb);
                        frame.Point = contact.Point;
                        frame.Normal = contact.Normal;
                        frame.GradientX = 0;
                        frame.GradientY = 0;
                        ++contactCount;
                    }
                    limbData.ContactPointBase = static_cast<std::uint8_t>(base);
                    limbData.ContactPointCount = static_cast<std::uint8_t>(contactCount - base);
                }
            }
            query.ContactPointCount = contactCount;
            query.ContactFrameCount = contactCount;

            // A ground plane per limb keeps the flat preview query well formed even while
            // one foot swings; a swing plane carries no load and is not marked confirmed.
            query.MotionSupportCount = std::min(InOutState.Skeleton.LimbCount, Coupling::MaxMotionSupports);
            query.SupportCount = query.MotionSupportCount;
            for (std::uint32_t limb{0U}; limb < query.MotionSupportCount; ++limb)
            {
                const LimbEvidence& limbEvidence{evidence[limb]};
                MotionFraction share{0U};
                if (limbEvidence.Planted)
                {
                    share = static_cast<MotionFraction>(shareBase + ((limb == lastPlanted) ? shareRemainder : 0U));
                }
                const MotionVector centreRaw{ToRaw(limbEvidence.Centre)};
                MotionSupport& support{query.MotionSupports[limb]};
                support = MotionSupport{};
                support.Point = centreRaw;
                support.Normal = ToRawDirection(limbNormals[limb]);
                support.SurfaceVelocity = MotionVector{};
                support.Friction = friction;
                support.NormalForce = limbEvidence.Planted ? static_cast<MotionForce>(forcePerLimb) : 0;
                if ((InOutState.Config.UseKernelBody != 0U) && InOutState.KernelFeet[limb].Supported)
                {
                    support.NormalForce = static_cast<MotionForce>(
                        std::lround(static_cast<double>(InOutState.KernelFeet[limb].NormalForce) * 1024.0));
                }
                support.LoadShare = share;
                support.Traction = limbEvidence.Planted ? friction : 0U;
                support.CoP = centreRaw;
                support.AnchorAge = static_cast<std::uint16_t>(
                    std::min<std::uint32_t>(limbEvidence.AnchorAge, std::numeric_limits<std::uint16_t>::max()));
                support.Channel = static_cast<std::uint8_t>(limb);
                support.ContactFrameBase =
                    limbEvidence.Planted ? query.Limbs[limb].ContactPointBase : static_cast<std::uint8_t>(0U);
                support.ContactFrameCount = limbEvidence.Planted ? 2U : 0U;
                support.Flags = limbEvidence.Planted ? static_cast<std::uint8_t>(Coupling::SupportPlaneFlag::Confirmed)
                                                     : static_cast<std::uint8_t>(Coupling::SupportPlaneFlag::None);

                SupportPlane& legacy{query.Supports[limb]};
                legacy = SupportPlane{};
                legacy.PointX = centreRaw.X;
                legacy.PointY = centreRaw.Y;
                legacy.PointZ = centreRaw.Z;
                legacy.NormalX = support.Normal.X;
                legacy.NormalY = support.Normal.Y;
                legacy.NormalZ = support.Normal.Z;
                legacy.VelocityX = 0;
                legacy.VelocityY = 0;
                legacy.VelocityZ = 0;
                legacy.Friction = friction;
                legacy.Channel = static_cast<std::uint16_t>(limb);
                legacy.Flags =
                    limbEvidence.Planted ? static_cast<std::uint32_t>(Coupling::SupportPlaneFlag::Confirmed) : 0U;
            }

            const bool grounded{plantedCount != 0U};
            const std::uint32_t groundFlag{grounded ? static_cast<std::uint32_t>(QueryFlag::Grounded) : 0U};
            query.Flags = groundFlag;
            query.MotionFlags = groundFlag;

            // Reachable-envelope samples: constant-velocity extrapolation at 0.1 s steps.
            const Pcmf::Vector3 velocity{ToMeters(bodyVelocityRaw)};
            std::uint32_t trajectoryCount{0U};
            for (std::uint32_t sample{0U}; sample < Coupling::MaxMotionTrajectorySamples; ++sample)
            {
                const std::uint32_t timeTicks{6U * (sample + 1U)};
                const float seconds{static_cast<float>(timeTicks) * InOutState.Config.FixedDeltaSeconds};
                MotionTrajectorySample& entry{query.MotionTrajectory[trajectoryCount]};
                entry = MotionTrajectorySample{};
                entry.Position = ToRaw(Pcmf::Vector3{InOutState.BodyPosition.X + (velocity.X * seconds),
                                                     InOutState.BodyPosition.Y + (velocity.Y * seconds),
                                                     InOutState.BodyHeight});
                entry.Velocity = bodyVelocityRaw;
                entry.Facing = FacingOf(InOutState.BodyYaw);
                entry.TimeTicks = static_cast<std::uint16_t>(
                    std::min<std::uint32_t>(timeTicks, std::numeric_limits<std::uint16_t>::max()));
                entry.ContactMask = static_cast<std::uint16_t>(SupportMaskAt(query.AppliedPlan, InTick + timeTicks));
                entry.Flags = 0U;
                entry.AvailableAcceleration = static_cast<std::int32_t>(
                    std::lround(static_cast<double>(InOutState.Config.Acceleration) * 1024.0));
                entry.RequiredImpulse = 0;
                ++trajectoryCount;
            }
            query.MotionTrajectoryCount = trajectoryCount;

            for (std::uint32_t sample{0U}; sample < Coupling::MaxTrajectorySamples; ++sample)
            {
                const float seconds{0.2F * static_cast<float>(sample + 1U)};
                Coupling::TrajectorySample& entry{query.Trajectory[sample]};
                entry = Coupling::TrajectorySample{};
                entry.X = QuantizePosition(velocity.X * seconds);
                entry.Y = QuantizePosition(velocity.Y * seconds);
                entry.Z = 0;
                const Pcmf::Vector3 direction{(InOutState.Speed > 0.05F) ? Pcmf::Vector3{velocity.X, velocity.Y, 0.0F}
                                                                         : facing};
                const MotionDirection quantized{DirectionOf(direction)};
                entry.DirectionX = quantized.X;
                entry.DirectionY = quantized.Y;
                entry.DirectionZ = 0;
                entry.TimeMilliseconds = static_cast<std::uint16_t>(200U * (sample + 1U));
            }

            query.EnvironmentHeightCount = std::min<std::uint32_t>(8U, Coupling::MaxEnvironmentHeights);
            for (std::uint32_t sample{0U}; sample < query.EnvironmentHeightCount; ++sample)
            {
                query.EnvironmentHeights[sample] = 0;
            }
            query.EnvironmentConfidence = Coupling::UnitFraction;

            return Coupling::ValidateMotionQuery(query);
        }

        /** Apply the bounded ledger correction to the pose root and evaluate FK. */
        void ApplyPoseCorrection(PcmlLoop::State& InOutState) noexcept
        {
            InOutState.ContactPose = Pcmf::Pose{};
            Pcmf::DecodePose(InOutState.Pose, InOutState.ContactPose);

            // Visible root = canonical body proxy + PoseRootOffset + DisplayRootResidual
            // + the coupling's bounded PoseCorrection. PoseCorrection is one visible
            // offset and is never written back to canonical state.
            std::int64_t correction[3]{static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[0]) +
                                           static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[0]) +
                                           static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.X),
                                       static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[1]) +
                                           static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[1]) +
                                           static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.Y),
                                       static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[2]) +
                                           static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[2]) +
                                           static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.Z)};
            const std::int64_t cap{InOutState.RootCorrectionCap};
            const std::uint64_t squared{static_cast<std::uint64_t>(
                (correction[0] * correction[0]) + (correction[1] * correction[1]) + (correction[2] * correction[2]))};
            const std::int64_t magnitude{static_cast<std::int64_t>(std::sqrt(static_cast<double>(squared)))};
            if ((cap <= 0) || (magnitude > cap))
            {
                if (magnitude > 0)
                {
                    correction[0] = (correction[0] * cap) / magnitude;
                    correction[1] = (correction[1] * cap) / magnitude;
                    correction[2] = (correction[2] * cap) / magnitude;
                }
                else
                {
                    correction[0] = 0;
                    correction[1] = 0;
                    correction[2] = 0;
                }
            }
            InOutState.AppliedRootCorrection[0] = static_cast<MotionPosition>(correction[0]);
            InOutState.AppliedRootCorrection[1] = static_cast<MotionPosition>(correction[1]);
            InOutState.AppliedRootCorrection[2] = static_cast<MotionPosition>(correction[2]);
            InOutState.RootCorrection = Pcmf::Vector3{DequantizePosition(InOutState.AppliedRootCorrection[0]),
                                                      DequantizePosition(InOutState.AppliedRootCorrection[1]),
                                                      DequantizePosition(InOutState.AppliedRootCorrection[2])};

            if (InOutState.Pose.JointCount > 0U)
            {
                const MotionPosition encodedX{ClampPositionRaw(
                    static_cast<std::int64_t>(InOutState.Pose.Joints[0].Translation.X) + correction[0])};
                const MotionPosition encodedY{ClampPositionRaw(
                    static_cast<std::int64_t>(InOutState.Pose.Joints[0].Translation.Y) + correction[1])};
                const MotionPosition encodedZ{ClampPositionRaw(
                    static_cast<std::int64_t>(InOutState.Pose.Joints[0].Translation.Z) + correction[2])};
                InOutState.Pose.Joints[0].Translation.X = encodedX;
                InOutState.Pose.Joints[0].Translation.Y = encodedY;
                InOutState.Pose.Joints[0].Translation.Z = encodedZ;
            }

            Pcmf::Pose visiblePose{};
            Pcmf::DecodePose(InOutState.Pose, visiblePose);
            Pcmf::EvaluateFk(
                InOutState.Skeleton, visiblePose, InOutState.BodyPosition, InOutState.BodyYaw, InOutState.WorldPose);

            if (InOutState.Config.UseKernelBody != 0U)
            {
                for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
                {
                    InOutState.FootSlip[limb] = 0.0F;
                    const Coupling::MotionAnchor& anchor{InOutState.Report.Anchors[limb]};
                    if ((anchor.Valid == 0U) || (limb >= InOutState.Skeleton.LimbCount))
                    {
                        continue;
                    }
                    const Pcmf::Vector3 sole{SoleCentreWorld(InOutState.Skeleton, InOutState.WorldPose, limb)};
                    const Pcmf::Vector3 anchored{ToMeters(anchor.Point)};
                    const float dx{sole.X - anchored.X};
                    const float dy{sole.Y - anchored.Y};
                    InOutState.FootSlip[limb] = std::sqrt((dx * dx) + (dy * dy));
                }
            }
        }

        void Fail(PcmlLoop::State& InOutState, const char* InText, ContractError InError) noexcept
        {
            InOutState.Failed = 1U;
            InOutState.LastErrorText = InText;
            InOutState.LastErrorCode = InError;
        }
    }  // namespace

    void PcmlLoop::Tick() noexcept
    {
        if ((Data == nullptr) || (Data->Initialized == 0U) || (Data->Failed != 0U))
        {
            return;
        }
        if (Data->Tick > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max()))
        {
            Fail(*Data, "tick index exceeds the motion contract range", ContractError::None);
            return;
        }

        const std::uint32_t tickIndex{static_cast<std::uint32_t>(Data->Tick)};
        const MotionStep step{Data->Scheduler.BeginTick(tickIndex)};
        const ContactPlan appliedForTick{Data->Scheduler.GetAppliedPlan()};

        ApplyAutoDrive(*Data);
        if (Data->Config.UseKernelBody != 0U)
        {
            StepKernelBody(*Data);
        }
        else
        {
            IntegrateBody(*Data);
        }

        const ContractError queryError{BuildQuery(*Data, tickIndex, step)};
        if (queryError != ContractError::None)
        {
            Fail(*Data, "motion query validation failed", queryError);
            return;
        }

        Data->Prediction = Data->Scheduler.Predict(Data->Query);
        Data->LastPlanCommitted = 0U;
        Data->ReleasedAnchorMask = 0U;

        MotionPoseBuffer& pose{Data->Pose};
        pose.Capacity = Coupling::MaxPoseJoints;
        const bool evaluated{(Data->NullMode != 0U) ? Data->NullBackend.Evaluate(Data->Query, pose, Data->Report)
                                                    : Data->Backend.Evaluate(Data->Query, pose, Data->Report)};
        if (!evaluated)
        {
            Fail(*Data, "PCMF evaluation failed", ContractError::None);
            return;
        }
        pose.SkeletonId = Data->Skeleton.Id;
        if (pose.JointCount == 0U)
        {
            Fail(*Data, "PCMF evaluation produced an empty pose", ContractError::InvalidPose);
            return;
        }
        const ContractError poseError{Coupling::ValidatePoseBuffer(pose)};
        if (poseError != ContractError::None)
        {
            Fail(*Data, "pose buffer validation failed", poseError);
            return;
        }

        ContractError reportError{Coupling::ValidateMotionReport(Data->Report)};
        if ((reportError != ContractError::None) && (Data->Report.HasPlanDraft != 0U))
        {
            // A malformed draft is discarded; the rest of the report still corrects the tick.
            Data->Report.HasPlanDraft = 0U;
            Data->Report.PlanDraft = ContactPlan{};
            Data->Report.MotionQualityFlags |= static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PlanRejected);
            reportError = Coupling::ValidateMotionReport(Data->Report);
        }
        if (reportError != ContractError::None)
        {
            Fail(*Data, "motion report validation failed", reportError);
            return;
        }

        Data->Ledger = Data->Scheduler.Reconcile(Data->Query, Data->Report);

        if ((step.TickKind == PlanTickKind::Replan) && (Data->Report.HasPlanDraft != 0U))
        {
            const bool committed{Data->Scheduler.CommitPlan(Data->Report.PlanDraft, tickIndex)};
            Data->LastPlanCommitted = committed ? 1U : 0U;
            if (!committed)
            {
                Data->Report.MotionQualityFlags |=
                    static_cast<std::uint32_t>(Coupling::MotionQualityFlag::PlanRejected);
            }
            else if (Coupling::HasMotionEvent(Data->Scheduler.GetLedger().Flags, Coupling::MotionEvent::PlanChanged))
            {
                Data->ReleasedAnchorMask = Data->Scheduler.GetLedger().ReleasedAnchorMask;
            }
        }
        else
        {
            (void)Data->Scheduler.CarryLease(tickIndex);
        }

        Data->Ledger = Data->Scheduler.GetLedger();
        Data->AppliedPlan = appliedForTick;
        Data->LastTickKind = step.TickKind;

        ApplyPoseCorrection(*Data);

        Data->Observability = (Data->NullMode != 0U) ? Pcmf::PcmfObservability{} : Data->Backend.GetObservability();
        ++Data->Tick;
    }

    bool PcmlLoop::IsInitialized() const noexcept
    {
        return (Data != nullptr) && (Data->Initialized != 0U);
    }

    bool PcmlLoop::IsHealthy() const noexcept
    {
        return (Data != nullptr) && (Data->Initialized != 0U) && (Data->Failed == 0U);
    }

    const char* PcmlLoop::GetLastError() const noexcept
    {
        return (Data != nullptr) ? Data->LastErrorText : "";
    }

    ContractError PcmlLoop::GetLastContractError() const noexcept
    {
        return (Data != nullptr) ? Data->LastErrorCode : ContractError::None;
    }

    const PcmlConfig& PcmlLoop::GetConfig() const noexcept
    {
        static const PcmlConfig emptyConfig{};
        return (Data != nullptr) ? Data->Config : emptyConfig;
    }

    std::uint64_t PcmlLoop::GetTick() const noexcept
    {
        return (Data != nullptr) ? Data->Tick : 0U;
    }

    const Pcmf::Vector3& PcmlLoop::GetBodyPosition() const noexcept
    {
        static const Pcmf::Vector3 origin{};
        return (Data != nullptr) ? Data->BodyPosition : origin;
    }

    Pcmf::Vector3 PcmlLoop::GetBodyVelocity() const noexcept
    {
        return (Data != nullptr) ? Data->BodyVelocity : Pcmf::Vector3{};
    }

    float PcmlLoop::GetBodyYaw() const noexcept
    {
        return (Data != nullptr) ? Data->BodyYaw : 0.0F;
    }

    float PcmlLoop::GetBodyHeight() const noexcept
    {
        return (Data != nullptr) ? Data->BodyHeight : 0.0F;
    }

    float PcmlLoop::GetSpeed() const noexcept
    {
        return (Data != nullptr) ? Data->Speed : 0.0F;
    }

    const Pcmf::Skeleton& PcmlLoop::GetSkeleton() const noexcept
    {
        static const Pcmf::Skeleton emptySkeleton{};
        return (Data != nullptr) ? Data->Skeleton : emptySkeleton;
    }

    const MotionQuery& PcmlLoop::GetQuery() const noexcept
    {
        static const MotionQuery emptyQuery{};
        return (Data != nullptr) ? Data->Query : emptyQuery;
    }

    const MotionReport& PcmlLoop::GetReport() const noexcept
    {
        static const MotionReport emptyReport{};
        return (Data != nullptr) ? Data->Report : emptyReport;
    }

    const Coupling::MotionLedgerState& PcmlLoop::GetLedger() const noexcept
    {
        static const Coupling::MotionLedgerState emptyLedger{};
        return (Data != nullptr) ? Data->Ledger : emptyLedger;
    }

    const Coupling::PredictedReport& PcmlLoop::GetPrediction() const noexcept
    {
        static const Coupling::PredictedReport emptyPrediction{};
        return (Data != nullptr) ? Data->Prediction : emptyPrediction;
    }

    const MotionPoseBuffer& PcmlLoop::GetPose() const noexcept
    {
        static const MotionPoseBuffer emptyPose{};
        return (Data != nullptr) ? Data->Pose : emptyPose;
    }

    const Pcmf::WorldPose& PcmlLoop::GetWorldPose() const noexcept
    {
        static const Pcmf::WorldPose emptyWorld{};
        return (Data != nullptr) ? Data->WorldPose : emptyWorld;
    }

    const Pcmf::PcmfObservability& PcmlLoop::GetObservability() const noexcept
    {
        static const Pcmf::PcmfObservability emptyObservation{};
        return (Data != nullptr) ? Data->Observability : emptyObservation;
    }

    const Pcmf::PcmfBackend& PcmlLoop::GetBackend() const noexcept
    {
        static const Pcmf::PcmfBackend emptyBackend{};
        return (Data != nullptr) ? Data->Backend : emptyBackend;
    }

    PlanTickKind PcmlLoop::GetTickKind() const noexcept
    {
        return (Data != nullptr) ? Data->LastTickKind : PlanTickKind::Replan;
    }

    std::uint32_t PcmlLoop::GetReleasedAnchorMask() const noexcept
    {
        return (Data != nullptr) ? Data->ReleasedAnchorMask : 0U;
    }

    const ContactPlan& PcmlLoop::GetAppliedPlan() const noexcept
    {
        static const ContactPlan emptyPlan{};
        return (Data != nullptr) ? Data->AppliedPlan : emptyPlan;
    }

    const ContactPlan& PcmlLoop::GetCommittedPlan() const noexcept
    {
        static const ContactPlan emptyPlan{};
        return (Data != nullptr) ? Data->Scheduler.GetCommittedPlan() : emptyPlan;
    }

    Pcmf::Vector3 PcmlLoop::GetRootCorrection() const noexcept
    {
        return (Data != nullptr) ? Data->RootCorrection : Pcmf::Vector3{};
    }

    bool PcmlLoop::LastPlanCommitted() const noexcept
    {
        return (Data != nullptr) && (Data->LastPlanCommitted != 0U);
    }

    bool PcmlLoop::HasKernel() const noexcept
    {
        return (Data != nullptr) && (Data->Config.UseKernelBody != 0U);
    }

    float PcmlLoop::GetKernelNormalForce(int InLimb) const noexcept
    {
        if ((Data == nullptr) || (InLimb < 0) || (InLimb >= static_cast<int>(Coupling::MaxMotionLimbs)))
        {
            return 0.0F;
        }
        return Data->KernelFeet[static_cast<std::size_t>(InLimb)].NormalForce;
    }

    float PcmlLoop::GetKernelTotalForce() const noexcept
    {
        return (Data != nullptr) ? Data->KernelTotalForce : 0.0F;
    }

    float PcmlLoop::GetKernelDisplacement() const noexcept
    {
        return (Data != nullptr) ? Data->KernelDisplacement : 0.0F;
    }

    float PcmlLoop::GetFootSlip(int InLimb) const noexcept
    {
        if ((Data == nullptr) || (InLimb < 0) || (InLimb >= static_cast<int>(Coupling::MaxMotionLimbs)))
        {
            return 0.0F;
        }
        return Data->FootSlip[static_cast<std::size_t>(InLimb)];
    }

    void PcmlLoop::SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept
    {
        if ((Data == nullptr) || (InPrimitiveId >= static_cast<std::int32_t>(Data->Backend.GetPrimitiveCount())))
        {
            return;
        }
        Data->Config.ForcedPrimitiveId = InPrimitiveId;
        Data->Backend.SetForcedPrimitive(InPrimitiveId);
    }

    std::int32_t PcmlLoop::GetForcedPrimitive() const noexcept
    {
        return (Data != nullptr) ? Data->Config.ForcedPrimitiveId : -1;
    }

    void PcmlLoop::SetForceTuning(const PcmlForceTuning& InTuning) noexcept
    {
        if (Data != nullptr)
        {
            Data->ForceTuning = InTuning;
        }
    }

    const PcmlForceTuning& PcmlLoop::GetForceTuning() const noexcept
    {
        static const PcmlForceTuning empty{};
        return (Data != nullptr) ? Data->ForceTuning : empty;
    }

    void PcmlLoop::SetAutoDrivePreset(std::uint8_t InPreset) noexcept
    {
        if (Data != nullptr)
        {
            Data->Config.AutoDrivePreset = InPreset;
        }
    }

    std::uint8_t PcmlLoop::GetAutoDrivePreset() const noexcept
    {
        return (Data != nullptr) ? Data->Config.AutoDrivePreset : 0U;
    }

    void PcmlLoop::SetTerrain(std::uint8_t InTerrain) noexcept
    {
        if ((Data == nullptr) || (InTerrain > 4U))
        {
            return;
        }
        Data->Config.Terrain = InTerrain;
        if (Data->Config.UseKernelBody != 0U)
        {
            if (InTerrain == static_cast<std::uint8_t>(Showcase::TerrainPreset::Procedural))
            {
                Showcase::BuildProceduralTrail(Data->BodyPosition.Y, Data->Procedural);
                Data->Terrain = Data->Procedural.World;
            }
            else
            {
                Showcase::BuildTerrainWorld(static_cast<Showcase::TerrainPreset>(InTerrain), Data->Terrain);
            }
            ConfigureKernelProbes(*Data);
            ResetKernelBody(*Data);
        }
        Reset();
    }

    void PcmlLoop::SetProceduralWindow(float InBodyY) noexcept
    {
        if ((Data == nullptr) || (Data->Config.Terrain != 4U) || (Data->Config.UseKernelBody == 0U))
        {
            return;
        }
        if (Showcase::AdvanceProceduralTrail(InBodyY, Data->Procedural))
        {
            Data->Terrain = Data->Procedural.World;
        }
    }

    std::int64_t PcmlLoop::GetProceduralStart() const noexcept
    {
        return (Data != nullptr) ? Data->Procedural.StartStep : 0;
    }
}  // namespace Cbl::Demo::PcmfLab
