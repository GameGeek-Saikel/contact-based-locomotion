// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcml.cpp
 * @brief Minimal physics-coupled motion loop implementation.
 */

#include <Demo/App/PcmfLab/Pcml.h>

#include <Cbl/Animation/Pcmf/Binding.h>
#include <Cbl/Core/Contacts/Budget.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Loads.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Core/Locomotion/Facing.h>
#include <Cbl/Core/Physics/StateOps.h>
#include <Cbl/Core/Time/TickConfig.h>
#include <Cbl/Math/Quantization.h>
#include <Demo/App/Showcase/TerrainWorld.h>
#include <Demo/Kit/Config/DriveBankLoader.h>
#include <Demo/Reference/Host/Backend/DemoHostCharacter.h>
#include <Demo/Reference/Host/Backend/FootAnchorSlip.h>
#include <Demo/Reference/Host/Backend/HostInput.h>
#include <Demo/Reference/Pcmf/PcmfReference.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace Cbl::Demo::PcmfLab
{
    namespace Kernel = Cbl::Kernel;

    namespace Drive = Cbl::Kernel::Drive;

    namespace Physics = Cbl::Kernel::Physics;

    namespace Locomotion = Cbl::Kernel::Locomotion;

    namespace Contacts = Cbl::Kernel::Contacts;

    namespace Config = Cbl::Demo::Config;

    namespace Host = Cbl::Host;

    namespace Time = Cbl::Kernel::Time;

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

        /** Directory that holds the drive authoring assets; the demo build supplies the asset root. */
#ifdef CBL_DEMO_ASSET_DIR
        constexpr const char* DefaultDriveAssetsDirectory{CBL_DEMO_ASSET_DIR "/Config"};
#else
        constexpr const char* DefaultDriveAssetsDirectory{"Demo/Assets/Config"};
#endif

        /** Ladder magnitude of the walk node on the three-state demo ladder (idle, walk, run). */
        constexpr float WalkLadderMagnitude{0.5F};

        /** Ladder magnitude of the Jog family; it is the run node's animation set. */
        constexpr float JogLadderMagnitude{1.0F};

        /** Ladder magnitude of the run node on the three-state demo ladder. */
        constexpr float RunLadderMagnitude{1.0F};

        /** Wish magnitude below this is no movement input. */
        constexpr float MovementDeadband{0.05F};

        constexpr double TwoPi{6.28318530717958647692};

        /** Half distance between the two reported sole points, metres. */
        constexpr float SoleHalfLength{0.08F};

        /** Defined below with the reference body helpers; declared for the kernel step. */
        void Fail(PcmlLoop::State& InOutState, const char* InText, ContractError InError) noexcept;

        /** Defined with the kernel ground helpers; declared for the load fallback. */
        [[nodiscard]] bool KernelGroundNormal(const PcmlLoop::State& InState,
                                              double& OutX,
                                              double& OutY,
                                              double& OutZ) noexcept;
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

        /** @return True when the path names a readable file. */
        [[nodiscard]] bool FileExists(const std::string& InPath) noexcept
        {
            std::ifstream stream{InPath, std::ios::binary};
            return stream.good();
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

        /** @return The body forward in the kernel L frame; yaw 0 faces +X. */
        [[nodiscard]] Pcmf::Vector3 ForwardOf(float InYaw) noexcept
        {
            return Pcmf::Vector3{std::cos(InYaw), std::sin(InYaw), 0.0F};
        }

        /** @return The body right in the kernel L frame; yaw 0 faces +Y. */
        [[nodiscard]] Pcmf::Vector3 RightOf(float InYaw) noexcept
        {
            return Pcmf::Vector3{-std::sin(InYaw), std::cos(InYaw), 0.0F};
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

        /** @return The index and world position of the lowest sole point of one limb. */
        [[nodiscard]] std::uint32_t LowestSolePointIndex(const Pcmf::Skeleton& InSkeleton,
                                                         const Pcmf::WorldPose& InWorld,
                                                         std::uint32_t InLimb,
                                                         Pcmf::Vector3& OutPoint) noexcept
        {
            std::uint32_t lowestIndex{0U};
            OutPoint = SolePointWorld(InSkeleton, InWorld, InLimb, 0U);
            for (std::uint32_t point{1U}; point < Pcmf::MaxSolePoints; ++point)
            {
                const Pcmf::Vector3 candidate{SolePointWorld(InSkeleton, InWorld, InLimb, point)};
                if (candidate.Z < OutPoint.Z)
                {
                    OutPoint = candidate;
                    lowestIndex = point;
                }
            }
            return lowestIndex;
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

        /** Rig binding view handed to the PCMF. */
        Pcmf::BindingView RigBinding{};

        /** Primitive identity table: supplied by the host in kernel-only, else copied from the field. */
        std::vector<Pcmf::FieldPrimitiveInfo> Primitives{};

        /** Human-readable warnings produced by the drive asset load. */
        std::vector<std::string> DriveWarnings{};

        /** Analysis settings from the project tuning document; the host's contact detection uses them. */
        Config::AnalysisSettings Analysis{};

        /** Owns the dynamic text behind LastErrorText. */
        std::string ErrorStorage{};

        float StopSpeedMps{0.05F};

        float SlipLimitMeters{0.08F};

        float MaxStepHeightMeters{0.22F};

        float MaxSlopeCos{0.70710678F};

        double GravityMps2{9.81};

        double MuStatic{0.9};

        double MuKinetic{0.9};

        PcmlInput Input{};

        /** Detected contact windows of the played clip; empty leaves the schedule in charge. */
        ClipContactSet ClipContacts{};

        /** Logical stances of the played clip, built from the windows; the pure-physics schedule. */
        ClipStance ClipStances[2U * MaxClipContacts]{};

        std::uint32_t ClipStanceCount{0U};

        /** Loaded-stance fraction of the played clip, supplied to the drive support channel. */
        float SupportDuty{0.0F};

        /** Peak mechanical power per limb, W/kg of body mass; zero disables that limb's cap. */
        std::array<float, Drive::MaxLimbs> LegPeakPowerWPerKg{};

        /** Maximum support force per limb, body-weight multiples. */
        std::array<float, Drive::MaxLimbs> MaxForceBodyWeights{};

        /** First-order support loading time per limb, seconds. */
        std::array<float, Drive::MaxLimbs> ForceRiseSeconds{};

        /** One while a logical stance is open on the limb, and the stance start it was opened for. */
        std::uint8_t ActiveClipStanceValid[Drive::MaxLimbs]{};

        float ActiveClipStanceStartS[Drive::MaxLimbs]{};

        Pcmf::Vector3 BodyPosition{};

        Pcmf::Vector3 BodyVelocity{};

        float BodyYaw{0.0F};

        float BodyHeight{0.0F};

        float GroundZ{0.0F};

        float Speed{0.0F};

        std::uint64_t Tick{0U};

        /**
         * Tick at which the forced primitive was selected. The pose phase and the pure-physics
         * stance lookup measure elapsed clip time from here, so every primitive starts at phase 0
         * and a one-shot reaches its last frame exactly one clip duration after selection.
         */
        std::uint64_t PrimitiveStartTick{0U};

        /**
         * First tick whose elapsed clip time reached a one-shot's duration; zero while the clip
         * is playing. From this tick the loop holds the last frame and the body at rest.
         */
        std::uint64_t PrimitiveHoldTick{0U};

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

        // Kernel drive mode. The reference-body path leaves these at zero.
        Showcase::TerrainWorld Terrain{};

        Showcase::InfiniteTrail Infinite{};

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

        /** Terrain probing, stance anchor, slope tilt, and two-bone IK of the host pose. */
        FootPlanting Feet{};

        /** Current static slope crouch used by the fixed stand probe, metres. */
        float SupportCrouch{0.0F};

        /** One after the foot planting pass has produced a real support measurement. */
        std::uint8_t FootLoadsMeasured{0U};

        /** Baked per-animation drive bank. */
        Drive::Bank Bank{};

        /** Per-limb plants of the new drive core. */
        Drive::PlantSet DrivePlants{};

        /** Persistent transition-brake memory. */
        Drive::DriveMemory DriveMemory{};

        /** Last new-core drive result. */
        Drive::StepResult Drive{};

        /** Directive committed for the last kernel tick. */
        Drive::Directive Directive{};

        /** Fixed working layer carried between drive ticks. */
        Physics::FixedWorkingState DriveWorking{};

        /** Baked animation identities and timing. */
        std::vector<Config::DriveAnimationInfo> Animations{};

        /** Authoring names of the baked media rows, in bank order. */
        std::vector<std::string> MediaNames{};

        /** Active ground medium index in the bank. */
        std::uint32_t ActiveMedia{0U};

        /** Numeric ids of the walk and jog rows. */
        std::uint32_t WalkAnimId{0U};
        std::uint32_t JogAnimId{0U};

        /** Stance ticks of the walk and jog rows. */
        std::uint16_t WalkStanceTicks{0U};
        std::uint16_t JogStanceTicks{0U};

        /** Per-limb contact loads aggregated from the contact budget for the last drive tick. */
        Contacts::PlantLoad KernelLoads[Drive::MaxLimbs]{};

        /** Kernel-only host sole-slip trackers, one per limb. */
        Host::Backend::FootAnchorSlip KernelSlip[Coupling::MaxMotionLimbs]{};

        /** Lowest sole point and plant the kernel-only slip anchors follow. */
        std::uint32_t KernelSlipPoint[Coupling::MaxMotionLimbs]{};
        std::uint32_t KernelSlipPlant[Coupling::MaxMotionLimbs]{};

        /** Ladder state selected for the PCMF this tick, one-based; 0 when none. */
        std::uint32_t LadderStateId{0U};

        /** Probe index to limb channel map for the plant loads; 0xFF ignores the probe. */
        std::uint8_t ProbeToLimb[4]{0U, 1U, 0xFFU, 0xFFU};

        std::uint32_t ProbeToLimbCount{2U};

        /**
         * Consecutive ticks each limb has been scheduled in swing by the applied plan.
         * Two ticks confirm a toe-off; a single scheduled swing tick is planner jitter and
         * must not re-arm the plant, or a plan refresh would grant a free drive impulse.
         */
        std::uint32_t ScheduledSwingTicks[Drive::MaxLimbs]{};

        /** Absolute release tick of the plan window a limb's plant opened in; zero when none. */
        std::uint32_t WindowedReleaseTick[Drive::MaxLimbs]{};

        /** Raw asset pose supplied by the host; the solve does not choose the visible pose. */
        Pcmf::Pose OverridePose{};

        std::uint8_t OverridePoseValid{0U};

        /** Pure-physics stance edge: a plant may only open at the first tick of a stance. */
        std::uint8_t PureStanceArmed[Drive::MaxLimbs]{};

        std::uint8_t PureStanceSupport[Drive::MaxLimbs]{};

        float KernelTotalForce{0.0F};

        float KernelDisplacement{0.0F};

        Pcmf::Vector3 KernelOrigin{};

        float FootSlip[Coupling::MaxMotionLimbs]{};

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
        /** @return The exact rational tick delta of a positive duration in seconds. */
        [[nodiscard]] Time::TickDelta MakeTickDelta(float InSeconds) noexcept
        {
            const double microseconds{std::max(1.0, std::round(static_cast<double>(InSeconds) * 1000000.0))};
            const Time::TickDelta delta{static_cast<std::uint32_t>(microseconds), 1000000U, 0U};
            return Time::NormalizeTickDelta(delta);
        }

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
            InOutState.RootCorrection = Pcmf::Vector3{};
            InOutState.AppliedRootCorrection[0] = 0;
            InOutState.AppliedRootCorrection[1] = 0;
            InOutState.AppliedRootCorrection[2] = 0;
        }

        /** @return The lower-case regime identity of a binding regime name; 0xFF when unknown. */
        [[nodiscard]] std::uint32_t RegimeIdFromName(const std::string& InName) noexcept
        {
            std::string lower{InName};
            std::transform(lower.begin(),
                           lower.end(),
                           lower.begin(),
                           [](unsigned char InCharacter) { return static_cast<char>(std::tolower(InCharacter)); });
            if (lower == "walk")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Walk);
            }
            if (lower == "jog")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Jog);
            }
            if (lower == "run")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Run);
            }
            if (lower == "stop")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Stop);
            }
            if (lower == "turn")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Turn);
            }
            if (lower == "flight")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Flight);
            }
            if (lower == "land")
            {
                return static_cast<std::uint32_t>(Coupling::ContactRegime::Land);
            }
            return 0xFFU;
        }

        /** @return The ladder magnitude that presents a pattern regime. */
        [[nodiscard]] float RegimeLadderMagnitude(std::uint32_t InRegime) noexcept
        {
            switch (static_cast<Coupling::ContactRegime>(InRegime))
            {
                case Coupling::ContactRegime::Walk:
                    return WalkLadderMagnitude;
                case Coupling::ContactRegime::Jog:
                    return JogLadderMagnitude;
                case Coupling::ContactRegime::Run:
                    return RunLadderMagnitude;
                default:
                    return 0.0F;
            }
        }

        /** @return The PCMF rig binding built from the host binding and the bound skeleton. */
        [[nodiscard]] bool BuildRigBinding(PcmlLoop::State& InOutState) noexcept
        {
            const Config::DriveAnimationInfo* walk{nullptr};
            const Config::DriveAnimationInfo* jog{nullptr};
            for (const Config::DriveAnimationInfo& animation : InOutState.Animations)
            {
                if (animation.Name == "Walk_Fwd_Loop")
                {
                    walk = &animation;
                }
                else if (animation.Name == "Jog_Fwd_Loop")
                {
                    jog = &animation;
                }
            }
            if ((walk == nullptr) || (jog == nullptr))
            {
                return false;
            }
            Pcmf::BindingView view{};
            view.StateCount = 2U;
            view.SiteCount = 4U;
            const auto fillState =
                [&](std::uint32_t InIndex, const Config::DriveAnimationInfo& InInfo, Coupling::ContactRegime InRegime)
            {
                Pcmf::BindingState& state{view.States[InIndex]};
                state = Pcmf::BindingState{};
                state.StateId = InIndex;
                state.RegimeId = static_cast<std::uint32_t>(InRegime);
                state.FirstSite = InIndex * 2U;
                state.SiteCount = 2U;
                state.StrideM = static_cast<float>(InInfo.StrideMeters);
                state.CadenceMaxHz = static_cast<float>(InInfo.CadenceMaxHz);
                state.StanceWindowS = static_cast<float>(InInfo.StanceSeconds);
                state.SolePointCount = 4U;
                for (std::uint32_t slot{0U}; slot < 2U; ++slot)
                {
                    Pcmf::BindingSite& site{view.Sites[state.FirstSite + slot]};
                    site = Pcmf::BindingSite{};
                    site.State = static_cast<std::uint16_t>(InIndex);
                    site.Slot = static_cast<std::uint16_t>(slot);
                    site.LimbChannel = static_cast<std::uint16_t>(
                        std::min<std::uint32_t>(slot, static_cast<std::uint32_t>(Pcmf::MaxSkeletonLimbs - 1U)));
                    site.BoneJoint = 0U;
                    if (slot < InOutState.Skeleton.LimbCount)
                    {
                        site.BoneJoint = static_cast<std::uint16_t>(std::min<std::uint32_t>(
                            InOutState.Skeleton.Limbs[slot].AnkleJoint,
                            (InOutState.Skeleton.JointCount > 0U) ? InOutState.Skeleton.JointCount - 1U : 0U));
                    }
                }
            };
            fillState(0U, *walk, Coupling::ContactRegime::Walk);
            fillState(1U, *jog, Coupling::ContactRegime::Jog);
            InOutState.RigBinding = view;
            return Pcmf::ValidateBindingView(view, InOutState.Skeleton.LimbCount, InOutState.Skeleton.JointCount) ==
                   Pcmf::BindingError::None;
        }

        /** Adopt one baked medium row into the host state; the index is clamped. */
        void ApplyGroundMedium(PcmlLoop::State& InOutState, std::uint32_t InMedium) noexcept
        {
            if (InOutState.Bank.MediaCount == 0U)
            {
                return;
            }
            const std::uint32_t index{std::min(InMedium, static_cast<std::uint32_t>(InOutState.Bank.MediaCount - 1U))};
            InOutState.ActiveMedia = index;
            const Drive::Media& media{InOutState.Bank.Media[index]};
            InOutState.GravityMps2 = media.GravityMps2;
            InOutState.MuStatic = media.MuStatic;
            InOutState.MuKinetic = media.MuKinetic;
        }

        /** @return True when the drive documents baked and their values were adopted. */
        [[nodiscard]] bool LoadDriveAssets(PcmlLoop::State& InOutState) noexcept
        {
            const char* directory{(InOutState.Config.DriveAssetsDirectory != nullptr)
                                      ? InOutState.Config.DriveAssetsDirectory
                                      : DefaultDriveAssetsDirectory};
            const std::string base{directory};
            const std::string profilePath{base + "/LocomotionProfile.toml"};
            const std::string projectPath{base + "/ProjectConfig.toml"};
            const std::string bindingPath{base + "/Binding.toml"};
            const std::string tuningPath{base + "/ProjectTuning.toml"};
            const Config::DriveBankLoadResult loaded{
                FileExists(projectPath)
                    ? Config::LoadDriveBankFromProjectFiles(projectPath.c_str(), profilePath.c_str())
                    : Config::LoadDriveBankFromFiles(profilePath.c_str(), bindingPath.c_str(), tuningPath.c_str())};
            if (!loaded.Ok)
            {
                InOutState.ErrorStorage = "drive assets failed: " + loaded.Error;
                InOutState.LastErrorText = InOutState.ErrorStorage.c_str();
                return false;
            }
            InOutState.Bank = loaded.Bank;
            if (InOutState.Config.MirrorLateralDrive != 0U)
            {
                // The host retargets the authored clips through a lateral reflection: its body's
                // right is the Studio frame's left. Mirror every row's lateral lobe into that
                // frame; the forward lobe, the curve, and the contact windows are unchanged.
                MirrorBankLateral(InOutState.Bank);
            }
            InOutState.Analysis = loaded.Analysis;
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                InOutState.LegPeakPowerWPerKg[limb] = static_cast<float>(loaded.LegPeakPowerWattsPerKilogram[limb]);
                InOutState.MaxForceBodyWeights[limb] = static_cast<float>(loaded.MaxForceBodyWeights[limb]);
                InOutState.ForceRiseSeconds[limb] = static_cast<float>(loaded.ForceRiseSeconds[limb]);
            }
            InOutState.Animations = loaded.Animations;
            InOutState.MediaNames.clear();
            InOutState.MediaNames.reserve(loaded.Media.size());
            for (const Config::DriveMediaInfo& media : loaded.Media)
            {
                InOutState.MediaNames.push_back(media.Name);
            }
            InOutState.ActiveMedia = 0U;
            InOutState.DrivePlants = Drive::MakePlantSet(2U);
            InOutState.DriveWorking = Physics::FixedWorkingState{};
            InOutState.DriveMemory = Drive::DriveMemory{};
            InOutState.Drive = Drive::StepResult{};

            InOutState.WalkAnimId = 0U;
            InOutState.JogAnimId = 0U;
            for (const Config::DriveAnimationInfo& animation : InOutState.Animations)
            {
                if (animation.Name == "Walk_Fwd_Loop")
                {
                    InOutState.WalkAnimId = animation.AnimId;
                    const Drive::Row* row{Drive::FindRow(InOutState.Bank, animation.AnimId, 0U, 0U)};
                    if (row != nullptr)
                    {
                        InOutState.WalkStanceTicks = row->StanceTicks;
                    }
                }
                else if (animation.Name == "Jog_Fwd_Loop")
                {
                    InOutState.JogAnimId = animation.AnimId;
                    const Drive::Row* row{Drive::FindRow(InOutState.Bank, animation.AnimId, 0U, 0U)};
                    if (row != nullptr)
                    {
                        InOutState.JogStanceTicks = row->StanceTicks;
                    }
                }
            }
            if ((InOutState.WalkAnimId == 0U) || (InOutState.JogAnimId == 0U))
            {
                InOutState.ErrorStorage = "drive bank is missing Walk_Fwd_Loop or Jog_Fwd_Loop";
                InOutState.LastErrorText = InOutState.ErrorStorage.c_str();
                return false;
            }

            InOutState.DriveWarnings.clear();
            for (const Config::DriveBankWarning& warning : loaded.Warnings)
            {
                InOutState.DriveWarnings.push_back(warning.Where.empty() ? warning.Message
                                                                         : warning.Where + ": " + warning.Message);
            }
            InOutState.StopSpeedMps = static_cast<float>(InOutState.Bank.Policy.StopSpeedMps);
            InOutState.SlipLimitMeters = static_cast<float>(InOutState.Bank.Policy.SlipLimitM);
            InOutState.MaxStepHeightMeters = static_cast<float>(InOutState.Bank.Policy.MaxStepHeightM);
            InOutState.MaxSlopeCos = static_cast<float>(InOutState.Bank.Policy.MaxSlopeCos);
            const std::int32_t configuredMedium{InOutState.Config.GroundMedium};
            ApplyGroundMedium(InOutState, (configuredMedium < 0) ? 0U : static_cast<std::uint32_t>(configuredMedium));
            return true;
        }

        void ConfigureKernelProbes(PcmlLoop::State& InOutState) noexcept
        {
            Host::Backend::DemoHostCharacterConfig& config{InOutState.HostConfig};
            const double massKg{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)};
            config = Host::Backend::MakeDemoHostCharacterConfig((massKg > 0.0) ? massKg : 80.0);
            config.Delta = MakeTickDelta(InOutState.Config.FixedDeltaSeconds);
            config.Gravity = InOutState.GravityMps2;
            config.MassKilograms = (massKg > 0.0) ? massKg : 80.0;
            config.PatternFriction = InOutState.MuStatic;
            config.Support.MaxSlopeCosRaw = static_cast<std::int16_t>(
                std::lround(std::clamp(static_cast<double>(InOutState.MaxSlopeCos), 0.0, 1.0) * 32767.0));
            config.Support.MaxStepHeight = static_cast<std::uint32_t>(
                std::clamp<std::int64_t>(RawMeters(InOutState.MaxStepHeightMeters),
                                         0,
                                         static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max())));
            config.Solve.DeltaSeconds = static_cast<double>(InOutState.Config.FixedDeltaSeconds);
            config.Solve.Budget.MassKilograms = config.MassKilograms;
            config.Solve.Budget.Gravity = InOutState.GravityMps2;
            // The host contact path resolves geometry, contact, budget, slide, and support
            // height only: the kernel drive step owns the drive and the slope channel, so the
            // local gravity here is zero and the vertical channel stays accounted.
            config.Medium = Physics::MediumResponse{};
            config.Medium.Gravity = 0.0;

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
                probe.RadiusRaw =
                    RawMeters((InOutState.Config.KernelOnly != 0U) ? InOutState.Config.FootProbeRadius : 0.055F);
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

            // Fixed sole plane: a small sphere whose bottom sits BodyHeight below the body
            // root. The envelope then snaps the body to the terrain without reading the
            // animated pose.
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
            config.Pattern.MuPattern = InOutState.MuStatic;
            config.PatternFriction = InOutState.MuStatic;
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
            // The pure-physics slope can accelerate without a terminal speed: at 60 Hz a
            // 36 m/s descent already drops 0.35 m per tick. Keep the slope window wider than
            // one tick of that fall, otherwise the ground follow declares the body airborne
            // and the vertical channel never recovers. Flat and stair terrain keep the
            // step-sized window so a ledge still reads as a ledge.
            const bool endlessSlope{InOutState.Config.KernelOnly != 0U && InOutState.Config.Terrain == 2U};
            config.Ground.ProbeUpRaw = RawMeters(endlessSlope ? 1.20F : 0.35F);
            config.Ground.ProbeDownRaw = RawMeters(endlessSlope ? 1.80F : 0.55F);
            // The kernel drive step descends slopes at the driven speed, so the airborne
            // landing tolerance must cover one tick of slope descent, not one stair edge.
            config.Ground.LandToleranceRaw = RawMeters(endlessSlope ? 1.00F : 0.30F);
            config.Thrust = Host::Backend::MakeThrustGrant(InOutState.Config.ReferenceRunSpeed);

            // Foot probes 0 and 1 carry limbs 0 and 1; containment probes carry no plant.
            InOutState.ProbeToLimb[0] = 0U;
            InOutState.ProbeToLimb[1] = 1U;
            InOutState.ProbeToLimb[2] = 0xFFU;
            InOutState.ProbeToLimb[3] = 0xFFU;
            InOutState.ProbeToLimbCount = 2U;
        }

        /** @return The terrain probe and IK configuration of the host pose adapter. */
        [[nodiscard]] FootPlantConfig MakeFootPlantConfig(const PcmlConfig& InConfig) noexcept
        {
            FootPlantConfig config{};
            config.Enabled = InConfig.EnableFootPlanting;
            config.ProbeRadius = InConfig.FootProbeRadius;
            config.SoleThickness[0] = std::max(0.0F, InConfig.FootSoleThickness[0]);
            config.SoleThickness[1] = std::max(0.0F, InConfig.FootSoleThickness[1]);
            return config;
        }

        /**
         * @brief Entry velocity of the forced loop in the kernel frame, m/s.
         *
         * A steady loop's net contact impulse is zero: it holds a speed but cannot create one. The
         * pure-physics showcase therefore enters the forced animation at the animation's authored
         * speed, the same initial condition the studio preview uses, and keeps playing that one
         * clip. The speed comes from the binding's `speed_mps` when the animation declares one, else
         * from the primitive's authored field speed.
         *
         * @return True when the selected primitive is a moving loop; false leaves the body at rest.
         */
        [[nodiscard]] const Pcmf::FieldPrimitiveInfo* FindPrimitive(const PcmlLoop::State& InState,
                                                                    std::uint32_t InPrimitiveId) noexcept
        {
            return (InPrimitiveId < InState.Primitives.size()) ? &InState.Primitives[InPrimitiveId] : nullptr;
        }

        /**
         * @brief Entry velocity of the forced clip in the kernel frame, m/s.
         *
         * A clip enters at the analysis reference body velocity: a loop's closed-orbit mean speed
         * or a one-shot's first loaded plant speed. When no reference track exists the shared
         * ground speed is the fallback, then the primitive direction at the field speed anchor; a
         * clip with neither stays at rest.
         */
        [[nodiscard]] bool EntryVelocity(const PcmlLoop::State& InState, float& OutX, float& OutY) noexcept
        {
            OutX = 0.0F;
            OutY = 0.0F;
            const std::int32_t forced{InState.Config.ForcedPrimitiveId};
            if ((forced < 0) || (InState.Config.UseKernelBody == 0U))
            {
                return false;
            }
            const std::uint32_t primitive{static_cast<std::uint32_t>(forced)};
            const Pcmf::FieldPrimitiveInfo* infoPtr{FindPrimitive(InState, primitive)};
            if (infoPtr == nullptr)
            {
                return false;
            }
            const Pcmf::FieldPrimitiveInfo info{*infoPtr};
            if (static_cast<Coupling::ContactRegime>(info.RegimeId) == Coupling::ContactRegime::Stop)
            {
                return false;
            }
            // The analysis reference body velocity is the Studio closed-orbit seed. Prefer it over
            // the shared ground speed: the two agree only when the clip is a constant treadmill.
            if (info.ReferenceValid != 0U)
            {
                const double referenceX{static_cast<double>(info.ReferenceVelocityX)};
                const double referenceY{static_cast<double>(info.ReferenceVelocityY)};
                if (((referenceX * referenceX) + (referenceY * referenceY)) > 1.0e-12)
                {
                    const Pcmf::Vector3 forwardAxis{ForwardOf(InState.BodyYaw)};
                    const Pcmf::Vector3 rightAxis{RightOf(InState.BodyYaw)};
                    OutX = static_cast<float>((forwardAxis.X * referenceX) + (rightAxis.X * referenceY));
                    OutY = static_cast<float>((forwardAxis.Y * referenceX) + (rightAxis.Y * referenceY));
                    return true;
                }
            }
            // A one-shot without a reference track falls back to the shared ground speed, the same
            // order the Studio reference uses. A zero ground leaves the clip at rest.
            const double speed{static_cast<double>(info.SpeedAnchor)};
            double velocityX{static_cast<double>(info.VelocityX)};
            double velocityY{static_cast<double>(info.VelocityY)};
            if (!(speed > 0.0) && ((velocityX * velocityX) + (velocityY * velocityY) < 1.0e-12))
            {
                return false;
            }
            if ((velocityX * velocityX) + (velocityY * velocityY) < 1.0e-12)
            {
                float forward{0.0F};
                float right{0.0F};
                switch (static_cast<Coupling::GaitDirection>(info.DirectionId))
                {
                    case Coupling::GaitDirection::Forward:
                        forward = 1.0F;
                        break;
                    case Coupling::GaitDirection::Back:
                        forward = -1.0F;
                        break;
                    case Coupling::GaitDirection::StrafeLeft:
                        right = -1.0F;
                        break;
                    case Coupling::GaitDirection::StrafeRight:
                        right = 1.0F;
                        break;
                    default:
                        return false;
                }
                velocityX = speed * static_cast<double>(forward);
                velocityY = speed * static_cast<double>(right);
            }
            const Pcmf::Vector3 forwardAxis{ForwardOf(InState.BodyYaw)};
            const Pcmf::Vector3 rightAxis{RightOf(InState.BodyYaw)};
            OutX = static_cast<float>((forwardAxis.X * velocityX) + (rightAxis.X * velocityY));
            OutY = static_cast<float>((forwardAxis.Y * velocityX) + (rightAxis.Y * velocityY));
            return true;
        }

        /** One forced primitive's row set, timing, and measured speed. */
        struct PrimitiveDrive
        {
            std::uint32_t AnimId{0U};

            double StrideMeters{1.4};

            double StanceSeconds{0.62};

            float SpeedMps{0.0F};

            bool Loop{true};
        };

        /**
         * @brief Resolve the forced primitive to its bank animation, stride, stance, and speed.
         *
         * The pure-physics showcase plays one animation, so its contact program comes from that
         * animation's binding rather than from the PCMF plan. Speed is the clip's measured body
         * speed; a one-shot has no steady speed and the detected contact windows time its rows.
         */
        [[nodiscard]] PrimitiveDrive ResolvePrimitiveDrive(const PcmlLoop::State& InState) noexcept
        {
            PrimitiveDrive drive{};
            const std::int32_t forced{InState.Config.ForcedPrimitiveId};
            if ((forced < 0) || (InState.Config.UseKernelBody == 0U))
            {
                return drive;
            }
            const std::uint32_t primitive{static_cast<std::uint32_t>(forced)};
            const Pcmf::FieldPrimitiveInfo* infoPtr{FindPrimitive(InState, primitive)};
            if (infoPtr == nullptr)
            {
                return drive;
            }
            const Pcmf::FieldPrimitiveInfo info{*infoPtr};
            drive.SpeedMps = info.SpeedAnchor;
            drive.Loop = (info.SourceClip[0] == '\0') || IsLoopClipName(info.SourceClip);
            for (const Config::DriveAnimationInfo& animation : InState.Animations)
            {
                if (animation.Name == info.SourceClip)
                {
                    drive.AnimId = animation.AnimId;
                    drive.StanceSeconds = animation.StanceSeconds;
                    break;
                }
            }
            drive.StrideMeters = std::max(0.2, static_cast<double>(info.Stride));
            return drive;
        }

        /** @brief Set the forced clip's entry velocity; one-shots and idle start at rest. */
        void SeedEntryVelocity(PcmlLoop::State& InOutState) noexcept
        {
            float velocityX{0.0F};
            float velocityY{0.0F};
            (void)EntryVelocity(InOutState, velocityX, velocityY);
            Physics::VelocityVector velocity{};
            velocity.X = static_cast<double>(velocityX);
            velocity.Y = static_cast<double>(velocityY);
            InOutState.Character.State = Physics::SetVelocity(InOutState.Character.State, velocity);
            Physics::LoadFromCanonical(InOutState.Character.State, InOutState.Character.Working);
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
            spec.MassKilograms = Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass);
            InOutState.Character = Host::Backend::DemoHostCharacter{};
            InOutState.Character.State = Physics::MakeCanonicalState(spec);
            Physics::LoadFromCanonical(InOutState.Character.State, InOutState.Character.Working);
            SeedEntryVelocity(InOutState);
            InOutState.Character.StepIndex = 0U;
            InOutState.StepInput = Host::Backend::DemoStepInput{};
            InOutState.StepInput.World = InOutState.Terrain.World;
            InOutState.KernelOrigin = InOutState.BodyPosition;
            InOutState.KernelDisplacement = 0.0F;
            InOutState.KernelTotalForce = 0.0F;
            InOutState.Feet.Reset();
            InOutState.SupportCrouch = 0.0F;
            InOutState.FootLoadsMeasured = 0U;
            const std::uint32_t limbCount{
                std::max<std::uint32_t>(1U, std::min<std::uint32_t>(InOutState.Skeleton.LimbCount, Drive::MaxLimbs))};
            InOutState.DrivePlants = Drive::MakePlantSet(limbCount);
            InOutState.Directive = Drive::Directive{};
            InOutState.DriveWorking = Physics::FixedWorkingState{};
            InOutState.DriveMemory = Drive::DriveMemory{};
            InOutState.Drive = Drive::StepResult{};
            InOutState.LadderStateId = 0U;
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                InOutState.KernelLoads[limb] = Contacts::PlantLoad{};
                InOutState.ScheduledSwingTicks[limb] = 0U;
                InOutState.WindowedReleaseTick[limb] = 0U;
                InOutState.PureStanceArmed[limb] = 0U;
                // Treat the limbs as already supported so the stance in progress at layer start is
                // skipped: its plant would open mid-window and deliver a truncated lobe.
                InOutState.PureStanceSupport[limb] = 1U;
            }
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                InOutState.KernelFeet[limb] = PcmlLoop::State::KernelFoot{};
                InOutState.FootSlip[limb] = 0.0F;
                InOutState.KernelSlip[limb].Reset();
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

            // The normal load of a slope is m g cos(theta), not m g: the tangential gravity
            // component is carried by the drive rows, not by the normal contact. Split the
            // true total by the measured foot normals so a foot on a step and a foot on the
            // slope each carry their own share. This is the load the cone uses.
            double normalX{0.0};
            double normalY{0.0};
            double normalZ{1.0};
            bool haveNormal{KernelGroundNormal(InOutState, normalX, normalY, normalZ)};
            if (!haveNormal)
            {
                normalX = 0.0;
                normalY = 0.0;
                normalZ = 0.0;
                double weight{0.0};
                for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
                {
                    if (!InOutState.KernelFeet[limb].Supported)
                    {
                        continue;
                    }
                    const double z{std::clamp(static_cast<double>(InOutState.KernelFeet[limb].Normal.Z), 0.0, 1.0)};
                    normalX += static_cast<double>(InOutState.KernelFeet[limb].Normal.X) * z;
                    normalY += static_cast<double>(InOutState.KernelFeet[limb].Normal.Y) * z;
                    normalZ += z;
                    weight += z;
                }
                if (weight > 1.0e-9)
                {
                    normalX /= weight;
                    normalY /= weight;
                    normalZ /= weight;
                    haveNormal = true;
                }
                else
                {
                    normalX = 0.0;
                    normalY = 0.0;
                    normalZ = 1.0;
                }
            }
            const double nz{std::clamp(normalZ, 0.0, 1.0)};
            const float massKg{static_cast<float>(Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass))};
            const double gravity{InOutState.GravityMps2};
            const double totalNormal{static_cast<double>(massKg) * gravity * nz};
            double normalWeight{0.0};
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                if (InOutState.KernelFeet[limb].Supported)
                {
                    normalWeight += std::clamp(static_cast<double>(InOutState.KernelFeet[limb].Normal.Z), 0.0, 1.0);
                }
            }
            float totalForce{0.0F};
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {
                if (!InOutState.KernelFeet[limb].Supported)
                {
                    continue;
                }
                const double weight{std::clamp(static_cast<double>(InOutState.KernelFeet[limb].Normal.Z), 0.0, 1.0)};
                const double share{(normalWeight > 1.0e-9) ? (weight / normalWeight)
                                                           : (1.0 / static_cast<double>(planted))};
                InOutState.KernelFeet[limb].NormalForce = static_cast<float>(totalNormal * share);
                totalForce += InOutState.KernelFeet[limb].NormalForce;
            }
            InOutState.KernelTotalForce = totalForce;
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

        /** Intent resolved from the host input on the state ladder. */
        struct ResolvedIntent
        {
            float DirX{0.0F};

            float DirY{1.0F};

            float Magnitude{0.0F};

            std::uint8_t MovementHeld{0U};
        };

        /** @return The normalized world wish and the ladder magnitude of the input. */
        [[nodiscard]] ResolvedIntent ResolveIntent(const PcmlLoop::State& InState) noexcept
        {
            const PcmlInput& input{InState.Input};
            float forward{Clamp(input.MoveForward, -1.0F, 1.0F)};
            float right{Clamp(input.MoveRight, -1.0F, 1.0F)};
            float wish{std::sqrt((forward * forward) + (right * right))};
            if (wish > 1.0F)
            {
                forward /= wish;
                right /= wish;
                wish = 1.0F;
            }
            if (wish < MovementDeadband)
            {
                forward = 0.0F;
                right = 0.0F;
                wish = 0.0F;
            }
            const bool running{(input.Run != 0U) || (input.Sprint != 0U)};
            ResolvedIntent intent{};
            intent.MovementHeld = (wish > MovementDeadband) ? 1U : 0U;
            if (input.LadderMagnitude >= 0.0F)
            {
                intent.Magnitude = Clamp(input.LadderMagnitude, 0.0F, 1.0F);
            }
            else if (wish > 0.0F)
            {
                intent.Magnitude = running ? RunLadderMagnitude : WalkLadderMagnitude;
            }
            const Pcmf::Vector3 forwardAxis{ForwardOf(InState.BodyYaw)};
            const Pcmf::Vector3 rightAxis{RightOf(InState.BodyYaw)};
            Pcmf::Vector3 direction{};
            if (wish > 0.0F)
            {
                direction.X = (forwardAxis.X * forward) + (rightAxis.X * right);
                direction.Y = (forwardAxis.Y * forward) + (rightAxis.Y * right);
            }
            else
            {
                direction = forwardAxis;
            }
            const float length{std::sqrt((direction.X * direction.X) + (direction.Y * direction.Y))};
            if (length > 1.0e-6F)
            {
                direction.X /= length;
                direction.Y /= length;
            }
            else
            {
                direction = Pcmf::Vector3{1.0F, 0.0F, 0.0F};
            }
            intent.DirX = direction.X;
            intent.DirY = direction.Y;
            return intent;
        }

        /** @return The averaged world ground normal of the supported feet. */
        /**
         * @brief The support plane's normal, which is what the kernel's slope channel reads.
         *
         * It must be the ground the body stands on, not a foot's contact normal: an animated foot
         * rolls on its sole, so averaging per-foot normals tilts the ground by up to about 20
         * degrees on flat terrain and the kernel then books a gravity impulse down that false
         * slope. The host ground pass already carries the support plane's hit normal; use it and
         * report no slope while the body is airborne.
         */
        [[nodiscard]] bool KernelGroundNormal(const PcmlLoop::State& InState,
                                              double& OutX,
                                              double& OutY,
                                              double& OutZ) noexcept
        {
            OutX = 0.0;
            OutY = 0.0;
            OutZ = 1.0;
            if (InState.Config.UseKernelBody == 0U)
            {
                return false;
            }
            double x{0.0};
            double y{0.0};
            double z{1.0};
            if (InState.Character.Ground.Grounded != 0U)
            {
                x = ComponentQ15(InState.Character.Ground.NormalX);
                y = ComponentQ15(InState.Character.Ground.NormalY);
                z = ComponentQ15(InState.Character.Ground.NormalZ);
            }
            else
            {
                // The body probe owns the support plane while it is grounded. When it is not,
                // a confirmed foot plane is still valid slope evidence for the drive.
                double weight{0.0};
                x = 0.0;
                y = 0.0;
                z = 0.0;
                for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
                {
                    if (!InState.KernelFeet[limb].Supported)
                    {
                        continue;
                    }
                    const double cz{std::clamp(static_cast<double>(InState.KernelFeet[limb].Normal.Z), 0.0, 1.0)};
                    x += static_cast<double>(InState.KernelFeet[limb].Normal.X) * cz;
                    y += static_cast<double>(InState.KernelFeet[limb].Normal.Y) * cz;
                    z += cz;
                    weight += cz;
                }
                if (!(weight > 0.0))
                {
                    return false;
                }
                x /= weight;
                y /= weight;
                z /= weight;
            }
            const double length{std::sqrt((x * x) + (y * y) + (z * z))};
            if (!(length > 1.0e-9))
            {
                return false;
            }
            x /= length;
            y /= length;
            z /= length;
            if (z < 0.0)
            {
                x = -x;
                y = -y;
                z = -z;
            }
            OutX = x;
            OutY = y;
            OutZ = z;
            return true;
        }

        /** @return The contract transmission, Q0.15, from the new report's Q16 value. */
        [[nodiscard]] Coupling::MotionFraction TransmissionFromReport(const Drive::LimbReport& InReport) noexcept
        {
            return static_cast<Coupling::MotionFraction>(
                std::min<std::uint32_t>(32767U, (InReport.TransmissionQ16 + 1U) >> 1U));
        }

        /** @return The contract flag bits of one new-core plant and report. */
        [[nodiscard]] std::uint16_t MapPlantFlags(const Drive::PlantState& InPlant,
                                                  const Drive::LimbReport& InReport) noexcept
        {
            if ((InPlant.PlantId == 0U) || (InPlant.Loaded == 0U))
            {
                return 0U;
            }
            std::uint16_t flags{static_cast<std::uint16_t>(Coupling::MotionLimbFlag::Valid)};
            if (Drive::HasPlantFlag(InPlant.Flags, Drive::PlantFlag::Enabled))
            {
                flags |= static_cast<std::uint16_t>(Coupling::MotionLimbFlag::Enabled);
            }
            if ((InPlant.Sliding != 0U) || Drive::HasPlantFlag(InPlant.Flags, Drive::PlantFlag::Sliding) ||
                ((InReport.Flags & static_cast<std::uint32_t>(Drive::DriveFlag::Sliding)) != 0U))
            {
                flags |= static_cast<std::uint16_t>(Coupling::MotionLimbFlag::Sliding);
            }
            if (Drive::HasPlantFlag(InPlant.Flags, Drive::PlantFlag::FrictionClip) ||
                ((InReport.Flags & static_cast<std::uint32_t>(Drive::DriveFlag::FrictionClip)) != 0U))
            {
                flags |= static_cast<std::uint16_t>(Coupling::MotionLimbFlag::FrictionClip);
            }
            if (Drive::HasPlantFlag(InPlant.Flags, Drive::PlantFlag::ImpulseShort))
            {
                flags |= static_cast<std::uint16_t>(Coupling::MotionLimbFlag::ImpulseShort);
            }
            return flags;
        }

        void ApplyAutoDrive(PcmlLoop::State& InOutState) noexcept
        {
            if (InOutState.Config.AutoDrive == 0U)
            {
                return;
            }
            PcmlInput& input{InOutState.Input};
            const std::uint8_t preset{InOutState.Config.AutoDrivePreset};
            if (InOutState.Config.ForcedPrimitiveId >= 0)
            {
                const std::uint32_t primitive{static_cast<std::uint32_t>(InOutState.Config.ForcedPrimitiveId)};
                const Pcmf::FieldPrimitiveInfo* infoPtr{FindPrimitive(InOutState, primitive)};
                if (infoPtr == nullptr)
                {
                    return;
                }
                const Pcmf::FieldPrimitiveInfo info{*infoPtr};
                const auto regime{static_cast<Coupling::ContactRegime>(info.RegimeId)};
                const auto direction{static_cast<Coupling::GaitDirection>(info.DirectionId)};
                input.MoveForward = 0.0F;
                input.MoveRight = 0.0F;
                input.Turn = 0.0F;
                input.Run = 0U;
                input.Sprint = 0U;
                if (regime == Coupling::ContactRegime::Turn)
                {
                    input.Turn = (direction == Coupling::GaitDirection::AimLeft)
                                     ? 1.0F
                                     : ((direction == Coupling::GaitDirection::AimRight) ? -1.0F : 0.0F);
                }
                else if (regime != Coupling::ContactRegime::Stop)
                {
                    const float velocityX{info.VelocityX};
                    const float velocityY{info.VelocityY};
                    const float speed{std::sqrt((velocityX * velocityX) + (velocityY * velocityY))};
                    if (speed > 1.0e-4F)
                    {
                        input.MoveForward = velocityX / speed;
                        input.MoveRight = velocityY / speed;
                    }
                    else
                    {
                        switch (direction)
                        {
                            case Coupling::GaitDirection::Forward:
                                input.MoveForward = 1.0F;
                                break;
                            case Coupling::GaitDirection::Back:
                                input.MoveForward = -1.0F;
                                break;
                            case Coupling::GaitDirection::StrafeLeft:
                                input.MoveRight = -1.0F;
                                break;
                            case Coupling::GaitDirection::StrafeRight:
                                input.MoveRight = 1.0F;
                                break;
                            default:
                                break;
                        }
                    }
                }
                input.Run =
                    ((regime == Coupling::ContactRegime::Jog) || (regime == Coupling::ContactRegime::Run)) ? 1U : 0U;
                input.LadderMagnitude = RegimeLadderMagnitude(info.RegimeId);
                return;
            }
            const float seconds{static_cast<float>(InOutState.Tick) * InOutState.Config.FixedDeltaSeconds};
            input.MoveForward = 0.0F;
            input.MoveRight = 0.0F;
            input.Turn = 0.0F;
            input.Run = 0U;
            input.Sprint = 0U;
            if (preset == 1U)
            {
                // Walk to run ladder blend: the field moves from the walk family to the Jog
                // family as the intent magnitude rises.
                const float cycle{0.5F - (0.5F * std::cos(static_cast<float>(TwoPi) * seconds / 8.0F))};
                input.MoveForward = 1.0F;
                input.LadderMagnitude = WalkLadderMagnitude + ((JogLadderMagnitude - WalkLadderMagnitude) * cycle);
            }
            else if (preset == 2U)
            {
                // Direction sweep: forward -> left -> back -> right, blending the authored
                // walk direction clips through the field.
                const float angle{static_cast<float>(TwoPi) * seconds / 10.0F};
                input.MoveForward = std::cos(angle);
                input.MoveRight = std::sin(angle);
                input.LadderMagnitude = JogLadderMagnitude;
            }
            else if (preset == 3U)
            {
                // Turn in place: the ladder stays at the rest state and the turn request
                // drives the accounted facing channel.
                input.Turn = 0.65F;
                input.LadderMagnitude = 0.0F;
            }
            else
            {
                input.MoveForward = 1.0F;
                input.Run = 1U;
                input.LadderMagnitude = RunLadderMagnitude;
            }
        }

        /**
         * @return Ticks elapsed since the forced primitive was selected.
         *
         * The clip phase and the pure-physics stance lookup measure clip time from the
         * selection tick, not from the layer start, so a primitive selected mid-run plays from
         * its first frame. The handler clamps instead of wrapping on a stale selection tick.
         */
        [[nodiscard]] std::uint32_t PrimitiveElapsedTicks(const PcmlLoop::State& InState) noexcept
        {
            if (InState.Tick <= InState.PrimitiveStartTick)
            {
                return 0U;
            }
            return static_cast<std::uint32_t>(std::min<std::uint64_t>(InState.Tick - InState.PrimitiveStartTick,
                                                                      std::numeric_limits<std::uint32_t>::max()));
        }

        void StepKernelBody(PcmlLoop::State& InOutState) noexcept
        {
            const PcmlInput& input{InOutState.Input};
            const std::uint32_t tick{static_cast<std::uint32_t>(InOutState.Tick)};

            double groundNormalX{0.0};
            double groundNormalY{0.0};
            double groundNormalZ{1.0};
            const bool hasGroundNormal{KernelGroundNormal(InOutState, groundNormalX, groundNormalY, groundNormalZ)};
            float crouchTarget{0.0F};
            if ((InOutState.Config.KernelOnly != 0U) && hasGroundNormal && (groundNormalZ > 1.0e-3))
            {
                const double tangent{std::sqrt((groundNormalX * groundNormalX) + (groundNormalY * groundNormalY)) /
                                     groundNormalZ};
                crouchTarget = static_cast<float>(
                    std::clamp(static_cast<double>(InOutState.Config.SlopeCrouchMeters) * tangent, 0.0, 0.12));
            }
            const float crouchStep{1.2F * InOutState.Config.FixedDeltaSeconds};
            InOutState.SupportCrouch += std::clamp(crouchTarget - InOutState.SupportCrouch, -crouchStep, crouchStep);
            const float supportCrouch{InOutState.SupportCrouch};

            // The probes follow the previous visible pose. The sphere bottom is the mesh sole,
            // not the ankle bone: the pure-physics boot touches the terrain where the skin ends.
            const bool feetReady{InOutState.Feet.IsInitialized()};
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                Pcmf::Vector3 sole{};
                if ((InOutState.Config.KernelOnly != 0U) && feetReady)
                {
                    sole = InOutState.Feet.GetMeshSoleWorld(limb, InOutState.WorldPose);
                    sole.Z += InOutState.Config.FootProbeRadius;
                }
                else
                {
                    sole = SoleCentreWorld(InOutState.Skeleton, InOutState.WorldPose, limb);
                }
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
            stand.Offset =
                Host::Geometry::KernelRaw3{0, 0, RawMeters(0.05F - (InOutState.Config.BodyHeight - supportCrouch))};
            InOutState.StepInput.ProbeOffsetCount = 4U;
            InOutState.StepInput.World = InOutState.Terrain.World;

            // The loads come from the contact evidence of the previous host contact pass: the
            // contact budget plus the per-probe limb map, with the host support table as the
            // load fallback on the triangle-mesh terrains where the overlap snapshot is empty.
            Drive::PlantLoadMapping mapping{};
            mapping.Budget = &InOutState.Character.Budget;
            mapping.LimbOfProbe = InOutState.ProbeToLimb;
            mapping.ProbeCount = InOutState.ProbeToLimbCount;
            mapping.MuStatic = InOutState.MuStatic;
            mapping.MuKinetic = InOutState.MuKinetic;
            Contacts::PlantLoad loads[Drive::MaxLimbs]{};
            (void)Drive::BuildPlantLoads(mapping, loads);
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                if ((loads[limb].Loaded == 0U) && (limb < Coupling::MaxMotionLimbs) &&
                    InOutState.KernelFeet[limb].Supported)
                {
                    loads[limb].Loaded = 1U;
                    loads[limb].NormalSumNewtons = static_cast<double>(InOutState.KernelFeet[limb].NormalForce);
                    loads[limb].Sliding = 0U;
                }
            }

            // The applied plan's support schedule is the contact program. For every limb the
            // host resolves the current continuous support run and passes its end as the kernel
            // release tick: the plant then spreads the authored impulse and the absorption over
            // exactly this run, so a plant closes at toe-off with both counters fully spent.
            // Outside the schedule the limb is unloaded, which is what ends the plant.
            const Coupling::ContactPlan& appliedPlan{InOutState.Scheduler.GetAppliedPlan()};
            const bool planApplied{InOutState.Scheduler.HasAppliedPlan()};
            const bool scheduleValid{planApplied && HasRemainingTick(appliedPlan, tick)};
            std::uint32_t scheduleIndex{0U};
            std::uint32_t scheduledSupport{0U};
            if (scheduleValid)
            {
                scheduleIndex = tick - appliedPlan.PlanValidFrom;
                scheduledSupport = (scheduleIndex < appliedPlan.SupportScheduleCount)
                                       ? appliedPlan.SupportSchedule[scheduleIndex]
                                       : 0U;
            }
            std::uint32_t releaseTicks[Drive::MaxLimbs]{};
            std::uint32_t releaseMask{0U};
            std::uint16_t startShares[Drive::MaxLimbs]{};
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                if (scheduleValid)
                {
                    if ((scheduledSupport & (1U << limb)) != 0U)
                    {
                        std::uint32_t run{1U};
                        while (((scheduleIndex + run) < appliedPlan.SupportScheduleCount) &&
                               ((appliedPlan.SupportSchedule[scheduleIndex + run] & (1U << limb)) != 0U))
                        {
                            ++run;
                        }
                        // The plan is the contact program: a scheduled support limb is loaded
                        // for the whole run even when the geometric probe flickers. The normal
                        // load still comes from the contact budget when the budget reports it.
                        if (loads[limb].Loaded == 0U)
                        {
                            std::uint32_t supportCount{0U};
                            for (std::uint32_t scheduledLimb{0U}; scheduledLimb < Drive::MaxLimbs; ++scheduledLimb)
                            {
                                if ((scheduledSupport & (1U << scheduledLimb)) != 0U)
                                {
                                    ++supportCount;
                                }
                            }
                            const double massKg{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)};
                            loads[limb].Loaded = 1U;
                            loads[limb].NormalSumNewtons =
                                (massKg * InOutState.GravityMps2) / static_cast<double>(std::max(supportCount, 1U));
                        }
                        releaseTicks[limb] = tick + run;
                        releaseMask |= (1U << limb);
                        InOutState.WindowedReleaseTick[limb] = tick + run;
                        InOutState.ScheduledSwingTicks[limb] = 0U;
                    }
                    else
                    {
                        InOutState.ScheduledSwingTicks[limb] =
                            std::min<std::uint32_t>(InOutState.ScheduledSwingTicks[limb] + 1U, 4U);
                        if (InOutState.ScheduledSwingTicks[limb] >= 2U)
                        {
                            loads[limb] = Contacts::PlantLoad{};
                        }
                    }
                }
                // Toe-off: the previous support run ended and the schedule does not continue
                // it. The kernel already spent both counters over the run, so closing here
                // loses no impulse and grants no free drive on the next run.
                if ((InOutState.WindowedReleaseTick[limb] != 0U) && (tick >= InOutState.WindowedReleaseTick[limb]))
                {
                    loads[limb] = Contacts::PlantLoad{};
                    InOutState.WindowedReleaseTick[limb] = 0U;
                }
                InOutState.KernelLoads[limb] = loads[limb];
            }

            // The pure-physics showcase owns its contact program. It plays one forced animation, so
            // one stance per limb per cycle, half a cycle apart, comes from that animation's stride,
            // speed, and stance window. The PCMF plan and the probe flicker must not re-arm a row
            // mid-cycle: a re-armed row delivers its reverse lobe again and nets a spurious impulse,
            // which drifts the speed instead of holding it. A plant keeps the row's own stance
            // window because no release tick is supplied.
            std::uint32_t pureAnimId{0U};
            std::uint8_t activeContact[2]{0U, 0U};
            std::uint32_t pureStanceMask{0U};
            bool pureContactProgram{false};
            // One while a one-shot clip has reached its end and the loop holds the last frame.
            bool primitiveEnded{false};
            if (InOutState.Config.ForcedPrimitiveId >= 0)
            {
                const double stepsPerSecond{(InOutState.Config.FixedDeltaSeconds > 0.0F)
                                                ? (1.0 / static_cast<double>(InOutState.Config.FixedDeltaSeconds))
                                                : 60.0};
                const bool jogInput{(InOutState.Input.Run != 0U) || (InOutState.Input.Sprint != 0U)};
                PrimitiveDrive drive{ResolvePrimitiveDrive(InOutState)};
                if (drive.AnimId == 0U)
                {
                    drive.AnimId = jogInput ? InOutState.JogAnimId : InOutState.WalkAnimId;
                    drive.StanceSeconds =
                        static_cast<double>(jogInput ? InOutState.JogStanceTicks : InOutState.WalkStanceTicks) /
                        stepsPerSecond;
                    if (InOutState.RigBinding.StateCount > 0U)
                    {
                        const std::uint32_t state{(jogInput && (InOutState.RigBinding.StateCount > 1U)) ? 1U : 0U};
                        drive.StrideMeters = static_cast<double>(InOutState.RigBinding.States[state].StrideM);
                    }
                }
                if ((drive.AnimId != 0U) && (drive.SpeedMps > 0.0F) && (drive.StanceSeconds > 0.0))
                {
                    // The detected clip contacts are the contact program when the host supplies them:
                    // a limb is loaded only between its landing and lift-off frames, the windows the
                    // drive rows were solved against. Without them the layer falls back to a
                    // stride/stance schedule from the binding.
                    bool scheduled[2]{false, false};
                    const ClipContactSet& contacts{InOutState.ClipContacts};
                    const bool contactsValid{(contacts.DurationS > 0.0F) &&
                                             ((contacts.Count[0] > 0U) || (contacts.Count[1] > 0U))};
                    const std::uint32_t elapsedTicks{PrimitiveElapsedTicks(InOutState)};
                    if (contactsValid)
                    {
                        releaseMask = 0U;
                        const double duration{static_cast<double>(contacts.DurationS)};
                        const double elapsed{static_cast<double>(elapsedTicks) *
                                             static_cast<double>(InOutState.Config.FixedDeltaSeconds)};
                        // A one-shot has no cycle to wrap: once its clip time reaches the clip
                        // duration the loop holds the last frame. No plant may open or re-arm on
                        // that frozen pose, and the ending tick must not advance the body (the
                        // rest lock below zeroes the velocity before the step). A loop wraps, so
                        // only a non-loop clip can end.
                        primitiveEnded = (!contacts.Loop) && (elapsed >= duration);
                        if (primitiveEnded)
                        {
                            if (InOutState.PrimitiveHoldTick == 0U)
                            {
                                InOutState.PrimitiveHoldTick = InOutState.Tick;
                            }
                            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                            {
                                InOutState.ActiveClipStanceValid[limb] = 0U;
                                InOutState.PureStanceArmed[limb] = 0U;
                                InOutState.PureStanceSupport[limb] = 0U;
                            }
                        }
                        for (std::uint32_t limb{0U}; (limb < 2U) && !primitiveEnded; ++limb)
                        {
                            ClipStance stance{};
                            if (!FindActiveClipStance(InOutState.ClipStances,
                                                      InOutState.ClipStanceCount,
                                                      static_cast<std::uint8_t>(limb),
                                                      elapsedTicks,
                                                      stepsPerSecond,
                                                      elapsed,
                                                      duration,
                                                      contacts.Loop,
                                                      stance))
                            {
                                InOutState.ActiveClipStanceValid[limb] = 0U;
                                continue;
                            }
                            scheduled[limb] = true;
                            activeContact[limb] = stance.ContactIndex;
                            // The stance carries its half-open tick window; the plant captures the
                            // absolute release tick from it. The window is reported in primitive
                            // ticks, so shift it onto the loop's absolute tick grid.
                            const std::int64_t relativeEnd{static_cast<std::int64_t>(stance.EndTick) -
                                                           static_cast<std::int64_t>(elapsedTicks)};
                            releaseTicks[limb] = static_cast<std::uint32_t>(
                                std::max<std::int64_t>(1, static_cast<std::int64_t>(tick) + relativeEnd));
                            releaseMask |= (1U << limb);
                            if ((InOutState.ActiveClipStanceValid[limb] == 0U) ||
                                (InOutState.ActiveClipStanceStartS[limb] != stance.StartS))
                            {
                                InOutState.ActiveClipStanceValid[limb] = 1U;
                                InOutState.ActiveClipStanceStartS[limb] = stance.StartS;
                                // A stance that started before the visible cycle is seeded at its
                                // elapsed curve share; a normal stance starts at zero.
                                startShares[limb] = ClipStanceStartShareQ16(stance, elapsedTicks);
                            }
                        }
                    }
                    else
                    {
                        const std::uint32_t stanceTicks{static_cast<std::uint32_t>(
                            std::max(1.0, std::round(drive.StanceSeconds * stepsPerSecond)))};
                        const std::uint32_t strideTicks{static_cast<std::uint32_t>(std::max(
                            1.0,
                            std::round((drive.StrideMeters / static_cast<double>(drive.SpeedMps)) * stepsPerSecond)))};
                        const std::uint32_t cycleTicks{std::max(stanceTicks + 1U, strideTicks)};
                        const std::uint32_t cyclePhase{elapsedTicks % cycleTicks};
                        const std::uint32_t halfCycle{cycleTicks / 2U};
                        scheduled[0] = cyclePhase < stanceTicks;
                        scheduled[1] = (((cyclePhase + halfCycle) % cycleTicks) < stanceTicks);
                    }
                    // A plant may only open at the first tick of a stance. At layer start the limbs are
                    // already mid-stance, and a plant opened there has a truncated window whose lobe
                    // nets a one-time impulse; those partial stances stay unloaded instead.
                    bool support[2]{false, false};
                    for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                    {
                        if (contactsValid)
                        {
                            support[limb] = scheduled[limb];
                            InOutState.PureStanceArmed[limb] = scheduled[limb] ? 1U : 0U;
                            InOutState.PureStanceSupport[limb] = scheduled[limb] ? 1U : 0U;
                            continue;
                        }
                        if (!scheduled[limb])
                        {
                            InOutState.PureStanceArmed[limb] = 0U;
                        }
                        else if (InOutState.PureStanceSupport[limb] == 0U)
                        {
                            InOutState.PureStanceArmed[limb] = 1U;
                        }
                        InOutState.PureStanceSupport[limb] = scheduled[limb] ? 1U : 0U;
                        support[limb] = (InOutState.PureStanceArmed[limb] != 0U) && scheduled[limb];
                    }
                    const std::uint32_t supportCount{(support[0] ? 1U : 0U) + (support[1] ? 1U : 0U)};
                    pureStanceMask = (support[0] ? 1U : 0U) | (support[1] ? 2U : 0U);
                    const double massKg{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)};
                    const double trueNormal{massKg * InOutState.GravityMps2 * std::clamp(groundNormalZ, 0.0, 1.0)};
                    for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
                    {
                        loads[limb] = Contacts::PlantLoad{};
                        if ((limb < 2U) && support[limb])
                        {
                            const bool measured{InOutState.FootLoadsMeasured != 0U};
                            // The detected contact window is the support program. A probe gap
                            // inside a scheduled stance must not remove the leg load: dropping
                            // it also removes the gravity support and lets the body fall, which
                            // then makes the next stance miss. Use the measured normal when the
                            // foot is on the surface and the slope-normal fallback otherwise.
                            if ((!measured) || InOutState.KernelFeet[limb].Supported || contactsValid)
                            {
                                loads[limb].Loaded = 1U;
                                loads[limb].NormalSumNewtons =
                                    ((measured) && InOutState.KernelFeet[limb].Supported &&
                                     (InOutState.KernelFeet[limb].NormalForce > 0.0F))
                                        ? static_cast<double>(InOutState.KernelFeet[limb].NormalForce)
                                        : (trueNormal / static_cast<double>(std::max(supportCount, 1U)));
                                loads[limb].MuStatic = InOutState.MuStatic;
                                loads[limb].MuKinetic = InOutState.MuKinetic;
                            }
                        }
                        InOutState.KernelLoads[limb] = loads[limb];
                    }
                    if (!contactsValid)
                    {
                        releaseMask = 0U;
                    }
                    pureAnimId = drive.AnimId;
                    pureContactProgram = true;
                }
            }

            // One-shot hold: the clip has ended, so the body comes to rest on its last frame.
            // Zero the velocity and the carry layers before the step, so the ending tick cannot
            // coast on the previous velocity; the canonical position is kept. Clearing the fixed
            // working layer also clears its velocity residual, so the next tick starts from exact
            // rest instead of a stale sub-quantum carry.
            if (primitiveEnded)
            {
                InOutState.Character.State =
                    Physics::SetVelocity(InOutState.Character.State, Physics::VelocityVector{});
                InOutState.Character.Working.VelocityX = 0.0;
                InOutState.Character.Working.VelocityY = 0.0;
                InOutState.Character.Working.VelocityZ = 0.0;
                InOutState.Character.Working.VelocityResidualX = 0.0;
                InOutState.Character.Working.VelocityResidualY = 0.0;
                InOutState.Character.Working.VelocityResidualZ = 0.0;
                InOutState.DriveWorking = Physics::FixedWorkingState{};
            }

            const ResolvedIntent intent{ResolveIntent(InOutState)};

            const bool jog{(input.Run != 0U) || (input.Sprint != 0U)};
            const std::uint32_t selectedAnim{jog ? InOutState.JogAnimId : InOutState.WalkAnimId};
            const std::uint16_t selectedStance{jog ? InOutState.JogStanceTicks : InOutState.WalkStanceTicks};
            Drive::Directive directive{};
            directive.Tick = tick;
            directive.PlanId = 1U;
            directive.PlanValidFrom = tick;
            directive.PlanValidTo = tick + 64U;
            directive.ActiveCount = 1U;
            directive.LimbCount = 2U;
            directive.ContactValidMask = 0x03U;
            directive.ReleaseValidMask = static_cast<std::uint8_t>(releaseMask);
            directive.ActiveAnimId[0] = (pureAnimId != 0U) ? pureAnimId : selectedAnim;
            directive.ActiveWeightQ16[0] = 65535U;
            directive.Flags = static_cast<std::uint16_t>(Drive::DirectiveFlag::Valid);
            for (std::uint32_t limb{0U}; limb < 2U; ++limb)
            {
                directive.ContactIndex[limb] = activeContact[limb];
                // A held one-shot has no release window to fall back to: the stance fallback
                // would re-arm a row on the frozen last frame, so the release stays invalid.
                if (releaseTicks[limb] != 0U)
                {
                    directive.ReleaseTick[limb] = releaseTicks[limb];
                }
                else
                {
                    directive.ReleaseTick[limb] = primitiveEnded ? 0U : tick + selectedStance;
                }
            }
            Drive::StepInput driveInput{};
            driveInput.State = InOutState.Character.State;
            driveInput.Working = InOutState.DriveWorking;
            driveInput.Delta = InOutState.HostConfig.Delta;
            driveInput.BankPtr = &InOutState.Bank;
            driveInput.Directive = directive;
            driveInput.Plants = InOutState.DrivePlants;
            driveInput.Memory = InOutState.DriveMemory;
            driveInput.Facing = InOutState.Drive.Facing.State;
            driveInput.IntentDirX = static_cast<double>(intent.DirX);
            driveInput.IntentDirY = static_cast<double>(intent.DirY);
            driveInput.FacingDirX = std::cos(static_cast<double>(InOutState.BodyYaw));
            driveInput.FacingDirY = std::sin(static_cast<double>(InOutState.BodyYaw));
            driveInput.IntentMagnitude = static_cast<double>(intent.Magnitude);
            driveInput.TurnRequest = static_cast<double>(Clamp(input.Turn, -1.0F, 1.0F));
            driveInput.MovementHeld = intent.MovementHeld;
            driveInput.HasGroundNormal = hasGroundNormal ? 1U : 0U;
            driveInput.GroundNormalX = groundNormalX;
            driveInput.GroundNormalY = groundNormalY;
            driveInput.GroundNormalZ = groundNormalZ;
            double supportDuty{static_cast<double>(InOutState.SupportDuty)};
            if (!(supportDuty > 0.0) && scheduleValid && (appliedPlan.SupportScheduleCount > 0U))
            {
                std::uint32_t supportedTicks{0U};
                for (std::uint32_t index{0U}; index < appliedPlan.SupportScheduleCount; ++index)
                {
                    supportedTicks += (appliedPlan.SupportSchedule[index] != 0U) ? 1U : 0U;
                }
                supportDuty =
                    static_cast<double>(supportedTicks) / static_cast<double>(appliedPlan.SupportScheduleCount);
            }
            driveInput.SupportDuty = supportDuty;
            driveInput.Tick = tick;
            driveInput.StepIndex = InOutState.Character.StepIndex;
            driveInput.HasSupportLoads = 1U;
            const double bodyMass{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)};
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                driveInput.Loads[limb] = loads[limb];
                driveInput.SupportLoads[limb] = loads[limb];
                driveInput.PlantStartShareQ16[limb] = startShares[limb];
                if ((limb < 2U) && InOutState.Feet.IsInitialized())
                {
                    const FootPlantSample& foot{InOutState.Feet.GetSample(limb)};
                    const bool actualContact{(foot.Contact != 0U) || (foot.ToeContact != 0U) ||
                                             (foot.HeelContact != 0U)};
                    if ((InOutState.SupportDuty > 0.0F) && (InOutState.SupportDuty < 0.50F) && actualContact &&
                        (driveInput.SupportLoads[limb].Loaded == 0U))
                    {
                        driveInput.SupportLoads[limb].Loaded = 1U;
                        driveInput.SupportLoads[limb].NormalSumNewtons = bodyMass * 9.81 * 0.5;
                    }
                }
            }
            for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
            {
                driveInput.MaxLimbPowerWatts[limb] =
                    static_cast<double>(InOutState.LegPeakPowerWPerKg[limb]) * bodyMass;
                driveInput.MaxLimbForceNewtons[limb] =
                    static_cast<double>(InOutState.MaxForceBodyWeights[limb]) * bodyMass * 9.81;
                driveInput.LimbForceRiseSeconds[limb] = static_cast<double>(InOutState.ForceRiseSeconds[limb]);
            }
            driveInput.BodySpeedMps =
                static_cast<double>(std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                              (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y)));
            driveInput.ActiveMedia =
                static_cast<std::uint8_t>(std::min<std::uint32_t>(InOutState.ActiveMedia, Drive::MaxMedia - 1U));
            const Drive::StepResult drive{Drive::StepDrive(driveInput)};
            if ((drive.Flags & static_cast<std::uint32_t>(Drive::StepFlag::InvalidBank)) != 0U ||
                (drive.Flags & static_cast<std::uint32_t>(Drive::StepFlag::InvalidDirective)) != 0U ||
                (drive.Flags & static_cast<std::uint32_t>(Drive::StepFlag::InvalidInput)) != 0U)
            {
                Fail(InOutState,
                     "kernel drive step rejected the bank, the directive, or the intent",
                     ContractError::None);
                return;
            }
            InOutState.Drive = drive;
            InOutState.Directive = directive;
            InOutState.DrivePlants = drive.Plants;
            InOutState.DriveMemory = drive.Memory;
            InOutState.DriveWorking = drive.Step.Working;
            InOutState.LadderStateId = jog ? 2U : 1U;
            InOutState.BodyYaw = static_cast<float>(std::remainder(drive.Facing.State.YawRadians, TwoPi));

            // Drive::StepDrive is the only body integrator: its state is the canonical body
            // position and velocity. The host contact pass then runs from that state with a zero
            // velocity so its own integration does not move the probe origin: it samples the
            // support height at the driven position, keeps the collision and support evidence,
            // and produces the next tick's contact budget. Its own integration is not applied.
            Physics::CanonicalState driveState{drive.Step.State};
            driveState.YawRate = Kernel::Math::QuantizeYawRate(drive.Facing.State.YawRate);
            Physics::CanonicalState hostStart{driveState};
            hostStart = Physics::SetVelocity(hostStart, Physics::VelocityVector{0.0, 0.0, 0.0});
            Physics::WorkingState hostWorking{};
            Physics::LoadFromCanonical(hostStart, hostWorking);
            InOutState.Character.State = hostStart;
            InOutState.Character.Working = hostWorking;
            InOutState.StepInput.BaseImpulse = Physics::ImpulseVector{};
            InOutState.StepInput.ChannelImpulseCount = 0U;
            (void)Host::Backend::StepDemoHostCharacter(
                InOutState.Character, InOutState.HostConfig, InOutState.StepInput);
            const Physics::CanonicalState hostState{InOutState.Character.State};
            Physics::CanonicalState finalState{driveState};
            finalState.PositionZ = hostState.PositionZ;
            // A downhill fall must not become an unbounded speed source. Cap only the
            // component that runs down the support plane; lateral and uphill motion stay
            // untouched. The cap scales gently with grade and uses the character's own
            // authored walk/run speeds as the baseline.
            const double surfaceHorizontal{
                std::sqrt((groundNormalX * groundNormalX) + (groundNormalY * groundNormalY))};
            if (hasGroundNormal && (surfaceHorizontal > 0.05))
            {
                const double downX{groundNormalX / surfaceHorizontal};
                const double downY{groundNormalY / surfaceHorizontal};
                const Physics::VelocityVector velocity{Physics::GetVelocity(finalState)};
                const double downhill{(velocity.X * downX) + (velocity.Y * downY)};
                const double baseSpeed{
                    std::max(InOutState.Config.ReferenceWalkSpeed, InOutState.Config.ReferenceRunSpeed)};
                const double maxDownhill{static_cast<double>(baseSpeed) * (1.0 + (0.5 * surfaceHorizontal))};
                if (downhill > maxDownhill)
                {
                    const double excess{downhill - maxDownhill};
                    finalState = Physics::SetVelocity(finalState,
                                                      Physics::VelocityVector{velocity.X - (downX * excess),
                                                                              velocity.Y - (downY * excess),
                                                                              velocity.Z});
                }
            }
            InOutState.Character.State = finalState;
            Physics::LoadFromCanonical(finalState, InOutState.Character.Working);
            CollectKernelFeet(InOutState);

            // The contact pass measured the current foot planes. Re-seat the scheduled plant
            // loads on those planes so the HUD and the next cone see the true normal force.
            if (InOutState.Config.ForcedPrimitiveId >= 0)
            {
                const double fallbackNormal{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass) *
                                            InOutState.GravityMps2 * std::clamp(groundNormalZ, 0.0, 1.0)};
                std::uint32_t supportCount{0U};
                for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                {
                    supportCount += (loads[limb].Loaded != 0U) ? 1U : 0U;
                }
                for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
                {
                    if ((limb < 2U) && (loads[limb].Loaded != 0U))
                    {
                        loads[limb].NormalSumNewtons =
                            ((InOutState.KernelFeet[limb].Supported) &&
                             (InOutState.KernelFeet[limb].NormalForce > 0.0F))
                                ? static_cast<double>(InOutState.KernelFeet[limb].NormalForce)
                                : (fallbackNormal / static_cast<double>(std::max(supportCount, 1U)));
                        InOutState.KernelLoads[limb] = loads[limb];
                    }
                    else if (limb >= 2U)
                    {
                        InOutState.KernelLoads[limb] = loads[limb];
                    }
                }
            }
            float totalForce{InOutState.KernelTotalForce};
            if (pureContactProgram)
            {
                totalForce = 0.0F;
                for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
                {
                    totalForce += static_cast<float>(InOutState.KernelLoads[limb].NormalSumNewtons);
                }
            }
            InOutState.KernelTotalForce = totalForce;
            InOutState.BodyYaw = static_cast<float>(std::remainder(drive.Facing.State.YawRadians, TwoPi));
            SyncBodyFromKernel(InOutState);

            if ((InOutState.Config.KernelOnly != 0U) && (InOutState.Config.EnableFootPlanting != 0U) &&
                (InOutState.OverridePoseValid != 0U) && InOutState.Feet.IsInitialized())
            {
                std::uint32_t loadedMask{0U};
                for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                {
                    if (((pureStanceMask & (1U << limb)) != 0U) || (loads[limb].Loaded != 0U))
                    {
                        loadedMask |= (1U << limb);
                    }
                }
                // The knee is locked to the pelvis facing, not to the travel direction. A
                // lateral or diagonal step changes where the foot lands, but must not rotate
                // the knee out of the hip's sagittal plane.
                const Pcmf::Vector3 poleHint{std::cos(InOutState.BodyYaw), std::sin(InOutState.BodyYaw), 0.0F};
                InOutState.Feet.Update(InOutState.OverridePose,
                                       InOutState.BodyPosition,
                                       InOutState.BodyYaw,
                                       poleHint,
                                       InOutState.Terrain.World,
                                       loadedMask,
                                       InOutState.Config.FixedDeltaSeconds);

                // The contact pass above sampled the previous visible pose. Re-seat the
                // support evidence on the pose the solver just planted, so the HUD and the
                // next plant load read the foot the player sees.
                double totalNormal{static_cast<double>(Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)) *
                                   InOutState.GravityMps2 * std::clamp(groundNormalZ, 0.0, 1.0)};
                double normalWeight{0.0};
                std::uint32_t contactCount{0U};
                const bool forced{InOutState.Config.ForcedPrimitiveId >= 0};
                for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                {
                    const FootPlantSample& sample{InOutState.Feet.GetSample(limb)};
                    const bool stance{(!forced) || ((pureStanceMask & (1U << limb)) != 0U) ||
                                      (loads[limb].Loaded != 0U)};
                    const bool contact{stance && (sample.Contact != 0U)};
                    if (contact)
                    {
                        normalWeight += std::clamp(static_cast<double>(sample.Normal.Z), 0.0, 1.0);
                        ++contactCount;
                    }
                }
                double normalSum{0.0};
                for (std::uint32_t limb{0U}; limb < 2U; ++limb)
                {
                    const FootPlantSample& sample{InOutState.Feet.GetSample(limb)};
                    const bool stance{(!forced) || ((pureStanceMask & (1U << limb)) != 0U) ||
                                      (loads[limb].Loaded != 0U)};
                    const bool contact{stance && (sample.Contact != 0U)};
                    InOutState.KernelLoads[limb] = loads[limb];
                    if (!contact)
                    {
                        InOutState.KernelLoads[limb].NormalSumNewtons = 0.0;
                        InOutState.KernelFeet[limb].Supported = false;
                        InOutState.KernelFeet[limb].NormalForce = 0.0F;
                        continue;
                    }
                    const double weight{std::clamp(static_cast<double>(sample.Normal.Z), 0.0, 1.0)};
                    const double share{(normalWeight > 1.0e-9) ? (weight / normalWeight)
                                                               : (1.0 / static_cast<double>(contactCount))};
                    InOutState.KernelLoads[limb].Loaded = 1U;
                    InOutState.KernelLoads[limb].NormalSumNewtons = totalNormal * share;
                    InOutState.KernelFeet[limb].Supported = true;
                    InOutState.KernelFeet[limb].Point = sample.Point;
                    InOutState.KernelFeet[limb].Normal = sample.Normal;
                    InOutState.KernelFeet[limb].GroundZ = sample.Point.Z;
                    InOutState.KernelFeet[limb].NormalForce =
                        static_cast<float>(InOutState.KernelLoads[limb].NormalSumNewtons);
                    normalSum += InOutState.KernelLoads[limb].NormalSumNewtons;
                }
                InOutState.KernelTotalForce = static_cast<float>(normalSum);

                InOutState.FootLoadsMeasured = 1U;
            }
        }

    }  // namespace

    void MirrorBankLateral(Kernel::Drive::Bank& InOutBank) noexcept
    {
        for (std::uint32_t index{0U}; index < InOutBank.RowCount; ++index)
        {
            InOutBank.Rows[index].ImpulseY = -InOutBank.Rows[index].ImpulseY;
        }
    }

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
        std::vector<Pcmf::FieldPrimitiveInfo> primitives{};
        const std::uint32_t primitiveCount{field->GetPrimitiveCount()};
        primitives.reserve(primitiveCount);
        for (std::uint32_t primitive{0U}; primitive < primitiveCount; ++primitive)
        {
            primitives.push_back(field->GetPrimitiveInfo(primitive));
        }
        return Initialize(InConfig, skeleton, std::move(*field), primitives);
    }

    bool PcmlLoop::Initialize(const PcmlConfig& InConfig,
                              const Pcmf::Skeleton& InSkeleton,
                              Pcmf::Field&& InField,
                              const std::vector<Pcmf::FieldPrimitiveInfo>& InPrimitives) noexcept
    {
        delete Data;
        Data = new State{};
        Data->Config = InConfig;

        const PcmlConfig& config{Data->Config};
        const bool validConfig{IsFinite(config.FixedDeltaSeconds) && (config.FixedDeltaSeconds > 0.0F) &&
                               IsFinite(config.ReferenceWalkSpeed) && (config.ReferenceWalkSpeed >= 0.0F) &&
                               IsFinite(config.ReferenceRunSpeed) && (config.ReferenceRunSpeed > 0.0F) &&
                               (config.ReferenceRunSpeed >= config.ReferenceWalkSpeed) &&
                               IsFinite(config.ReferenceAcceleration) && (config.ReferenceAcceleration > 0.0F) &&
                               IsFinite(config.ReferenceDeceleration) && (config.ReferenceDeceleration > 0.0F) &&
                               IsFinite(config.ReferenceTurnRateRadians) && (config.ReferenceTurnRateRadians >= 0.0F) &&
                               IsFinite(config.BodyHeight) && (config.BodyHeight > 0.0F) &&
                               IsFinite(config.MaxRootCorrection) && (config.MaxRootCorrection >= 0.0F) &&
                               IsFinite(config.FootProbeRadius) && (config.FootProbeRadius > 0.0F) &&
                               IsFinite(config.FootSoleThickness[0]) && (config.FootSoleThickness[0] >= 0.0F) &&
                               IsFinite(config.FootSoleThickness[1]) && (config.FootSoleThickness[1] >= 0.0F) &&
                               IsFinite(config.SlopeCrouchMeters) && (config.SlopeCrouchMeters >= 0.0F) &&
                               (config.ReplanIntervalTicks > 0U) && (config.PlanHorizonTicks > 0U)};
        if (!validConfig)
        {
            Data->Failed = 1U;
            Data->LastErrorText = "invalid PcmlConfig";
            return false;
        }
        if ((config.KernelOnly != 0U) && (config.UseKernelBody == 0U))
        {
            Data->Failed = 1U;
            Data->LastErrorText = "KernelOnly requires UseKernelBody";
            return false;
        }

        Data->Skeleton = InSkeleton;
        if ((Data->Skeleton.JointCount == 0U) || (Data->Skeleton.LimbCount == 0U))
        {
            Data->Failed = 1U;
            Data->LastErrorText = "host skeleton is empty";
            return false;
        }

        if (!LoadDriveAssets(*Data))
        {
            Data->Failed = 1U;
            return false;
        }
        Pcmf::Pose initialContactPose{Pcmf::MakeBindPose(Data->Skeleton)};
        if (config.KernelOnly != 0U)
        {
            if (InPrimitives.empty())
            {
                Data->Failed = 1U;
                Data->LastErrorText = "kernel-only initialization needs a primitive table";
                return false;
            }
            Data->Primitives = InPrimitives;
        }
        else
        {
            // The field primitive carries the measured stride. Override the bank's neutral
            // defaults before the rig binding and the loop entry read them.
            for (Config::DriveAnimationInfo& animation : Data->Animations)
            {
                for (std::uint32_t primitive{0U}; primitive < InField.GetPrimitiveCount(); ++primitive)
                {
                    const Pcmf::FieldPrimitiveInfo info{InField.GetPrimitiveInfo(primitive)};
                    if (animation.Name == info.SourceClip)
                    {
                        animation.StrideMeters = std::max(0.2, static_cast<double>(info.Stride));
                        break;
                    }
                }
            }
            if (!BuildRigBinding(*Data))
            {
                Data->Failed = 1U;
                Data->LastErrorText = "PCMF rig binding does not match the skeleton";
                return false;
            }

            Pcmf::PcmfConfig backendConfig{};
            float nominalStride{1.4F};
            if (Data->RigBinding.StateCount > 1U)
            {
                nominalStride = std::max(0.2F, Data->RigBinding.States[1U].StrideM);
            }
            else if (Data->RigBinding.StateCount > 0U)
            {
                nominalStride = std::max(0.2F, Data->RigBinding.States[0U].StrideM);
            }
            backendConfig.NominalStride = nominalStride;
            backendConfig.PlanHorizonTicks = std::min(config.PlanHorizonTicks, Coupling::MaxPlanHorizon);
            backendConfig.MaxPoseRootOffset = config.MaxRootCorrection;
            backendConfig.PelvisHeight = config.BodyHeight;
            backendConfig.FootHeight = config.FootHeight;
            backendConfig.ProducePlanDraft = 1U;
            backendConfig.EnableAnchors = 1U;
            backendConfig.ForcedPrimitiveId = config.ForcedPrimitiveId;
            if (config.ForcedPrimitiveId >= 0)
            {
                // A forced primitive is a pose player, not a contact planner: world anchors,
                // plan drafts, and force feedback fight the host's own contact program.
                backendConfig.EnableAnchors = 0U;
                backendConfig.ProducePlanDraft = 0U;
                backendConfig.ForcePhaseGain = 0.0F;
                backendConfig.ForcePoseGain = 0.0F;
            }
            if (!InField.IsInitialized())
            {
                Data->Failed = 1U;
                Data->LastErrorText = "host PCMF field is not initialized";
                return false;
            }
            if (InField.GetPrimitiveCount() > 0U)
            {
                InField.EvaluatePrimitivePose(0U, 0.0F, initialContactPose);
            }
            if (!Data->Backend.Initialize(Data->Skeleton, std::move(InField), Data->RigBinding, backendConfig))
            {
                Data->Failed = 1U;
                Data->LastErrorText = "PCMF backend initialization failed";
                return false;
            }
            const std::uint32_t primitiveCount{Data->Backend.GetPrimitiveCount()};
            Data->Primitives.clear();
            Data->Primitives.reserve(primitiveCount);
            for (std::uint32_t primitive{0U}; primitive < primitiveCount; ++primitive)
            {
                Data->Primitives.push_back(Data->Backend.GetPrimitiveInfo(primitive));
            }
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
        if (config.KernelOnly != 0U)
        {
            Pcmf::EncodePose(Data->ContactPose, Data->Pose);
            Data->Pose.SkeletonId = Data->Skeleton.Id;
            // A kernel-only host that supplies no clip still has a visible pose: the initial
            // contact pose. Keep it as the host pose so the foot adapter has a pose to plant.
            Data->OverridePose = Data->ContactPose;
            Data->OverridePoseValid = 1U;
        }
        ResetBody(*Data);
        Pcmf::EvaluateFk(Data->Skeleton, Data->ContactPose, Data->BodyPosition, Data->BodyYaw, Data->WorldPose);
        if (config.UseKernelBody != 0U)
        {
            const std::uint8_t terrainIndex{
                static_cast<std::uint8_t>(std::min<std::uint8_t>(config.Terrain, static_cast<std::uint8_t>(3U)))};
            if (terrainIndex == static_cast<std::uint8_t>(Showcase::TerrainPreset::Course))
            {
                Showcase::BuildTerrainWorld(Showcase::TerrainPreset::Course, Data->Terrain);
            }
            else
            {
                Showcase::BuildInfiniteTrail(
                    static_cast<Showcase::TerrainPreset>(terrainIndex), Data->BodyPosition.X, Data->Infinite);
                Data->Terrain = Data->Infinite.World;
            }
            ConfigureKernelProbes(*Data);
            if (!Data->Feet.Initialize(Data->Skeleton, MakeFootPlantConfig(config)))
            {
                Data->Failed = 1U;
                Data->LastErrorText = "foot planting initialization failed";
                return false;
            }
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

    bool PcmlLoop::InitializeKernelOnly(const PcmlConfig& InConfig,
                                        const Pcmf::Skeleton& InSkeleton,
                                        const std::vector<Pcmf::FieldPrimitiveInfo>& InPrimitives) noexcept
    {
        PcmlConfig config{InConfig};
        config.KernelOnly = 1U;
        config.UseKernelBody = 1U;
        // The kernel-only path does not read the field, but the shared initializer takes one by
        // value. Allocate it on the heap: the field is about 0.6 MB and the host frame is capped
        // at the default 1 MB reserve.
        auto unusedField{std::make_unique<Pcmf::Field>()};
        return Initialize(config, InSkeleton, std::move(*unusedField), InPrimitives);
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
        if (Data->Config.KernelOnly != 0U)
        {
            Pcmf::EncodePose(Data->ContactPose, Data->Pose);
            Data->Pose.SkeletonId = Data->Skeleton.Id;
            Data->OverridePose = Data->InitialContactPose;
            Data->OverridePoseValid = 1U;
        }
        Data->AppliedPlan = ContactPlan{};
        Data->Feet.Reset();
        Data->SupportCrouch = 0.0F;
        Data->FootLoadsMeasured = 0U;
        Data->Tick = 0U;
        Data->PrimitiveStartTick = 0U;
        Data->PrimitiveHoldTick = 0U;
        Data->StateEpoch += 1U;
        ResetBody(*Data);
        if ((Data->Config.Terrain != static_cast<std::uint8_t>(Showcase::TerrainPreset::Course)) &&
            (Data->Config.UseKernelBody != 0U))
        {
            Showcase::BuildInfiniteTrail(
                static_cast<Showcase::TerrainPreset>(Data->Config.Terrain), Data->BodyPosition.X, Data->Infinite);
            Data->Terrain = Data->Infinite.World;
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

    void PcmlLoop::SetClipContacts(const ClipContactSet& InContacts) noexcept
    {
        if (Data == nullptr)
        {
            return;
        }
        ClipContactSet normalized{InContacts};
        normalized.DurationS =
            ((normalized.DurationS > 0.0F) && std::isfinite(normalized.DurationS)) ? normalized.DurationS : 0.0F;
        for (std::uint32_t limb{0U}; limb < 2U; ++limb)
        {
            normalized.Count[limb] =
                static_cast<std::uint8_t>(std::min<std::uint32_t>(normalized.Count[limb], MaxClipContacts));
        }
        bool same{(Data->ClipContacts.DurationS == normalized.DurationS) &&
                  (Data->ClipContacts.Loop == normalized.Loop)};
        if (same)
        {
            for (std::uint32_t limb{0U}; (limb < 2U) && same; ++limb)
            {
                if (Data->ClipContacts.Count[limb] != normalized.Count[limb])
                {
                    same = false;
                    break;
                }
                for (std::uint32_t index{0U}; index < normalized.Count[limb]; ++index)
                {
                    if ((Data->ClipContacts.Windows[limb][index].StartS != normalized.Windows[limb][index].StartS) ||
                        (Data->ClipContacts.Windows[limb][index].EndS != normalized.Windows[limb][index].EndS))
                    {
                        same = false;
                        break;
                    }
                }
            }
        }
        if (same)
        {
            return;
        }
        Data->ClipContacts = normalized;
        Data->ClipStanceCount = BuildClipStances(Data->ClipContacts, Data->ClipStances, 2U * MaxClipContacts);
        Data->SupportDuty = ComputeSupportDuty(Data->ClipContacts);
        for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
        {
            Data->ActiveClipStanceValid[limb] = 0U;
            Data->ActiveClipStanceStartS[limb] = 0.0F;
            Data->PureStanceArmed[limb] = 0U;
            Data->PureStanceSupport[limb] = 0U;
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
                return Scene::InfiniteHeight(Scene::InfiniteProfile::Slope, InX);
            }
            if (InConfig.Terrain == 3U)
            {
                return Scene::InfiniteHeight(Scene::InfiniteProfile::Stairs, InX);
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

        /** @return The reference-body speed of a ladder magnitude for the animation layer. */
        [[nodiscard]] float ReferenceSpeedFor(float InMagnitude, const PcmlConfig& InConfig) noexcept
        {
            const float magnitude{Clamp(InMagnitude, 0.0F, 1.0F)};
            const float walk{InConfig.ReferenceWalkSpeed};
            const float run{std::max(InConfig.ReferenceRunSpeed, walk)};
            if (magnitude <= WalkLadderMagnitude)
            {
                return walk * (magnitude / WalkLadderMagnitude);
            }
            const float blend{(magnitude - WalkLadderMagnitude) / (RunLadderMagnitude - WalkLadderMagnitude)};
            return walk + ((run - walk) * blend);
        }

        /** Integrate the reference body once for the tick; this is the animation-layer body writer. */
        void IntegrateBody(PcmlLoop::State& InOutState) noexcept
        {
            const PcmlConfig& config{InOutState.Config};
            const float deltaSeconds{config.FixedDeltaSeconds};
            const ResolvedIntent intent{ResolveIntent(InOutState)};
            const float referenceSpeed{ReferenceSpeedFor(intent.Magnitude, config)};
            const float integratedSpeed{(intent.MovementHeld != 0U) ? referenceSpeed : 0.0F};

            const Pcmf::Vector3 wishDirection{intent.DirX, intent.DirY, 0.0F};
            const Pcmf::Vector3 referenceVelocity{
                wishDirection.X * integratedSpeed, wishDirection.Y * integratedSpeed, 0.0F};
            const Pcmf::Vector3 delta{
                referenceVelocity.X - InOutState.BodyVelocity.X, referenceVelocity.Y - InOutState.BodyVelocity.Y, 0.0F};
            const float deltaLength{std::sqrt((delta.X * delta.X) + (delta.Y * delta.Y))};
            const float currentSpeed{std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                               (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y))};
            const float rate{(integratedSpeed < currentSpeed) ? config.ReferenceDeceleration
                                                              : config.ReferenceAcceleration};
            const float maxDelta{rate * deltaSeconds};
            if ((deltaLength <= maxDelta) || (deltaLength <= 1.0e-6F))
            {
                InOutState.BodyVelocity = referenceVelocity;
            }
            else
            {
                const float scale{maxDelta / deltaLength};
                InOutState.BodyVelocity.X += delta.X * scale;
                InOutState.BodyVelocity.Y += delta.Y * scale;
                InOutState.BodyVelocity.Z = 0.0F;
            }

            const float maxSpeed{std::max(config.ReferenceWalkSpeed, config.ReferenceRunSpeed)};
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
            InOutState.BodyYaw = WrapYaw(InOutState.BodyYaw + (Clamp(InOutState.Input.Turn, -1.0F, 1.0F) *
                                                               config.ReferenceTurnRateRadians * deltaSeconds));
            InOutState.BodyHeight = InOutState.BodyPosition.Z;
            InOutState.Speed = std::sqrt((InOutState.BodyVelocity.X * InOutState.BodyVelocity.X) +
                                         (InOutState.BodyVelocity.Y * InOutState.BodyVelocity.Y));
        }

        /**
         * @brief Build the solver-authored query for the current tick.
         *
         * Contact evidence is the kernel plant record when the drive step owns the body, and
         * the applied plan plus the previous report for the reference body. The per-limb drive
         * block carries the plant counters and the drive evidence of the tick.
         */
        ContractError BuildQuery(PcmlLoop::State& InOutState, std::uint32_t InTick, const MotionStep& InStep) noexcept
        {
            MotionQuery& query{InOutState.Query};
            query = MotionQuery{};
            query.Tick = InTick;
            query.DeltaMicroseconds = static_cast<std::uint32_t>(
                std::max<long>(1L, std::lround(static_cast<double>(InOutState.Config.FixedDeltaSeconds) * 1000000.0)));
            query.Mode = Coupling::AuthorityMode::Kernel;
            query.Gravity = QuantizeSpeed(static_cast<float>(InOutState.GravityMps2));
            query.TimeScale = Coupling::UnitFraction;

            const bool kernelBody{InOutState.Config.UseKernelBody != 0U};
            const float referenceTurnRate{InOutState.Config.ReferenceTurnRateRadians};
            const float yawRate{kernelBody ? static_cast<float>(InOutState.Drive.Facing.State.YawRate)
                                           : (Clamp(InOutState.Input.Turn, -1.0F, 1.0F) * referenceTurnRate)};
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
            query.YawRate = Kernel::Math::QuantizeAngle(static_cast<double>(yawRate));

            query.BodyPosition = bodyRaw;
            query.BodyVelocity = bodyVelocityRaw;
            query.BodyFacing = FacingOf(InOutState.BodyYaw);
            query.BodyYawRate = QuantizeAngle(yawRate);
            query.BodyHeight = QuantizePosition(InOutState.BodyHeight);
            query.StateEpoch = InOutState.StateEpoch;
            query.ModeEpoch = 1U;
            query.FieldEpoch = 1U;
            query.SkeletonId = InOutState.Skeleton.Id;
            query.SnapshotAge = 0U;
            query.StyleId = 0U;
            const double massKilograms{Kernel::Math::DequantizeMass(InOutState.Bank.Character.Mass)};
            query.MassGrams =
                static_cast<std::uint32_t>(std::max<std::int64_t>(0, std::llround(massKilograms * 1000.0)));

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
            query.AimYaw = QuantizeAngle(InOutState.Input.AimYaw);
            query.TorsoYaw = query.AimYaw;

            const ResolvedIntent intent{ResolveIntent(InOutState)};
            const Pcmf::Vector3 intentDirection{intent.DirX, intent.DirY, 0.0F};
            query.IntentDirection = DirectionOf(intentDirection);
            query.IntentMagnitude = QuantizeFraction(intent.Magnitude);
            query.DriveEnable = intent.MovementHeld;
            query.LadderStateId = kernelBody ? InOutState.LadderStateId : 0U;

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

            const auto clampImpulse = [](std::int64_t InValue) noexcept -> MotionImpulse
            {
                return static_cast<MotionImpulse>(
                    std::clamp<std::int64_t>(InValue,
                                             static_cast<std::int64_t>(std::numeric_limits<MotionImpulse>::lowest()),
                                             static_cast<std::int64_t>(std::numeric_limits<MotionImpulse>::max())));
            };
            const auto clampPosition = [](std::int64_t InValue) noexcept -> MotionPosition
            {
                return static_cast<MotionPosition>(
                    std::clamp<std::int64_t>(InValue, Coupling::MotionPositionMin, Coupling::MotionPositionMax));
            };
            const auto clampForce = [](double InNewtons) noexcept -> MotionForce
            {
                return static_cast<MotionForce>(
                    std::clamp<std::int64_t>(std::llround(InNewtons * 1024.0),
                                             static_cast<std::int64_t>(std::numeric_limits<MotionForce>::lowest()),
                                             static_cast<std::int64_t>(std::numeric_limits<MotionForce>::max())));
            };

            // Tangential impulse capacity of each plant: the contact budget's friction force
            // integrated over the tick. The kernel drive report carries no separate channel.
            std::int64_t tractionRaw[Drive::MaxLimbs]{};
            if (kernelBody)
            {
                const Contacts::ContactBudget& budget{InOutState.Character.Budget};
                const std::uint32_t pointCount{std::min(budget.PointCount, Contacts::MaxBudgetPoints)};
                for (std::uint32_t index{0U}; index < pointCount; ++index)
                {
                    const Contacts::BudgetPoint& point{budget.Points[index]};
                    if ((point.GateOpen == 0U) || (point.Key.ProbeIndex >= InOutState.ProbeToLimbCount))
                    {
                        continue;
                    }
                    const std::uint32_t limb{InOutState.ProbeToLimb[point.Key.ProbeIndex]};
                    if (limb >= Drive::MaxLimbs)
                    {
                        continue;
                    }
                    const double frictionNewtons{static_cast<double>(point.FrictionForceRaw) / 1024.0};
                    tractionRaw[limb] += std::llround(
                        frictionNewtons * static_cast<double>(InOutState.Config.FixedDeltaSeconds) * 65536.0);
                }
            }

            LimbEvidence evidence[Coupling::MaxMotionLimbs]{};
            std::uint32_t plantedCount{0U};
            std::uint32_t lastPlanted{0U};
            for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
            {
                LimbEvidence& limbEvidence{evidence[limb]};
                const Drive::PlantState* plant{
                    (limb < InOutState.DrivePlants.Count) ? &InOutState.DrivePlants.Limbs[limb] : nullptr};
                const bool kernelContact{kernelBody && (plant != nullptr) && (plant->PlantId != 0U) &&
                                         (plant->Loaded != 0U)};
                if (kernelBody)
                {
                    limbEvidence.State = kernelContact ? ContactState::Confirmed : ContactState::Swing;
                }
                else if (planApplied)
                {
                    limbEvidence.State =
                        ((supportMask & (1U << limb)) != 0U) ? ContactState::Confirmed : ContactState::Swing;
                }
                else
                {
                    limbEvidence.State = InOutState.Report.Limbs[limb].Contact;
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
                        if (!kernelBody)
                        {
                            limbEvidence.Centre.Z = anchorPoint.Z;
                        }
                        limbEvidence.AnchorAge = anchor.Age;
                        limbEvidence.HasAnchor = 1U;
                    }
                    else if (planApplied && (query.AppliedPlanId != 0U))
                    {
                        const Pcmf::Vector3 foothold{ToMeters(query.AppliedPlan.Limbs[limb].Foothold)};
                        limbEvidence.Centre.X = foothold.X;
                        limbEvidence.Centre.Y = foothold.Y;
                    }
                }
                if (kernelBody)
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
                limbNormals[limb] = (kernelBody && InOutState.KernelFeet[limb].Supported)
                                        ? InOutState.KernelFeet[limb].Normal
                                        : Pcmf::Vector3{0.0F, 0.0F, 1.0F};
            }

            const float massFloat{static_cast<float>(massKilograms)};
            const std::int64_t weightRaw{std::lround(static_cast<double>(massFloat) * InOutState.GravityMps2 * 1024.0)};
            const std::int64_t forcePerLimb{plantedCount != 0U ? (weightRaw / plantedCount) : 0};
            MotionFraction shareBase{0U};
            MotionFraction shareRemainder{0U};
            if (plantedCount != 0U)
            {
                shareBase = static_cast<MotionFraction>(Coupling::MotionFractionOne / plantedCount);
                shareRemainder = static_cast<MotionFraction>(Coupling::MotionFractionOne - (shareBase * plantedCount));
            }

            const MotionFraction friction{QuantizeFraction(static_cast<float>(InOutState.MuStatic))};
            std::uint32_t contactCount{0U};
            std::uint32_t contactFrameBase[Coupling::MaxMotionLimbs]{};
            std::uint32_t contactFrameCount[Coupling::MaxMotionLimbs]{};
            for (std::uint32_t limb{0U}; limb < query.LimbCount; ++limb)
            {
                const LimbEvidence& limbEvidence{evidence[limb]};
                MotionLimb& limbData{query.Limbs[limb]};
                limbData.Contact = limbEvidence.State;
                if (kernelBody)
                {
                    const Drive::PlantState* plant{
                        (limb < InOutState.DrivePlants.Count) ? &InOutState.DrivePlants.Limbs[limb] : nullptr};
                    const bool kernelContact{limbEvidence.State == ContactState::Confirmed};
                    if (kernelContact && (plant != nullptr))
                    {
                        const Drive::LimbReport& driveLimb{InOutState.Drive.Drive.Limbs[limb]};
                        limbData.PlantId = plant->PlantId;
                        limbData.LimbClock = plant->LimbClock;
                        limbData.RemainingImpulse = clampImpulse(driveLimb.Remaining);
                        limbData.DeliveredImpulse = clampImpulse(driveLimb.Delivered);
                        limbData.NormalLoad = clampForce(InOutState.KernelLoads[limb].NormalSumNewtons);
                        limbData.Traction = clampImpulse(tractionRaw[limb]);
                        limbData.Slip =
                            clampPosition(std::llround(static_cast<double>(InOutState.FootSlip[limb]) * 4096.0));
                        limbData.Transmission = TransmissionFromReport(driveLimb);
                        limbData.Flags = MapPlantFlags(*plant, driveLimb);
                        for (std::uint32_t closeIndex{0U}; closeIndex < InOutState.Drive.CloseCount; ++closeIndex)
                        {
                            const Drive::PlantCloseRecord& close{InOutState.Drive.Closes[closeIndex]};
                            if (close.Limb != limb)
                            {
                                continue;
                            }
                            if (Drive::HasPlantFlag(close.Flags, Drive::PlantFlag::ImpulseShort))
                            {
                                limbData.Flags = static_cast<std::uint16_t>(
                                    limbData.Flags |
                                    static_cast<std::uint16_t>(Coupling::MotionLimbFlag::ImpulseShort));
                            }
                            if (Drive::HasPlantFlag(close.Flags, Drive::PlantFlag::WindupMiss))
                            {
                                limbData.Flags = static_cast<std::uint16_t>(
                                    limbData.Flags | static_cast<std::uint16_t>(Coupling::MotionLimbFlag::WindupMiss));
                            }
                        }
                    }
                }
                else if (limbEvidence.Planted)
                {
                    // The reference body has no kernel plant record, but the drive block stays
                    // the only per-limb physical channel, so it carries the reference load.
                    limbData.NormalLoad = static_cast<MotionForce>(forcePerLimb);
                }

                if (limbEvidence.Planted)
                {
                    // The stable anchor is the sole contact point. Do not rebuild it as
                    // foot centre plus toe offset: that would move the anchor by one sole
                    // half-length every tick and trip the slip release.
                    const Pcmf::Vector3 toe{limbEvidence.HasAnchor != 0U
                                                ? limbEvidence.Centre
                                                : Pcmf::Add(limbEvidence.Centre, Pcmf::Scale(facing, SoleHalfLength))};
                    const Pcmf::Vector3 heel{
                        limbEvidence.HasAnchor != 0U
                            ? Pcmf::Subtract(limbEvidence.Centre, Pcmf::Scale(facing, SoleHalfLength * 2.0F))
                            : Pcmf::Add(limbEvidence.Centre, Pcmf::Scale(facing, -SoleHalfLength))};
                    const Pcmf::Vector3 points[2]{toe, heel};
                    contactFrameBase[limb] = contactCount;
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
                    contactFrameCount[limb] = contactCount - contactFrameBase[limb];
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
                support.NormalForce = limbEvidence.Planted ? query.Limbs[limb].NormalLoad : 0;
                support.LoadShare = share;
                support.Traction = limbEvidence.Planted ? friction : 0U;
                support.CoP = centreRaw;
                support.AnchorAge = static_cast<std::uint16_t>(
                    std::min<std::uint32_t>(limbEvidence.AnchorAge, std::numeric_limits<std::uint16_t>::max()));
                support.Channel = static_cast<std::uint8_t>(limb);
                support.ContactFrameBase = static_cast<std::uint8_t>(
                    limbEvidence.Planted ? contactFrameBase[limb] : static_cast<std::uint32_t>(0U));
                support.ContactFrameCount = static_cast<std::uint8_t>(
                    limbEvidence.Planted ? contactFrameCount[limb] : static_cast<std::uint32_t>(0U));
                support.Flags = limbEvidence.Planted ? static_cast<std::uint8_t>(Coupling::SupportPlaneFlag::Confirmed)
                                                     : static_cast<std::uint8_t>(Coupling::SupportPlaneFlag::None);

                SupportPlane& planeEntry{query.Supports[limb]};
                planeEntry = SupportPlane{};
                planeEntry.PointX = centreRaw.X;
                planeEntry.PointY = centreRaw.Y;
                planeEntry.PointZ = centreRaw.Z;
                planeEntry.NormalX = support.Normal.X;
                planeEntry.NormalY = support.Normal.Y;
                planeEntry.NormalZ = support.Normal.Z;
                planeEntry.VelocityX = 0;
                planeEntry.VelocityY = 0;
                planeEntry.VelocityZ = 0;
                planeEntry.Friction = friction;
                planeEntry.Channel = static_cast<std::uint16_t>(limb);
                planeEntry.Flags =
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
                    std::lround(static_cast<double>(InOutState.Config.ReferenceAcceleration) * 1024.0));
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

        void ApplyPoseCorrection(PcmlLoop::State& InOutState) noexcept
        {
            InOutState.ContactPose = Pcmf::Pose{};
            Pcmf::DecodePose(InOutState.Pose, InOutState.ContactPose);

            // A host-owned pose is the visible pose as authored. The clip already carries its own
            // root motion, so the solve's root offset and display residual - which are computed for
            // the solved pose, not for this one - must not move it.
            const bool hostPose{InOutState.OverridePoseValid != 0U};
            // Visible root = canonical body proxy + PoseRootOffset + DisplayRootResidual
            // + the coupling's bounded PoseCorrection. PoseCorrection is one visible
            // offset and is never written back to canonical state.
            std::int64_t correction[3]{0, 0, 0};
            if (!hostPose)
            {
                correction[0] = static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[0]) +
                                static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[0]) +
                                static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.X);
                correction[1] = static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[1]) +
                                static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[1]) +
                                static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.Y);
                correction[2] = static_cast<std::int64_t>(InOutState.Ledger.PoseCorrection[2]) +
                                static_cast<std::int64_t>(InOutState.Report.PoseRootOffset[2]) +
                                static_cast<std::int64_t>(InOutState.Report.DisplayRoot.Residual.Z);
            }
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
                    // The anchor already measures the contact probe against its touchdown point. A
                    // sole centre would add the authored heel-to-toe roll, which is presentation, not
                    // CBL slip; reporting that drift would fail a correct anchor.
                    InOutState.FootSlip[limb] = MetersFromRaw(anchor.Slip);
                }
            }
        }

        /**
         * @brief Update the kernel-only host sole slip from the visible sole and the drive plant.
         *
         * The PCMF anchor is absent in kernel-only mode. The host tracker measures the visible
         * sole centre against its touchdown point instead, so the HUD and the tick log report the
         * slide the showcase actually shows.
         */
        void UpdateKernelFootSlip(PcmlLoop::State& InOutState) noexcept
        {
            if (InOutState.Config.KernelOnly == 0U)
            {
                return;
            }
            const Host::Backend::FootAnchorSlipConfig config{};
            const double delta{static_cast<double>(InOutState.Config.FixedDeltaSeconds)};
            for (std::uint32_t limb{0U}; limb < Coupling::MaxMotionLimbs; ++limb)
            {

                const Drive::PlantState& plant{InOutState.DrivePlants.Limbs[limb]};
                if (plant.Loaded == 0U)
                {
                    (void)InOutState.KernelSlip[limb].Update(0.0, 0.0, false, delta, config);
                    InOutState.FootSlip[limb] = 0.0F;
                    InOutState.KernelSlipPlant[limb] = 0U;
                    InOutState.KernelSlipPoint[limb] = 0U;
                    continue;
                }
                Pcmf::Vector3 contact{};
                const std::uint32_t point{
                    LowestSolePointIndex(InOutState.Skeleton, InOutState.WorldPose, limb, contact)};
                if (plant.PlantId != InOutState.KernelSlipPlant[limb])
                {
                    InOutState.KernelSlipPlant[limb] = plant.PlantId;
                    InOutState.KernelSlipPoint[limb] = point;
                    InOutState.KernelSlip[limb].Reset();
                    const Host::Backend::FootAnchorSlipSample sample{InOutState.KernelSlip[limb].Update(
                        static_cast<double>(contact.X), static_cast<double>(contact.Y), true, delta, config)};
                    InOutState.FootSlip[limb] = static_cast<float>(sample.SlipMeters);
                    continue;
                }
                if (point != InOutState.KernelSlipPoint[limb])
                {
                    // Heel-to-toe roll reseats the contact point; it is presentation, not slip.
                    InOutState.KernelSlipPoint[limb] = point;
                    InOutState.KernelSlip[limb].Reanchor(static_cast<double>(contact.X),
                                                         static_cast<double>(contact.Y));
                    InOutState.FootSlip[limb] = 0.0F;
                    continue;
                }
                const Host::Backend::FootAnchorSlipSample sample{InOutState.KernelSlip[limb].Update(
                    static_cast<double>(contact.X), static_cast<double>(contact.Y), true, delta, config)};
                InOutState.FootSlip[limb] = static_cast<float>(sample.SlipMeters);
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

        if (Data->Config.KernelOnly != 0U)
        {
            ApplyAutoDrive(*Data);
            StepKernelBody(*Data);
            // The host-owned pose is the visible pose. The non-kernel tick encodes it after
            // the solve; the kernel-only path has no solve, so encode it here before the FK.
            if (Data->OverridePoseValid != 0U)
            {
                Pcmf::EncodePose(Data->OverridePose, Data->Pose);
                Data->Pose.SkeletonId = Data->Skeleton.Id;
            }
            ApplyPoseCorrection(*Data);
            UpdateKernelFootSlip(*Data);
            Data->LastTickKind = PlanTickKind::Replan;
            ++Data->Tick;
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
        if (Data->OverridePoseValid != 0U)
        {
            // The host plays the clip itself: the solve still fills the query and report, but the
            // visible pose is the host's sample of the asset.
            Pcmf::EncodePose(Data->OverridePose, pose);
            pose.SkeletonId = Data->Skeleton.Id;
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

    void PcmlLoop::SetPoseOverride(const Pcmf::Pose& InPose) noexcept
    {
        if (Data == nullptr)
        {
            return;
        }
        Data->OverridePose = InPose;
        Data->OverridePose.JointCount = std::min(InPose.JointCount, Coupling::MaxPoseJoints);
        Data->OverridePoseValid = 1U;
    }

    bool PcmlLoop::HasPoseOverride() const noexcept
    {
        return (Data != nullptr) && (Data->OverridePoseValid != 0U);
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

    std::uint32_t PcmlLoop::GetPrimitiveCount() const noexcept
    {
        return (Data != nullptr) ? static_cast<std::uint32_t>(Data->Primitives.size()) : 0U;
    }

    const Pcmf::FieldPrimitiveInfo& PcmlLoop::GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept
    {
        static const Pcmf::FieldPrimitiveInfo empty{};
        return ((Data != nullptr) && (InPrimitiveId < Data->Primitives.size())) ? Data->Primitives[InPrimitiveId]
                                                                                : empty;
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

    const Drive::Bank& PcmlLoop::GetDriveBank() const noexcept
    {
        static const Drive::Bank emptyBank{};
        return (Data != nullptr) ? Data->Bank : emptyBank;
    }

    const Config::AnalysisSettings& PcmlLoop::GetAnalysisSettings() const noexcept
    {
        static const Config::AnalysisSettings defaults{};
        return (Data != nullptr) ? Data->Analysis : defaults;
    }

    const Drive::Directive& PcmlLoop::GetDriveDirective() const noexcept
    {
        static const Drive::Directive emptyDirective{};
        return (Data != nullptr) ? Data->Directive : emptyDirective;
    }

    const Drive::PlantSet& PcmlLoop::GetDrivePlants() const noexcept
    {
        static const Drive::PlantSet emptyPlants{};
        return (Data != nullptr) ? Data->DrivePlants : emptyPlants;
    }

    const Drive::StepResult& PcmlLoop::GetDrive() const noexcept
    {
        static const Drive::StepResult emptyDrive{};
        return (Data != nullptr) ? Data->Drive : emptyDrive;
    }

    const std::vector<std::string>& PcmlLoop::GetDriveMediaNames() const noexcept
    {
        static const std::vector<std::string> emptyNames{};
        return (Data != nullptr) ? Data->MediaNames : emptyNames;
    }

    std::int32_t PcmlLoop::GetGroundMedium() const noexcept
    {
        return (Data != nullptr) ? static_cast<std::int32_t>(Data->ActiveMedia) : 0;
    }

    float PcmlLoop::GetGroundMuStatic() const noexcept
    {
        return (Data != nullptr) ? static_cast<float>(Data->MuStatic) : 0.0F;
    }

    void PcmlLoop::SetGroundMedium(std::int32_t InMedium) noexcept
    {
        if (Data == nullptr)
        {
            return;
        }
        const std::uint32_t previous{Data->ActiveMedia};
        ApplyGroundMedium(*Data, (InMedium < 0) ? 0U : static_cast<std::uint32_t>(InMedium));
        Data->Config.GroundMedium = static_cast<std::int32_t>(Data->ActiveMedia);
        if ((Data->Config.KernelOnly == 0U) || (Data->ActiveMedia == previous))
        {
            return;
        }
        // A live friction change alters the contact program mid-cycle. Re-seed the entry and
        // reopen the plants so switching back does not leave the body on the previous medium's
        // velocity and slip. The body position is kept; only the motion and contact state reset.
        const Physics::CanonicalState savedState{Data->Character.State};
        Data->Character = Host::Backend::DemoHostCharacter{};
        Data->Character.State = savedState;
        Physics::LoadFromCanonical(Data->Character.State, Data->Character.Working);
        Data->Character.StepIndex = 0U;
        Data->StepInput = Host::Backend::DemoStepInput{};
        Data->StepInput.World = Data->Terrain.World;
        Data->DrivePlants = Drive::MakePlantSet(2U);
        Data->DriveWorking = Physics::FixedWorkingState{};
        Data->DriveMemory = Drive::DriveMemory{};
        Data->Drive = Drive::StepResult{};
        Data->Feet.Reset();
        for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
        {
            Data->KernelLoads[limb] = Contacts::PlantLoad{};
            if (limb < Coupling::MaxMotionLimbs)
            {
                Data->KernelFeet[limb] = PcmlLoop::State::KernelFoot{};
                Data->FootSlip[limb] = 0.0F;
                Data->KernelSlip[limb].Reset();
            }
            Data->ActiveClipStanceValid[limb] = 0U;
            Data->ActiveClipStanceStartS[limb] = 0.0F;
            Data->PureStanceArmed[limb] = 0U;
            Data->PureStanceSupport[limb] = 0U;
        }
        Data->FootLoadsMeasured = 0U;
        SeedEntryVelocity(*Data);
    }

    std::uint32_t PcmlLoop::GetLadderStateId() const noexcept
    {
        return (Data != nullptr) ? Data->LadderStateId : 0U;
    }

    float PcmlLoop::GetStopSpeedMps() const noexcept
    {
        return (Data != nullptr) ? Data->StopSpeedMps : 0.0F;
    }

    float PcmlLoop::GetSlipLimitMeters() const noexcept
    {
        return (Data != nullptr) ? Data->SlipLimitMeters : 0.0F;
    }

    const std::vector<std::string>& PcmlLoop::GetDriveWarnings() const noexcept
    {
        static const std::vector<std::string> emptyWarnings{};
        return (Data != nullptr) ? Data->DriveWarnings : emptyWarnings;
    }

    float PcmlLoop::GetKernelNormalForce(int InLimb) const noexcept
    {
        if ((Data == nullptr) || (InLimb < 0) || (InLimb >= static_cast<int>(Drive::MaxLimbs)))
        {
            return 0.0F;
        }
        return static_cast<float>(Data->KernelLoads[static_cast<std::size_t>(InLimb)].NormalSumNewtons);
    }

    float PcmlLoop::GetKernelTotalForce() const noexcept
    {
        return (Data != nullptr) ? Data->KernelTotalForce : 0.0F;
    }

    float PcmlLoop::GetSupportDuty() const noexcept
    {
        return (Data != nullptr) ? Data->SupportDuty : 0.0F;
    }

    double PcmlLoop::GetSupportForce() const noexcept
    {
        return (Data != nullptr) ? Data->Drive.SupportForceNewtons : 0.0;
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

    PcmlFootContact PcmlLoop::GetFootContact(int InLimb) const noexcept
    {
        PcmlFootContact result{};
        if ((Data == nullptr) || (InLimb < 0) || (InLimb >= static_cast<int>(Pcmf::MaxSkeletonLimbs)))
        {
            return result;
        }
        const FootPlantSample& sample{Data->Feet.GetSample(static_cast<std::uint32_t>(InLimb))};
        result.Loaded = sample.Loaded;
        result.HasGround = sample.HasGround;
        result.Planted = sample.Planted;
        result.Following = sample.Following;
        result.Contact = sample.Contact;
        result.Clamped = sample.Clamped;
        result.Released = sample.Released;
        result.Point = sample.Point;
        result.Sole = sample.Sole;
        result.Normal = sample.Normal;
        result.Anchor = sample.Anchor;
        result.Gap = sample.Gap;
        result.ToeGap = sample.ToeGap;
        result.HeelGap = sample.HeelGap;
        result.ToeContact = sample.ToeContact;
        result.HeelContact = sample.HeelContact;
        result.Lift = sample.Lift;
        result.Tilt = sample.Tilt;
        result.Slope = sample.Slope;
        result.Rise = sample.Rise;
        result.KneeBend = sample.KneeBend;
        return result;
    }

    void PcmlLoop::SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept
    {
        if (Data == nullptr)
        {
            return;
        }
        if (Data->Config.KernelOnly != 0U)
        {
            // A kernel-only loop always plays one primitive; a blended field has no body.
            if ((InPrimitiveId < 0) || (InPrimitiveId >= static_cast<std::int32_t>(Data->Primitives.size())))
            {
                return;
            }
        }
        else if (InPrimitiveId >= static_cast<std::int32_t>(Data->Primitives.size()))
        {
            return;
        }
        Data->Config.ForcedPrimitiveId = InPrimitiveId;
        // The clip phase restarts at the selection tick: every primitive, loop or one-shot,
        // plays from its first frame when it is selected instead of inheriting the layer clock.
        Data->PrimitiveStartTick = Data->Tick;
        Data->PrimitiveHoldTick = 0U;
        if (Data->Config.KernelOnly == 0U)
        {
            Data->Backend.SetForcedPrimitive(InPrimitiveId);
        }
        // The row set and the pose follow the primitive, so restart the plants and enter the new
        // loop at its own authored speed instead of carrying the previous loop's velocity.
        const std::uint32_t limbCount{
            std::max<std::uint32_t>(1U, std::min<std::uint32_t>(Data->Skeleton.LimbCount, Drive::MaxLimbs))};
        Data->DrivePlants = Drive::MakePlantSet(limbCount);
        Data->DriveMemory = Drive::DriveMemory{};
        Data->Directive = Drive::Directive{};
        Data->Feet.Reset();
        for (std::uint32_t limb{0U}; limb < Drive::MaxLimbs; ++limb)
        {
            Data->KernelLoads[limb] = Contacts::PlantLoad{};
            Data->ScheduledSwingTicks[limb] = 0U;
            Data->WindowedReleaseTick[limb] = 0U;
            Data->ActiveClipStanceValid[limb] = 0U;
            Data->ActiveClipStanceStartS[limb] = 0.0F;
            Data->PureStanceArmed[limb] = 0U;
            Data->PureStanceSupport[limb] = 0U;
            if (limb < Coupling::MaxMotionLimbs)
            {
                Data->KernelFeet[limb] = PcmlLoop::State::KernelFoot{};
                Data->FootSlip[limb] = 0.0F;
                Data->KernelSlip[limb].Reset();
            }
        }
        Data->FootLoadsMeasured = 0U;
        SeedEntryVelocity(*Data);
    }

    const PcmlInput& PcmlLoop::GetInput() const noexcept
    {
        static const PcmlInput empty{};
        return (Data != nullptr) ? Data->Input : empty;
    }

    std::int32_t PcmlLoop::GetForcedPrimitive() const noexcept
    {
        return (Data != nullptr) ? Data->Config.ForcedPrimitiveId : -1;
    }

    std::uint64_t PcmlLoop::GetPrimitiveStartTick() const noexcept
    {
        return (Data != nullptr) ? Data->PrimitiveStartTick : 0U;
    }

    std::uint64_t PcmlLoop::GetPrimitiveHoldTick() const noexcept
    {
        return (Data != nullptr) ? Data->PrimitiveHoldTick : 0U;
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
        if ((Data == nullptr) || (InTerrain > 3U))
        {
            return;
        }
        Data->Config.Terrain = InTerrain;
        if (Data->Config.UseKernelBody != 0U)
        {
            if (InTerrain == static_cast<std::uint8_t>(Showcase::TerrainPreset::Course))
            {
                Showcase::BuildTerrainWorld(Showcase::TerrainPreset::Course, Data->Terrain);
            }
            else
            {
                Showcase::BuildInfiniteTrail(
                    static_cast<Showcase::TerrainPreset>(InTerrain), Data->BodyPosition.X, Data->Infinite);
                Data->Terrain = Data->Infinite.World;
            }
            ConfigureKernelProbes(*Data);
            (void)Data->Feet.Initialize(Data->Skeleton, MakeFootPlantConfig(Data->Config));
            ResetKernelBody(*Data);
        }
        Reset();
    }

    void PcmlLoop::SetInfiniteWindow(float InBodyY) noexcept
    {
        if ((Data == nullptr) || (Data->Config.Terrain == 1U) || (Data->Config.UseKernelBody == 0U))
        {
            return;
        }
        if (Showcase::AdvanceInfiniteTrail(InBodyY, Data->Infinite))
        {
            Data->Terrain = Data->Infinite.World;
        }
    }

    std::int64_t PcmlLoop::GetInfiniteStart() const noexcept
    {
        return (Data != nullptr) ? Data->Infinite.StartStep : 0;
    }
}  // namespace Cbl::Demo::PcmfLab
