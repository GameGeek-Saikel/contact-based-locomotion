// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcml.h
 * @brief Minimal physics-coupled motion loop (PCML) for the pure animation preview.
 *
 * The loop owns the host body state, the motion query, the coupling scheduler, one PCMF
 * backend, and the kernel drive state. It is a host-side composition, not another
 * architecture layer: the kernel drive step advances the fused and physics layers, while
 * the animation layer uses a host reference integrator so the preview is animation-only.
 * The PCMF never writes the body state.
 *
 * Frame convention (kernel L): X/Y are horizontal and Z is up. The body faces +X at
 * yaw 0; +Y is the body's right. The demo renderer draws in the same L frame; the avatar's
 * glTF mesh is the only Y-up data and is reflected at the model matrix.
 *
 * Tick order for tick N:
 * 1. scheduler.BeginTick(N) resolves the tick kind and the applied plan.
 * 2. The host resolves the intent and the body advances once: a kernel drive tick
 *    (contact path plus Drive::StepDrive) or the reference integrator.
 * 3. The host builds and validates the motion query.
 * 4. scheduler.Predict(query) serves the predicted contact channels.
 * 5. backend.Evaluate(query, pose, report) evaluates the PCMF pose.
 * 6. scheduler.Reconcile(query, report) returns the bounded correction ledger.
 * 7. A replan tick with a plan draft commits it for N + 1; otherwise the lease carries.
 * 8. The host applies the bounded pose correction to the pose root and evaluates FK.
 *
 * The body is advanced only by the host in step 2. Steps 4-8 are read-only with respect
 * to the body. A failed initialization or evaluation leaves the loop in an unhealthy
 * state that the visual host and tests can query.
 */

#pragma once

#include <Demo/App/PcmfLab/ClipContacts.h>

#include <Demo/App/PcmfLab/GroundContact.h>

#include <Demo/App/PcmfLab/ContactGrounding.h>

#include <Demo/App/PcmfLab/ContactForce.h>

#include <Demo/Kit/Config/DriveBankLoader.h>

#include <Cbl/Animation/Pcmf/Pcmf.h>
#include <Cbl/Animation/Pcmf/Field.h>
#include <Cbl/Core/Drive/Bank.h>
#include <Cbl/Core/Drive/Directive.h>
#include <Cbl/Core/Drive/Plant.h>
#include <Cbl/Core/Drive/Step.h>
#include <Cbl/Coupling/MotionScheduler.h>

#include <cstdint>
#include <string>
#include <vector>

namespace Cbl::Demo::PcmfLab
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /** Geometry and support behaviour of the ground the character stands on. */
    struct GroundModelConfig
    {
        /** Ground-follow probe window above the body, metres. */
        float ProbeUpM{0.35F};

        /** Ground-follow probe window below the body, metres. */
        float ProbeDownM{0.55F};

        /** Vertical tolerance for a landing during ground follow, metres. */
        float LandToleranceM{0.30F};

        /** Smallest discrete step the climb limit admits, metres; zero for continuous ground. */
        float MinClimbStepM{0.0F};

        /** Discrete tread pitch and rise, metres; zero disables tread snapping. */
        float TreadPitchM{0.0F};
        float TreadRiseM{0.0F};

        /** Ticks the body holds its last support height across a support gap. */
        std::uint32_t SupportHoldTicks{6U};

        /** One when the body height follows the stair macro grade with a feed-forward term. */
        std::uint8_t StairHeightFollow{0U};

        /** One when loaded limbs follow the phase-2 arbiter instead of the clip contact program. */
        std::uint8_t UseArbiterLoad{1U};

        /** One when phase 3 projects the authored drive row onto the support plane. */
        std::uint8_t ProjectDriveRow{0U};

        /** One when the body-centre column caps the support-weighted body height. */
        std::uint8_t UseBodyColumnHeight{1U};

        /** Time constant of the stance-height filter above the support plane, seconds. */
        float StanceHeightFilterSeconds{1.0F};

        /** Optional fixed reference plane through nosings. */
        std::uint8_t UseReferencePlane{0U};
        Pcmf::Vector3 ReferenceNormal{0.0F, 0.0F, 1.0F};
        float ReferenceOffset{0.0F};

        /** One when the host ground-follow height is rate-limited by the stair grade. */
        std::uint8_t LimitHostHeightRate{0U};

        /** One when peak power caps the climb speed on a graded surface. */
        std::uint8_t ApplyGradePowerLimit{0U};
    };

    /** Host configuration for the preview loop. Values are fixed after Initialize. */
    struct PcmlConfig
    {
        /** Fixed tick duration in seconds. Must be finite and positive. */
        float FixedDeltaSeconds{1.0F / 60.0F};

        /** Host reference integration only: walk speed in m/s for the animation layer. */
        float ReferenceWalkSpeed{1.4F};

        /** Host reference integration only: run speed in m/s for the animation layer. */
        float ReferenceRunSpeed{4.6F};

        /** Host reference integration only: speed-up rate in m/s^2. */
        float ReferenceAcceleration{8.0F};

        /** Host reference integration only: slow-down rate in m/s^2. */
        float ReferenceDeceleration{12.0F};

        /** Host reference integration only: body yaw rate in rad/s for the turn input. */
        float ReferenceTurnRateRadians{2.5F};

        /** Pelvis height above the z = 0 support plane, metres. */
        float BodyHeight{0.95F};

        /** Ankle height above the sole plane, metres; set from the host skeleton. */
        float FootHeight{0.08F};

        /** Hard cap for the visible pose-root correction, metres. */
        float MaxRootCorrection{0.12F};

        /** Replan cadence in ticks; other ticks are lease ticks. */
        std::uint32_t ReplanIntervalTicks{8U};

        /** Contact plan horizon in ticks. */
        std::uint32_t PlanHorizonTicks{48U};

        /** When set, evaluate the held-pose null backend instead of the PCMF. */
        std::uint8_t UseNullBackend{0U};

        /** When set, the kernel drive step owns displacement and contacts. */
        std::uint8_t UseKernelBody{0U};

        /**
         * When set, mirror the lateral axis of every baked drive row.
         *
         * The profile rows are authored in the Studio character frame (+Y right). A host that
         * retargets the clips through a lateral reflection sees the opposite lateral axis, so it
         * must mirror each row's lateral impulse into its own body frame. Forward and vertical
         * components are unchanged; contact windows and the curve are frame invariant.
         */
        std::uint8_t MirrorLateralDrive{0U};

        /**
         * When set, a foot anchor the leg cannot reach fades the pose lock instead of holding it.
         *
         * Enable for a retargeted rig whose clip reaches full stance-leg extension mid-stance; the
         * horizontal reach clamp would otherwise slide the planted boot. The reference skeleton
         * keeps the anchor and lets the clamp own the limb.
         */
        std::uint8_t ReleaseUnreachablePoseLock{0U};

        /**
         * When set with UseKernelBody, the tick runs the kernel body only.
         *
         * The PCMF solve, the coupling scheduler, the plan, the anchors, and the pose
         * correction are skipped. The host pose is the visible pose; the kernel owns the body.
         */
        std::uint8_t KernelOnly{0U};

        /** Auto-drive the selected primitive/preset for the showcase layers. */
        std::uint8_t AutoDrive{0U};

        /** Auto-drive preset when no primitive is forced: 0 forward run, 1 walk-jog blend, 2 direction sweep, 3 turn. */
        std::uint8_t AutoDrivePreset{1U};

        /** Scene preset: 0 infinite flat, 1 course, 2 infinite slope, 3 infinite stairs. Scene building only. */
        std::uint8_t ScenePreset{0U};

        /**
         * Ground geometry and support behaviour consumed by the physics path.
         *
         * A production host fills this from its collision/navmesh query. The demo fills it from
         * the scene preset; the physics stage never reads the scene preset.
         */
        GroundModelConfig Ground{};

        /** Foot probe sphere radius, metres; the probe bottom represents the mesh sole. */
        float FootProbeRadius{0.020F};

        /** Vertical mesh-sole offset below the bone sole plane, metres, per limb. */
        float FootSoleThickness[2]{0.0F, 0.0F};

        /**
         * Walk cap on the final target-ankle movement, m/s.
         *
         * The loop applies this cap to a walk and zeroes it (disabled) when the selected
         * primitive is a jog or another measured fast clip. A primitive switch re-applies the
         * choice, so a walk-to-jog switch does not keep the walk rate.
         */
        float MaxTargetSpeedMps{0.0F};

        /** Static body lowering on a slope, metres of drop per unit of slope tangent. */
        float SlopeCrouchMeters{0.12F};

        /** Clearance kept below the clip's measured foot lift when it limits a step, metres. */
        float StairStepMarginM{0.020F};

        /** Forward speed the stair bootstrap impulse tries to sustain, m/s. */
        float StairAssistTargetSpeed{0.70F};

        /** Fraction of the forward-speed deficit applied as a host impulse each tick. */
        float StairAssistGain{0.050F};

        std::uint8_t Reserved0{0U};

        /** -1 = blended PCMF field; otherwise a reference primitive id. */
        std::int32_t ForcedPrimitiveId{-1};

        /** Active ground medium index in the baked bank; the first medium is the default. */
        std::int32_t GroundMedium{0};

        std::uint32_t Reserved2{0U};

        /**
         * Directory that holds LocomotionProfile.toml, Binding.toml, and ProjectTuning.toml.
         * A null pointer selects the directory compiled into the demo assets define.
         */
        const char* DriveAssetsDirectory{nullptr};
    };

    /**
     * @brief Mirror every bank row's lateral impulse into a reflected host frame.
     *
     * The profile rows are authored in the Studio character frame (+Y right). A host that
     * retargets the clips through a lateral reflection sees the opposite lateral axis, so it
     * must negate the lateral lobe once at bank load. The forward lobe, the vertical lobe, and
     * the authored cumulative curve are unchanged; this is a frame conversion, not an edit of
     * the authored values.
     */
    void MirrorBankLateral(Kernel::Drive::Bank& InOutBank) noexcept;

    /**
     * Host input snapshot.
     *
     * W/S drive MoveForward, A/D drive MoveRight (strafe), and arrow keys drive Turn.
     * Shift selects the run tier; the run state plays the Jog family.
     */
    struct PcmlInput
    {
        /** Forward/right wish in [-1, 1]; forward is the body-frame +X at yaw zero. */
        float MoveForward{0.0F};

        float MoveRight{0.0F};

        /** Aim offset from the body yaw, radians; a hint for the query only. */
        float AimYaw{0.0F};

        /** Requested speed tier. */
        std::uint8_t Run{0U};

        /** Alias of Run; Shift sets either field. */
        std::uint8_t Sprint{0U};

        /** Yaw input in [-1, 1]; positive turns left (counter-clockwise around +Z). */
        float Turn{0.0F};

        /**
         * Intent magnitude on the state ladder in [0, 1]; negative derives it from the
         * movement input and the run tier. A scripted drive sets it directly.
         */
        float LadderMagnitude{-1.0F};
    };

    /**
     * @brief Minimal PCML loop: body -> query -> prediction -> PCMF -> correction -> plan.
     *
     * The object owns no window or GPU resource. It is deterministic: the same
     * initialization and input sequence produce the same body, pose, report, ledger, and
     * committed plan, and no wall clock is read.
     */
    class PcmlLoop
    {
    public:
        PcmlLoop() = default;
        ~PcmlLoop();

        PcmlLoop(const PcmlLoop&) = delete;
        PcmlLoop& operator=(const PcmlLoop&) = delete;
        PcmlLoop(PcmlLoop&&) = delete;
        PcmlLoop& operator=(PcmlLoop&&) = delete;

        /**
         * @brief Create the reference skeleton and assemble the scheduler, backend,
         *        assets, and the reset body state.
         *
         * @return false when the configuration, the drive assets, or a subsystem fails
         *         to initialize.
         */
        [[nodiscard]] bool Initialize(const PcmlConfig& InConfig = PcmlConfig{}) noexcept;

        /** Initialize with a host-built skeleton/field (for the UAL-sampled PCMF field). */
        [[nodiscard]] bool Initialize(const PcmlConfig& InConfig,
                                      const Pcmf::Skeleton& InSkeleton,
                                      Pcmf::Field&& InField,
                                      const std::vector<Pcmf::FieldPrimitiveInfo>& InPrimitives = {}) noexcept;

        /**
         * @brief Initialize a kernel-only loop with the host's primitive table.
         *
         * The loop owns the body, the drive bank, the clip contacts, and the pose FK. It does not
         * build a PCMF field or backend, and a tick never runs the coupling scheduler or solve.
         */
        [[nodiscard]] bool InitializeKernelOnly(const PcmlConfig& InConfig,
                                                const Pcmf::Skeleton& InSkeleton,
                                                const std::vector<Pcmf::FieldPrimitiveInfo>& InPrimitives) noexcept;

        /** Clear the body, ticks, scheduler, backend, drive state, and diagnostics; keep the config. */
        void Reset() noexcept;

        /** Replace the host input snapshot used by the next tick. */
        void SetInput(const PcmlInput& InInput) noexcept;

        /**
         * @brief Replace the clip contact windows the pure-physics layer opens its plants on.
         *
         * Detected by the host from the played clip, the way the Studio analysis detects them. With
         * a valid set the drive opens a plant on the landing frame and releases it on the lift-off
         * frame; without one the layer falls back to its stride/stance schedule.
         */
        void SetClipContacts(const ClipContactSet& InContacts) noexcept;

        /** Advance one fixed tick; a no-op after a failure. */
        void Tick() noexcept;

        /** @return Whether Initialize succeeded. */
        [[nodiscard]] bool IsInitialized() const noexcept;

        /** @return Whether the last initialization/evaluation/validation succeeded. */
        [[nodiscard]] bool IsHealthy() const noexcept;

        /** @return A stable, human-readable failure reason; empty while healthy. */
        [[nodiscard]] const char* GetLastError() const noexcept;

        /** @return The contract error of the last failed validation. */
        [[nodiscard]] Coupling::ContractError GetLastContractError() const noexcept;

        /** @return The configuration; defaults before initialization. */
        [[nodiscard]] const PcmlConfig& GetConfig() const noexcept;

        /** @return The next tick index to evaluate (the number of completed ticks). */
        [[nodiscard]] std::uint64_t GetTick() const noexcept;

        /** @return The canonical body root in the kernel frame; Z equals the body height. */
        [[nodiscard]] const Pcmf::Vector3& GetBodyPosition() const noexcept;

        /** @return The horizontal body velocity in the kernel frame, m/s. */
        [[nodiscard]] Pcmf::Vector3 GetBodyVelocity() const noexcept;

        /** @return The body yaw in radians; +X is zero and positive turns left. */
        [[nodiscard]] float GetBodyYaw() const noexcept;

        /** @return The body height above the z = 0 support plane, metres. */
        [[nodiscard]] float GetBodyHeight() const noexcept;

        /**
         * @return The calibrated pelvis height above the support plane, metres.
         *
         * Falls back to the configured body height before the grounding stage is initialized.
         */
        [[nodiscard]] float GetStandHeight() const noexcept;

        /** @return The horizontal body speed in m/s. */
        [[nodiscard]] float GetSpeed() const noexcept;

        /** @return The reference skeleton. */
        [[nodiscard]] const Pcmf::Skeleton& GetSkeleton() const noexcept;

        /** @return The query built for the last tick. */
        [[nodiscard]] const Coupling::MotionQuery& GetQuery() const noexcept;

        /** @return The report written by the backend for the last tick. */
        [[nodiscard]] const Coupling::MotionReport& GetReport() const noexcept;

        /** @return The correction/debt ledger of the last tick, after plan commit. */
        [[nodiscard]] const Coupling::MotionLedgerState& GetLedger() const noexcept;

        /** @return The predicted contact channels served for the last tick. */
        [[nodiscard]] const Coupling::PredictedReport& GetPrediction() const noexcept;

        /** @return The pose buffer with the bounded root correction already applied. */
        [[nodiscard]] const Coupling::MotionPoseBuffer& GetPose() const noexcept;

        /**
         * @brief Supply the visible pose directly; the host plays the clip itself.
         *
         * The pure-physics showcase plays one asset clip instead of the PCMF field, so the host
         * samples the clip and hands the pose here before each tick. The solve still produces the
         * query and report, but the visible pose is the host's.
         */
        void SetPoseOverride(const Pcmf::Pose& InPose) noexcept;

        /**
         * @brief Whether the host supplies the visible pose.
         *
         * A host-owned pose carries its own root motion, so the solve's root offset and display
         * residual are reported but never applied to it.
         */
        [[nodiscard]] bool HasPoseOverride() const noexcept;

        /** @return The FK result of the visible pose, including the correction. */
        [[nodiscard]] const Pcmf::WorldPose& GetWorldPose() const noexcept;

        /** @return The last-tick PCMF diagnostics; empty when the null backend is active. */
        [[nodiscard]] const Pcmf::PcmfObservability& GetObservability() const noexcept;

        /** @return The PCMF backend (initialized even when the null backend is selected). */
        [[nodiscard]] const Pcmf::PcmfBackend& GetBackend() const noexcept;

        /** @return The primitive identity table, filled from the field or the host. */
        [[nodiscard]] std::uint32_t GetPrimitiveCount() const noexcept;

        /** @return The primitive identity at one index; empty when out of range. */
        [[nodiscard]] const Pcmf::FieldPrimitiveInfo& GetPrimitiveInfo(std::uint32_t InPrimitiveId) const noexcept;

        /** Update one primitive identity after the host re-measured its clip. */
        void SetPrimitiveInfo(std::uint32_t InPrimitiveId, const Pcmf::FieldPrimitiveInfo& InInfo) noexcept;

        /** Re-seed the body velocity from the selected primitive's measured entry motion. */
        void ReseedEntryVelocity() noexcept;

        /** @return The tick kind resolved by the coupling layer for the last tick. */
        [[nodiscard]] Coupling::PlanTickKind GetTickKind() const noexcept;

        /** @return Limbs released by the plan commit performed on the last tick, or zero. */
        [[nodiscard]] std::uint32_t GetReleasedAnchorMask() const noexcept;

        /** @return The plan applied for the last tick; empty when none. */
        [[nodiscard]] const Coupling::ContactPlan& GetAppliedPlan() const noexcept;

        /** @return The current committed plan slot. */
        [[nodiscard]] const Coupling::ContactPlan& GetCommittedPlan() const noexcept;

        /** @return The visible root correction applied by the host, metres. */
        [[nodiscard]] Pcmf::Vector3 GetRootCorrection() const noexcept;

        /** @return Whether the plan draft produced on the last tick was committed. */
        [[nodiscard]] bool LastPlanCommitted() const noexcept;

        /** @return True when the kernel drive step owns this loop's body. */
        [[nodiscard]] bool HasKernel() const noexcept;

        /** @return The baked per-animation drive bank loaded from the authoring assets. */
        [[nodiscard]] const Kernel::Drive::Bank& GetDriveBank() const noexcept;

        /** @return The committed directive applied on the last kernel tick. */
        [[nodiscard]] const Kernel::Drive::Directive& GetDriveDirective() const noexcept;

        /** @return The persistent plants of the new drive step. */
        [[nodiscard]] const Kernel::Drive::PlantSet& GetDrivePlants() const noexcept;

        /** @return The last new-core drive result; empty for the reference body. */
        [[nodiscard]] const Kernel::Drive::StepResult& GetDrive() const noexcept;

        /** @return The authoring names of the baked media rows, in bank order. */
        [[nodiscard]] const std::vector<std::string>& GetDriveMediaNames() const noexcept;

        /** @return The active ground medium index. */
        [[nodiscard]] std::int32_t GetGroundMedium() const noexcept;

        /** @return The active ground static friction coefficient. */
        [[nodiscard]] float GetGroundMuStatic() const noexcept;

        /** @brief Select one baked ground medium; out-of-range indices are clamped. */
        void SetGroundMedium(std::int32_t InMedium) noexcept;

        /** @return The ladder state selected for the PCMF this tick, 1-based; 0 when none. */
        [[nodiscard]] std::uint32_t GetLadderStateId() const noexcept;

        /** @return The project rest-state handoff speed, m/s. */
        [[nodiscard]] float GetStopSpeedMps() const noexcept;

        /** @return The project anchor slip limit, m. */
        [[nodiscard]] float GetSlipLimitMeters() const noexcept;

        /** @return Human-readable warnings produced by the drive asset load. */
        [[nodiscard]] const std::vector<std::string>& GetDriveWarnings() const noexcept;

        /** @return The analysis settings loaded from the project tuning document. */
        [[nodiscard]] const Config::AnalysisSettings& GetAnalysisSettings() const noexcept;

        /** @return Per-limb normal force from the contact budget, newtons. */
        [[nodiscard]] float GetKernelNormalForce(int InLimb) const noexcept;

        /** @return Total normal contact force in the last kernel step, newtons. */
        [[nodiscard]] float GetKernelTotalForce() const noexcept;

        /** @return The loaded-stance fraction of the played clip, [0, 1]. */
        [[nodiscard]] float GetSupportDuty() const noexcept;

        /** @return One when the forced primitive's own contact program ran this tick. */
        [[nodiscard]] std::uint8_t GetPureContactProgram() const noexcept;

        /** @return The strength-limited support force of the last drive tick, N. */
        [[nodiscard]] double GetSupportForce() const noexcept;

        /** @return Horizontal kernel displacement from the reset position, metres. */
        [[nodiscard]] float GetKernelDisplacement() const noexcept;

        /**
         * @return Foot slip in metres: the PCMF anchor slip, or the host lowest-sole slip in
         *         kernel-only mode.
         */
        [[nodiscard]] float GetFootSlip(int InLimb) const noexcept;

        /** @return The bone-anchored ground probes and their plane grouping for the last tick. */
        [[nodiscard]] const GroundContactSample& GetGroundContact() const noexcept;

        /** @return The active reference world used by the ground probes. */
        [[nodiscard]] const Host::Geometry::ReferenceWorld& GetReferenceWorld() const noexcept;

        /** Evaluate the calibrated probes on a supplied world pose for display. */
        [[nodiscard]] bool EvaluateGroundProbes(
            const Pcmf::WorldPose& InWorld,
            GroundProbePose (&Out)[GroundProbeLimbCount][GroundProbeCount]) const noexcept;

        /** @return The phase-2 anchors, leg targets, and the body Z applied on the last tick. */
        [[nodiscard]] const ContactGroundingResult& GetContactGrounding() const noexcept;

        /** @return The phase-2 tuning, for a host that re-solves a leg at display time. */
        [[nodiscard]] const ContactGroundingConfig& GetGroundingConfig() const noexcept;

        /** @return The phase-3 impulse split, absorption, and friction result of the last tick. */
        [[nodiscard]] const ContactForceResult& GetContactForce() const noexcept;

        /** @return The measured swing-foot clearance of the played clip, metres. */
        [[nodiscard]] float GetAnimatedFootLiftM() const noexcept;

        /** @return The largest riser the played clip can clear, metres. */
        [[nodiscard]] float GetClimbLimitM() const noexcept;

        /**
         * @return The played clip's phase in cycles, [0, 1).
         *
         * The phase is the clip time base: it advances at the clip's natural rate. The host
         * samples the clip pose at this phase and the contact windows use the same phase.
         */
        [[nodiscard]] float GetClipPhase() const noexcept;

        /** @brief Force one reference field primitive, or -1 to restore blending. */
        void SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept;

        /** @return The effective input for the last completed tick (including auto-drive). */
        [[nodiscard]] const PcmlInput& GetInput() const noexcept;

        /** @return The forced primitive id, or -1 when the field is blended. */
        [[nodiscard]] std::int32_t GetForcedPrimitive() const noexcept;

        /**
         * @return The tick at which the forced primitive was selected.
         *
         * A clip's phase is measured from this tick, not from the layer start, so a primitive
         * selected mid-run plays from its first frame. Initialization and reset start at tick 0.
         */
        [[nodiscard]] std::uint64_t GetPrimitiveStartTick() const noexcept;

        /**
         * @return The tick at which a one-shot clip reached its end and the loop began holding
         *         the final pose; zero while the clip is still playing.
         *
         * On that tick the loop closes every plant, stops arming rows, and brings the body to
         * rest while keeping the canonical position. The pose stays on the clip's last frame.
         */
        [[nodiscard]] std::uint64_t GetPrimitiveHoldTick() const noexcept;

        /** @brief Select the blended-field auto-drive preset used when no primitive is forced. */
        void SetAutoDrivePreset(std::uint8_t InPreset) noexcept;

        /** @return The blended-field auto-drive preset. */
        [[nodiscard]] std::uint8_t GetAutoDrivePreset() const noexcept;

        /** @brief Switch the showcase scene preset and reset the host body/loop. */
        void SetScenePreset(std::uint8_t InScenePreset) noexcept;

        /** Replace the physics ground model; the scene preset is unchanged. */
        void SetGroundModel(const GroundModelConfig& InGround) noexcept;

        /**
         * @brief Stream the infinite terrain window around the body.
         *
         * Does nothing for the fixed course. Call once per tick (or frame) before the
         * next Tick; the world only changes when the body crosses a step boundary.
         */
        void SetInfiniteWindow(float InBodyY) noexcept;

        /** @return The first step index of the current infinite window. */
        [[nodiscard]] std::int64_t GetInfiniteStart() const noexcept;

        /** @brief Opaque implementation state; not part of the preview API. */
        struct State;

    private:
        State* Data{nullptr};
    };
}  // namespace Cbl::Demo::PcmfLab
