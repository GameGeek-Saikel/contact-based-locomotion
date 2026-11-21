// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file Pcml.h
 * @brief Minimal physics-coupled motion loop (PCML) for the pure animation preview.
 *
 * The loop owns the reference body state, the motion query, the coupling scheduler, and
 * one PCMF backend. It is a host-side composition, not another architecture layer: the
 * kernel is replaced by a reference body integrator so the preview is animation-only.
 * The PCMF never writes the reference body state.
 *
 * Frame convention (kernel frame): X/Y are horizontal and Z is up. The body faces +Y at
 * yaw 0; +X is the body's right. The demo renderer converts to its Y-up frame at the
 * drawing boundary only.
 *
 * Tick order for tick N:
 * 1. scheduler.BeginTick(N) resolves the tick kind and the applied plan.
 * 2. The host integrates the reference body for tick N exactly once.
 * 3. The host builds and validates the motion query.
 * 4. scheduler.Predict(query) serves the predicted contact channels.
 * 5. backend.Evaluate(query, pose, report) evaluates the PCMF pose.
 * 6. scheduler.Reconcile(query, report) returns the bounded correction ledger.
 * 7. A replan tick with a plan draft commits it for N + 1; otherwise the lease carries.
 * 8. The host applies the bounded pose correction to the pose root and evaluates FK.
 *
 * The body is advanced only by the host in step 2. Steps 4-8 are read-only with respect
 * to the reference body. A failed initialization or evaluation leaves the loop in an
 * unhealthy state that the visual host and tests can query.
 */

#pragma once

#include <Cbl/Animation/Pcmf/Pcmf.h>
#include <Cbl/Coupling/MotionScheduler.h>

#include <cstdint>

namespace Cbl::Demo::PcmfLab
{
    namespace Coupling = Cbl::Kernel::Coupling;

    /**
     * @brief Per-clip force tuning resolved from MotionForceConfig.toml.
     *
     * The values are host inputs. The simplified Pcml kernel body maps them as:
     * `force_n` -> body impulse cap, `windup_s` -> drive ramp, `follow_through_s` ->
     * coast hold, `direction_deg` -> drive direction (mean of both legs),
     * `brake_coefficient` -> deceleration scale. `slip_limit_m` is used by the demo
     * as the slip warning/display threshold; the generic host body has no per-clip
     * kernel slip limit.
     */
    struct PcmlForceTuning
    {
        std::uint8_t Active{0U};

        float ForceNewtons[2]{-1.0F, -1.0F};

        float WindupSeconds[2]{-1.0F, -1.0F};

        float FollowThroughSeconds[2]{0.0F, 0.0F};

        float DirectionDegrees[2]{0.0F, 0.0F};

        float BrakeCoefficient[2]{-1.0F, -1.0F};

        float SlipLimitMeters[2]{-1.0F, -1.0F};
    };

    /** Host configuration for the preview loop. Values are fixed after Initialize. */
    struct PcmlConfig
    {
        /** Fixed tick duration in seconds. Must be finite and positive. */
        float FixedDeltaSeconds{1.0F / 60.0F};

        /** Walk speed in m/s. */
        float WalkSpeed{1.4F};

        /** Run speed in m/s. */
        float RunSpeed{4.6F};

        /** Speed-up rate in m/s^2 when a wish is active. */
        float Acceleration{8.0F};

        /** Slow-down rate in m/s^2 when the wish is released or reversed. */
        float Deceleration{12.0F};

        /** Body yaw rate in rad/s for the turn input. */
        float TurnRateRadians{2.5F};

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

        /** Reference body mass in grams, used for expected contact loads. */
        std::uint32_t MassGrams{80000U};

        /** Power budget hint carried by the query, 1/1024 W. */
        std::int32_t PowerBudget{4096};

        /** Brake authority hint carried by the query, 1/65536 kg m/s. */
        std::int32_t BrakeAuthority{262144};

        /** When set, evaluate the held-pose null backend instead of the PCMF. */
        std::uint8_t UseNullBackend{0U};

        /** When set, the kernel host backend owns displacement and contacts. */
        std::uint8_t UseKernelBody{0U};

        /** Auto-drive the selected primitive/preset for the showcase layers. */
        std::uint8_t AutoDrive{0U};

        /** Auto-drive preset when no primitive is forced: 0 forward, 1 speed blend, 2 direction sweep, 3 turn. */
        std::uint8_t AutoDrivePreset{1U};

        /** Terrain preset: 0 infinite flat, 1 course, 2 infinite slope, 3 infinite stairs. */
        std::uint8_t Terrain{0U};

        std::uint8_t Reserved0{0U};

        /** -1 = blended PCMF field; otherwise a reference primitive id. */
        std::int32_t ForcedPrimitiveId{-1};

        std::uint32_t Reserved2{0U};
    };

    /**
     * Host input snapshot.
     *
     * W/S drive MoveForward, A/D drive MoveRight (strafe), and arrow keys drive Turn.
     * Shift selects the run speed; either Run or Sprint is enough.
     */
    struct PcmlInput
    {
        /** Forward/right wish in [-1, 1]; forward is the body-frame +Y. */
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

        /** Explicit target speed in m/s; negative selects the walk/run tier. */
        float TargetSpeed{-1.0F};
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
         *        and the reset body state.
         *
         * @return false when the configuration is invalid or a subsystem fails to
         *         initialize.
         */
        [[nodiscard]] bool Initialize(const PcmlConfig& InConfig = PcmlConfig{}) noexcept;

        /** Initialize with a host-built skeleton/field (for the UAL-sampled PCMF field). */
        [[nodiscard]] bool Initialize(const PcmlConfig& InConfig,
                                      const Pcmf::Skeleton& InSkeleton,
                                      Pcmf::Field&& InField) noexcept;

        /** Clear the body, ticks, scheduler, backend, and diagnostics; keep the config. */
        void Reset() noexcept;

        /** Replace the host input snapshot used by the next tick. */
        void SetInput(const PcmlInput& InInput) noexcept;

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

        /** @return The body yaw in radians; +Y is zero and positive turns left. */
        [[nodiscard]] float GetBodyYaw() const noexcept;

        /** @return The body height above the z = 0 support plane, metres. */
        [[nodiscard]] float GetBodyHeight() const noexcept;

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

        /** @return The FK result of the visible pose, including the correction. */
        [[nodiscard]] const Pcmf::WorldPose& GetWorldPose() const noexcept;

        /** @return The last-tick PCMF diagnostics; empty when the null backend is active. */
        [[nodiscard]] const Pcmf::PcmfObservability& GetObservability() const noexcept;

        /** @return The PCMF backend (initialized even when the null backend is selected). */
        [[nodiscard]] const Pcmf::PcmfBackend& GetBackend() const noexcept;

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

        /** @return True when the kernel host backend owns this loop's body. */
        [[nodiscard]] bool HasKernel() const noexcept;

        /** @return Per-limb normal force from the kernel contact budget, newtons. */
        [[nodiscard]] float GetKernelNormalForce(int InLimb) const noexcept;

        /** @return Total normal contact force in the last kernel step, newtons. */
        [[nodiscard]] float GetKernelTotalForce() const noexcept;

        /** @return Horizontal kernel displacement from the reset position, metres. */
        [[nodiscard]] float GetKernelDisplacement() const noexcept;

        /** @return Absolute foot slip from the PCMF anchor, metres. */
        [[nodiscard]] float GetFootSlip(int InLimb) const noexcept;

        /** @brief Force one reference field primitive, or -1 to restore blending. */
        void SetForcedPrimitive(std::int32_t InPrimitiveId) noexcept;

        /** @brief Apply the force tuning for the active animation (or clear it with Active=0). */
        void SetForceTuning(const PcmlForceTuning& InTuning) noexcept;

        /** @return The tuning currently used by the kernel body. */
        [[nodiscard]] const PcmlForceTuning& GetForceTuning() const noexcept;

        /** @return The effective input for the last completed tick (including auto-drive). */
        [[nodiscard]] const PcmlInput& GetInput() const noexcept;

        /** @return The forced primitive id, or -1 when the field is blended. */
        [[nodiscard]] std::int32_t GetForcedPrimitive() const noexcept;

        /** @brief Select the blended-field auto-drive preset used when no primitive is forced. */
        void SetAutoDrivePreset(std::uint8_t InPreset) noexcept;

        /** @return The blended-field auto-drive preset. */
        [[nodiscard]] std::uint8_t GetAutoDrivePreset() const noexcept;

        /** @brief Switch the showcase terrain preset and reset the host body/loop. */
        void SetTerrain(std::uint8_t InTerrain) noexcept;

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
