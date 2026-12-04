// CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
// SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
// SPDX-License-Identifier: MIT

/**
 * @file CblDriveAbi.h
 * @brief C surface for the per-animation drive core: bank, directive, plant blob, and one step.
 *
 * The bank is passed as opaque baked bytes; the plant set, drive memory, and facing state are opaque
 * fixed-size blobs so a C host does not mirror their internal layout. The directive, loads, intent,
 * and result summary are explicit so a host can build and inspect them without C++.
 */

#pragma once

#include <stdint.h>

#include <Cbl/Abi/CblAbi.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /** Maximum limbs in one drive bank or step. */
#define CBL_DRIVE_MAX_LIMBS 8

    /** Maximum active animations in one directive. */
#define CBL_DRIVE_MAX_ACTIVE_ANIMS 4

    /** Maximum contact indices per part. */
#define CBL_DRIVE_MAX_CONTACT_INDICES 4

    /** Curve sample count: 16 intervals plus the endpoint. */
#define CBL_DRIVE_CURVE_SAMPLES 17

    /** Opaque plant-set blob size; at least the compiled PlantSet. */
#define CBL_DRIVE_PLANT_SET_BYTES 2048

    /** Opaque drive-memory blob size. */
#define CBL_DRIVE_MEMORY_BYTES 32

    /** Opaque facing-state blob size. */
#define CBL_DRIVE_FACING_BYTES 64

    /** Fixed working state, mirror of the kernel's 1/2^24 layer. */
    typedef struct CblFixedWorkingState
    {
        int64_t PositionX;
        int64_t PositionY;
        int64_t PositionZ;
        int64_t VelocityX;
        int64_t VelocityY;
        int64_t VelocityZ;
        int64_t PositionResidualX;
        int64_t PositionResidualY;
        int64_t PositionResidualZ;
        int64_t VelocityResidualX;
        int64_t VelocityResidualY;
        int64_t VelocityResidualZ;
    } CblFixedWorkingState;

    /** One committed drive directive. */
    typedef struct CblDriveDirective
    {
        uint64_t Tick;
        uint32_t PlanId;
        uint32_t PlanValidFrom;
        uint32_t PlanValidTo;
        uint16_t LeaseTicks;
        uint8_t ActiveCount;
        uint8_t LimbCount;
        uint8_t ContactValidMask;
        uint8_t ReleaseValidMask;
        uint16_t Flags;
        uint16_t Reserved0;
        uint32_t ActiveAnimId[CBL_DRIVE_MAX_ACTIVE_ANIMS];
        uint16_t ActiveWeightQ16[CBL_DRIVE_MAX_ACTIVE_ANIMS];
        uint16_t Reserved1;
        uint8_t ContactIndex[CBL_DRIVE_MAX_LIMBS];
        uint8_t Reserved2;
        uint32_t ReleaseTick[CBL_DRIVE_MAX_LIMBS];
        uint32_t Reserved3;
    } CblDriveDirective;

    /** One per-limb contact load. */
    typedef struct CblDriveLoad
    {
        double NormalSumNewtons;
        double MuStatic;
        double MuKinetic;
        uint8_t Loaded;
        uint8_t Sliding;
        uint8_t Reserved[6];
    } CblDriveLoad;

    /** One step intent and environment. */
    typedef struct CblDriveIntent
    {
        double DirectionX;
        double DirectionY;
        double FacingDirX;
        double FacingDirY;
        double Magnitude;
        double TurnRequest;
        double GroundNormalX;
        double GroundNormalY;
        double GroundNormalZ;
        double SupportDuty;
        double ExternalImpulseX;
        double ExternalImpulseY;
        double ExternalImpulseZ;
        double ExternalOffsetX;
        double ExternalOffsetY;
        double ExternalOffsetZ;
        uint32_t DeltaNumerator;
        uint32_t DeltaDenominator;
        uint64_t StepIndex;
        uint32_t Tick;
        uint8_t MovementHeld;
        uint8_t HasGroundNormal;
        uint8_t HasExternalImpulse;
        uint8_t ActiveMedia;
        uint8_t Reserved[4];
    } CblDriveIntent;

    /** One drive step input. */
    typedef struct CblDriveCoreInput
    {
        uint32_t StructSize;
        uint32_t Reserved0;
        CblCanonicalState State;
        CblFixedWorkingState Working;
        const void* Bank;
        uint32_t BankSize;
        uint32_t Reserved1;
        CblDriveDirective Directive;
        uint8_t Plants[CBL_DRIVE_PLANT_SET_BYTES];
        uint8_t Memory[CBL_DRIVE_MEMORY_BYTES];
        uint8_t Facing[CBL_DRIVE_FACING_BYTES];
        CblDriveLoad Loads[CBL_DRIVE_MAX_LIMBS];
        CblDriveIntent Intent;
    } CblDriveCoreInput;

    /** One per-limb result summary. */
    typedef struct CblDriveLimbSummary
    {
        uint32_t PlantId;
        uint8_t LimbChannel;
        uint8_t ContactIndex;
        uint8_t Enabled;
        uint8_t Flags;
        uint16_t LimbClock;
        uint16_t Reserved0;
        int32_t Remaining;
        int32_t Delivered;
        int32_t NormalLoadRaw;
        int32_t Traction;
        int32_t SupportForceRaw;
        int32_t Reserved2;
        double Lambda;
        uint16_t TransmissionQ16;
        uint16_t Reserved1;
    } CblDriveLimbSummary;

    /** The body work ledger. */
    typedef struct CblDriveLedger
    {
        int64_t ActuatorWorkIn;
        int64_t GravityWork;
        int64_t ContactWork;
        int64_t BrakeWork;
        int64_t FrictionDissipation;
        int64_t ContactImpactLoss;
        int64_t ForcedWork;
        int64_t DampingWork;
        int64_t RegenStored;
        int64_t RegenWorkIn;
        int64_t LiftWork;
        int64_t LiftActuatorBudget;
        uint32_t Flags;
        uint32_t Reserved;
    } CblDriveLedger;

    /** One plant close record. */
    typedef struct CblDriveClose
    {
        uint8_t Limb;
        uint8_t Reserved0;
        uint16_t Flags;
        uint32_t PlantId;
        int32_t ShortfallX;
        int32_t ShortfallY;
        int32_t ShortfallZ;
        uint16_t TransmissionQ16;
        uint16_t Reserved1;
    } CblDriveClose;

    /** One drive step result. */
    typedef struct CblDriveCoreResult
    {
        uint32_t StructSize;
        uint32_t Reserved0;
        CblCanonicalState State;
        CblFixedWorkingState Working;
        CblDriveDirective Applied;
        uint8_t Plants[CBL_DRIVE_PLANT_SET_BYTES];
        uint8_t Memory[CBL_DRIVE_MEMORY_BYTES];
        uint8_t Facing[CBL_DRIVE_FACING_BYTES];
        CblDriveClose Closes[CBL_DRIVE_MAX_LIMBS];
        uint32_t CloseCount;
        uint32_t PlantFlags;
        CblDriveLimbSummary Limbs[CBL_DRIVE_MAX_LIMBS];
        CblDriveLedger Ledger;
        double SupportForceNewtons;
        double SupportTargetNewtons;
        uint32_t Flags;
        uint32_t Reserved1;
    } CblDriveCoreResult;

    /** @return The byte size of the baked drive bank. */
    CBL_API uint32_t CBL_CALL cbl_drive_bank_bytes(void);

    /** @return `CblStatus_Ok` when the baked bank validates. */
    CBL_API CblStatus CBL_CALL cbl_drive_bank_validate(const void* bank, uint32_t size);

    /** @return The byte size of the opaque plant-set blob. */
    CBL_API uint32_t CBL_CALL cbl_drive_plant_set_bytes(void);

    /** @brief Initialize an opaque plant-set blob with @p limb_count channels. */
    CBL_API CblStatus CBL_CALL cbl_drive_plant_set_init(void* plants, uint32_t size, uint32_t limb_count);

    /** @brief Run one authoritative drive step through the C boundary. */
    CBL_API CblStatus CBL_CALL cbl_drive_step(const CblDriveCoreInput* input, CblDriveCoreResult* output);

#ifdef __cplusplus
}
#endif
