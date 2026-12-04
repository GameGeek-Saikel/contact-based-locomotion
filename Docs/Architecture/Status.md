# Status

This page records the current verification of the tree. It is not normative: the architecture pages define the model,
and the test targets below are the evidence. A row passes only with a named target and a recorded run.

## Current verification

| Area | Evidence | Result |
|---|---|---|
| CBL build | Build\cbl.bat -Task build | pass |
| Kernel, coupling, PCMF, drive | CBLKernelTests, CBLMotionCouplingTests, CBLPcmfTests, CBLDriveCoreTests | pass |
| Drive conformance G1-G15 | CBLConformanceTests | pass |
| Pure-physics foot contact | CBLPcmlTests: FootPlantingLandsOnSlopeAndTilts, KernelOnlySlopeFootContactIsMeasured, SlopeNormalLoadIsBelowTheFlatLoad | pass |
| Ground-strength support | CBLDriveCoreTests: StrengthSupportCancelsSlopeGravity, StrengthRiseTimeRampsTheSupportForce, StrengthPowerCapsTheSupportForce; CBLPcmlTests: ClipSupportDutyIsTheUnionOfTheContactWindows, WalkKeepsGroundSupportOnThirtyThreePercent (600-tick slope climb) | pass |
| Per-limb strength | LocomotionProfile `[character.<limb>]`; Studio character left/right groups; CBLPcmlTests 45 total | pass |
| Foot planting smoothness | CBLPcmlTests: FlatFootPlantingHasNoSingleTickSnap, JogOnSlopeDoesNotPenetrateTheTerrain | pass |
| Jog slope climb | CBLPcmlTests: JogOnSlopeDoesNotPenetrateTheTerrain (speed assertion) | pass |
| Downhill bound | CBLPcmlTests: BackwardDownhillSpeedStaysBounded | pass |
| Lateral eight-way terrain | CBLPcmlTests: InfiniteTrailsCoverLateralEightWayMovement | pass |
| Endless slope descent | CBLPcmlTests: InfiniteTrailStreamsBackwardDownhill, InfiniteSlopeKeepsTheBodyOnTheSurfaceDownhill, SlopeSwitchKeepsTheBodyOnTheSurfaceDownhill | pass |
| Pure animation slope / stairs | CTest: CBLAnimationLab* probes | pass |
| Demo | CTest: three known failures, one skipped | see [Known failures](../Testing/KnownFailures.md) |
| Studio | npm run typecheck, npm test, npm run build, npm run check:isolation, npx playwright test e2e/cbl-preview.spec.ts | pass |

The three known failures are CBLDemoFusedTerrainProbe, CBLDemoPredictionTrackProbe, and CBLDemoFusedRunSteerProbe.
CBLDemoFusedEnterProbe is skipped because the internal reference lab asset has no jog entry; the pure-physics
showcase loads UAL_Expanded and exposes the three Jog_Fwd_Enter clips.

## Reproduce

    Build\cbl.bat -Task build
    ctest --test-dir Build\out\dev --output-on-failure

    cd Tools
    npm run typecheck
    npm test
    npm run build
    npm run check:isolation
    npx playwright test e2e/cbl-preview.spec.ts

## Related documents

- [Testing](../Testing/README.md): commands, labels, targets, and gates.
- [Known failures](../Testing/KnownFailures.md): the current red probes.
- [Overview](Overview.md): the architecture the tests measure.
