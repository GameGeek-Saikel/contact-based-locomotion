# Testing

Test entry points, CTest targets, probes, coverage, and gates for CBL.

## Commands

Run the full CTest suite against the existing dev build:

```cmd
Build\cbl.bat -Task test
```

Configure, build, and test in one step:

```cmd
Build\cbl.bat -Task all
```

Use `-Preset debug` or `-Preset release` to select another preset. Build output is under `Build/out/<preset>`. CTest writes the last run to `Build/out/<preset>/Testing/Temporary/LastTest.log`.

## CTest target granularity

The default build registers 68 CTest entries. The nine GoogleTest binaries contain 656 cases in total. CTest registers one entry per test target; a GoogleTest target runs all its cases in one process, and assertions and failure messages stay in that process. This keeps the CTest list readable and makes each entry a stable gate.

To isolate a suite or case, pass `--gtest_filter` to the generated test executable under `Build/out/<preset>/Test/`. To register each case as its own CTest entry, set `CBL_GTEST_PER_CASE=ON` in the CMake cache before configuring. The default is one entry per target.

## Labels

CTest labels group targets for filtering and reporting:

| Label | Targets |
|---|---|
| `kernel` | `CBLKernelTests`, `KernelConstraints`, `SourcePatterns`, `GtestSuites`, `GoldenVectorFixedPoint` |
| `framework` | `CBLFrameworkTests` |
| `acceptance` | `CBLAcceptanceTests` |
| `animation` | `CBLAnimationTests` and the animation and fused Demo probes |
| `demo` | Demo probes and `CBLDemoLabTuningTests` |
| `contact` | Fused contact and terrain probes |
| `physics` | `CBLPhysicsLabTests` |
| `bench` | `CBLAnimationBench`, `CBLKernelBenchContact`, `CBLKernelBenchHost` |
| `constraints` | `KernelConstraints`, `SourcePatterns`, `GtestSuites`, `GoldenVectorFixedPoint` |
| `capi` | `CBLCAbiCSmoke` |

A target can carry more than one label. Bench entries are registered only when `CBL_BUILD_BENCH=ON`; the dev preset leaves it off.

## Kernel and framework targets

| Target | Coverage |
|---|---|
| `CBLKernelTests` | Canonical state, quantization and fixed point, tick schedule, contact budget and solve, support frames, impulse, coupling, LDF, ECS, morphology, host scenarios, and ground follow. `HostBackend.GroundFollow*` covers slope tracking, stair climbing, steep-slope blocking, ledge fall, and the disable A/B. `HostBackend.SupportImpulse*` covers normal and tangent decomposition on slopes. `HostBackend.GroundFollowBlocksRampFromBelow` rejects entry from under a ramp. |
| `CBLAcceptanceTests` | M0 exit criteria, searcher attacks, bunny hop, robustness, and specification acceptance. |
| `CBLFrameworkTests` | Framework sanity and kernel dependency rules. |
| `CBLAnimationTests` | Animation database, search, transitions, foot lock, ground rebase, runtime, and the animation bridge. |
| `CBLPhysicsLabTests` | Physics Lab determinism, replay, strafing, stairs support, and slope mesh query. |
| `CBLDemoLabTuningTests` | Per-leg tuning defaults, clip-count stability after reset, accessor bounds, and connectivity filters. Does not load assets or open a window. |

## Manifest and constraint entries

| Entry | Coverage |
|---|---|
| `KernelConstraints` | Link-closure whitelist, forbidden exception and RTTI constructs, forbidden math and time sources, file headers, and header guards. |
| `SourcePatterns` | Source pattern scan for `[[nodiscard]] void`, dead constants, and related rules. |
| `GtestSuites` | Reads `--gtest_list_tests` from the kernel and acceptance binaries and fails if a required suite disappears. |
| `GoldenVectorFixedPoint` | Fixed-point golden vectors in `GoldenVector/FixedPoint.*`: bit-identical results across platforms. |
| `CBLCAbiCSmoke` | Compiles and links a pure C translation unit against `CblAbi.h`. |

## Animation subset probes

All animation probes drive the real `TickLab()` path. CTest runs them through the internal `CBLDemo --mode internal-reference-animation` alias; layer 3 itself is `--mode animation`.

| Probe | CTest entry | Gate |
|---|---|---|
| `--headless --frames 10` | `CBLAnimationLabHeadlessSmoke` | UAL1 and UAL2 load, the Motion Matching database is ready, a search runs, and the character moves. |
| `--headless --frames 60 --scene full` | `CBLAnimationLabHeadlessFullScene` | Full scene load and per-foot support trace. |
| `--headless --frames 60 --scene course` | `CBLAnimationLabHeadlessCourse` | Course terrain load and tick advance. |
| `--terrain-probe --scene course` | `CBLAnimationLabTerrainProbe` | Wall, low steps, stairs, slopes, platform, beam, low-side slope entry, and a triangle-only wall. |
| `--prediction-probe --scene course` | `CBLAnimationLabPredictionProbe` | 1.2 s forward visibility, wall truncation, wall slide, 0.45 m step blocking, and Idle after a head-on block. |
| `--monkey --seed 1 --no-diagonal` | `CBLAnimationLabMonkey` | Idle, four cardinal Walk clips, turns, and displacement. |
| `--monkey --seed 1 --rm` | `CBLAnimationLabMonkeyRootMotion` | Root-motion consumption. |
| `--model <UAL1.glb> --monkey --seed 1 --no-diagonal` | `CBLAnimationLabMonkeyCustomModel` | `--model` still loads the default UAL2 supplement. |
| `--steady` | `CBLAnimationLabSteady` | 10 s of walking plus 3 s of stopping. |
| `--steady --rm` | `CBLAnimationLabSteadyRootMotion` | The same steady gate with root-motion assets. |
| `--stop-probe` | `CBLAnimationLabStopProbe` | Playback rate falls with speed, Idle starts below 0.20 m/s, and joints do not jump. |
| `--start-probe` | `CBLAnimationLabStartProbe` | Walk selection tick, pre-selection displacement, and planted-foot speed. |
| `--transition-probe` | `CBLAnimationLabTransitionProbe` | Ankle speed and joint step during transitions stay within the steady-state budget. |
| `--sprint-probe` | `CBLAnimationLabSprintProbe` | Walk to Run, 8-way continuous run, turn while running, Shift release, and full stop. |
| `--sprint-probe --rm` | `CBLAnimationLabSprintProbeRootMotion` | Root-motion assets with input-integrated Jog. |
| `--turn-probe` | `CBLAnimationLabTurnProbe` | Standing turn tiers, full authored turns, upper-body residual, and foot drift. |
| `--turn-move-probe` | `CBLAnimationLabMovingTurnProbe` | Moving 180-degree camera turn: start ticks, yaw rate, response, body-velocity angle, and upper-body lead. |
| `--reverse-probe` | `CBLAnimationLabReverseProbe` | Camera reversal does not select `Walk_Bwd` unless S is held. |
| `--camera-spin-probe` | `CBLAnimationLabCameraSpinProbe` | Continuous 10 rad/s camera spin in continuous and freeze modes. |
| `--fore-aft-probe` | `CBLAnimationLabForeAftProbe` | W to S and W to A switch directly to Bwd or L without body rotation. |
| `--continuous-probe` | `CBLAnimationLabContinuousProbe` | 24 direction samples, 8-clip Walk blend coverage, and joint-step bounds. |
| `--native-8-probe` | `CBLAnimationLabNative8Probe` | All eight directions select their native Walk clip. |
| `--opposite-probe` | `CBLAnimationLabOppositeProbe` | Key pairs resolve to the last pressed direction and stay in Walk. |
| `--keyboard-8way-probe` | `CBLAnimationLabKeyboard8WayProbe` | W to WA to W to WD transitions do not restart the blend. |
| `--camera-follow-probe` | `CBLAnimationLabCameraFollowProbe` | Camera target smoothing over a 0.18 m step and a 1.2 m drop. |
| `--record-selftest` | `CBLAnimationLabRecordReplay` | Script input, CSV write, parse, and tick-accurate replay. |
| `--spin --no-diagonal` | `CBLAnimationLabSpin` | Leg geometry with the 4-cardinal baseline. |

## Fused displacement probes

Fused probes run against the default Demo, where the kernel owns displacement. CTest runs them through `CBLDemo`.

| Probe | CTest entry | Gate |
|---|---|---|
| `--contact-probe --scene full` | `CBLDemoContactProbe` | Zero propulsion without support, material-dependent acceleration, per-plant absolute foot-slip budget, and stopping distance. See [Foot slip metric](../Architecture/SlipMetric.md). |
| `--contact-probe --scene course` | `CBLDemoContactProbeCourse` | The same contact gates on stairs, slopes, and obstacles. |
| `--fused-terrain-probe --scene course` | `CBLDemoFusedTerrainProbe` | Slope height following, stair ascent and descent, platform step, 50-degree blocking, and per-foot terrain gates. |
| `--speed-slip-probe --scene flat` | `CBLDemoFusedSpeedSlipProbe` | Per-direction ankle drift budgets for Walk and Jog. |
| `--sprint-probe` | `CBLDemoFusedSprintProbe` | Contact-gated sprint speed, Jog side speed, 1x playback, and turn while sprinting. |
| `--continuous-probe` | `CBLDemoFusedContinuousProbe` | Continuous direction layer follows fast velocity turns without joint spikes. |
| `--direction-probe --scene flat` | `CBLDemoFusedDirectionProbe` | Per-direction displacement, per-plant absolute slip peak, joint step and acceleration, transitions, and playback alignment. |
| `--quick-stop-probe --scene flat` | `CBLDemoFusedQuickStopProbe` | Braking keeps the old direction until the character stops, then turns. |
| `--direction-prediction-probe --scene flat` | `CBLDemoDirectionPredictionProbe` | WASD changes predict straight; camera turns predict a bounded arc. |
| `--prediction-track-probe --scene flat` | `CBLDemoPredictionTrackProbe` | The predicted 0.2-1.2 s path matches the actual path after the camera stops. |
| `--input-buffer-probe --scene flat` | `CBLDemoInputBufferProbe` | Key-release noise, release grace, and direct A to D switching. |
| `--jitter-probe --scene flat` | `CBLDemoJitterProbe` | Fast A/D alternation produces no net displacement and does not drop Walk. |
| `--enter-probe --scene flat` | `CBLDemoFusedEnterProbe` | Enter windup does not move the body, and the handoff to Loop has no stall. |
| `--key-brake-probe --scene flat` | `CBLDemoFusedKeyBrakeProbe` | Movement keys alone brake and reverse within the stop window. |
| `--camera-turn-probe --scene flat` | `CBLDemoFusedCameraTurnProbe` | Holding a direction while turning the camera keeps speed and foot contact. |
| `--brake-foot-probe --scene flat` | `CBLDemoFusedBrakeFootProbe` | Braking and stopping do not amplify joint acceleration or teleport the pose. |
| `--side-drive-probe --scene flat` | `CBLDemoFusedSideDriveProbe` | Side-run acceleration lands on the drive leg's stance phase. |
| `--run-steer-probe --scene flat` | `CBLDemoFusedRunSteerProbe` | Run direction changes steer continuously and do not fall back to Idle or Walk. |
| `--hardcut-probe --scene flat` | `CBLDemoFusedHardCutProbe` | Every clip switch has an active transition. |
| `--start-probe --scene flat` | `CBLDemoFusedStartProbe` | Walk selection and planted-foot speed under kernel contact. |
| `--opposite-probe --scene flat` | `CBLDemoFusedOppositeProbe` | Key pairs and fast reversals stay in Walk without clip restarts. |
| `--stop-probe --scene flat` | `CBLDemoFusedStopProbe` | Idle timing and playback ramp under contact friction. |
| `--keyboard-8way-probe` | `CBLDemoFusedKeyboard8WayProbe` | Animation direction and velocity direction stay within 0.22 rad. |

## Coverage matrix

| Area | Covered behavior |
|---|---|
| Numeric | Quantization, error budgets, fixed-point path, golden vectors, static contact equilibrium with heterogeneous normals and four or more contacts. |
| State | Canonical state, relock, rollback, state hash. |
| Time | Physics rate, submission rate, and tick-rate matrix. |
| Contacts | Budget, support frame, impulse, slide, and peer coupling. |
| Authority | Arbitration rules and order independence. |
| Host | Probes, sweeps, snapshots, end-to-end constraints. |
| Animation interface | `AnimGaitState`, one-tick latch, foot-slip ratio, MotionReport bridge, 15-bit fraction direction raw values. |
| Coupling contract | `MotionQuery`, `MotionReport`, and `MotionLedger` layout and validation; report latch; root residual clamp and rotation; root-motion and distance-curve displacement sources; mode hysteresis; teleport and stale degradation; height request clamp; bit-identical reconciliation. |
| Input and intent | Kernel `MergeInputSnapshot` (dead zone, magnitude normalization, quantization in one pass), `MotionIntent`, host debounce, camera frame, and diagonal quantization. |
| Animation runtime | Motion Matching database, search, trajectory prediction, continuous direction blend, inertialization, foot lock, foot anchor, ground rebase, display grounding, root ledger, checkpoint replay, and 30/60 scheduling. |
| Fused displacement | Per-foot contact gating, material friction to traction budget, foot surface velocity, foot-lock residual, code-vs-animation travel ratio, and per-direction slip and knee jitter. Absolute anchor slip is the target contact gate (see [Foot slip metric](../Architecture/SlipMetric.md)); the reference probes are a comparison baseline. |
| Robustness | Corrupt snapshot headers, non-finite input, anisotropic scale tables, and foot-slip flag exclusivity. |
| Data | LDF validation and binary round trip; `.cblmm` database round trip. |

## Acceptance and evidence

Acceptance clauses are in [the CBL paper](../Paper/README.md). The numeric model is in [NumericModel.md](../Reference/NumericModel.md), grounding behavior in [grounding-and-slopes.md](../Research/grounding-and-slopes.md), and the animation scenario matrix in [animation-industry-bugs.md](../Research/animation-industry-bugs.md).

Evidence sources:

- `Build\cbl.bat -Task test` runs the full CTest suite with failure output.
- Fixed-point golden vectors and state hashes establish bit-level determinism.
- Demo diagnostics: `--trace-mm` (cost, evaluated frames, foot-lock phase, quality flags), `--trace-coupling` (contract reconciliation), `--trace-timing` (stage timings), `--trace-ground` (grounding readings), and `--trace-contact` (contact, traction, slip).

Physics Lab evidence and commands are in [PhysicsLab.md](PhysicsLab.md). Animation Lab controls, terrain, and probes are in [AnimationLab.md](AnimationLab.md).

## Gates

| Gate | Command |
|---|---|
| MSVC build and tests | `Build\cbl.bat -Task all` |
| clang-cl build and tests | `Build\cbl.bat -Task gate` |
| Formatting | `Build\cbl.bat -Task format` |
| Source patterns | `Build\cbl.bat -Task lint` |
| Tracked build artifacts | `Build\cbl.bat -Task artifacts` |

Build and gate details are in [BuildGates.md](../Reference/BuildGates.md).


## PCMF and PCML

| Suite | Contents |
|---|---|
| `CBLMotionCouplingTests` | Motion contract validation, plan slots and causality, prediction/fallback, refresh vs change, lease, debt/correction caps, contact holes, determinism |
| `CBLPcmfTests` | Field weights/patterns/phase, plan draft validity and causality, contact solve, force/root invariants, null-backend fallback, terrain queries |
| `CBLPcmlTests` | PCML loop: reference and kernel body modes, forced primitive, course terrain, plan/lease timing, bounded correction, determinism |
| `CBLPcmfFusedHeadlessSmoke` | `--mode fused --headless --frames 90 --terrain course`: kernel + PCMF Demo body |
| `CBLUalPhysicsHeadlessSmoke` | `--mode physics --headless --frames 90 --terrain stairs`: per-animation kernel showcase |
| `CBLUalPhysicsInfiniteSlope` | `--mode physics --headless --frames 120 --terrain slope --primitive 1` |
| `CBLUalPhysicsWalkBack` | `--mode physics --headless --frames 60 --terrain flat --primitive 2` |
| `CBLUalAnimationBlendPreset` | `--mode pcmf --headless --frames 180 --preset 1` |
| `CBLUalAnimationDirectionSweep` | `--mode pcmf --headless --frames 180 --terrain course --preset 2` |
| `CBLUalRetargetAlign` | `--mode pcmf --headless --frames 120 --align-limit 0.05`: skin/FK alignment gate |
| `CBLDemoLogSelfTest` | `--mode physics --headless --frames 60 --log-selftest`: validates `demo.log`, `input.log`, and `ticks.csv` |
| `CBLDemoForceConfig` | `--mode physics --headless --frames 30 --force-config Demo/Assets/Config/MotionForceConfig.toml`: loads the designer force table and reaches the active clip |
| `CBLDemoAnimationField` | `--mode animation --headless --frames 180 --terrain flat`: PCMF motion-field/pose-matching smoke |
| `CBLPcmfInfiniteStairs` | `--mode physics --headless --frames 120 --terrain stairs`: infinite stair stream |
| `CBLPcmfAnimationHeadlessSmoke` | `--mode pcmf --headless --frames 90 --terrain course`: PCMF-only showcase |
