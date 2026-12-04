# Testing

This page lists the test commands, targets, labels, and drive conformance gates. A gate passes only with a named
fixture and a recorded run; [Status](../Architecture/Status.md) records the current verification.

Three demo probes are current known failures, and one probe is skipped; see [Known failures](KnownFailures.md).

## 1. Commands

| Task | Command |
|---|---|
| Build and run the suite | Build\cbl.bat -Task test |
| Configure, build, and test | Build\cbl.bat -Task all |
| Repeat with clang-cl | Build\cbl.bat -Task gate |
| Run CTest from the root | ctest --preset dev |
| Run one target | ctest --test-dir Build/out/dev -R CBLDriveTests --output-on-failure |
| Run one label | ctest --test-dir Build/out/dev -L conformance |
| Run one case | Build\out\dev\Test\CBLDriveTests.exe --gtest_filter=ResolveRows.* |

Preset debug and preset release select another build preset. Output goes to Build/out/PRESET, and CTest writes the
last run to Build/out/PRESET/Testing/Temporary/LastTest.log.

## 2. Granularity

CTest registers one entry per test target by default. A GoogleTest target runs all its cases in one process, so the
entry stays stable and a failure prints its assertion in that process's output. Each GoogleTest entry has a 900 s
timeout; a benchmark entry has 300 s or 600 s. Pass --gtest_filter to the binary to isolate a case; configure with
-DCBL_GTEST_PER_CASE=ON to register each case as its own entry.

## 3. Labels

| Label | Targets |
|---|---|
| kernel | CBLKernelTests, the constraint entries, CBLCAbiCSmoke |
| drive | CBLDriveTests |
| conformance | CBLConformanceTests |
| coupling | CBLMotionCouplingTests |
| pcmf | CBLPcmfTests and the PCMF headless entries |
| animation | CBLAnimationTests and the internal reference probes |
| acceptance | CBLAcceptanceTests |
| framework | CBLFrameworkTests |
| physics | CBLPhysicsLabTests and the physics entries |
| demo | CBLDemoLabTuningTests and the demo entries |
| capi | CBLCAbiCSmoke |
| bench | The benchmark entries |
| constraints | KernelConstraints, SourcePatterns, GtestSuites, GoldenVectorFixedPoint |

ctest --test-dir Build/out/dev --print-labels lists the labels in the configured build.

## 4. Targets

| Target | Label | Coverage |
|---|---|---|
| CBLKernelTests | kernel | Canonical state and fixed point, quantization, tick schedule, authority, contact budget and support, the cone, collision, the hash, and the C ABI |
| CBLDriveTests | drive | Bank load, directive validation, row resolution, plant lifecycle, signed curve shares, the transition brake, the body-level brake distribution, the energy ledger, and the full drive step |
| CBLConformanceTests | conformance | The G1-G15 gates below, each with a known-answer fixture |
| CBLMotionCouplingTests | coupling | Directive slot, prediction, correction, lease, debt, holes, and the pose/display ledgers |
| CBLPcmfTests | pcmf | Field, patterns, phase, planner, solve, report, and the proposed directive |
| CBLAnimationTests | animation | The internal reference runtime: database and search, trajectory, transitions, foot lock, ground rebase, root motion, and the bridge |
| CBLAcceptanceTests | acceptance | Bunny hop, searcher attacks, robustness, and the specification acceptance clauses |
| CBLFrameworkTests | framework | Framework sanity and the kernel dependency rule |
| CBLPhysicsLabTests | physics | Flat walk, reset and replay hashes, slope query, strafe, and stair support |
| CBLDemoLabTuningTests | demo | Host-side tuning defaults and reset, without assets or a window |

## 5. Static entries

| Entry | Check |
|---|---|
| KernelConstraints | Link closure, forbidden exceptions and RTTI, forbidden math and time sources, file headers, and header guards |
| SourcePatterns | NoDiscardVoid and DeadConstants; the source scan for G9 is a separate gate |
| GtestSuites | Reads --gtest_list_tests and fails if a required suite disappears |
| GoldenVectorFixedPoint | Fixed-point golden vectors are bit-identical across platforms |
| CBLCAbiCSmoke | Compiles and links a pure C translation unit against CblAbi.h, including the bank, directive, plant set, and drive step |

## 6. Drive conformance gates

Each gate has one fixture in CBLConformanceTests. A fixture loads a deterministic bank and directive, runs a
controlled world, and asserts the gate statement. The statements and derivations are in
[Drive numbers](../Architecture/DriveNumbers.md) section 8.

| Gate | Fixture | Statement |
|---|---|---|
| G1 | LoopBalance | A level loop's cycle net is zero within one impulse quantum |
| G2 | NetTotal | The delivered net equals the authored net, or ImpulseShort reports the remainder |
| G3 | MassScaling | The same impulse on a different mass gives delta v = J / m within one speed quantum |
| G4 | FrictionMonotonicity | Lowering the material mu never increases the delivered tangential impulse |
| G5 | WindowIndependence | A window change with no contact loss delivers the same net within one quantum |
| G6 | Onset | No drive before the enable tick; an early close reports WindupMiss |
| G7 | Release | No drive at or after the release tick |
| G8 | Determinism | The fixed-point drive step hashes identically across supported rates and platforms |
| G9 | NoSetpoint | A source scan finds no target-speed field or servo in the kernel |
| G10 | PhaseRate | speed / stride clamped by cadence_max, with CadenceClamped at the cap |
| G11 | TransitionBrake | From 8 m/s the brake stops in 0.815 s over 3.26 m at 1 g |
| G12 | EnergyClosure | The integer ledger closes within its documented residual on every scenario |
| G13 | MultiPlantBrake | Two to eight loaded plants never reverse the body or raise its kinetic energy |
| G14 | InputRateIndependence | One stick gives the same snapshot at one, four, and eight samples |
| G15 | SelectionDeterminism | The same active IDs and Q16 weights give the same resolved row and plant |

The control test scales the animation's authored foot speed by two at fixed mu and asserts that body speed
does not change; only anchors, slip, and phase may.

## 7. Acceptance policy

1. A green CTest run is the regression bar. -Task all runs it with MSVC and warnings as errors; -Task gate repeats it
   with clang-cl.
2. A gate passes only when its evidence exists, with the run, the host, and the scope. A design is not a result.
3. A borrowed backend is never evidence for the architecture. The internal reference runtime is reference data.
4. The acceptance label holds the acceptance suite for the kernel contract; the kernel label holds the unit and
   consistency bar; the conformance label holds the drive gates.
5. Acceptance runs with root motion and display grounding disabled.
6. Benchmarks print and pass. Only --enforce-contact-gate can fail a contact-load reading.
7. Format, source patterns, and tracked build artifacts are separate gates; [Build gates](../Reference/BuildGates.md)
   lists them.

## 8. Related documents

- [Drive model](../Architecture/DriveModel.md): the channel the gates measure.
- [Drive numbers](../Architecture/DriveNumbers.md): derivations and gate statements.
- [Status](../Architecture/Status.md): the current verification.
- [Locomotion profile](../Reference/LocomotionProfile.md) and [Project config](../Reference/ProjectConfig.md): the data a fixture loads.
- [Build gates](../Reference/BuildGates.md): compiler, format, source-pattern, and artifact gates.
