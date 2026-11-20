# Foot slip metric

The owner reported a defect in the demo's foot absolute-slip calculation and check: the check should use the absolute distance between the current foot contact point and the position where the foot first contacted the ground, not a speed. A foot can move 2 cm in one tick, which is 1.2 m/s at 60 Hz, and a speed-based gate treats that as a large slip even though the absolute displacement is small. The inverse case is worse: a slow 5 cm drift has a small speed and passes the speed gates.

This page records the review, the required metric, and the migration status. **Status: implemented for the demo's per-leg force gate, governor, and the dedicated slip probes. The display grounding release and the camera-turn, key-brake, run-steer, turn, and start motion-quality probes still use sole-speed diagnostics; they are not absolute-slip gates.**

## Definitions

| Quantity | Definition | Unit | Role |
|---|---|---|---|
| Absolute anchor slip | Horizontal distance between the current lowest sole contact point and the contact point captured at the start of the plant | m | Primary health metric |
| Anchor slip rate | `abs(slip_t - slip_{t-1}) / dt`; `LabFootContact::SlipSpeedMps` | m/s | Diagnostic only |
| Sole world velocity | Longitudinal component of the display sole's world velocity; `FootWorldSlipMps` | m/s | Diagnostic only |
| Code/animation travel ratio | Body distance divided by support-foot model travel over a one-second window; `FootSlipRatio`/`DistanceSlipRatio` | dimensionless | Separate consistency diagnostic |
| Force-ledger slip | Untransmitted tangential force divided by the request; `SlipFraction` | dimensionless | Traction accounting, not foot slip |

Absolute slip is a world-space contact property. The demo owns it host-side in `Cbl/Host/Backend/FootAnchorSlip.h`; the coupling contract is not the place to add it without a schema revision.

## Why the rate is the wrong check

| Case | Absolute slip | Old rate | Old speed gate | Required verdict |
|---|---|---|---|---|
| 2 cm in one tick, then stop | 2 cm | 1.2 m/s | Fails a 0.30 m/s gate; cuts force | Pass: 2 cm is small |
| 5 cm over one second | 5 cm | 0.05 m/s | Passes every speed gate | Fail: 5 cm is a real drag |
| 2 cm out and 2 cm back | 2 cm peak | 1.2 m/s twice, then 0 | Fails twice | Pass; the peak distance is 2 cm |
| Tangential 2 cm at constant radius | 2 cm (vector) | 0 | Passes | Pass; the rate is blind to it |

The old `SlipSpeedMps` was the rate of change of the **scalar radial distance**, not the rate of the displacement vector. It undercounted tangential motion and radial oscillation, and it overcounted a one-tick jump. The rate is now diagnostic only.

## Implementation map

| Item | Location | Behavior |
|---|---|---|
| Anchor helper | `Cbl/Host/Backend/FootAnchorSlip.h` | Pure state machine: first-plant anchor, current/peak distance, grace ticks, teleport and roll re-anchoring, no cumulative-threshold reset |
| Anchor capture | `LabKernel.cpp`, `SampleLabKernelContacts` | First stance tick whose display sole point is within 12 mm (normal distance) of the support plane. A two-tick grace still measures the distance but delays the force gate |
| Contact point | Same | Actual lowest toe/heel sole point from the shared `FootSoleFrame`; toe/heel switches re-anchor with a roll counter instead of counting as slip |
| Force cut | Same, `StepLabKernelMovement` | Linear factor from `FootAnchorSlipDerateFactor(slip, limit)`; per-leg absolute limit 45 mm; one-tick 2 cm passes, a 5 cm slow drag derates |
| Governor | Same | Mean absolute slip above twice the limit for 0.12 s, and only after grace, reduces speed (experimental, off by default) |
| Reset | Same | Only support loss, a single-tick displacement above 0.30 m, or a toe/heel roll. Teleport and roll counts are exposed separately |
| Display grounding | `Animation/FootGrounding.cpp` | Low-passed sole speed above 0.30 m/s still releases support; this is a separate kinematic gate, not the slip check |
| Contact probe | `LabProbesContact.cpp` | Gates the code/animation travel ratio and the per-plant absolute peak against the 45 mm force limit; speed is printed as diagnostic |
| Direction probe | Same | Gates per-direction absolute peak (50 mm forward/diagonal, 150 mm backward, 300 mm lateral), with the travel ratio and pose checks |
| Speed-slip probe | Same | Gates ankle absolute drift with 20/30 cm (walk) and 30/55 cm (jog) budgets |
| Sprint probe | `LabProbesLocomotion.cpp` | Side gate uses the per-plant absolute slip of settled stance feet; the run slip summary prints absolute distance |
| Camera turn, key brake, run steer, brake foot | `LabProbesFused.cpp` | Motion-quality gates mostly on sole speed p95/max; absolute slip is not their acceptance metric |
| Turn, start | `LabProbesLocomotion.cpp` | Motion-quality gates on sole-speed maxima; absolute slip is not their acceptance metric |
| Terrain | `LabProbesTerrain.cpp` | Per-tick 3-D sole step; a jump regression, not cumulative slip |

## Required metric

1. **Primary:** per-plant absolute horizontal distance of the actual lowest sole contact point from the first confirmed support position.
2. **Secondary:** per-plant absolute ankle drift, which is less sensitive to foot roll and is used by the speed-slip probe.
3. **Diagnostics only:** radial rate, sole world velocity, code/animation travel ratio. They must not cut force or fail an acceptance gate that claims to measure absolute slip.

### Anchor lifecycle

- Capture at the first confirmed support tick. The display sole must be within the 12 mm contact window so the landing/coupling-correction frame is not counted; keep a two-tick grace before the force gate but keep counting distance.
- Keep the anchor for the whole support phase. Do not reset at a cumulative distance threshold; a 0.18 m reset hides a real 18 cm drag.
- Reset only on support loss (a new plant starts a new anchor), a single-tick displacement above the 0.30 m teleport threshold, or a toe/heel roll switch. Count the resets; do not count the jump as slip.
- Keep the radial rate, sole velocity, and travel ratio as diagnostics.

### Per-leg and body statistics

- Per leg: current absolute slip, per-plant peak, plant ticks, gate eligibility, teleport and roll counts.
- Body: maximum and mean absolute slip across measured feet, sample count, and the maximum plant peak.
- Gate: per-leg absolute limit (45 mm in the demo), applied only after the grace ticks and only while the sample is valid. The derate shape is linear.

## Acceptance cases

The helper covers these cases in `Test/Demo/FootAnchorSlipTest.cpp`:

| Case | Setup | Expected |
|---|---|---|
| One-tick 2 cm | Anchor at 0; foot at 2 cm after one tick | Absolute slip 2 cm; rate 1.2 m/s as diagnostic; no derate with a 4 cm test limit; no reset |
| Slow 5 cm | 1 mm/tick for 50 ticks | Absolute slip 5 cm; derate at the 4 cm test limit; no silent reset |
| Oscillation | 2 cm out, 2 cm back | Peak absolute 2 cm; no derate; rate only a diagnostic |
| Teleport | 35 cm in one tick | Reset count 1; teleport not counted as slip |
| Support loss | Swing then new plant | New anchor; previous plant's maximum retained in the stats |
| Tick rate | Same 2 cm at 30, 60, 120 Hz | Absolute verdict identical; rate differs and is not gated |
| Roll switch | Toe/heel switch over 12 cm | Re-anchor without counting the roll as slip |
| Probe validity | No sample or too few plants | Probes require sample counts instead of passing on a default value |

## Migration status

| Phase | Change | Status |
|---|---|---|
| 1 | Pure anchor-slip helper and unit tests | Done |
| 2 | Rename host fields to absolute slip; capture at first support; measure every stance foot; remove the 0.18 m reset; add teleport/roll counters | Done |
| 3 | Per-leg force cut and governor use the absolute limit; rate/sole velocity are diagnostics | Done |
| 4 | Fix the probes: contact, direction, sprint, and speed-slip use the absolute metric; camera turn, start, and turn still use sole speed | Partial |
| 5 | Debug UI shows absolute slip and limit in mm, colours by slip, labels rate as diagnostic; before/after captures in the PR | Done |
| 6 | Contract field | Not planned; absolute slip is host-side |

## Claim boundary

- The demo's per-leg force gate, governor, and dedicated slip probes use the absolute contact-point distance.
- The display grounding release and the camera-turn/start/turn motion-quality probes still use sole-speed diagnostics. They may conservatively release or derate on a one-tick correction; do not cite them as absolute-slip evidence.
- The code/animation travel ratio is a separate consistency diagnostic; it is not foot slip and must not be the only slip gate.
- `MotionReport::FootSlipRatio` is a body-speed ratio under animation foot lock, not a substitute for absolute slip.

## Related documents

- [Coupling](Coupling.md): `FootSlipRatio` is a speed ratio, not absolute slip.
- [Demo architecture](../Implementation/DemoArchitecture.md): fused tick order and the slip-gate row.
- [Testing](../Testing/README.md): probe coverage and the current contact gate.
- [Positioning](Positioning.md): claim status.
- [Paper](../Paper/README.md): current evaluation and limitations.
