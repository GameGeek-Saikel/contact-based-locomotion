# Foot slip metric

The owner reported a defect in the demo's foot absolute-slip calculation and check: the check should use the absolute distance between the current foot contact point and the position where the foot first contacted the ground, not a speed. A foot can move 2 cm in one tick, which is 1.2 m/s at 60 Hz, and a speed-based gate treats that as a large slip even though the absolute displacement is small. The inverse case is worse: a slow 5 cm drift has a small speed and passes the speed gates.

This page records the independent review, the required metric, and the migration plan. **Status: identified defect and target design. The reference implementation still uses the rate of anchor drift in the per-leg force cut and in several probes; the code/probe migration is a follow-up, not part of the documentation reframe that introduced this page.**

## Definitions

| Quantity | Definition | Unit | Role |
|---|---|---|---|
| Absolute anchor slip | Horizontal distance between the current contact point and the contact point captured when support began | m | Required primary health metric |
| Anchor slip rate | `abs(slip_t - slip_{t-1}) / dt`; the current `SlipSpeedMps` | m/s | Diagnostic only |
| Sole world velocity | Longitudinal component of the display sole's world velocity; current `FootWorldSlipMps` | m/s | Diagnostic only |
| Code/animation travel ratio | Body distance divided by support-foot model travel over a one-second window; current `FootSlipRatio`/`DistanceSlipRatio` | dimensionless | Separate consistency diagnostic |
| Force-ledger slip | Untransmitted tangential force divided by the request; `SlipFraction` | dimensionless | Traction accounting, not foot slip |

Absolute slip is a world-space contact property. It belongs to the host contact/kernel layer, which knows the support plane, the contact point, and the body pose. The animation layer cannot know the true ground contact, and the coupling contract is not the place to add it without a schema revision.

## Why the rate is the wrong check

| Case | Absolute slip | Current rate | Current speed gate | Required verdict |
|---|---|---|---|---|
| 2 cm in one tick, then stop | 2 cm | 1.2 m/s | Fails a 0.30 m/s gate; cuts force | Pass: 2 cm is small |
| 5 cm over one second | 5 cm | 0.05 m/s | Passes every speed gate | Fail: 5 cm is a real drag |
| 2 cm out and 2 cm back | 2 cm peak | 1.2 m/s twice, then 0 | Fails twice | Pass; the peak distance is 2 cm |
| Tangential 2 cm at constant radius | 2 cm (vector) | 0 | Passes | Pass; the rate is blind to it |

The current `SlipSpeedMps` is the rate of change of the **scalar radial distance**, not the rate of the displacement vector. It undercounts tangential motion and radial oscillation, and it overcounts a one-tick jump. It is not a physical slip speed.

## Current implementation map

| Item | Location | Behavior |
|---|---|---|
| Anchor capture | `Demo/App/AnimationLab/Lab/LabKernel.cpp`, `SampleLabKernelContacts` | Captured at `StanceTicks >= 4`, not the first contact; the first three ticks are not measured |
| Absolute drift | Same, `DriftMeters` | Horizontal distance from the anchor; display and print only |
| Rate | Same, `SlipSpeedMps` | `abs(drift - previous) / dt`; drives the per-leg force cut and several probes |
| Force cut | Same, `StepLabKernelMovement` | Factor `1 - (slip - limit) / limit`; 0.30 m/s = 5 mm/tick at 60 Hz; a 2 cm tick cuts the leg to zero |
| Governor | Same | Mean speed ratio above twice the limit for 0.12 s reduces speed |
| Reset | Same | Cumulative drift above 0.18 m silently re-anchors and discards the sample |
| Display grounding | `Animation/FootGrounding.cpp` | Low-passed sole speed above 0.30 m/s releases support; the same rate-vs-distance issue |
| Contact probe | `Demo/App/AnimationLab/Lab/LabProbesContact.cpp` | Gates only the code/animation travel ratio; absolute drift is printed, not asserted |
| Direction probe | Same | Gates contact-point mean speed and the travel ratio; absolute sole/anchor drift is printed |
| Speed-slip probe | Same | Gates ankle absolute drift with 20/30 cm (walk) and 30/55 cm (jog) budgets; the mean denominator is double-counted |
| Sprint probe | `LabProbesLocomotion.cpp` | Gates anchor speed mean/peak; side slip includes non-settled feet |
| Camera turn, key brake, run steer, brake foot | `LabProbesFused.cpp` | Mostly sole speed p95/max; one `plantedOk` is a literal `true` |
| Turn, start | `LabProbesLocomotion.cpp` | Small-turn and start gates are sole-speed maxima; a 2 cm tick can fail them |
| Terrain | `LabProbesTerrain.cpp` | Per-tick 3-D sole step; a jump regression, not cumulative slip |

The review found additional issues: the kernel's "sole" point is a toe/heel midpoint plus a vertical offset, not the actual contact point; `FootWorldSlipMps` is longitudinal-only and blind to yaw and low speed; the `FootSlipRatio` contract field is a body-speed ratio produced only under animation foot lock and has no kernel consumer; several probe statistics are computed but never used; and `SpeedSlipProbe`'s mean denominator is doubled. These are recorded here so the follow-up does not rediscover them.

**Default behavior caveat.** The per-leg speed override is off by default (`-1`), and the slip governor is off. The defect is still observable without them: the debug panel colors a 2 cm tick red, the turn and start probes can fail, and the display grounding's 0.30 m/s support release reacts. When the override is enabled (the debug panel enables it), the force cut can zero that leg for the tick.

## Required metric

1. **Primary:** per-plant absolute horizontal distance of the actual lowest sole contact point from the first confirmed support position.
2. **Secondary:** per-plant absolute ankle drift, which is less sensitive to foot roll and is already used by the speed-slip probe.
3. **Diagnostics only:** radial rate, sole world velocity, code/animation travel ratio. They must not cut force or fail an acceptance gate that claims to measure absolute slip.

### Anchor lifecycle

- Capture at the first confirmed support tick, not after four ticks. Measure from that anchor; keep a two-tick grace before the force gate to avoid landing artifacts, but keep counting the distance.
- Keep the anchor for the whole support phase. Do not reset it at a cumulative distance threshold; a 0.18 m reset hides a real 18 cm drag.
- Reset only on support loss (a new plant starts a new anchor) or a single-tick displacement above a teleport threshold (for example 0.30 m). Count the reset and do not count the teleport displacement as slip.
- Handle toe/heel contact-point switches explicitly: a roll switch is not slip. Use the actual lowest sole point per plant and re-anchor the point on a switch with a `Roll` flag.
- Sample the contact/kernel point, not the post-correction display pose, or skip transition/coupling-correction frames for the force gate. The current sample runs after pose adjustment, pivot lock, grounding IK, and secondary lock, so a one-tick correction is indistinguishable from ground slip.

### Per-leg and body statistics

- Per leg: current absolute slip, per-plant maximum, anchor ticks, validity, reset count.
- Body: maximum absolute slip across measured feet, mean of measured feet, sample count, reset count.
- Gate: per-leg absolute limit (for example 4 cm), applied only after the grace ticks and only while the sample is valid. The derate shape can stay linear.
- The governor, if kept, uses the absolute mean or maximum, not the speed ratio.

## Acceptance cases

| Case | Setup | Expected |
|---|---|---|
| One-tick 2 cm | Anchor at 0; foot at 2 cm after one tick | Absolute slip 2 cm; rate 1.2 m/s as diagnostic; no derate with a 4 cm limit; no reset |
| Slow 5 cm | 1 mm/tick for 50 ticks | Absolute slip 5 cm; derate at the 4 cm limit; no silent reset |
| Oscillation | 2 cm out, 2 cm back; and tangential 2 cm at constant radius | Peak absolute 2 cm; no derate; rate only a diagnostic |
| Teleport | 35 cm in one tick | Reset count 1; teleport not counted as slip |
| Support loss | Swing then new plant | New anchor; previous plant's maximum retained in the stats |
| Multi-leg | Six or eight channels; one leg 2 cm, another 5 cm | Only the 5 cm leg derates; per-leg values distinct; no species branch |
| Tick rate | Same 2 cm at 30, 60, 120 Hz | Absolute verdict identical; rate differs and is not gated |
| Probe validity | No closed window, zero plants, or too few samples | Probe fails; no default ratio 1.0 pass |

## Migration plan

| Phase | Change | Status |
|---|---|---|
| 1 | Add a pure anchor-slip helper and unit tests for the cases above | Follow-up |
| 2 | Rename the host fields to absolute slip; capture at first support; measure every stance foot; remove the cumulative 0.18 m reset; add teleport/reset counters | Follow-up |
| 3 | Switch the per-leg force cut and governor to the absolute limit; keep rate/sole velocity as diagnostics | Follow-up |
| 4 | Fix the probes: contact, direction, speed-slip, sprint, camera turn, start, turn; require sample counts and closed windows; fix the doubled mean denominator | Follow-up |
| 5 | Update the debug UI: show absolute drift and limit in metres, color by drift, label speed as diagnostic; capture before/after evidence for the PR | Follow-up; needs a UI capture |
| 6 | Consider a contract field only if a kernel consumer needs it; otherwise keep absolute slip host-side | Not planned |

Phase 1 and 2 are the core. Phases 3-4 are the check. Phase 5 is the visible debug surface and needs the before/after evidence required for a UI change. Phase 6 is explicitly out of scope: the current `MotionReport::FootSlipRatio` is a body-speed ratio, foot-lock-only, and not a substitute.

## Claim boundary

- The demo's current per-leg force cut and several probes use the rate of anchor drift. This is a known defect, not the intended metric.
- The required metric is absolute contact-point distance. The review's acceptance cases define it; the implementation is a follow-up.
- The paper and README must not claim the absolute gate is implemented until the follow-up probes pass.
- The code/animation travel ratio is a useful separate consistency diagnostic; it is not foot slip and must not be the only slip gate.

## Related documents

- [Coupling](Coupling.md): `FootSlipRatio` is a speed ratio, not absolute slip.
- [Demo architecture](../Implementation/DemoArchitecture.md): fused tick order and the slip-gate row.
- [Testing](../Testing/README.md): probe coverage and the current Contact gate.
- [Positioning](Positioning.md): claim status.
- [Paper](../Paper/README.md): current evaluation and limitations.
