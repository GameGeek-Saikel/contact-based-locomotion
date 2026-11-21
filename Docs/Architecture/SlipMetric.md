# Foot slip metric

Absolute anchor slip is the primary foot-contact health metric. It is the distance between the current foot contact point and the point where that foot first established support, not a speed. A speed gate misclassifies both directions: a 2 cm correction in one tick is 1.2 m/s at 60 Hz but only 2 cm of slip, while a slow 5 cm drag has a small speed and passes a speed gate.

The distance is measured in the **contact frame** (the support plane/tangent plus its gradient) or in 3D when the support is non-planar. A horizontal-only distance under-reports slip along a slope. The gate is normalized by foot length or stride for non-humanoid/morphology profiles; the 45 mm default is a humanoid starting value, not a universal constant.

## Definitions

| Quantity | Definition | Role |
|---|---|---|
| Absolute anchor slip | Contact-frame (or 3D) distance between the current sole contact point and the point captured at the first confirmed support tick of the plant | Primary metric |
| Per-plant peak | Maximum absolute slip over one plant | Force/pose gate |
| Normalized slip | Absolute slip divided by foot length or stride, per morphology profile | Cross-morphology gate |
| Anchor slip rate | Change of slip per tick | Diagnostic only |
| Sole world velocity | World velocity of the display sole | Diagnostic only |
| Code/animation travel ratio | Body displacement divided by support-foot model travel over a window | Separate consistency diagnostic |
| Slip fraction | Untransmitted tangential force divided by the request | Traction accounting, not foot slip |

Absolute slip is a world-space contact property. The PCMF report carries it per limb; the kernel/PCMF acceptance uses it. It is not derived from `FootSlipRatio` or from a body-speed ratio.

## Why the rate is not the gate

| Case | Absolute slip | Slip rate | Expected result |
|---|---|---|---|
| 2 cm in one tick, then stop | 2 cm | 1.2 m/s | Pass: small absolute slip |
| 5 cm over one second | 5 cm | 0.05 m/s | Fail: real drag |
| 2 cm out and 2 cm back | 2 cm peak | 1.2 m/s twice, then 0 | Pass: peak distance is 2 cm |
| Tangential 2 cm at constant radius | 2 cm | 0 | Pass: the rate is blind to tangential motion |

The rate is a diagnostic. It must not cut force, release an anchor, or fail an acceptance gate that claims to measure absolute slip.

## Target metric

1. **Primary:** per-plant absolute distance in the contact frame (or 3D) of the actual lowest sole contact point from the first confirmed support position.
2. **Secondary:** per-plant absolute ankle drift, for cases where foot roll makes the sole point noisy.
3. **Diagnostics only:** slip rate, sole world velocity, code/animation travel ratio. They may inform a visual inspection but do not gate absolute slip.

### Anchor lifecycle

- Capture at the first confirmed support tick. The sole must be within the contact window so the landing/coupling-correction frame is not counted; keep a grace period before the force gate but keep measuring.
- Keep the anchor for the whole support phase. Do not reset at a cumulative distance threshold; a reset hides a real drag.
- Reset only on support loss (a new plant starts a new anchor) or a teleport above the discontinuity threshold. A toe/heel roll is a reseat, not a reset: the contact-point displacement across the roll is carried into the plant accumulation, then the anchor is re-seated. Count resets and reseats separately; do not count a roll as slip.
- A moving support plane updates the anchor by the surface velocity; a fixed plane keeps the anchor fixed.

### Release reason and anchor handling

| Release reason | Anchor handling |
|---|---|
| `ContactLost` | Reset: new plant starts a new anchor |
| `Teleport` | Reset: discontinuity; teleport is not slip |
| `PlanChanged` | Carry accumulated slip, then reseat |
| `ReachLimit` | Carry accumulated slip, then reseat |
| `SupportPolytope` | Carry accumulated slip, then reseat |
| `SlipLimit` | Carry accumulated slip, then reseat |
| `SolveFailed` | Carry accumulated slip, then reseat |
| `PlanExpired` | Carry accumulated slip, then reseat |
| `PhaseConflict` | Carry accumulated slip, then reseat |
| `RollReseat` | Carry the contact-point displacement across the roll, then reseat; never reset |

Only `ContactLost` and `Teleport` reset a plant. The post-grace peak is the gate; the all-tick peak is diagnostic.

### Per-limb and body statistics

- Per limb: current absolute slip, `PerPlantPeakAll`, `PerPlantPeakPostGrace`, plant ticks, grace ticks elapsed, derate factor, reset/reseat counts.
- Body: maximum and mean absolute slip across measured limbs, sample count, maximum plant peak.

**Gate and derate.** The gate value is `PerPlantPeakPostGrace`; the current slip only updates the peak and raises an early-warning flag. Grace is excluded from the gate but retained in `PerPlantPeakAll`. The first `GraceTicks = 2` confirmed support ticks are measured and counted but not derated, so a landing correction is not mistaken for drag. Let `s` be the per-plant peak, `s_limit` the profile-scaled limit, `s0 = 0.5 s_limit`, and `s1 = s_limit`. The derate is

```text
d = 1                              s <= s0
d = 1 - (s - s0) / (s1 - s0)       s0 < s < s1
d = 0                              s >= s1
```

`d` scales reported contact confidence and the planner's safety margin; in the motion contract slip control is **report-only** and `d` does not scale kernel force. The only allowed responses are derate, anchor release, and replan; there is no closed-loop slip force controller. A multi-point foot frame/plane gradient is used for stairs, ridges, and roll; see [Motion adaptation](MotionAdaptation.md).

## Acceptance cases

| Case | Setup | Expected |
|---|---|---|
| One-tick 2 cm | Anchor at 0; foot at 2 cm after one tick | Absolute 2 cm; rate 1.2 m/s diagnostic; no derate at a 4 cm test limit |
| Slow 5 cm | 1 mm/tick for 50 ticks | Absolute 5 cm; derate after grace at the 4 cm test limit; no silent reset |
| Oscillation | 2 cm out, 2 cm back | Peak 2 cm; no derate; rate diagnostic |
| Teleport | 35 cm in one tick | Reset count 1; teleport not counted as slip |
| Support loss | Swing then new plant | New anchor; previous plant maximum retained |
| Tick rate | Same 2 cm at 30/60/120 Hz | Absolute result identical; rate differs and is not gated |
| Roll switch | Toe/heel switch over 12 cm | Carry the reseat displacement into the plant; no reset and no zeroing |
| Invalid sample | No sample or too few plants | Fail closed or report insufficient data; do not pass on a default |

## Contract

The PCMF report carries per-limb `AbsoluteAnchorSlip`, `NormalizedSlip`, `PerPlantPeak`, `SlipDerate`, `GraceTicksElapsed`, `SlipControlMode`, `AnchorAge`, `PlantId`, `ReleaseReason`, reset/reseat counters, and roll-carry distance, plus the contact-frame id/normal/gradient and the morphology profile id. The kernel query/motion report extension carries these fields; The kernel contract's `FootSlipRatio` is a speed ratio and is not a substitute. The root-height policy is lowest support + pelvis, reach-clamped; a higher support does not overextend the lower leg. See [Motion adaptation](MotionAdaptation.md) and [Motion contract](Contract.md). The acceptance path is:

```text
PCMF report slip + anchor state
  -> coupling/contact gate
  -> per-limb force/pose correction (bounded)
  -> no silent reset; resets counted
  -> acceptance: absolute slip, not rate
```

## Claim boundary

- The target contact gate uses absolute anchor slip; slip rate and sole velocity are diagnostics. Slip control is report-only in the motion contract.
- Only support loss or teleport/rollback starts a new plant and resets the anchor. A toe/heel roll is a reseat that carries the accumulated slip; it is not a reset and is counted separately.
- The code/animation travel ratio is a separate consistency diagnostic; it is not foot slip.
- The PCMF validation matrix uses this metric for flat, slope, stairs, rough, and moving-platform cases.

## Related documents

- [Motion adaptation](MotionAdaptation.md): PCMF report and contact solve.
- [Coupling](Coupling.md): motion report fields.
- [Positioning](Positioning.md): target claim boundary.
- [Performance budget](../Reference/PerformanceBudget.md): measurement protocol.
