# Foot slip metric

Absolute anchor slip is the measured distance between the current sole contact point and the anchor recorded when
the plant began. It is a measurement, never an authored value.

## 1. Definition

```text
s = |p_contact - p_anchor|
```

`p_anchor` is the lowest loaded sole point at the first confirmed support tick of the plant. `p_contact` is the lowest loaded sole point on the current tick. The PCMF solve measures `s` as the world-space Euclidean distance in metres, including the vertical component; a horizontal-only distance under-reports slip on a slope or a rolled foot.

Absolute slip is a distance, not a speed. A 2 cm correction in one tick is 1.2 m/s at 60 Hz but only 2 cm of slip; a 5 cm drag at 1 mm per tick is 0.06 m/s but 5 cm. A rate gate fails both cases in opposite directions. `SlipRatio = s / stride` scales the distance by the binding stride for reporting; it is not a control input.

| Quantity | Definition | Role |
|---|---|---|
| Absolute anchor slip | Distance from the current sole point to the plant anchor | Primary metric |
| Per-plant maximum | `PeakSlip`, including the grace ticks | Diagnostic and report |
| Post-grace maximum | `PeakSlipPostGrace`, after the landing grace | Acceptance gate |
| Slip rate | Change of `Slip` per tick | Diagnostic only |
| `SlipRatio` | `s / stride` | Scale-free report; not a drive input |

## 2. Where the anchor is recorded

The PCMF contact solve owns the anchor, per limb. The anchor is not the planned foothold: it records where the sole actually landed. The kernel and the contact plan never hold it. The motion report carries it to the coupling layer and replay restores it.

| Item | Field | Meaning |
|---|---|---|
| Anchor point | `MotionAnchor.Point` | World point captured at the first confirmed support tick |
| Current slip | `MotionAnchor.Slip` | Distance this tick, 20.12 m |
| Per-plant maximum | `MotionAnchor.PeakSlip` | Maximum since capture, grace included |
| Post-grace maximum | `MotionAnchor.PeakSlipPostGrace` | Maximum after the grace; the gate value |
| Plant identity and age | `PlantId`, `Age`, `GraceTicks` | Monotonic plant id, confirmed ticks since capture, grace length |
| Release state | `ReleaseReason`, `Valid` | Why the anchor ended; `Valid` while it is held |

The solve also exposes `AnchorSlip[L]` in its observation for a quick per-limb read. The kernel contract's `FootSlipRatio` is a foot-speed ratio, not this distance, and is not a substitute.

## 3. Lifecycle

1. **Capture.** On the first tick a limb is confirmed loaded and has a contact point, the solver records the lowest loaded sole point as the anchor, assigns the next `PlantId`, sets `Age = 0`, and clears `Slip`, `PeakSlip`, and `PeakSlipPostGrace`.
2. **Measure.** On each later confirmed tick, `Slip` is the distance to the anchor, `Age` increases by one, and `PeakSlip` takes the maximum. `PeakSlipPostGrace` takes the maximum only once `Age` passes `GraceTicks`, so the landing ticks are measured and reported but do not enter the gate.
3. **Release.** The anchor ends on a release event. The next confirmed tick captures a new anchor and a new `PlantId`; the previous plant's peak stays in the report for the tick on which it was released.
4. **No silent reset.** A cumulative-distance threshold never resets the anchor. A toe/heel roll is a reseat, not a reset: the contract's `RollReseat` moves the anchor to the new contact point and keeps the accumulated peak. A teleport is a discontinuity and is not counted as slip.

| Release reason | Trigger | Anchor handling |
|---|---|---|
| `SlipLimit` | Current `Slip` exceeds `SlipLimit` | End the anchor; the foot target follows the planned foothold or current contact |
| `ContactLost` | The kernel no longer confirms a loaded contact | End the anchor; the next plant starts a new one |
| `Teleport` | Teleport or rollback discontinuity | End the anchor; the displacement is not slip |
| `PlanChanged` | A committed plan change names the limb | End only the changed limbs; a refresh or lease releases none |
| `PlanExpired` | The applied plan expires | End the held anchors; fall back |
| `PhaseConflict`, `ReachLimit` | Phase conflict or IK reach failure | End the anchor and report the reason |

The contract also reserves `SupportPolytope` and `SolveFailed` as release reasons. The prototype solve does not emit either reason yet.

## 4. Threshold, per-plant maximum, and release

Project tuning supplies `SlipLimit`, the absolute slip threshold in metres. Its default is 0.08 m, a humanoid-scale value that a morphology profile may scale. The value is a diagnostic threshold, not a drive or transition-brake parameter; the profile has no slip key.

The solver releases the anchor when the current slip is greater than `SlipLimit` and records `Reason = SlipLimit`. A `SlipLimit` release ends the anchor only. It does not end the kernel plant or change `remaining`: the drive still uses the applied release tick or the pattern window. The foot target then follows the planned foothold, the current contact point, or the support point, so the pose does not keep stretching toward a stale anchor.

`PeakSlip` is the per-plant maximum. `PeakSlipPostGrace` is the same maximum restricted to ticks after the grace. The gate reads the post-grace value; the current slip only updates the peaks and can trigger the release. Both values are reported per limb, so a landing correction is visible without being treated as drag.

## 5. Gate and acceptance

The gate is `PeakSlipPostGrace <= SlipLimit` for the limb, using the scaled limit where the morphology profile declares one. It is an absolute-distance gate; the rate, the sole world velocity, and the code/animation travel ratio are diagnostics and must not fail it.

A report-only derate may scale contact confidence or the planner's safety margin from the measured peak. It never scales kernel force, and the motion contract has no closed-loop slip force controller. The only allowed responses are anchor release, derate of reported confidence, and replan.

| Case | Setup | Expected |
|---|---|---|
| One-tick spike | 2 cm in one tick | Pass; the 1.2 m/s rate is diagnostic only |
| Slow drag | 1 mm per tick for 50 ticks | Fail at a 4 cm test limit; 5 cm accumulated; no reset |
| Oscillation | 2 cm out and back | Peak 2 cm; pass; the rate is diagnostic |
| Teleport | 35 cm in one tick | End the anchor; the displacement is not slip |
| Support loss | Swing, then a new plant | New anchor; the previous plant's peak is retained |
| Tick rate | The same 2 cm at 30, 60, and 120 Hz | The absolute result is identical; the rate differs |
| Roll reseat | Toe/heel switch over 12 cm | Reseat the anchor, keep the peak, no reset |
| Invalid sample | Non-finite point or no sample | End the plant or report insufficient data; never pass on a default |

The acceptance path is `PCMF measure and release -> report -> coupling/contact gate -> accept, derate, or replan`, with no silent reset. The anchor is also the reference for the foot target: while it is valid, the solve keeps the sole on that point; after release, the target follows the plan or the current contact.

## 6. A measurement, not an input

| Not | Why |
|---|---|
| An authored value | No profile key writes slip; `SlipLimit` is a project threshold |
| A drive or transition-brake input | The drive and the cone read impulse, load, and friction, never slip |
| A force controller | The only responses are release, report-only derate, and replan |
| A speed or a rate | `FootSlipRatio` and the slip rate are separate diagnostics |
| A contact-state flag | It measures a contact that the kernel already confirmed; it cannot create one |

Slip answers how far the sole moved from its plant point. It does not answer how fast the body moved, how much impulse was delivered, or whether a contact exists.

## Related documents

- [Drive model](DriveModel.md): the signed impulse and transition brake that do not read slip.
- [Motion adaptation](MotionAdaptation.md): the PCMF report and contact solve.
- [Motion contract](Contract.md): the anchor and slip report fields.
- [Contact plan](ContactPlan.md): the committed change that releases changed anchors.
- [Coupling](Coupling.md): the corrected report and the contact gate.
- [Locomotion profile](../Reference/LocomotionProfile.md): the `AnchorSlip` and `SlipRatio` reporting surface.
- [Status](Status.md): the canonical status matrix.
