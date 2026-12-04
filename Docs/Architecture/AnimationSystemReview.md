# Animation acceptance gates

This page states the acceptance gates for the animation layer: one measurement, one pass condition, and one status
per gate. [Motion adaptation](MotionAdaptation.md) defines the measured quantities and [Status](Status.md) is the
canonical matrix.

A gate passes only with a recorded run with its host and scope. No animation measurement is claimed without one.

## How a gate passes

- Record the build, host, field and skeleton epoch, LOD tier, input sequence, and decision record. A result without
  them is not evidence.
- Read the report and the state hash. A quantity that cannot be read from the recorded run is not a gate.
- The borrowed Motion Matching backend is a comparison and never evidence for the PCMF.
- A failed gate invalidates every later gate. Acceptance is a chain, not a score.

## 1. Data coverage

| Measurement | Pass condition | Status |
|---|---|---|
| Weighted coverage fraction and per-cell reconstruction error on a fixed holdout set, plus the quality delta against the source clips | The worst axis and the worst cell are reported; the quality delta is at most 0.05; no cell is filled by an invented pattern or foothold | Open |

- Coverage is reported per axis (direction, speed, aim, terrain), with the worst cell, not only the mean.
- A cycle covers a direction only when it was authored or retargeted for it; the gate never infers eight directions
  from a cycle count.
- Outside coverage, the layer holds the nearest valid pattern and reports low confidence. A fallback is a
  reported result, not a pass.

## 2. Pose continuity

| Measurement | Pass condition | Status |
|---|---|---|
| Per-tick joint displacement, contact-hole rate, impulse and duration, phase monotonicity, and the `PhaseConflict` count over a scripted scenario | No joint step above the declared bound; every contact hole classified with a record; phase monotonic inside an epoch; no foot snap on a pattern change | Open |

- A contact hole is a recorded event, not a silent gap: it counts `|ExpectedNormalImpulse − NormalLoad · dt|` per
  limb and tick, with the applied normal impulse derived from the per-limb `NormalLoad` in 1/65536 kg m/s quanta;
  there is no separate applied-normal-impulse channel.
- A pattern change is a bounded transition with an event. A per-tick jump beyond the bound fails the gate even if
  the pose looks correct.
- The gate runs the same scenario at every supported tick rate and LOD tier.

## 3. Authority

| Measurement | Pass condition | Status |
|---|---|---|
| Byte comparison of the kernel state and ledger across three runs: animation evaluated, animation disabled by the null backend, and backend swapped | The kernel state hash and the ledger are identical in all three; the animation authors no body state and no force | Open |

- The null backend completes a full tick with `PlanState = NoPlan` and zero phase confidence, and the kernel steps
  on confirmed contact alone.
- The report carries pose, phase, anchors, plan, and residual. No report field is credited as an impulse, and no
  animation field is consumed as one.
- A source scan of the animation layer for writes to canonical state is part of the evidence, and it stays clean
  when the layer is rebuilt.

## 4. Force causality

| Measurement | Pass condition | Status |
|---|---|---|
| Two runs over the same kernel force sequence, with the per-limb response enabled and disabled, comparing canonical displacement, pose, and phase | Canonical state is identical; pose and phase differ beyond the dead band within the declared latency; the response settles without self-excitation | Open |

- A force step changes pose and phase and changes no displacement. The only path from force to velocity is the
  kernel's own contact solve.
- The response is a pure function of the recorded query. Replaying the query reproduces the offset.
- The gate applies the step during windup, after the enable switch opens, inside a cone clip, and at plant loss.

## 5. Terrain response

| Measurement | Pass condition | Status |
|---|---|---|
| Post-grace anchor slip, penetration, float, reach error, body and pelvis lean, and the display residual over the terrain matrix | `PeakSlipPostGrace` is at most `SlipLimit`; penetration and float are inside the morphology margin; no teleport, no limb stretch; the visible root stays inside its per-tick and per-plant caps | Open |

- The matrix is flat, 12, 22, and 32 degree slopes, 0.18 m stairs, a platform, a ridge or beam, rough ground, and a
  moving platform.
- Slip is an absolute distance in the contact frame, normalized by foot length or stride for a non-humanoid
  profile; a rate gate is not a substitute ([foot slip metric](SlipMetric.md)).
- A cap that would be exceeded clamps and flags. The residual never becomes canonical displacement.

## 6. Determinism

| Measurement | Pass condition | Status |
|---|---|---|
| Replay of a recorded decision record, comparing pose, report, display residual, and state hash | Identical pose, report, residual, and hash; the kernel path bitwise, the closed loop identical by decision record | Open on the closed loop |

- The record carries the tick kind, the applied and proposed plan ids with validity and lease, the phase and field
  epochs, the skeleton id, the field weights, anchors, plant ids, the counters, holes, debt, and both ledgers.
- Kernel replay is bitwise and implemented. The closed loop is replay-deterministic by decision record, not
  cross-platform bitwise.
- A missing record field fails the gate: an unreproducible tick is not accepted.

## 7. Performance

| Measurement | Pass condition | Status |
|---|---|---|
| Field and solve CPU p95 and p99 for 100 characters at a declared LOD on a named host, with the allocation count and the FK count | A planning reference only: 15 us per character, about 1.5 ms in total, one FK, one contact pass, zero steady-state allocations | Reference, not a gate |

- The planning reference excludes the planner, the kernel, the coupling layer, and the probes; the end-to-end
  figure is in [Performance budget](../Reference/PerformanceBudget.md).
- A measurement is reported with its host, build, character count, LOD tier, and the ratio of measured to
  reference. Hitting the reference is not a claim that the layer is fast in a shipped scene.
- LOD may lower the pose rate, the field top-k, or the swing-probe count. It never changes kernel authority or
  displacement.

## What a failure does

| Failure | Behaviour |
|---|---|
| Solve residual above threshold | Restore the last valid pose and anchors; set `SolveFailed` |
| Plan rejected or expired | Fall back to confirmed contact and the pattern contact window; release the held anchors |
| Coverage miss | Hold the nearest valid pattern and report low confidence; never invent a contact or a foothold |
| Budget or latency overrun | Degrade pose and contact quality in the documented order; never the physics tick |

A failure never adds a body writer, a hidden impulse, or an unrecorded correction. The kernel keeps stepping on
confirmed contact while the animation degrades.

## Status

The PCMF is a bounded humanoid prototype, and every gate on this page is open except the kernel-side bitwise
replay; the performance line is a planning reference. Kernel authority, the coupling contract, and the drive
channel that the gates read run in the tree. The borrowed backend is not evidence for any gate. The
[status matrix](Status.md) is canonical.

## Related documents

- [Motion adaptation](MotionAdaptation.md): the field, the solve, and the response under test.
- [Motion contract](Contract.md): the blocks and the recorded fields.
- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md), [foot slip metric](SlipMetric.md).
- [Frame pipeline](FramePipeline.md): the tick order and the degradation order.
- [Claim boundary](ClaimBoundary.md), [performance budget](../Reference/PerformanceBudget.md).
