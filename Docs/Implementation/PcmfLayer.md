# PCMF layer

The physics-coupled motion field (PCMF) is implemented as a bounded prototype in
`Cbl/Animation/Pcmf/`. It consumes the [motion contract](../Architecture/Contract.md)
and produces pose, a phase proposal, anchors, a contact-plan draft on replan ticks,
and a report. It never writes canonical body state and never commits a plan.

This is not a measured production result. The reference field is procedural and
humanoid; the demo field is sampled from the real UAL clips by
`Demo/App/PcmfLab/UalPreview.*`. The binary field asset, coverage optimizer,
quality-vs-clips gate, and 100-character performance target remain specified work.
See [Status](../Architecture/Status.md).

## Modules

| File | Responsibility |
|---|---|
| `Skeleton.h/.cpp` | Generic skeleton/pose data, local pose, FK, pose encode/decode. Bind data and the concrete morphotype are caller-owned |
| `Field.h/.cpp` | Compact phase-parameterized primitive set and top-k weights |
| `Pattern.h/.cpp` | Discrete contact-regime/direction/terrain pattern and hysteresis |
| `Phase.h/.cpp` | Body/limb phase, bounded warp, confidence, epoch |
| `Planner.h/.cpp` | Foothold candidates, support schedule, expected load, plan draft |
| `Solve.h/.cpp` | Contact-constrained pose solve, two-bone IK, force response, display residual |
| `Pcmf.h/.cpp` | Backend entry, report, observability, null/pose-hold backend |

## Tick behavior

On every tick the backend:

1. normalizes the query control point and selects a discrete contact pattern;
2. evaluates the compact field, takes the top-k weights, and blends the base pose;
3. proposes phase and warp toward confirmed kernel contact;
4. on a `Replan` tick, drafts the next-tick contact plan and validates it;
5. projects the pose onto anchors/footholds, support frames, joint limits, reach,
   lowest-support root height, aim, and the force response;
6. evaluates one FK and writes the caller-owned pose buffer;
7. reports phase, pattern, anchors, draft, force response, display residual, and
   quality flags.

The applied plan for the current tick comes from the coupling layer. A draft is for
the next tick and is never applied by the PCMF. Anchors release on contact
loss, committed plan change, reach/support/phase failure, slip limit, or teleport.

## Field and pattern

The reference builder (`Demo/Reference/Pcmf/ReferenceField.*`) builds up to 20
primitives from the reference gait families (walk, jog, run, stop, turn, strafe)
at eight phase keys. The showcase builder samples UAL clips into the same generic
primitive data. The solve and the field only see generic primitives. Primitive weights use a diagonal
normalized control metric and a temperature-scaled softmax with a fixed top-k. The
contact pattern is discrete: pose weights never turn support into a fractional
contact. The pattern tuple is composed from regime, direction/aim, and terrain, with
hysteresis and the documented fallback order terrain, direction, regime.

## Solve and force feedback

The solve uses the stable world anchor for a confirmed contact and the planned
foothold for a plan-confirmed contact. Two-bone IK clamps to the leg reach; the foot
aligns to the support frame; the root uses the lowest valid sole point and is
reach-clamped; the aim yaw is distributed across the torso chain. Per-limb normal
force, tangential force, load share, windup, and slip produce bounded, filtered pose
and phase-rate offsets. A force step changes pose or phase, never the reference body
position.

## Tests

`Test/Pcmf/PcmfTests.cpp` covers the skeleton/FK/pose round trip, field weights and
determinism, discrete patterns and hysteresis, phase bounds and confidence, plan
draft validity and causality, IK reach and anchor error, force-vs-root invariants,
pose-buffer capacity, null-backend fallback, and flat/slope/step terrain queries.
