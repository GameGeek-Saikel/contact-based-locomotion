# System overview

CBL is a data-driven locomotion architecture. A designer authors one contact row per animation, contact part, and contact
index; a deterministic kernel turns the active rows into a body impulse; the animation layer proposes pose and the next
drive directive. One layer owns each quantity, and one data model describes the drive.

## Three layers

| Layer | Owns | Code | Reads |
|---|---|---|---|
| Kernel | Horizontal position and velocity, contact and load, drive, transition brake, cone, collision, accounted height and facing, the energy ledger | `Cbl/Core`, `Cbl/Math` | The `DriveBank`, the committed `DriveDirective`, host contact evidence |
| Coupling | The typed contract, the directive slot, prediction, correction, the plan and motion ledgers | `Cbl/Coupling` | `MotionQuery`, `MotionReport` |
| Animation | Pose, phase, the contact plan, anchors, the next directive proposal | `Cbl/Animation/Pcmf` | `MotionQuery`, the kernel's per-limb force echo |

The kernel is the only writer of horizontal position, horizontal velocity, contact state, and the energy ledger. The
animation is the only writer of pose. The coupling writes neither; it validates, commits the directive, predicts the
report, and corrects the same-tick pose. A host may replace the animation behind the contract without changing the
kernel.

## One data model

A drive row is keyed by `(animation, part, contact index)`. The row carries the forward lobe of a signed whole-body
contact impulse, the onset after contact, the sampled signed shape over the delivery window, and the row's minimum
static friction demand. The row is data; the kernel has no state table and no second drive channel.

| Source | Owner | Content |
|---|---|---|
| Locomotion profile | Movement designer | Per animation, part, and contact index: `friction`, `onset`, `impulse`, and `shape` |
| Project config | Technical artist and technical director | Character, world, analysis, animation identity, and part-to-limb/contact binding |

A value that appears in neither document does not exist. The profile is the only designer surface and is normative
as written; see [Locomotion profile](../Reference/LocomotionProfile.md). The binding never adds a drive value; see
[Project config](../Reference/ProjectConfig.md). Stride, cadence, stance window, and loop speed are derived at bake
time from the field primitive table and the clip analysis; they are not authored sources.

## The kernel input

The kernel reads two data blocks every tick:

- A `DriveBank`, baked from the two documents. A row carries numeric animation, part, and contact-index identifiers,
  the stance and onset windows in ticks, the quantized impulse vector, the sampled cumulative curve, the friction
  demand, and the limb channel. The bank has no text and no asset names.
- A committed `DriveDirective`. It names the active animation identifiers, their Q16 weights, the active contact index
  for each limb, and the release tick of each plant. The animation proposes the directive; the coupling commits it; the
  kernel consumes only a committed directive.

The kernel resolves the active rows into one `ResolvedRow` per limb and advances the plants. It also reads the input
snapshot and the intent (direction, magnitude, movement-input presence, turn request) for the transition brake, the
facing channel, and the intent comparison. It never reads a clip name, a bone name, a float animation weight, or a
target speed.

## The tick

```text
tick N
  1  input          the host's windowed samples merge into one InputSnapshot
  2  intent         unit direction, magnitude, movement-input presence, turn request
  3  directive      apply the DriveDirective committed at the end of N-1
  4  contact        the host probe evidence becomes the contact budget and the per-limb load
  5  resolve        the active rows blend into one ResolvedRow per limb
  6  plants         open, advance, enable, close; sample onset, net impulse, and curve
  7  brake          the transition brake on a no-input or intent-direction-change tick
  8  demand         the signed curve share per plant
  9  cone           one resultant per plant; brake first, drive scaled
 10  gravity        the slope impulse with a confirmed contact
 11  forced         the external impulse and its yaw term
 12  integrate      v += (J_brake + J_drive + J_gravity + J_forced) / m;
                     drive is sustained: p += 0.5 * (v0 + v1) * dt
 13  slide          collide and slide
 14  facing         the accounted turn channel
 15  write          quantized state, plant counters, energy and angular ledgers, report
 16  query          state N, contact, support, the applied directive, aim
 18  predict        the report channels the committed directive supports for this tick
 19  animation      pose N; propose the drive directive for N+1
 20  report         pose, phase, anchors, per-limb force echo, proposed directive
 21  correct        the predicted report against the actual one
 22  commit         validate and commit the directive for N+1
 23  snapshot       quantized state, contact evidence hash, report, ledgers
```

The directive is causal: tick N runs the directive committed at the end of N-1. The animation at N proposes N+1; the
coupling validates it against the corrected report and commits it at the tick boundary. The animation never commits,
and the kernel never sees a draft.

## Design rules

- Input writes no body state. It produces an `InputSnapshot` and a `MotionIntent`.
- The kernel is the only body writer; the animation is the only pose writer; the coupling is the only directive
  committer.
- The drive is a per-row signed contact impulse. Speed is the integral of the delivered net impulse; no path holds a
  speed setpoint.
- The drive direction is the row's impulse vector rotated by the body facing into the kernel frame, not the intent
  direction. The intent selects and phases the animation; the row decides where the contact pushes.
- The transition brake is a body-level model, not a row. It runs at one medium gravity on a grounded no-input tick or
  an intent-direction change, is distributed over the loaded plants by normal load, is capped by `m|v|`, and is
  served before the drive in the same cone.
- One friction cone runs per plant on the resultant of the brake and the drive. The brake is served first; the drive
  is scaled by the largest admitted lambda.
- The row's `friction` is an authoring demand. The runtime cone uses the project material's `mu_s` and `mu_k`; a
  demand above the material reports a grip flag.
- The drive delivers the authored impulse in full. Only the friction cone and the slope gravity limit a row; the
  energy ledger measures and never limits.
- The energy ledger books every source and loss in channel order and closes within the documented work quantum. The
  cone clip is reported as a shortfall, not booked as dissipation.
- The committed directive is authoritative input. A draft, a client-local selection, or a predicted contact never
  reaches the kernel.
- The kernel has no names, text, pose, engine types, or per-character policy. Cross-layer data is a fixed-capacity POD
  block, validated at the boundary.
- The authoritative drive path is fixed-point and bitwise across supported platforms. The PCMF is floating; it affects
  pose and the proposed directive, and its decisions are recorded for replay.
- The height, facing, collision slide, and display root are accounted channels with one writer and one budget each.

## What is not in the model

The model has no target speed, no speed servo, no second drive channel, no gait table, no animation state machine in
the kernel, no clip event or gameplay tag in the kernel, no pitch or roll, no falling or landing impulse, no ballistic
flight, and no contact torque. The body is upright and yaw-only; the load is quasi-static and vertical. See
[Claim boundary](ClaimBoundary.md) for the physical and accounted channels.

## Related documents

- [Drive model](DriveModel.md), [Drive numbers](DriveNumbers.md): the drive channel, the curve, the brake, and the gates.
- [Kernel](Kernel.md): authority, contact, load, cone, collision, and facing.
- [Frame pipeline](FramePipeline.md): the normative tick order.
- [Motion contract](Contract.md), [Coupling](Coupling.md): the directive slot, query, report, prediction, and correction.
- [Locomotion profile](../Reference/LocomotionProfile.md) and [Project config](../Reference/ProjectConfig.md): the authoring surfaces.
- [Numeric model](../Reference/NumericModel.md): quanta, fixed point, and the ledger.
