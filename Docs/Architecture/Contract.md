# Motion contract

The typed boundary between the kernel, the coupling layer, and the animation layer. The contract is fixed-capacity,
trivially copyable, and quantized; no block owns memory and no block carries a pointer across a tick boundary. The
kernel consumes a committed `DriveDirective` and writes the query; the animation writes the report and the proposed
directive; the coupling validates, predicts, corrects, and commits.

## 1. Ownership

| Block | Owner | Direction |
|---|---|---|
| `Drive::Bank` | Data bake | Read-only, immortal |
| `Drive::Directive` | Coupling commits; animation proposes | Kernel input |
| `Drive::ResolvedRow` | Kernel, per limb, per tick | Kernel internal; echoed for replay |
| `Drive::PlantState` / `Drive::PlantSet` | Kernel | Persistent across ticks |
| `MotionQuery` | Kernel | Kernel -> animation |
| `MotionReport` | Animation | Animation -> coupling -> kernel |
| `MotionLedgerState` | Coupling | Coupling -> host/replay |
| `Drive::EnergyLedger`, `AngularLedger` | Kernel | Kernel -> report/replay |

The kernel never writes pose. The animation never writes canonical state, contact, or the committed directive. The
coupling writes neither body state nor pose; it writes the directive slot, prediction, correction, and the ledgers.

## 2. Quantization

| Quantity | Type | Quantum |
|---|---|---|
| Position, anchor, root, pose translation | `MotionPosition` | 1/4096 m, 20.12, range [-128, 128) m |
| Speed, surface velocity | `MotionSpeed` | 1/65536 m/s, 16.16 |
| Angle, yaw rate | `MotionAngle` | 1/65536 rad, 16.16 |
| Direction axis | `int16` | Q0.15 |
| Ratio, load share, confidence, weight | `MotionFraction` | Q0.15 |
| Normal force | `MotionForce` | 1/1024 N |
| Impulse | `MotionImpulse` | 1/65536 kg m/s |
| Curve sample | `int32` | Q16 signed |
| Work | `int64` | 1/1024 J |

All blocks store explicit padding where needed so a byte-wise compare and a replay hash do not depend on the compiler.
A reserved field is zero.

## 3. The drive directive

The directive is the authoritative selection and plan for one tick. The animation proposes it; the coupling validates
and commits it; the kernel applies it.

```text
Tick                    the tick the directive is for
PlanId                  the committed plan id; 0 on a bootstrap directive
PlanValidFrom/To        the plan's validity interval, inclusive/exclusive
LeaseTicks              the lease length; 0 when not leased
AnimationCount          0..MaxActiveAnims
AnimationId[]           numeric animation ids, nonzero, sorted
AnimationWeightQ16[]    Q16 weights, sum <= 65536; missing rows are zero and are not renormalized
LimbCount              0..MaxDriveLimbs
ContactIndex[]          the active contact index per limb
ContactValidMask        bit per limb: ContactIndex is valid
ReleaseTick[]           the exclusive end of the plant window per limb
ReleaseValidMask        bit per limb: ReleaseTick is valid
Flags                   Valid, Bootstrap, Lease, Refresh, Rejected
```

A directive is executable only when `Flags` carries `Valid`, the plan window contains the tick, and the animation
count, weights, contact indices, and release ticks pass validation. A draft, a predicted directive, or a client-local
directive never reaches the kernel. The kernel records the applied directive in the query and the replay bundle.

`MaxActiveAnims = 4`, `MaxDriveLimbs = 8`. The directive is a POD block with no names.

## 4. The resolved row

The kernel resolves the directive and the bank into one row per limb. The resolved row is kernel-internal; the report
echoes it for replay and diagnostics.

```text
Valid                  1 when at least one row contributes with a nonzero weight
LimbChannel            the limb channel
ContactIndex           the active contact index
RowCount               0..MaxActiveAnims
RowIndex[]             the bank row indices that contributed
RowWeightQ16[]         the matching Q16 weights
WeightSumQ16           the sum of the contributing weights, <= 65536
NetImpulseX/Y/Z        the blended G(1) * impulse vector, 1/65536 kg m/s
OnsetTicks             the weighted onset, rounded
WindowTicks            the weighted stance fallback, rounded
CurveSamples[]         the blended cumulative G at MaxCurveIntervals + 1 positions, Q16 signed
FrictionQ16            the max row friction demand, Q16
Flags                  MissingRow, WeightClipped, ContactIndexChanged
```

The curve samples are the runtime form of `G(s)`. The bake resamples the authored shape at `s = i / 16`; the kernel
interpolates. The last tick takes the remainder, so the sampled curve cannot drift the net.

## 5. The plant set

The plant set is the kernel's persistent per-limb contact state. It is not a field of `CanonicalState`.

```text
PlantSet
  Count                  active limb channels
  NextPlantId            monotonic id, first plant is 1
  Limbs[MaxLimbs]        PlantState

PlantState
  PlantId                monotonic; 0 means no plant
  LimbChannel / ContactIndex
  LimbClock              ticks since the first loaded tick
  OnsetTicks             sampled at the first loaded tick
  EnableTick             first tick with LimbClock >= OnsetTicks
  ReleaseTick            exclusive end of the drive window
  RemainingX/Y/Z         undelivered net impulse, 1/65536 kg m/s
  AuthoredX/Y/Z          the net impulse sampled at the enable tick
  DeliveredX/Y/Z         signed delivered impulse
  CurveSamples[]         the blended cumulative sampled at the enable tick
  RowIndex[] / RowWeightQ16[]  the captured active rows and weights
  Enabled, Sliding, WindupMiss, ImpulseShort, FrictionClip, GripDemand
```

A plant captures the resolved rows at its first loaded tick. A later directive does not rewrite an open plant. The
contact index in the plant and the directive must agree; a change closes the plant and opens a new one on the next
confirmed contact.

## 6. Motion query

The kernel writes the query after state N. It is read-only to the animation.

```text
Tick, DeltaMicroseconds
Body block: PositionX/Y/Z, VelocityX/Y/Z, FacingX/Y, YawRate, MassGrams
Tick kind, state epoch, mode epoch, field epoch, skeleton id, snapshot age
Host probe hash, snapshot hash
Applied DriveDirective
PlantSet (per-limb record)
Contact points, contact frames, supports, load share, CoP, normal load
Intent: unit direction, magnitude, movement held, turn request
Phase/pattern: epoch, body and limb phase, pattern id, contact regime, direction, terrain
Aim yaw, torso yaw, gravity
Trajectory, environment heights/proxies, required/excluded tags
```

The query has one body block. It does not carry a legacy drive-plan view or a duplicate set of body fields. The
applied directive is the only drive selection the animation reads.

## 7. Motion report

The animation writes the report after pose N. The coupling corrects and commits; the kernel reads the next committed
directive, not the report's proposal directly.

```text
Tick
Pose: joint count and caller-owned local pose buffer
Root delta, distance delta, root delta yaw, root-bone yaw offset
Balance projection, minimum foot height, foot-slip ratio
Phase: epoch, body and limb phase, confidence, phase rate, pattern id, contact regime, direction, terrain
Contact plan: the draft for N+1, including contact indices and release ticks
Anchors: world anchor, age, plant id, release reason, absolute slip
Per-limb force echo: plant id, contact index, remaining, delivered, normal load, traction, transmission, flags
Proposed DriveDirective for N+1
Quality flags, prediction debt, contact holes
Energy and angular summaries
Pose correction, pose root offset, display-root residual
```

The force echo is read-only; the animation copies the kernel's numbers. The proposed directive is a proposal, not a
body write. The coupling validates it, commits it, or keeps the previous committed directive.

## 8. The motion ledger

The coupling owns the ledger:

```text
AppliedDirectiveId, ProposedDirectiveId
TickKind (Replan/Lease), plan state, validity, lease
Phase epoch, field epoch, skeleton id
Prediction flags, anchor error, prediction debt/repay
Pose correction (bounded), contact correction (next tick)
Contact holes, released anchor mask, snapshot age
```

The ledger contains no canonical body state. It is not a second displacement writer.

## 9. Validation

A directive passes when:

- `AnimationCount <= MaxActiveAnims`, every id is nonzero and unique, every weight is in `[0, 65536]`, and the sum is
  `<= 65536`;
- `LimbCount <= MaxDriveLimbs`, each valid `ContactIndex` is in the binding's range, and each `ReleaseTick` is
  strictly after the current tick when valid;
- the plan window is nonempty and at most `MaxPlanHorizon`, and a non-bootstrap directive carries `Valid`;
- the plan id, lease, and flags are self-consistent.

A report passes when:

- `PoseJointCount <= MaxPoseJoints`, pose buffer capacity matches the count;
- `LimbCount <= MaxDriveLimbs`, the per-limb record is non-negative and consistent;
- the proposed directive passes the directive rules;
- the contact plan passes its own capacity and schedule rules.

A query passes when:

- the body block is finite and quantized;
- the counts are within capacity;
- the applied directive is valid and its window contains the query tick;
- the contact load and support evidence match their hashes and capacities.

## 10. Capacities

| Constant | Value | Use |
|---|---|---|
| `MaxDriveLimbs` | 8 | Per-limb channels |
| `MaxActiveAnims` | 4 | Active animation weights in a directive |
| `MaxCurveIntervals` | 16 | Curve samples are 17 Q16 values |
| `MaxPlanHorizon` | 64 | Plan validity and lease |
| `MaxPoseJoints` | 128 | Pose buffer |
| `MaxContactPoints` | 32 | 8 limbs x 4 sole points |
| `MaxContactFrames` | 32 | One frame per sole point |
| `MaxMotionSupports` | 8 | One support plane per loaded limb |
| `MaxEnvironmentProxies` | 8 | Environment footprint |
| `MaxTrajectorySamples` | 8 | Reachable trajectory |
| `MaxContactHoles` | 16 | Contact-hole records |
| `MaxContactIndices` | 4 | Per-part contact segments |

## Related documents

- [Drive model](DriveModel.md): the directive, the resolved row, and the plant.
- [Coupling](Coupling.md): the directive slot, prediction, and correction.
- [Frame pipeline](FramePipeline.md): the tick order and data age.
- [Project config](../Reference/ProjectConfig.md): contact indices and stance windows.
- [LdfSchema](../Reference/LdfSchema.md): the bank the directive addresses.
