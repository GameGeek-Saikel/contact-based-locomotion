# Host integration

What a host provides to CBL, what it must never do, and the order of the calls in one tick. The host owns the world, the
input devices, the collision geometry, and the animation backend; the kernel owns the body.

The kernel frame is L: `+X` forward, `+Y` right, `+Z` up, with gravity along `-Z`; the reference up axis is `+Z`.
A host converts its own axes with `Contacts::HostConvention`: Unreal is the identity map, while Unity and Godot use the
maps in [Coordinate system](../Reference/CoordinateSystem.md).

## 1. What the host provides

| Input | When | Contract |
|---|---|---|
| Raw input samples | Per tick, one window | Normalized axes, buttons, look-yaw delta; merged into one `InputSnapshot` |
| Contact probe evidence | Per tick, before the step | Current and previous contact snapshot, support normals, surface velocity, material ids, stable probe ids |
| Project tuning | At assembly | Material friction, gravity, medium, tick rate, stop speed, slip limit, terrain |
| External impulse | Per tick, when active | The resolved `ExternalImpulse` for the tick, from the profile preset program |
| Animation selection | Per tick, after the query | Active animation IDs, Q16 weights, contact indices, release ticks; proposed as a `DriveDirective` |
| Pose backend | Per tick, after the query | A pose buffer and a `MotionReport`; the host applies the pose |
| Display stage | Per render frame | `PoseCorrection` and `DisplayRootResidual`; never writes canonical state |

## 2. What the host must never do

- Write `CanonicalState` directly. Teleport, respawn, and network correction use the state ops and reset the working
  state; they do not poke position or velocity fields.
- Inject a speed, a target velocity, or a root-motion delta into the body. The row impulse is the only horizontal source.
- Author a drive value outside the profile. The host selects rows; it does not scale them.
- Run a directive that was not committed. A local, drafted, or predicted directive is not executable.
- Read `PoseCorrection` or `DisplayRootResidual` back into contact, support, anchors, or canonical state.
- Reuse a plant after a teleport or rollback. The plant set is part of the snapshot; restore it or reset it.

## 3. One tick

```text
1  sample the devices; merge the window into one InputSnapshot
2  build the intent: direction, magnitude, movement-input presence, turn
3  apply the committed DriveDirective for tick N
4  run the host probe; build the contact budget and the per-limb load
5  resolve the active rows into one ResolvedRow per limb
6  step the plants; sample onset, net impulse, and curve
7  serve the transition brake if the intent is empty or changed
8  serve the signed drive share per plant
9  run the cone, then gravity and the external impulse
10 integrate the fixed step; run collide-and-slide; write facing
11 write the query: state N, plants, applied directive, support, contact
12 predict the report for the animation
13 evaluate the animation pose from the query and the prediction
14 write the report; propose the directive for N+1
15 reconcile the prediction and the actual report; apply the bounded pose correction
16 commit the directive for N+1, or carry the lease
17 record the snapshot and the replay bundle
```

The host calls the kernel step once per physics tick. The submission tick may differ from the physics tick; the host
uses the closed-form step schedule, not an accumulator.

## 4. Contact evidence

The host is trusted for geometry and support, not for body state. Evidence passes when:

- every contact key is stable for the tick and matches the probe id;
- the normal is unit length and faces the reference up axis within the budget;
- the point lies inside the declared footprint and the limb's reach envelope;
- the surface velocity is finite and within `MaxSurfaceSpeed`;
- the per-limb load share sums to one within one quantum;
- the CoP lies inside the support polygon;
- the snapshot hash matches the query hash.

A rejected evidence set produces no propulsion and a quality flag. The host must not repair it by inventing a contact;
it holds the last confirmed support and requests a replan.

## 5. Directive handoff

The animation proposes the next directive; the coupling validates it and commits it. The host must not commit a
directive itself. On a replan tick the proposal is part of the report; on a lease tick the committed directive is
carried or extended, and the proposal is empty.

A host that does not run the PCMF may still provide a directive from a script, a replay, or a network message. The
directive must pass the same validation; the kernel does not accept a shortcut.

## 6. Teleport, respawn, and rollback

- Teleport and respawn: write the canonical state through the state ops, reset the working state and residuals, clear
  the plant set and the drive memory, release anchors, and prime the coupling with the new query.
- Rollback: restore the canonical state, the working state, the plant set, the drive memory, the facing state, the
  ledgers, the committed directive, and the animation decision record. Replay the input snapshots and the committed
  directives; do not replay a proposed directive.
- Network correction: apply a position correction only through the state ops. A velocity correction is not a legal
  host write; reconcile it through the drive authority or the transition brake, never by setting speed.

## 7. Replay

Record the input snapshot, the committed directive, the host probe evidence hash, the plant records, the drive memory,
the facing and energy ledgers, the animation decision record, the pose correction, and the display residual. A replay
of the same record must produce the same state hash and the same pose decision set.

## 8. Threading

- One actor's tick is single-threaded.
- Different actors may step in parallel; the step is a pure function of their own state and evidence.
- The bank and the field are read-only and may be shared.
- The contact snapshot is per actor or per batch; it is never mutated by the kernel step.
- A parallel host must keep the per-actor order inside the tick.

## 9. Failure handling

| Failure | Host action |
|---|---|
| Invalid bank | Reject the load; do not start the tick |
| Invalid directive | Keep the last committed directive; request a replan |
| Invalid evidence | Hold the last confirmed support; no propulsion; flag |
| Non-finite input | Fail closed; no drive; flag |
| Pose backend failure | Serve the last pose; keep the body state; flag |
| Display cap exceeded | Clamp; flag; keep canonical state |

## Related documents

- [Drive model](../Architecture/DriveModel.md): the channel the host drives.
- [Motion contract](../Architecture/Contract.md): the blocks the host passes.
- [C ABI](CAbi.md): the C surface.
- [Frame pipeline](../Architecture/FramePipeline.md): the tick order.
- [Kernel architecture](KernelArchitecture.md): the modules.
