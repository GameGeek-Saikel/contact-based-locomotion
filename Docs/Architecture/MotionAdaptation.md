# Physics-coupled motion field

The physics-coupled motion field (PCMF) is the animation layer: one contact-constrained pose solve per tick that
turns the kernel query into pose, a phase proposal, anchors, a plan draft, and a report. This page specifies it;
[Animation layer](Animation.md) is the summary and [PCMF acceptance gates](AnimationSystemReview.md) the evidence.

A humanoid field with two-limb contact is the reference implementation; the representation and equations below are
the specification.

## 1. Boundary

| Component | Rule |
|---|---|
| Kernel | Writes position, velocity, contact, load, friction, height, and facing; the PCMF writes joint transforms only |
| Plan, phase | Proposals: a confirmed plant wins, no plan invents support, and a proposal cannot veto a confirmed plant |
| Force response | Shapes pose and phase: it never becomes an impulse on the body |

The type boundary is [Motion contract](Contract.md); the stage is 19 of [Frame pipeline](FramePipeline.md).

## 2. Control vector

```text
z = [ v_b, w, v_lat, dphi, phi, n_s, h_s, e_path, a_aim, lambda_l, f_l, s ]
```

Body state supplies speed, yaw rate, and lateral velocity; the proposal supplies phase rate and body phase; the
query supplies support normal, step height, path samples, aim yaw, and the per-limb load share, signed delivered impulse,
remaining impulse, and normal load; the host-hint block supplies style. Each dimension is normalized by a fixed mean and standard
deviation carried in the field asset.

The prototype evaluates nine dimensions: speed, yaw rate, lateral velocity, aim offset, support tilt, step height,
load asymmetry, phase rate, and signed forward velocity. No dimension is a setpoint.

## 3. Primitives and the shared basis

Primitive `i` is `Phi_i(phi) = (P_i(phi), r_i(phi), a_i)`: a phase-parameterized local pose, a root and limb target
trajectory, and a style anchor. A primitive carries no contact bits, because the pattern owns support and a pose
weight never multiplies a support bit. It is a canonical cycle (idle, walk, run, turn, strafe, start, stop) or
a key pose with a phase interval, chosen by a coverage grid over the control space.

```text
P_i(phi) = B C_i(phi) + P_mean          B is J x d, d << J
```

`B` and `P_mean` are shared by every primitive and every character; a character stores its bind skeleton and its
own state. The prototype stores a full local pose at each of up to 8 phase keys instead, with at most 20
primitives. The basis bounds the asset: at most 2 MB, 20 cycles, and 300 key poses.

## 4. Weights, blending, and the discrete pattern

```text
w_i(z) = exp(-|W (z - z_i)|^2 / tau) / sum_j exp(-|W (z - z_j)|^2 / tau)
```

`W` is a diagonal metric, `tau` the temperature, and `z_i` the control anchor of primitive `i`. The top `k`
primitives are selected by `(distance, primitive id)` and renormalized under four rules: partition of unity within
one quantum; a top-k insertion that is hysteresis-gated or smoothed; regime gating that keeps a pose inside the
selected pattern family; and a phase warp that is monotonic and bounded, releasing the anchor as `PhaseConflict`.

Support is a discrete choice, and a pattern id is a `(regime, direction, terrain)` tuple. The animation's pattern
regime from the binding sets support timing and duty; direction sets foot placement and the torso target; terrain (flat, slope,
stair, rough, moving platform) sets the support frame, clearance, and foot roll. Each axis is selected with
hysteresis, and only tuples in the compatibility table are asserted; an incompatible tuple falls back in the order
terrain, direction, regime, then `flat/forward/walk`.

The contact program and the pattern are the single producer of the contact window. A pattern change drafts a plan
and is a bounded pose transition, 6 ticks in the prototype; [Phase model](PhaseModel.md) owns the window and the
events.

## 5. The contact plan and the release tick

The plan supplies the one timing value the drive reads, the release tick of each planned support span. For the
applied committed plan at tick `N`, `T_rem = max(ReleaseTick - N, 0) * dt` and the share is
`min(dt / max(T_rem, dt), 1)`: the drive's remaining window, over which [Drive model](DriveModel.md) section 5
spreads the remaining impulse.

| Event | Effect on the window |
|---|---|
| Draft for `N+1`, refresh, or lease | None; a draft has no authority on tick `N` and a plant in force keeps its release tick |
| Committed change | Re-bases on the first applied tick; a shorter window flushes the remainder at the friction cap, a longer one spreads it |
| No valid plan | The contact window of the selected pattern |

The delivered total is invariant across a window change, which [Drive numbers](DriveNumbers.md) gate G4 checks; a
plant that ends early voids the drive remainder as `ImpulseShort`.

## 6. The reachable-impulse query

The query is solver-authored from the post-step canonical state; each trajectory sample carries the impulse a plant
could still deliver rather than an acceleration request:

```text
J_k    <= min(remaining drive impulse, mu N dt)
v_k+1  =  clip(v_k + J_k / m, v_min, v_max)
```

A sample that reaches a bound is flagged `Saturated`, so the field receives a reachable speed, not an impossible
one.

| Block | Content |
|---|---|
| Per-limb | Contact, plant id, limb clock, remaining and delivered impulse, normal load, traction, slip, flags |
| Contact index, support | `ContactPointId` to limb, sole point, frame, plane, loaded bit; per-limb plane and per-point frame |
| Trajectory, plan, body | 8 samples of position, velocity, facing, contact mask, and reachable impulse; applied plan, applied and proposed ids, tick kind, validity, lease; body state and intent |

`StateEpoch`, `FieldEpoch`, `SkeletonId`, and `SnapshotAge` prove freshness, and a mismatched field or skeleton is
rejected before use. Capacities are in section 11.

## 7. The contact-constrained solve

The variables are joint offsets `dq`, foot targets `y_l`, and torso and aim yaw `psi`. There is no independent root
variable: the root comes from the kernel state, and a bounded pose correction is applied after the solve.

```text
min over dq, { y_l }, psi
    | W_p (P(dq) - P0) |^2 + l_a sum_l | y_l - a_l |^2        pose prior, anchor
  + l_s sum_l ( n_l . (y_l - p_l) )^2 + l_h ( h - h_s )^2     support plane, root height
  + l_psi | psi - psi_aim |^2 + l_f | F(dq) - F_t |^2         aim, force response
```

| Constraint | Form |
|---|---|
| Joint limits | `q_min <= q + dq <= q_max` |
| Reach, non-penetration | `abs(y_l - o_l) <= L_l`; `n_l . (y_l - p_l) >= -e_skin` |
| Anchor, support | `a_l` is the world anchor of a confirmed plant; the contact point of pressure stays inside the per-limb support polygon of the load solve |
| Root height | `h = min over l, j of n_l . p_l,j`, plus pelvis height, reach-clamped |

Priority runs from hard to soft: joint limits and non-penetration, the anchor and the support polygon, reach and
root height, aim, the force response, and the pose prior, with `psi` distributed over pelvis, spine, neck, and head.
A hard infeasibility releases the lowest priority anchor and reports; it never violates a joint limit silently.
Two-bone analytic IK is the inner solve per limb, `F(dq) = F0 + J_F dq` is evaluated once at the final pose, and
the solve warm-starts from the previous pose with fixed iterations, ties by lower limb and joint id, and no wall
clock. Exactly one global FK runs after all constraints; a residual above the threshold sets `SolveFailed` and
restores the last valid pose and anchors.

An anchor release is an event with a reason: `ContactLost`, `PlanChanged`, `ReachLimit`, `SupportPolytope`,
`SlipLimit`, `PhaseConflict`, `RollReseat`, `SolveFailed`, `Teleport`, `PlanExpired`. A committed plan change
releases only the limbs whose support or foothold changed; [foot slip metric](SlipMetric.md) owns the measurement.

## 8. Per-limb force response

The per-limb channel drives pose and phase, never displacement:

| Input | Response | Clamp |
|---|---|---|
| Normal load, load share | Pelvis shift and roll, stance knee flexion, foot pitch, torso counter-lean | Per-joint and pose-offset limits |
| Signed delivered impulse, limb clock | Phase rate, placement timing, arm swing, torso pitch, anticipatory crouch | Bounded phase rate, pose only |
| Traction, slip | Weight shift onto the loaded limb, stance width, pelvis drop, ankle roll | Pose, then anchor release |
| Contact loss | Release, lift, swing recovery | The kernel force is already zero |

```text
dP_f   = clamp(K_f * f~_l, -dP_max, dP_max)
dphi_f = w_0 + K_tau * tau~_l
```

`f~_l` and `tau~_l` are filtered per-limb summaries, `K_f` the pose gain, `K_tau` the phase-rate gain, and `w_0`
the nominal phase rate. The response is filtered, dead-banded, and clamped, and it is a pure function of the query.

| Stability target | Value | Status |
|---|---|---|
| Loop gain `g` | At most 0.5 | Open, not measured |
| Phase, gain, delay margin | 45 deg, 6 dB, 2 ticks | Open, not measured |
| Force, phase, offset filter | 2, 2, 4 ticks | Open, not measured |
| Dead bands | 2 percent of body weight, 1 percent of a cycle | Open, not measured |
| Warp limit | 0.02 cycle per tick, monotonic | A kernel bound |

Three loops share the path: force changes phase rate and placement, the phase rate moves the swing foot, and the
foot moves the kernel contact force. Saturated prediction debt freezes the phase warp and sets `DebtSaturated`;
[Latency](Latency.md) owns the debt. Four step tests gate the design: force, prediction error, low friction, and
contact loss, each of which must settle without self-excitation.

## 9. Terrain and morphology

Support normal, step height, and the future ground path enter the control point and the solve. On a slope the plane
is tilted; on a stair it is a tread. The solve projects the foot target onto the plane, rolls the foot, moves the
pelvis within reach, and clears the edge with a phase-dependent swing arc; a limb uses up to 4 sole points on one
plane, so a stair nosing or a rolled foot is a point set.

The interface is per limb and needs no species branch: two, four, six, or eight channels share the phase, anchor,
plane, and force-response semantics, and gait is data. A morphology profile scales step height, skin, slip, slope,
and reach; humanoid metres are defaults, not gates. Dynamic multi-leg gait is a phase-pattern family the reference
asset does not implement, and the six-leg test is a static stance slice.

## 10. Data construction

The field is built offline from annotated clips and rejected as a whole when it misses the declared quality.

| Step | Content |
|---|---|
| 1 | Select cycles and key poses by a coverage grid over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, and load |
| 2 | Annotate plant and release ticks, sole points, support planes, and provenance per clip |
| 3 | Normalize phase, resample at the tick rate, build `B` and `C_i(phi)` |
| 4 | Place the anchors `z_i`, then fit `W`, `tau`, the top-k, the compatibility table, the style anchors, and the retarget map |
| 5 | Measure coverage, reconstruction error, and contact-timing error on a holdout set |
| 6 | Compare with the source clips, leave one out, and reject a field that misses the delta |

The planning reference is at most 20 cycles, 300 key poses, and 2 MB, with a 95 percent valid-cell fraction and a
quality delta of at most 0.05 against the clips; none of them is a gate. [Field asset](FieldAsset.md) defines the
format, the cell metric, and the cycle-direction rule: a cycle covers a direction only when it was authored or
retargeted for it.

## 11. Capacities and performance

| Quantity | Capacity |
|---|---|
| Limbs `L`, contact points `P_c`, support planes `P_s` | 8, 32, 8 |
| Plan horizon `H`, trajectory samples `H_traj`, foothold candidates `K` | 64 ticks, 8, 4 per limb |
| Joints `J`, environment window `W`, contact holes | 128, 64, 16 |
| Field primitives, phase keys per primitive | 20, 8 |
| Shared basis dimension `d` | Open; below `J` |

An overflow rejects the whole block and nothing is truncated; layout, quantization, and reserved members are in
[Motion contract](Contract.md). At 60 Hz, 100 characters at about 1.5 ms of animation CPU is a planning reference,
not a measured result: 1 us for the query and control point, 4 us for the field weights, 3 us for the pose decode
and transition, 4 us for the contact solve and IK, 2 us for FK and the report, and 1 us of slack, so 15 us per
character. The field is shared, and per-character state is pose, anchors, phase, history, and LOD. The layer runs
one FK and one contact pass per character per tick, allocation-free after initialization, with a deterministic job
stagger; LOD may lower the pose rate, the top-k, or the swing-probe count. The end-to-end reference is in
[Performance budget](../Reference/PerformanceBudget.md).

## 12. Validation plan

Each area has one gate, one measurement, and one status; [PCMF acceptance gates](AnimationSystemReview.md) states
the measurement and the pass condition.

| Area | Gate | Status |
|---|---|---|
| Data | Coverage, reconstruction error, and quality against the clips | Open |
| Continuity | No unclassified contact hole, foot snap, or phase flicker | Open |
| Authority | Input-off and backend-swap leave the kernel state unchanged | Open |
| Force causality | A force step moves pose and phase and no displacement | Open |
| Terrain | Flat, slope, stair, platform, ridge, rough, and moving support | Open |
| Determinism | One decision record reproduces pose, report, and residual | Open |
| Performance | Field and solve CPU against the planning reference | Open |

A gate passes only with a recorded run on a named host, build, and scope; the borrowed Motion Matching backend is a
comparison, never evidence.

## Related documents

- [Animation layer](Animation.md), [PCMF acceptance gates](AnimationSystemReview.md), [status](Status.md).
- [Motion contract](Contract.md), [phase model](PhaseModel.md), [contact plan](ContactPlan.md).
- [Field asset](FieldAsset.md), [foot slip metric](SlipMetric.md), [latency](Latency.md).
- [Drive model](DriveModel.md), [drive numbers](DriveNumbers.md), [frame pipeline](FramePipeline.md).
- [Claim boundary](ClaimBoundary.md), [performance budget](../Reference/PerformanceBudget.md).
