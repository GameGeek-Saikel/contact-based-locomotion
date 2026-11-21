# Physics-coupled motion field (PCMF)

This page specifies the target animation architecture. The reference implementation is a comparison baseline, not the design.

The PCMF is one contact-constrained motion field. It replaces the clip database search plus foot-lock, display-grounding, and ground-rebase patches with:

1. a compact field of phase-parameterized motion primitives,
2. a kernel-predicted, force-limited query,
3. one contact-constrained pose solve, and
4. per-limb force feedback from the physical kernel.

The kernel remains the only body-displacement writer. The PCMF produces pose, a phase proposal, anchors, and a report.

## Design requirements

| # | Requirement | PCMF response |
|---|---|---|
| 1 | Good results from little data | A compact field of canonical cycles and key poses, selected by continuous weights, not a per-frame database search. Planning reference: at most 20 cycles / 300 key poses / 2 MB and a 95% valid-cell fraction; quality within a declared delta of the baseline. This is not a gate. |
| 2 | Future performance reference: 100 characters, 1.5 ms field/solve animation CPU | Shared field, no per-character database, one FK, one contact pass, no per-tick allocation, LOD and deterministic job stagger. Planning reference 15 µs/character; not a gate. |
| 3 | Continuous and physics-authoritative | The kernel state and its force-limited trajectory are the query. The animation phase is a proposal; kernel contact/force is authoritative. One writer per quantity. |
| 4 | Kernel force/impulse as animation feedback | Motion contract carries per-limb normal/tangential force, impulse, load share, traction, windup, and slip. They drive pose and phase, never displacement. |
| 5 | Physical terrain response | Support planes, step height, and surface normal enter the field and the contact solve. Foot pitch/roll, body lean, pelvis shift, and reach are constraints, not post-hoc corrections. |

## Architecture and ownership

```text
input -> contact program / authority
      -> kernel step: body state, contact schedule, per-limb force/impulse
      -> MotionMotion query: state + reachable trajectory + force/contact envelope
      -> PCMF: field weights -> base pose -> contact-constrained solve -> pose
      -> MotionMotion report: phase proposal, anchors, actual root delta, slip, quality
      -> coupling: predict N*, correct against N, bounded pose/contact correction
      -> display pose
```

| Quantity | Owner | PCMF rule |
|---|---|---|
| Body position, velocity, facing, vertical height | Kernel | No animation or input write; height is a contact/step plan, not a host snap |
| Contact schedule, normal/tangential force, impulse | Kernel | Detected from geometry/load; animation phase is a proposal, not a veto |
| Skeleton pose, joint transforms | PCMF | Bounded pose offsets; never writes canonical state |
| Foot phase proposal, anchors | PCMF | World anchors while planted; released on contact loss; no silent stretch |
| Root delta / body travel | PCMF report | Actual evaluated root travel, not authored speed x playback |
| Plan slots | PCMF + coupling | Draft for `N+1`; committed plan is the only executable plan |
| Display root | Display stage | `DisplayRootResidual` on top of the canonical body proxy; bounded and ledgered; never canonical |
| Coupling mode, prediction, ledger | Coupling | Read-only to canonical state; bounded corrections only |

## Motion field representation

### Control vector

The field is evaluated at a normalized control point

\[
z = \big[
v_b,\ \omega,\ v_{\mathrm{lat}},\ \dot\phi,\ \phi,\ n_s,\ h_s,\ e_{\mathrm{path}},\ a_{\mathrm{aim}},
\lambda_1,\ldots,\lambda_L,\ f_1,\ldots,f_L,\ s
\big],
\]

where \(v_b\) is body speed, \(\omega\) yaw rate, \(v_{\mathrm{lat}}\) lateral velocity, \(\dot\phi\) phase rate, \(n_s\) support normal, \(h_s\) step height, \(e_{\mathrm{path}}\) future path samples in the body/aim frame, \(a_{\mathrm{aim}}\) aim yaw, \(\lambda_l\) per-limb load share, \(f_l\) per-limb force/impulse summary, and \(s\) style parameters. Each dimension is normalized by a fixed mean and standard deviation; the normalization is part of the field asset.

### Primitives

The field contains \(K\) primitives. Primitive \(i\) is

\[
\Phi_i(\phi) = \big(P_i(\phi),\ c_i(\phi),\ r_i(\phi),\ a_i\big),
\]

where \(P_i(\phi)\) is a phase-parameterized pose, \(c_i(\phi)\in\{0,1\}^L\) the contact schedule, \(r_i(\phi)\) the root/limb target trajectory, and \(a_i\) a style anchor. A primitive is a canonical cycle (idle, walk, jog, run, turn, strafe, start, stop) or a key pose with a phase interval; the set is chosen by a coverage grid, not by terrain.

The pose is stored in a compact basis \(B\in\mathbb{R}^{J\times d}\), \(d\ll J\), with coefficients \(C_i(\phi)\in\mathbb{R}^{d}\):

\[
P_i(\phi) = B\,C_i(\phi) + \bar P,
\]

where \(\bar P\) is the mean pose. The basis and coefficients are shared; a character stores only its skeleton bind data and per-character state. The initial budget is \(K\le20\), at most 300 key poses, and at most 2 MB per field.

### Weights and blending

For control point \(z\), the primitive weights are

\[
w_i(z) = \frac{\exp\!\left(-\|W(z-z_i)\|_2^2/\tau\right)}
{\sum_{j=1}^{K}\exp\!\left(-\|W(z-z_j)\|_2^2/\tau\right)},
\]

with a diagonal or learned metric \(W\), temperature \(\tau\), and a top-\(k\) cutoff to keep the cost bounded. \(z_i\) is the control anchor of primitive \(i\). Weights are smoothed over a short window and phase-warped so a phase change does not switch the pose discontinuously.

The contact pattern is **discrete**. The field first selects a pattern (walk, jog, run, turn, strafe-left/right, stop, stair-up/down, flight) from a small set with hysteresis:

\[
p_t = \operatorname{SelectPattern}(z_t,\ p_{t-1};\ \text{hysteresis}),
\]

then it blends only poses/targets inside that pattern:

\[
P^0 = \sum_i w_i P_i(\phi), \qquad
r^0 = \sum_i w_i r_i(\phi), \qquad
c = \operatorname{contact}(p_t).
\]

Pose weights never multiply support bits into fractional contact. A pattern change is a contact event with a bounded transition; it drafts a new plan, and the phase/plan epoch advances only when the new plan is committed with a changed support schedule. This is a continuous pose field plus a discrete contact manifold, not a nearest-frame lookup. The field is O(\(K d\)) for weights and O(\(J d\)) for the pose; both are independent of any database size. See [Phase model](PhaseModel.md) and [Field asset](FieldAsset.md).

## Kernel-predicted query

The query is generated by the kernel after the canonical write, not reconstructed from input. It contains:

- current canonical state (position, velocity, facing, vertical height, contact summary);
- a reachable trajectory for the next \(H\) samples;
- per-limb contact state, force, impulse, load share, traction, windup, and slip;
- support planes with point, normal, surface velocity, friction, and confidence;
- per-point contact frames (frame id, plane id, sole-point index, point, normal, gradient);
- environment height/step data and aim/torso target;
- phase epoch/pattern, applied and proposed plan ids, plan validity/lease, per-limb plan/confidence, and `FootVelocitySource`/`AuthorityTag`;
- `ExpectedNormalImpulse`/`ExpectedLoadShare` per planned stance limb/tick and `PreContactImpulse` requests;
- `FieldEpoch`, `SkeletonId`, saturation, and reachability flags.

The trajectory is integrated from the current state under the physical envelope, not from a target curve:

\[
v_{k+1} = \operatorname{clip}\!\left(v_k + a_k\,\Delta t,\ v_{\min},\ v_{\max}\right),
\]

\[
a_k \le \min\!\left(a_{\mathrm{servo}},\ \mu_{\mathrm{eff}}N/m,\ a_{\mathrm{power}},\ a_{\mathrm{contact}}\right),\qquad
a_{\mathrm{power}}=
\begin{cases}
P/(m v_k), & v_k \ge v_\epsilon,\\
a_{\mathrm{servo}}, & v_k < v_\epsilon,
\end{cases}
\]

with slope/gravity feed-forward and the actual contact schedule. The turn limit comes from the available traction:

\[
|\omega_{k+1}-\omega_k| \le
\begin{cases}
a_{\mathrm{turn}}\Delta t / v_k, & v_k \ge v_\epsilon,\\
\omega_{\mathrm{stand}}, & v_k < v_\epsilon,
\end{cases}
\]

not from a configured turn rate. \(v_\epsilon\) is a profile-declared speed floor (0.1 m/s by default), not an epsilon tuned per frame. At standstill the power limit is inactive, the turn branch uses \(\omega_{\mathrm{stand}}\) from the turn-in-place profile, and a start or reverse-start request uses \(a_{\mathrm{servo}}\) with a signed direction change; no expression divides by zero. If the wish exceeds the envelope, the sample is clipped and flagged `Saturated`; the field receives the reachable state, not an impossible target.

The query is solver-authored and carries `StateTick` and a mode epoch so the animation can prove freshness. The host hint block (search tags, playback hints, style) is separated from physical fields.

## Per-tick computation

The pipeline is fixed and allocation-free after initialization.

### 1. Build the control point

From the query, compute body-frame velocity, yaw rate, lateral velocity, phase rate, support normal, step height, path samples, aim, per-limb load/force summaries, and style. Normalize to \(z_t\). The phase is predicted from the previous phase and the kernel contact timing, not reset on a clip switch.

### 2. Evaluate the field

Select a discrete contact pattern \(p_t\) (hysteresis), then compute weights \(w_i(z_t)\), take the top \(k\), and blend the base pose \(P^0\) and root/limb targets \(r^0\). On a `ReplanTick`, build the contact plan draft for the next tick (footholds, support schedule, contact frames) from the selected pattern; the coupling layer validates it against the corrected report and commits at the tick boundary. On a `LeaseTick`, skip the draft/commit and carry the committed lease. The PCMF never commits. The applied plan for the current tick was committed at the previous tick boundary (or is leased from the last evaluated tick) and is the only plan used by the solve and the kernel; see [Contact plan](ContactPlan.md). The field proposes phase \(\phi_t\); the kernel's contact state is authoritative, and a mismatch is reported. A refresh keeps the plan id and phase epoch; a committed change releases only the changed anchors.

### 3. Contact-constrained solve

Solve for joint offsets \(\Delta q\), foot targets \(y_l\), and torso/aim yaw \(\psi\):

\[
\min_{\Delta q,\{y_l\},\psi}
\|W_p(P(\Delta q)-P^0)\|^2
+ \lambda_a\sum_l \|y_l-a_l\|^2
+ \lambda_s\sum_l \left(n_l^\top (y_l-p_l)\right)^2
+ \lambda_h(h-h_s)^2
+ \lambda_\psi\|\psi-\psi_{\mathrm{aim}}\|^2
+ \lambda_f\|F(\Delta q)-F_{\mathrm{target}}\|^2,
\]

subject to

\[
\begin{aligned}
q_{\min} &\le q+\Delta q \le q_{\max},\\
\|y_l - o_l\| &\le \ell_l,\\
n_l^\top (y_l-p_l) &\ge -\varepsilon_{\mathrm{skin}},\\
a_l &= \text{world anchor of a confirmed contact},\\
\mathrm{CoP}_{\mathrm{load}} &\in \mathcal{P}_l \quad \text{(from the load QP; no moment equation)},\\
h &= \min_{l,j}\left(n_l^\top p_{l,j}\right)+h_{\mathrm{pelvis}}\ \text{(lowest valid sole point; reach-clamped)},\\
\psi &= \text{distributed over pelvis/spine/neck/head}.
\end{aligned}
\]

Here \(F(\Delta q)\) is the pose's per-limb force response, \(a_l\) the stable world anchor, \(p_{l,j}\) the valid sole point \(j\) of limb \(l\), \(o_l\) the limb origin, \(\ell_l\) the reach, \(h_{\mathrm{pelvis}}\) the pelvis height, and \(\mathcal{P}_l\) the support polytope.

The support geometry is per limb, not a single plane:

- The valid sole point set \(C_l=\{c_{l,j}\}\) and its contact frame (point, normal, gradient, frame id) come from the committed plan and the kernel query.
- The support polytope \(\mathcal{P}_l=\operatorname{conv}(C_l)\) is projected on the contact frame. The CoP must lie inside it; a non-planar patch uses the plane gradient to evaluate each sole point.
- The foot target \(y_l\) is projected into the contact frame; the root height uses the lowest valid sole point, not the lowest plane point. A higher support bends the higher limb instead of overextending the lower one.
- If the polytope or CoP is infeasible, the solver releases the lowest-priority contact and reports the reason; it never silently moves the root off the support.

The solve is deterministic:
- `dq` is a vector of local joint rotations/translations.
- `P(dq)` uses per-limb analytic FK/Jacobians during iterations; one **full global FK** is evaluated after all constraints.
- `F(dq)` is linearized as `F0 + J_F dq`, where `J_F` is the limb force/load-transfer Jacobian; the final force is evaluated once at the final pose. The force response model is defined in §4.
- Hard constraints: joint limits, non-penetration/skin, and a confirmed anchor. Support constraints: the support polytope/CoP. Soft constraints: reach/root height, aim, force response, pose prior.
- Priority: hard > confirmed anchor + support polytope/CoP > reach/root height > torso/aim > force response > pose prior. A hard infeasibility releases the lowest-priority anchor or aim and reports; it never silently violates a joint limit or the support polytope.
- Warm start from the previous pose; fixed iteration count/order; tie-break by lower limb/joint id; no wall clock. A residual above the profile threshold sets `SolveFailed` and falls back to the last valid pose/anchors.
- Two-bone IK is the inner solve per limb; an unreachable target moves on the support plane, not a silent clamp. A contact-plane or polytope violation releases the anchor and reports an explicit event.

An anchor release is a first-class event, not a silent state change. It carries the limb, tick, old/new anchor, reason code, and solver residual. The reason codes are `ContactLost`, `PlanChanged`, `ReachLimit`, `SupportPolytope`, `SlipLimit`, `PhaseConflict`, `RollReseat`, `SolveFailed`, `Teleport`, and `PlanExpired`. A release caused by a committed plan change also increments the plan epoch; a roll reseat carries the accumulated slip and does not reset it.

The solve order is:

```text
root from kernel state (no independent root variable)
  -> per-limb contact target (support plane + anchor + phase)
  -> foot and toe/heel orientation
  -> two-bone IK with joint limits and pole
  -> residual projection (reach, penetration, root height)
  -> torso/aim yaw distribution
  -> force-response offsets
  -> transition decay
  -> one FK
  -> final pose + report
```

There is exactly one FK pass after all constraints. The solve has no independent root offset `delta_r`. A bounded `PoseCorrection` is applied after the solve, and the visible root is

```text
visible_root = canonical_body_proxy + PoseCorrection + DisplayRootResidual
```

`RootDelta` is canonical only. `PoseRootOffset` is reported separately, the total visible offset has per-tick and per-plant caps, and replay records all components. No component writes back to canonical state. Pose history, anchors, and the phase proposal survive rollback.

### 4. Force feedback

The kernel's per-limb force enters the solve as targets and offsets, never as a body translation:

| Force input | Pose/phase response | Clamp |
|---|---|---|
| Normal force / load share | Pelvis shift/roll, stance knee flexion, foot pitch/toe roll, torso counter-lean | Per-joint and root-offset limits; no horizontal root translation |
| Tangential force / impulse | Phase rate, foot placement timing, arm swing, torso pitch | Bounded phase rate; no body displacement |
| Force charge / windup / contact lag | Anticipatory crouch/lean, extension timing | Pose only; no root velocity |
| Slip speed / ratio | Grip, stance widening, pelvis drop, ankle torque | No root correction |
| Available traction / turn limit | Lean angle and maximum direction rate | Clamp to \(a_{\mathrm{turn}}/v\) |
| Contact loss / normal-force drop | Release phase/anchor, lift, swing recovery | Kernel force goes to zero; no support force retained |
| Support polygon / CoP | Balance pose, weight shift | Pose only |

`F(\Delta q)` is pose shaping only. It does not feed force back into the kernel or write body state; the causal loop is force -> phase -> foot velocity -> station boundary -> impulse. The response is filtered with a short low-pass and a deadband, and is a pure function of the query:

\[
\Delta P_f=\operatorname{clamp}\!\left(K_f\tilde f_l,\,-\Delta P_{\max},\,\Delta P_{\max}\right),\qquad
\dot\phi_f=\omega_0+K_\tau\tilde\tau_l,
\]

where \(\tilde f_l,\tilde\tau_l\) are filtered force/impulse summaries, \(K_f\) is the pose/force gain, \(K_\tau\) the phase-rate/force gain, and \(\omega_0\) the nominal phase rate. The animation never reads kernel internals directly; force arrives through the query. A force step must change pose/phase and must not change canonical position/velocity except through the kernel's own force.

### 5. Stability and loop budget

Three loops share the force/phase path: force changes phase rate and foot placement, phase rate drives the stance/swing foot model velocity, and foot velocity changes the kernel contact force. A fourth loop is the predictor-corrector: prediction error becomes debt, and debt adjusts the next contact input. Phase warp is a bounded inner loop.

For a limb, write the error plant in discrete time:

\[
x_{k+1}=A x_k + B u_k + E d_k,\qquad y_k=C x_k + n_k,
\]

where \(x=[e_f,e_\phi,e_v,D]^\top\) stacks force, phase, and foot-velocity error plus debt; \(u=[\Delta f,\Delta\dot\phi]^\top\) is the force/warp response; \(d\) is the intent/terrain disturbance; \(A\) is the error-transition matrix with diagonal decay \(1-\Delta t/\tau_f\) for force, \(1\) for phase and foot velocity, and \(1-\Delta t/T_{\mathrm{repay}}\) for debt; \(B\) maps \(u\) into force/phase; \(E\) maps the disturbance; and \(C\) selects the measured force, phase, and foot-velocity channels (debt is not measured). Here `dt` is one tick and all time constants are in ticks. This is a local design linearization, not an identified plant.

The scalar gains are defined from the documented force response. Let \(K_f\) be the pose offset per unit force (the force-response gain), \(K_\tau\) the phase-rate change per unit force summary, \(\omega_0\) the nominal phase rate, \(r_c\) the contact moment arm, \(v_{\mathrm{nom}}\) the nominal body speed, and \(k_c\) the local contact/foot-velocity stiffness:

| Gain | Definition | Documented source |
|---|---|---|
| \(K_{fp}\) | \(K_\tau r_c\) | force-response phase-rate term |
| \(K_{pv}\) | \(v_{\mathrm{nom}}/\omega_0\) | phase-to-foot model velocity, nominal stride |
| \(K_{vf}\) | \(k_c\), with \(k_c=1/K_f\) at the design point and bounded by friction/traction | force-response pose gain and contact cone |
| \(d_{\mathrm{sense}}\) | \(0\) when `SnapshotAge = 0`, otherwise \(1\) tick | query snapshot age |
| \(d_{\mathrm{filter}}\) | group delay of the force/phase low-pass, about \(\tau_f\) | filter table below |

At the design point \(g=K_{fp}K_{pv}K_{vf}\) and \(D=d_{\mathrm{sense}}+d_{\mathrm{filter}}+1\) ticks. The design requirements are \(g\le0.5\), phase margin at least \(45^\circ\), gain margin at least \(6\,\mathrm{dB}\), and delay margin at least 2 ticks. These margins are qualitative design targets until the plant is calibrated against measured force/phase/foot-velocity responses; no measured margin is claimed.

| Element | Default design value |
|---|---|
| Force/phase low-pass \(\tau_f\) | 2 ticks |
| Warp low-pass \(\tau_w\) | 4 ticks |
| Correction low-pass \(\tau_c\) | 2 ticks |
| Force deadband | 2% of body weight |
| Phase deadband | 1% of cycle |
| Warp rate limit | 0.02 cycle/tick, monotonic |

The predictor debt is bounded and repaid explicitly:

\[
D_{k+1}=\operatorname{clamp}\left(D_k+\Delta J_{\mathrm{pred}}-\Delta J_{\mathrm{actual}},-D_{\max},D_{\max}\right),\qquad
J_{\mathrm{repay},k}=\min\left(\frac{|D_k|}{T_{\mathrm{repay}}},\,r_{\max}J_{\mathrm{brake,max}}\right),
\]

with \(T_{\mathrm{repay}}=4\) ticks, profile-declared \(D_{\max}\) in kg*m/s, and dimensionless \(r_{\max}=0.25\) by default; \(J_{\mathrm{repay},k}\) is an impulse per tick. At the cap, anti-windup reduces the predicted impulse cap by \(1-|D_k|/D_{\max}\), freezes phase warp, and sets `DebtSaturated`; no further debt accrues. A correction never adds positive work beyond \(B_{\mathrm{pos}}\), and debt is clipped rather than hidden. If \(B_{\mathrm{pos}}=0\) and \(D\ne0\), the correction is clipped/carried and `DebtUnrepaid` is set; debt is never repaid by hidden energy. Contact loss, plan change, and teleport reset the debt and the warp integrator.

Step-response tests are required before a stability claim: a force step, a prediction-error step, a low-friction step, and contact loss. Each must settle without self-excitation, and the debt must return below its cap. The margins above are design requirements; no measured margin is claimed.

### 6. Torso/aim split

The lower body follows the kernel movement and contact plan. The upper body faces the aim target. The solve distributes the yaw difference across pelvis, spine, neck, and head within joint limits, with a per-joint weight. The aim target is a query field; it is not a hand-authored per-direction transition. This gives strafe and turn-in-place without a separate clip set.

### 7. Report and correction

The report carries the evaluated pose, the phase proposal, stable anchors, canonical root delta, `PoseRootOffset`/`PoseCorrection`, absolute slip and post-grace peak, contact confidence, `PreContactImpulseApplied`, `FootVelocitySource`, force-response offsets, and quality flags. It never reports authored speed x playback as travel. `PredictedReport` is a strict whitelist (contact state, anchor/foothold, support plane/frame id, phase/confidence, plan id/epoch, validity, reason bits); it does not contain pose, travel, slip, force, display, energy, or angular data.

The coupling predicts report \(N^*\) from the last actual report, state, intent, and applied plan, and uses it for the kernel's next contact/phase input. After the animation, it compares \(N^*\) with the actual report, applies a bounded pose correction before the shape snapshot, and sends a bounded contact/force correction forward. The kernel remains the only body writer; the correction cannot add net positive work.

## Display root

The canonical body proxy is the kernel position plus accounted height/facing. It is the only body location used by the query, contact, gameplay, and acceptance. The display root is:

\[
\text{visible root} = \text{canonical body proxy} + \text{PoseCorrection} + \text{DisplayRootResidual}.
\]

The residual is produced by one display stage from foot-ground mismatch, step smoothing, and contact roll. It is bounded per tick and per plant by the morphology profile, accumulated in `DisplayRootLedger`, and reported with its caps and flags. If a cap would be exceeded, the residual is clamped and flagged; it is never converted into canonical displacement. The residual cannot write canonical position, velocity, facing, height, query fields, support, contact, or anchors.

Replay records the residual, its per-tick and per-plant ledger, and the caps. The residual is applied after the pose solve and before the shape snapshot. The target has exactly one display-residual stage; stacked display grounding, ground rebase, and `--rm` root-motion offsets are legacy/debug paths, not the target and not acceptance evidence. See [Motion contract](Contract.md) and [PCMF acceptance gates](AnimationSystemReview.md).

## Data construction

The field is built offline:

1. Select canonical cycles and key poses by a coverage grid over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, and load.
2. Annotate per-limb contact (support/swing, plant/release), foot targets, root trajectory, and support planes.
3. Normalize phases, resample at the tick rate, and build the compact pose basis \(B\) and coefficients \(C_i(\phi)\).
4. Place control anchors \(z_i\) by k-means or a coverage optimizer; fit the metric \(W\) and temperature \(\tau\).
5. Build style anchors and the retarget map.
6. Evaluate quality-vs-clips and leave-one-clip-out; reject a field that misses the declared quality delta.

The planning reference is at most 20 cycles, 300 key poses, 2 MB, and a 95% valid-cell fraction; it is not a gate. Data efficiency is measured by the quality-vs-clips curve and the coverage grid, not by storing more frames.

## Performance and LOD

Field/solve-only planning reference; the planner is a separate 1-2 µs amortized line and is **not** in this table. This is not a total animation or frame budget.

| Stage | Budget per character per tick |
|---|---:|
| Query/control | 1 µs |
| Field weights | 4 µs |
| Pose decode + transition | 3 µs |
| Contact solve + IK | 4 µs |
| FK/report | 2 µs |
| Slack | 1 µs |
| **Field/solve total** | **15 µs** |

At 60 Hz, 100 characters at 1.5 ms field/solve animation CPU is a future planning reference, not a measured result. The field is shared; per-character state is pose, anchors, phase, history, and LOD. There is no per-character database search, no per-tick heap allocation, and no duplicate display-grounding pass. LOD may reduce pose rate, contact probes, or field top-k, but the kernel stays at 60 Hz for all characters. Searches/jobs are deterministic and staggered; p95 and p99 are measured, not just the average.

## Foot contact frame

A single plane per limb is not enough for a stair nosing, a ridge, or a rolled foot. The solve uses a **limb contact frame**:

- 4 sole points (toe/ball/heel/edges) with local positions;
- a support frame (point, normal, tangent, roll/pitch) fitted to the valid points;
- a plane gradient for a non-planar support patch;
- per-point penetration/float margins;
- toe/heel roll events with anchor re-seat, not a snap.

The foot target is the support frame/point set, not only the plane at the current pose. Root height uses the lowest valid support point plus pelvis height, reach-clamped. Absolute slip is measured in the contact plane (horizontal component plus gradient) or in 3D, and is normalized by foot length/stride for non-humanoid profiles; see [Foot slip metric](SlipMetric.md).

## Coverage, scale, and failure

The field asset defines coverage cells, reconstruction-error thresholds, a fallback cell, and a topology/retarget map; see [Field asset](FieldAsset.md). Coverage is weighted by the expected query distribution, and a cycle covers a direction only when it is authored for that direction or a validated mirror/rotation/retarget map covers it; the design does not assume eight directions from twenty cycles. Outside coverage, the solver holds the nearest valid pattern/pose and reports low confidence; it does not invent a pattern/foothold. A per-morphology profile scales step height, skin, slip, slope, and reach; fixed humanoid meters are defaults, not universal gates.

## Terrain and morphology

Support planes and step height come from the kernel. On a slope, the plane is tilted; on a stair, it is a tread. The contact solve projects the foot target onto the plane, rolls the foot, and moves the root/pelvis within reach. A swing arc clears the step edge by a phase-dependent lift. The field's terrain dimensions are support normal, step height, and the future ground path, so the same base prior covers flat, slope, stairs, and rough ground; rough/moving-platform acceptance is a separate gate.

The interface is per limb. Two, four, six, or eight channels share phase, anchor, plane, and force-site semantics. Gait is data: phase offsets, duty factors, stride, support polygon. A six-leg tripod is six channels with a phase pattern, not a solver branch; the reference test is a static stance slice, and dynamic multi-leg gait is future work. A non-humanoid asset needs a skeleton, a field prior, contact annotation, and a retarget map; the kernel and the solve do not need a species branch.

## Vertical channel and flight

Vertical height is an accounted support-height plan, not a ballistic trajectory. Ballistic flight, jump, fall, and landing impulse are out of scope for the target; a missing support holds or falls back rather than launching the body. The reference demo's gravity/airborne path is a reference/debug path, not target behavior. Horizontal support gaps (including run flight) carry horizontal momentum only.

## Dynamic multi-leg patterns

The reference six-leg test is a static stance slice through the budget/support/coupling path; it is not dynamic locomotion. Dynamic multi-leg gait is a phase-pattern family:

- **Tripod:** limbs split into two alternating sets, duty about 0.5.
- **Ripple/metachronal:** phase offsets spread across the limb set with duty above 0.5, so more than one limb is in support.
- **Wave:** a slower metachronal pattern with a larger support polygon.

Each pattern is data: phase offsets, duty factor, stride, support polygon, swing clearance, and a retarget map that assigns limb roles. The pattern composes with direction/aim and terrain as described in [Phase model](PhaseModel.md). A dynamic multi-leg gate must cover straight walk, turn, slope, reverse, support-gap count, and self-collision; the reference asset does not implement these gaits, so no dynamic non-humanoid result is claimed.

## Validation

| Area | Gate |
|---|---|
| Data | Planning reference: <=20 cycles / 300 key poses / 2 MB; 95% valid-cell fraction; quality within the declared delta; quality-vs-clips and leave-one-clip-out |
| Performance | Future planning reference: 100 characters at about 1.5 ms field/solve animation CPU plus planner; 15 µs/character; one FK; no per-tick allocation; shared field; declared LOD; not a hard gate |
| Authority | Input-off and backend-swap: kernel state unchanged; animation cannot write canonical state; phase cannot veto a valid kernel contact |
| Force | Per-leg force step changes pose/phase without body displacement; no feedback oscillation; force-response latency bounded |
| Terrain | Flat, 12/22/32 degree slopes, 0.18 m stairs, platform, ridge/beam, rough, moving platform; bounded slip, penetration, floating, reach, lean; no teleport/limb stretch |
| Continuity | Contact survives transitions and turns; no unclassified contact hole, foot snap, or phase flicker; contact holes reported by rate, impulse, and duration |
| Plan lifecycle | Tick N executes the committed plan from N-1; refresh keeps id/epoch/anchors; a committed change releases only changed anchors; lease covers LOD-skipped ticks |
| Display root | One residual stage; per-tick/per-plant caps and ledger hold; residual is in replay; canonical state unchanged |
| Determinism | Same inputs/field produce the same pose, report, and display residual; no wall clock; fixed iteration order |
| Independent validation | Golden scenes, A/B, blind visual comparison, independent validator; `--rm` and borrowed grounding disabled |

Implementation starts when the data, performance, terrain, and force gates pass and an independent validator signs off. The borrowed Motion Matching demo is not the PCMF and is not the acceptance target.

## Legacy baseline

The reference demo currently uses Motion Matching plus foot lock, display grounding, and ground rebase to keep the kernel playable. Those components are borrowed; they are not the architecture described here. They remain useful as a comparison baseline, but they do not set the data model, the control vector, the latency contract, or the performance target. Display grounding from that stack and the `--rm` root-motion path are debug/comparison paths: they are outside target authority, replay, and acceptance, and acceptance runs with both disabled. The PCMF is the target that replaces them.

## Related documents

- [PCMF acceptance gates](AnimationSystemReview.md): gates for a prototype.
- [Positioning](Positioning.md): claim boundary and target architecture.
- [Overview](Overview.md): layers and ownership.
- [Kernel](Kernel.md): physical state, contact, and coupling contract.
- [Coupling](Coupling.md): query/motion report, schedule, prediction, ledger.
- [Latency](Latency.md): predictor-corrector.
- [Performance budget](../Reference/PerformanceBudget.md): kernel measurements and PCMF budget.
- [Research: motion matching](../Research/motion-matching.md): algorithm background.
- [Research: AAA locomotion](../Research/aaa-locomotion-and-mm.md): reference directions.
