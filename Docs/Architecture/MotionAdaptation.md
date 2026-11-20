# Physics-coupled motion field (PCMF)

This page specifies the target animation architecture. It is the architecture the project is building; it is not a report on the borrowed Motion Matching demo. The reference implementation is a baseline for comparison, not the design.

The PCMF is one contact-constrained motion field. It replaces the clip database search plus foot-lock, display-grounding, and ground-rebase patches with:

1. a compact field of phase-parameterized motion primitives,
2. a kernel-predicted, force-limited query,
3. one contact-constrained pose solve, and
4. per-limb force feedback from the physical kernel.

The kernel remains the only body-displacement writer. The PCMF produces pose, a phase proposal, anchors, and a report.

## Design requirements

| # | Requirement | PCMF response |
|---|---|---|
| 1 | Good results from little data | A compact field of canonical cycles and key poses, selected by continuous weights, not a per-frame database search. Initial gate: at most 20 cycles / 300 key poses / 2 MB, 95% coverage grid, quality within a declared review delta of the baseline. |
| 2 | 100 high-precision characters <=1.5 ms animation CPU | Shared field, no per-character database, one FK, one contact pass, no per-tick allocation, LOD and deterministic job stagger. Target 15 us/character. |
| 3 | Continuous and physics-authoritative | The kernel state and its force-limited trajectory are the query. The animation phase is a proposal; kernel contact/force is authoritative. One writer per quantity. |
| 4 | Kernel force/impulse as animation feedback | Contract v2 carries per-limb normal/tangential force, impulse, load share, traction, windup, and slip. They drive pose and phase, never displacement. |
| 5 | Physical terrain response | Support planes, step height, and surface normal enter the field and the contact solve. Foot pitch/roll, body lean, pelvis shift, and reach are constraints, not post-hoc corrections. |

## Architecture and ownership

```text
input -> contact program / authority
      -> kernel step: body state, contact schedule, per-limb force/impulse
      -> MotionQuery v2: state + reachable trajectory + force/contact envelope
      -> PCMF: field weights -> base pose -> contact-constrained solve -> pose
      -> MotionReport v2: phase proposal, anchors, actual root delta, slip, quality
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

Pose weights never multiply support bits into fractional contact. A pattern change is a contact event with a bounded transition; the phase/plan epoch advances. This is a continuous pose field plus a discrete contact manifold, not a nearest-frame lookup. The field is O(\(K d\)) for weights and O(\(J d\)) for the pose; both are independent of any database size. See [Phase model](PhaseModel.md) and [Field asset](FieldAsset.md).

## Kernel-predicted query

The query is generated by the kernel after the canonical write, not reconstructed from input. It contains:

- current canonical state (position, velocity, facing, vertical height, contact summary);
- a reachable trajectory for the next \(H\) samples;
- per-limb contact state, force, impulse, load share, traction, windup, and slip;
- support planes with point, normal, surface velocity, friction, and confidence;
- environment height/step data and aim/torso target;
- phase epoch/pattern, contact-plan id and per-limb plan/confidence;
- saturation and reachability flags.

The trajectory is integrated from the current state under the physical envelope, not from a target curve:

\[
v_{k+1} = \operatorname{clip}\!\left(v_k + a_k\,\Delta t,\ v_{\min},\ v_{\max}\right),
\]

\[
a_k \le \min\!\left(a_{\mathrm{servo}},\ \mu_{\mathrm{eff}}N/m,\ P/(m v_k),\ a_{\mathrm{contact}}\right),
\]

with slope/gravity feed-forward and the actual contact schedule. The turn limit comes from the available traction, \( |\omega_{k+1}-\omega_k| \le a_{\mathrm{turn}}\Delta t / v_k\), not from a configured turn rate. If the wish exceeds the envelope, the sample is clipped and flagged `Saturated`; the field receives the reachable state, not an impossible target.

The query is solver-authored and carries `StateTick` and a mode epoch so the animation can prove freshness. The host hint block (search tags, playback hints, style) is separated from physical fields.

## Per-tick computation

The pipeline is fixed and allocation-free after initialization.

### 1. Build the control point

From the query, compute body-frame velocity, yaw rate, lateral velocity, phase rate, support normal, step height, path samples, aim, per-limb load/force summaries, and style. Normalize to \(z_t\). The phase is predicted from the previous phase and the kernel contact timing, not reset on a clip switch.

### 2. Evaluate the field

Select a discrete contact pattern \(p_t\) (hysteresis), then compute weights \(w_i(z_t)\), take the top \(k\), and blend the base pose \(P^0\) and root/limb targets \(r^0\). Build/refresh the contact plan (footholds, support schedule) for the selected pattern; see [Contact plan](ContactPlan.md). The field proposes phase \(\phi_t\); the kernel's contact state is authoritative, and a mismatch is reported.

### 3. Contact-constrained solve

Solve for joint offsets \(\Delta q\), root offset \(\delta r\), foot targets \(y_l\), and torso/aim yaw \(\psi\):

\[
\min_{\Delta q,\delta r,\{y_l\},\psi}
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
a_l &= \text{world anchor of a planted foot},\\
h &= \min_l(n_l^\top p_l)+h_{\mathrm{pelvis}}\ \text{(lowest support; reach-clamped)},\\
\psi &= \text{distributed over pelvis/spine/neck/head}.
\end{aligned}
\]

Here \(F(\Delta q)\) is the pose's per-limb force response, \(a_l\) the stable world anchor, \(p_l\) the support plane point, \(o_l\) the limb origin, \(\ell_l\) the reach, and \(h_{\mathrm{pelvis}}\) the pelvis height. The root-height policy is **lowest support + pelvis**, clamped by leg reach: a higher support never overextends the lower leg; the higher limb bends within joint limits. If the reach clamp binds, the solver lowers the root and reports `RootHeightClamped`.

The solve is deterministic:
- `dq` is a vector of local joint rotations/translations.
- `P(dq)` uses per-limb analytic FK/Jacobians during iterations; one **full global FK** is evaluated after all constraints.
- `F(dq)` is linearized as `F0 + J_F dq`, where `J_F` is the limb force/load-transfer Jacobian; the final force is evaluated once at the final pose. The force response model is defined in §4.
- Hard constraints: joint limits, reach, support-plane penetration/skin, anchor of a confirmed contact. Soft constraints: pose prior, root height, aim, force response.
- Priority: hard > anchor > root height > torso/aim > force response > pose prior. A hard infeasibility releases the lowest-priority anchor/aim and reports; it never silently violates a joint limit.
- Warm start from the previous pose; fixed iteration count/order; tie-break by lower limb/joint id; no wall clock. A residual above the profile threshold sets `SolveFailed` and falls back to the last valid pose/anchors.
- Two-bone IK is the inner solve per limb; an unreachable target moves on the support plane, not a silent clamp. A contact-plane violation releases the anchor and is reported.

The solve order is:

```text
root from kernel state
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

There is exactly one FK pass after all constraints. Pose history, anchors, and the phase proposal survive rollback.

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

The response is filtered with a short low-pass and a deadband, and is a pure function of the query. The animation never reads kernel internals directly; force arrives through the query. A force step must change pose/phase and must not change canonical position/velocity except through the kernel's own force.

### 5. Torso/aim split

The lower body follows the kernel movement and contact plan. The upper body faces the aim target. The solve distributes the yaw difference across pelvis, spine, neck, and head within joint limits, with a per-joint weight. The aim target is a query field; it is not a hand-authored per-direction transition. This gives strafe and turn-in-place without a separate clip set.

### 6. Report and correction

The report carries the evaluated pose, the phase proposal, stable anchors, actual root delta, absolute anchor slip, contact confidence, force-response offsets, and quality flags. It never reports authored speed x playback as travel.

The coupling predicts report \(N^*\) from the last actual report, state, intent, and force plan, and uses it for the kernel's next contact/phase input. After the animation, it compares \(N^*\) with the actual report, applies a bounded pose correction before the shape snapshot, and sends a bounded contact/force correction forward. The kernel remains the only body writer; the correction cannot add energy.

## Data construction

The field is built offline:

1. Select canonical cycles and key poses by a coverage grid over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, and load.
2. Annotate per-limb contact (support/swing, plant/release), foot targets, root trajectory, and support planes.
3. Normalize phases, resample at the tick rate, and build the compact pose basis \(B\) and coefficients \(C_i(\phi)\).
4. Place control anchors \(z_i\) by k-means or a coverage optimizer; fit the metric \(W\) and temperature \(\tau\).
5. Build style anchors and the retarget map.
6. Evaluate quality-vs-clips and leave-one-clip-out; reject a field that misses the declared review delta.

The initial gate is at most 20 cycles, 300 key poses, 2 MB, and 95% coverage. Data efficiency is measured by the quality-vs-clips curve and the coverage grid, not by storing more frames.

## Performance and LOD

| Stage | Budget per character per tick |
|---|---:|
| Query/control | 1 us |
| Field weights | 4 us |
| Pose decode + transition | 3 us |
| Contact solve + IK | 4 us |
| FK/report | 2 us |
| Slack | 1 us |
| **Total** | **15 us** |

At 60 Hz, 100 characters is 1.5 ms animation CPU. The field is shared; per-character state is pose, anchors, phase, history, and LOD. There is no per-character database search, no per-tick heap allocation, and no duplicate display-grounding pass. LOD may reduce pose rate, contact probes, or field top-k, but the kernel stays at 60 Hz for all characters. Searches/jobs are deterministic and staggered; p95 and p99 are measured, not just the average.

## Foot contact frame

A single plane per limb is not enough for a stair nosing, a ridge, or a rolled foot. The solve uses a **limb contact frame**:

- 3-5 sole points (toe/ball/heel/edges) with local positions;
- a support frame (point, normal, tangent, roll/pitch) fitted to the valid points;
- a plane gradient for a non-planar support patch;
- per-point penetration/float margins;
- toe/heel roll events with anchor re-seat, not a snap.

The foot target is the support frame/point set, not only the plane at the current pose. Root height uses the lowest valid support point plus pelvis height, reach-clamped. Absolute slip is measured in the contact plane (horizontal component plus gradient) or in 3D, and is normalized by foot length/stride for non-humanoid profiles; see [Foot slip metric](SlipMetric.md).

## Coverage, scale, and failure

The field asset defines coverage cells, a fallback cell, and a topology/retarget map; see [Field asset](FieldAsset.md). Outside coverage, the solver holds the nearest valid pattern/pose and reports low confidence; it does not invent a pattern/foothold. A per-morphology profile scales step height, skin, slip, slope, and reach; fixed humanoid meters are defaults, not universal gates.

## Terrain and morphology

Support planes and step height come from the kernel. On a slope, the plane is tilted; on a stair, it is a tread. The contact solve projects the foot target onto the plane, rolls the foot, and moves the root/pelvis within reach. A swing arc clears the step edge by a phase-dependent lift. The field's terrain dimensions are support normal, step height, and the future ground path, so the same base prior covers flat, slope, stairs, and rough ground; rough/moving-platform acceptance is a separate gate.

The interface is per limb. Two, four, six, or eight channels share phase, anchor, plane, and force-site semantics. Gait is data: phase offsets, duty factors, stride, support polygon. A six-leg tripod is six channels with a phase pattern, not a solver branch. A non-humanoid asset needs a skeleton, a field prior, contact annotation, and a retarget map; the kernel and the solve do not need a species branch.

## Validation

| Area | Gate |
|---|---|
| Data | <=20 cycles / 300 key poses / 2 MB; 95% coverage; quality within the declared delta; quality-vs-clips and leave-one-clip-out |
| Performance | 100 characters <=1.5 ms animation CPU at p95/p99 on a named host; 15 us/character; one FK; no per-tick allocation; shared field; declared LOD |
| Authority | Input-off and backend-swap: kernel state unchanged; animation cannot write canonical state; phase cannot veto a valid kernel contact |
| Force | Per-leg force step changes pose/phase without body displacement; no feedback oscillation; force-response latency bounded |
| Terrain | Flat, 12/22/32 degree slopes, 0.18 m stairs, platform, ridge/beam, rough, moving platform; bounded slip, penetration, floating, reach, lean; no teleport/limb stretch |
| Continuity | Contact survives transitions and turns; no force hole, foot snap, or phase flicker; display-root offset bounded |
| Determinism | Same inputs/field produce the same pose and report; no wall clock; fixed iteration order |
| Independent review | Golden scenes, A/B, blind visual review, independent validator; authors do not approve their own system |

The design is approved for implementation when the target data/performance/terrain/force gates are accepted and an independent review signs off. The borrowed Motion Matching demo is not the PCMF and is not the approval target.

## Legacy baseline

The reference demo currently uses Motion Matching plus foot lock, display grounding, and ground rebase to keep the kernel playable. Those components are borrowed; they are not the architecture described here. They remain useful as a comparison baseline, but they do not set the data model, the control vector, the latency contract, or the performance target. The PCMF is the target that replaces them.

## Related documents

- [Animation system review](AnimationSystemReview.md): design review and approval conditions for the PCMF.
- [Positioning](Positioning.md): claim boundary and target architecture.
- [Overview](Overview.md): layers and ownership.
- [Kernel](Kernel.md): physical state, contact, and coupling contract.
- [Coupling](Coupling.md): query/report v2, schedule, prediction, ledger.
- [Latency](Latency.md): predictor-corrector.
- [Performance budget](../Reference/PerformanceBudget.md): kernel measurements and PCMF budget.
- [Research: motion matching](../Research/motion-matching.md): algorithm background.
- [Research: AAA locomotion](../Research/aaa-locomotion-and-mm.md): reference directions.
