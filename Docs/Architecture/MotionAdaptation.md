# Motion adaptation

The reference demo's animation layer is a borrowed Motion Matching stack plus foot lock, display grounding, and ground rebase. This page describes the target **motion adaptation layer (MAL)**: one contact-constrained solve that treats sliding, foot reach, and ground contact as one problem instead of separate patches. It is a design, not an implemented result.

## Why the borrowed animation layer is not enough

Motion Matching is a retriever, not a generator. It selects a frame from a database; the database coverage sets the ceiling. The standard integration then adds separate fixes:

| Problem | Usual fix | Why it remains a patch |
|---|---|---|
| Foot sliding | Foot lock, distance matching, playback scaling | Each fix sees one cause; the support point, root trajectory, and playback rate are tuned separately |
| Ground contact | Ground rebase, display grounding, per-foot probes | The pose is corrected after selection; the selected frame may not fit the surface |
| IK reach and inversion | Two-bone IK clamps, pole vectors, knee limits | The target may be unreachable; the clamp hides the error instead of changing the contact plan |
| Stairs and slopes | Stair clips, warping, per-foot placement | The database needs terrain-specific content; a new terrain means new data |
| Transitions | Inertialization, blend times | Continuity is solved separately from contact |
| Morphology | Humanoid retargeting, extra clip sets | Clip-centric data does not generalize to six or eight limbs |

Each fix has its own threshold, tuning pass, and failure mode. The same visual defect can be caused by several of them, which makes the system hard to reason about.

## Thesis

Use the movement data as the primary signal and solve the pose against it:

1. The kernel produces the body trajectory, support planes, contact schedule, and per-limb force sites.
2. A compact motion prior supplies style: a small set of canonical cycles and poses, not an exhaustive terrain database.
3. One adaptation solve projects the prior onto the current contact constraints: anchors, support planes, foot reach, joint limits, root height, and transitions.
4. The result is a pose and a `MotionReport`; the kernel remains the only displacement writer.

This is the reverse of clip-driven locomotion. Instead of asking "which clip matches this trajectory", the layer asks "what pose satisfies this contact plan and still looks like the prior". Sliding, contact, and IK reach become constraints of one solve, not independent repairs.

## Layer placement

```text
Physics kernel (Cbl/)
  state, contact, authority, impulse
        |
        | MotionQuery: state, trajectory, supports, environment, contact program
        v
Motion adaptation layer (Animation/)
  prior + contact constraints + per-limb solve
        |
        | MotionReport: phase, anchors, root delta, quality
        v
Coupling and bridge (Bridge/, Cbl/Core/Coupling)
  contract, schedule, prediction, correction, ledger
```

The animation layer stays replaceable. The demo's Motion Matching runtime is one backend of the layer; the adaptation solve sits around it. The kernel does not know the skeleton, and the adaptation layer does not write body displacement.

## Representation

### Per-limb channel

The contract already provides eight channels. Each channel has:

| Field | Use in the solve |
|---|---|
| Phase | Support or swing; selects the constraint set |
| Anchor | World position of the planted contact point; the support constraint |
| Planted point | The contact point on the support plane |
| Support normal | Foot pitch and ground constraint |
| Ground offset | Penetration and floating margin |
| Force site | Where the limb may push; the kernel-side physical intent |

The solve is per channel, so the same code serves two, four, six, or eight limbs.

### Motion prior

The prior is a compact, contact-relative description of a gait:

- Canonical cycles for idle, walk, jog, run, and turn, expressed as root motion, per-limb phase, foot targets, joint angles, and contact events.
- Style parameters: stride length, duty factor, foot clearance, pelvis shift, arm swing, torso lean, and phase offsets.
- A small set of transition poses and turn poses.

The prior is not a frame-per-terrain database. Terrain and morphology change the constraints and the parameters, not the amount of stored motion. The current Motion Matching database can act as a prior for the demo; the target is a much smaller canonical set.

### Movement data as input

The kernel's contact schedule and body trajectory drive the pose:

- Body position and velocity set the root and the stride rate.
- Support planes set the foot targets and the root height.
- Contact events set the phase.
- Per-limb force sites and the support polygon set the load distribution and the pelvis shift.
- The trajectory and environment set the reachable foot placement.

This is the "reverse-drive animation from movement data" part: the physical plan is authored or simulated first; the pose is adapted to it.

## One constraint solve

The solve has one constraint set. The order is fixed and deterministic:

```text
root from body state
  -> per-limb contact target (support plane + anchor + phase)
  -> foot and toe/heel orientation
  -> two-bone IK with joint limits and pole
  -> residual projection (reach, penetration, root offset)
  -> transition offset decay
  -> final pose and MotionReport
```

| Constraint | Form | Replaces |
|---|---|---|
| Support anchor | A planted foot's world contact point stays at its contact position; a moving platform adds its surface velocity | Foot lock drift, slide correction |
| Ground contact | Sole points on or above the support plane within a skin; no penetration, no floating | Display grounding, ground rebase |
| IK reach | Target inside the limb's reachable set; knee pole and joint limits; unreachable targets are moved, not clamped silently | Per-limb IK clamps and inversion fixes |
| Root height | Body height from the support plane and pelvis geometry, bounded by the leg reach | Root rebase patched after pose selection |
| Body/pose separation | The root follows the kernel state; the pose offset is bounded; animation never writes displacement | Root-motion ledgers that fight the capsule |
| Transition continuity | Offset and velocity decay; contact events survive the blend | Per-clip blend tuning |
| Contact phase | Phase follows the kernel's contact and the animation's support annotation; a mismatch is reported, not hidden | Independent ground and animation phase checks |

The constraints are not independent post-processes. A foot target that is out of reach is moved on the support plane instead of being clamped; a support plane that moves is propagated to the anchor and the root together; a phase mismatch releases the anchor instead of stretching the leg.

## Stairs, slopes, and rough terrain

A walk prior can adapt to stairs and slopes without a stair-specific clip:

1. The support plane comes from the kernel contact or a host probe. On a slope it is tilted; on a stair it is a tread.
2. The foot target is the projected contact point on that plane, not the authored flat-ground point.
3. The swing arc clears the step edge by a phase-dependent lift; the lift is part of the gait parameter set, not a separate stair clip.
4. The root height and pelvis shift follow the support polygon; the trailing leg's reach limits the crouch.
5. The phase advances with body speed and the authored stride, so the foot lands when the body arrives.
6. Toe and heel contact roll from the foot geometry and the support plane, so a stair edge does not force a flat foot.

The current demo approximates this with display grounding after Motion Matching. The target integrates the same geometry into the adaptation solve, so the selected pose already respects the contact plan. The measurable claim is not "no stair clips are ever needed"; it is that a compact base prior plus the contact constraints covers a tested terrain set with bounded slip, penetration, and reach error.

## Morphology

The interface is per limb, not per species:

- Two legs, four legs, six legs, or eight channels share the same phase, anchor, plane, and force-site contract.
- Gait is data: phase offsets, duty factors, stride, support polygon. A tripod gait is six channels with a phase pattern, not a new solver.
- The adaptation solve is per limb and skeleton-agnostic; a retargeting map binds limb targets to a skeleton.
- The kernel side is already morphology-neutral: the six-leg slice runs through the same budget, solve, and coupling path.

The limit is the asset side. A non-humanoid character needs a skeleton, a motion prior, contact annotation, and a retargeting map. The kernel and the adaptation interface do not need a species branch.

## Relation to Motion Matching and Learned Motion Matching

- Motion Matching can remain the pose backend: retrieve a style-consistent pose, then adapt it to the contact plan.
- The adaptation layer can also run on a compact prior without a frame database, which is the asset-reduction target.
- Learned Motion Matching can compress the prior or the search. The adaptation constraints are orthogonal: a learned backend still has to satisfy contact and reach.
- The demo uses classic Motion Matching because it is a complete, licensed, and well-understood baseline. It is borrowed, not claimed.

## Asset reduction

The target is to reduce dependence on an exhaustive, ultra-high-quality animation database, not to eliminate authored motion:

- Terrain variation comes from constraints and a small parameter set, not from a stair/slope clip for every gait and direction.
- Morphology variation comes from channels and gait data, not a new clip set for every body.
- Style still needs a base set; the prior must be good enough to carry the character's identity.
- The comparison metric is coverage versus database size at a fixed quality budget: number of clips, memory, search cost, foot slip, reach error, and review score.

This is a research hypothesis. The repository has not measured it against the current Motion Matching baseline.

## Acceptance plan

| Area | Check |
|---|---|
| Unified solve | Disable each legacy patch (foot lock, display grounding, rebase) in turn; the unified solve must cover its tested cases without a new per-problem threshold |
| Terrain | One walk prior on flat, 12/22/32-degree slopes, 0.18 m stairs, and a platform; bounded absolute anchor slip, penetration, floating, and reach error |
| Morphology | Six-leg tripod stance through the same adaptation interface; no species branch |
| Transitions | Contact survives inertialization and turn transitions; no foot snap |
| Asset reduction | Coverage and cost compared with the current Motion Matching database at equal quality |
| Determinism | Same inputs and same prior produce the same pose and report |
| Performance | Solve cost per tick within the animation budget; no per-frame allocation |
| Regression | All existing fused probes, including slip, terrain, direction, and sprint |

## Roadmap

| Phase | Change | Status |
|---|---|---|
| 0 | Borrowed Motion Matching plus foot lock, display grounding, and rebase | Current reference demo |
| 1 | Unify foot lock, grounding, and rebase into one constraint projection; keep Motion Matching as the pose source | Design; smallest useful step |
| 2 | Contact-relative compact prior; adaptation from movement data; reduce database coverage | Research |
| 3 | Per-limb morphology: six-leg and alien characters with a retargeting map | Research |
| 4 | Optional learned or compressed prior | Research |

Phase 1 is the recommended next step: it addresses sliding, contact, and IK reach with one solver while keeping the borrowed pose source. It can be evaluated against the current probes before any database reduction is attempted.

## Non-goals

- Generating every animation from physics. Style, acting, and upper-body performance still need authored motion.
- Replacing the kernel's contact model. The adaptation layer consumes contact; it does not decide body displacement.
- A general motion synthesis model trained on large data. MAL is a constraint layer over a compact prior or an existing backend.
- A claim that the current demo already has these properties. The demo is the baseline.

## Related documents

- [Animation](Animation.md): the current borrowed runtime.
- [Latency](Latency.md): the predictor that feeds the layer.
- [Positioning](Positioning.md): claim status.
- [Borrowed components](../Reference/BorrowedComponents.md): what the demo reuses.
- [Research: motion matching](../Research/motion-matching.md): algorithm background.
- [Research: animation engineering](../Research/animation-engineering.md): foot lock and grounding practice.
