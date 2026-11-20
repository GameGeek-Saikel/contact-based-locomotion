# Motion adaptation

The reference demo's animation layer is a borrowed Motion Matching stack plus foot lock, display grounding, and ground rebase. This page describes the target **motion adaptation layer (MAL)** and its evolution into a **physics-coupled motion field (PCMF)**: one contact-constrained solve that treats sliding, foot reach, and ground contact as one problem instead of separate patches. It is a design, not an implemented result.

## Owner requirements and panel verdict

The animation system is reviewed against five owner requirements:

| # | Requirement | Current borrowed stack | Target PCMF |
|---|---|---|---|
| 1 | Good results with little data | Not met as an architecture: about 3.6-3.9k frames / 40-48 clips, dense full-pose frames; coverage sets the ceiling | Compact basis, at most 20 clips / 300 key poses / 2 MB, coverage grid |
| 2 | 100 high-precision characters at most 1.5 ms animation CPU | Not met: animation-owned about 24 us/character flat and 69-82 us/character course; 2.4-8.2 ms per 100 | 15 us/character, shared basis, one FK, no per-tick allocation |
| 3 | Continuous, physics-authoritative, deeply coupled | Partial: kernel owns horizontal displacement; query trajectory is intent-driven; facing is host-owned; animation phase gates force | Kernel-predicted trajectory, force-limited; one contact solve |
| 4 | Kernel force/impulse feedback | Not met: no load/force/impulse field in the animation contract; force is HUD-only | Per-limb force/impulse channels; causal pose/phase tests |
| 5 | Physical terrain response, no floating/teleport/distortion | Partial: display grounding/foot lock/rebase patches; vertical body height is a host ground-follow snap; known limits | One contact-constrained solve; acceptance matrix |

The current stack is **not approved** as the final animation architecture. The PCMF is **conditionally approved for a prototype**; the full verdict, evidence, and conditions are in [Animation system review](AnimationSystemReview.md).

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

## Physics-coupled motion field

The target PCMF has four parts:

1. **Kernel-predicted query.** The kernel's authority, impulse schedule, support transitions, force budget, and friction/traction limits generate a short-horizon trajectory and footfall plan. This is the TLOU2 MotionModel idea, but the synthetic spring model is replaced by the real contact physics. The animation does not derive its future from input alone.
2. **Compact motion field.** A small, retargetable basis of canonical cycles and key poses is blended in a continuous control space (local velocity, speed, yaw rate, travel/aim yaw, future path, support normal, step height, phase, per-limb load, style), following the RDR2 feature-space direction. The field is evaluated by weights, not a frame search. The initial data gate is at most 20 clips / 300 key poses / 2 MB, a 95% coverage grid, and quality within a stated review delta of the current baseline.
3. **Torso/aim split.** The lower body follows the kernel movement; the upper body faces an explicit aim target. The query carries a torso/aim channel, and the pose solve distributes yaw across pelvis/spine/neck/head within joint limits. This is the Horizon strafe direction without hand-authored per-direction transition rules.
4. **Force feedback.** Per-limb normal/tangential force, impulse, load share, force charge/windup, traction, and slip enter the query. They drive phase rate, pelvis/root lean, torso counter-lean, foot pitch/roll, swing clearance, and arm/torso counter-motion. They shape pose and phase; they never write displacement.

The prototype performance gate is 15 us/character and 1.5 ms for 100 high-precision characters (animation CPU). A plausible allocation is query 3 us, field 4 us, pose/transition 4 us, contact/IK 3 us, report/LOD 1 us. The basis and environment query are shared; characters use LOD, temporal amortization, and a deterministic search stagger. The current stack is 1.6x over on the flat best case and 4.6-5.4x over on the course case; the target is conditional on a new data path, one FK, one grounding pass, a shared database, and no per-tick allocation.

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

### Compact motion field

The field is a compact, contact-relative description of a gait:

- Canonical cycles for idle, walk, jog, run, and turn, expressed as root motion, per-limb phase, foot targets, joint angles, and contact events.
- Style parameters: stride length, duty factor, foot clearance, pelvis shift, arm swing, torso lean, and phase offsets.
- A small set of transition poses and turn poses.
- A continuous control vector: local velocity, speed, yaw rate, travel yaw relative to body, aim yaw relative to body, future path in body/aim frames, support normal, step height, phase, per-limb load, and style. The field blends the basis in this space; it is not a nearest-frame search.

The field is not a frame-per-terrain database. Terrain and morphology change the constraints and the parameters, not the amount of stored motion. The current Motion Matching database is the reference baseline; the target is a much smaller canonical set with a measured coverage/quality curve.

### Kernel-predicted query and force feedback

The kernel's physical state, not input alone, drives the query:

- Body position and velocity set the root and the stride rate.
- The kernel-predicted, force-limited trajectory sets the reachable future path and footfall plan.
- Support planes set the foot targets and the root height.
- Contact events and the per-limb force schedule set the phase.
- Per-limb normal/tangential force, impulse, load share, force charge, traction, and slip set the pose/phase response: pelvis shift, lean, knee flexion, foot pitch/roll, swing clearance, and arm/torso counter-motion.
- The trajectory and environment set the reachable foot placement.

The per-limb force data is a **target contract-v2 field**; the current `MotionQuery`/`MotionReport` carry no load, force, or impulse. The current demo's per-leg force sites are host debug overrides, not a runtime animation channel. Force feedback must be filtered/aggregated per limb and must never write displacement.

This is the "reverse-drive animation from movement data" part: the physical plan is simulated first; the pose is adapted to it. The target removes the input-derived trajectory and the host force backdoor reads.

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
| Data efficiency | At most 20 clips / 300 key poses / 2 MB; 95% coverage grid; quality within a stated review delta of the current baseline; quality-vs-clips curve and leave-one-clip-out |
| Performance | 100 high-precision characters, animation CPU <=1.5 ms (15 us/character) at p95, declared LOD; `AnimCrowdBench`; shared database; no per-tick allocation; one FK and one grounding pass |
| Unified solve | Disable each legacy patch (foot lock, display grounding, rebase) in turn; the unified solve must cover its tested cases without a new per-problem threshold |
| Authority | Input off / backend swap: kernel state unchanged; animation phase cannot veto a valid kernel contact; no animation displacement write |
| Force feedback | Per-leg force step changes pose/phase without writing displacement; filtered/aggregated per limb; no feedback instability |
| Terrain | Flat, 12/22/32-degree slopes, 0.18 m stairs, platform, ridge/beam, moving platform; bounded absolute anchor slip, penetration, floating, reach, body lean; no teleport/limb stretch |
| Morphology | Six-leg tripod stance through the same adaptation interface; no species branch; rendered non-humanoid is a separate scope |
| Transitions | Contact survives inertialization and turn transitions; no foot snap or force hole |
| Determinism | Same inputs and same prior produce the same pose and report; no per-tick allocation |
| Independent review | Golden scenes, A/B, blind visual review, independent validator; authors do not approve their own system |
| Regression | All existing fused probes, including slip, terrain, direction, and sprint |

## Roadmap

| Phase | Work | Gate |
|---|---|---|
| 0 | Borrowed Motion Matching plus foot lock, display grounding, and rebase | Current reference demo |
| A | Baseline measurement: 100-character benchmark, data/quality baseline, authority/force tests, claim corrections | Reproducible baseline |
| B | Compact motion field and basis build; shared prior; remove per-character database search | Data and performance gates |
| C | Kernel-predicted query and per-leg force feedback | Authority and force gates |
| D | One contact/pose solve on slopes, stairs, moving platform; lean/pelvis/foot roll | Terrain gate |
| E | 100-character performance and LOD | 1.5 ms gate |
| F | Independent validation and A/B review | Approval gate |
| G | Optional learned residual and non-humanoid retarget | Separate scope |

Phase A and B are the recommended first steps: the review found that the current database/search cannot meet the data or 100-character goals, and that the absence of a 100-character benchmark makes the claim untestable. Do not start by reducing the database or by unifying the patches alone; build the measurement first, then the compact field, then the contact solve, then force/morphology.

## Non-goals

- Generating every animation from physics. Style, acting, and upper-body performance still need authored motion.
- Replacing the kernel's contact model. The adaptation layer consumes contact; it does not decide body displacement.
- A general motion synthesis model trained on large data. MAL is a constraint layer over a compact prior or an existing backend.
- A claim that the current demo already has these properties. The demo is the baseline.

## Related documents

- [Animation system review](AnimationSystemReview.md): independent verdict, evidence, conditions, and validation matrix.
- [Animation](Animation.md): the current borrowed runtime.
- [Latency](Latency.md): the predictor that feeds the layer.
- [Positioning](Positioning.md): claim status.
- [Performance budget](../Reference/PerformanceBudget.md): measured ranges and the 100-character animation target.
- [Borrowed components](../Reference/BorrowedComponents.md): what the demo reuses.
- [Research: motion matching](../Research/motion-matching.md): algorithm background.
- [Research: animation engineering](../Research/animation-engineering.md): foot lock and grounding practice.
- [Research: AAA locomotion](../Research/aaa-locomotion-and-mm.md): reference directions.
