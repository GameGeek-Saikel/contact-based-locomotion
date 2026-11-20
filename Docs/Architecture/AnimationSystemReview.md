# Animation system review

Status: independent review and conditional approval for a prototype. The current borrowed Motion Matching stack is **not approved** as the final animation architecture against the owner's five requirements. The target physics-coupled motion field (PCMF) is **conditionally approved for a prototype**; the conditions are listed below.

## Mandate

The owner requires the animation system to satisfy five goals:

1. Produce good results from relatively little data; do not require artists to supply a large, high-quality animation database.
2. Cost at most 1.5 ms for the animation system with 100 high-precision characters moving in real time (about 15 us per character per tick).
3. Be continuous and coherent, with the physical character movement state as the authority rather than input, and be deeply coupled to the kernel.
4. Use the kernel's physical force/impulse data as animation feedback.
5. Respond realistically and physically to terrain (foot contact on slopes, body lean), with no floating, teleporting, or limb distortion.

The owner suggested three industry reference directions: The Last of Us Part II's MotionModel intent layer and future-trajectory prediction; Red Dead Redemption 2's continuous multi-dimensional feature-space Motion Matching; and Horizon Forbidden West's torso-facing strafe system.

## Review panel and method

| Role | Scope | Main question |
|---|---|---|
| Data and representation | Database, features, compact prior, continuous field, non-humanoid | Can the system reach the quality bar with far less authored motion? |
| Performance | Per-stage cost, 100-character budget, LOD, sharing, memory | Can 100 high-precision characters stay within 1.5 ms? |
| Physics authority and coupling | Kernel ownership, query trajectory, force feedback, continuity, latency | Is the physical state the authority, and does force data actually drive the pose? |
| Terrain and validation | Contact, slopes, stairs, body lean, IK, probes, acceptance | Does the system respond physically without floating, teleporting, or distortion? |

Four independent reviewers covered these areas; this page is the lead synthesis. Each reviewer worked from the repository code, docs, and measured ranges; no reviewer edited code. A goal is "met" only with a test or measurement, "partial" when a mechanism exists but the acceptance is incomplete, and "not met" when the mechanism is absent or the measured gap is material. A design is approved only for a bounded prototype phase, with pass/fail conditions.

### Reviewer verdicts on the current borrowed stack

| Reviewer | Verdict | Condition on the target |
|---|---|---|
| Data and representation | Not approved | Compact field at the data budget and review quality |
| Performance | Not approved | 100-character benchmark at the declared LOD |
| Physics authority and coupling | Partial | Kernel-predicted query and causal force feedback |
| Terrain and validation | Partial | Terrain acceptance matrix and independent review |

## Decision

| Goal | Current borrowed MM stack | Target PCMF |
|---|---|---|
| 1. Data efficiency | Not met as an architecture; partial raw-size credit | Conditional: compact basis plus generated variation |
| 2. 100-character performance | Not met | Conditional: shared basis, LOD, 15 us/character budget |
| 3. Physics authority and continuity | Partial | Conditional: kernel-predicted query and one contact solve |
| 4. Force feedback | Not met | Conditional: per-leg force/impulse channels and causal tests |
| 5. Terrain response | Partial behavior, not met in representation | Conditional: contact-constrained solve and acceptance matrix |

**Approval.** The current stack is not approved as the final animation architecture: it does not meet data efficiency, the 100-character budget, or force feedback, and it only partially meets physics authority and terrain response. The physics-coupled motion field is **conditionally approved for a prototype**, not for production. The panel recommends the baseline measurement and compact-field prototype first; no production claim is allowed until every condition below passes and an independent reviewer repeats the measurements.

The panel rejects "more Motion Matching clips", "LMM only", "more display-layer patches", and "input-derived trajectory" as answers to the five requirements, because each leaves at least one requirement unaddressed.

## Requirements and measurable acceptance

| # | Requirement | Metric | Current baseline | Target threshold |
|---|---|---|---|---|
| 1 | Little data, good results | Authored clips/key poses, memory, coverage grid; review quality | About 3.6-3.9k frames / 40-48 clips, ~11-12 MB dense full-pose frames; coverage sets the ceiling | At most 20 clips / 300 key poses / 2 MB; 95% coverage grid; quality within a stated review delta of the baseline |
| 2 | 100-character performance | Animation CPU per tick for 100 high-precision characters | Animation-owned about 24 us/character flat and 69-82 us/character course; 2.4-8.2 ms per 100; search alone 26.7-31.7 us/tick at 10 Hz | At most 1.5 ms animation CPU per 100 characters (15 us/character), with a declared LOD and no quality regression |
| 3 | Physics authority and continuity | Query/pose driven by kernel state; no input-only displacement; no pops | Kernel owns horizontal displacement; query uses kernel position/velocity but future trajectory comes from intent/steering/gait target; facing is host-owned; animation phase gates force; one-tick latch remains and is bypassed | Kernel-predicted trajectory and authority; same-state tests; continuous field evaluation |
| 4 | Force feedback | Kernel force/impulse changes pose/phase/lean without writing displacement | Per-leg force is display-only; `MotionQuery`, `MotionReport`, `FootChannel`, and `AnimGaitState` carry no load, normal/tangential force, or impulse | Per-leg force/impulse channels; causal step-response tests; no displacement write |
| 5 | Terrain response | Contact gap/penetration/slip, body lean, IK reach, no floating/teleport/distortion | Display grounding, foot lock, and rebase are patches; vertical body height is a host ground-follow snap; known floating, penetration, slip, and IK limits; no terrain feature in the search; no slope body lean | One contact-constrained solve; acceptance matrix per terrain class |

The 1.5 ms is an **animation-only CPU** budget. If the owner meant the total including the kernel, the documented kernel budget (7-15 ms per 100 characters; measured 0.7-3.8 ms per 100 flat/course) makes it impossible, and the scope must be stated.

## Current-state findings

Evidence map:

| Area | Main sources | Finding |
|---|---|---|
| Data | `Animation/Types.h`, `Animation/Database.*`, `Animation/Search.*`, `Docs/Reference/PerformanceBudget.md` | Nominally 57 features, about 30 unique; only two feet enter the search; the environment block repeats trajectory/height; no angular/lateral/torso/aim/force/style/morphology channel |
| Performance | `Docs/Reference/PerformanceBudget.md`, `Benchmarks/AnimationBench.cpp` | Animation-owned 24 us flat / 69-82 us course per character; 100 characters 2.4-8.2 ms; no crowd benchmark; per-character database ownership |
| Authority | `Demo/App/AnimationLab/Lab/LabQuery.cpp`, `Animation/Types.h`, `Bridge/MotionCoupling.*`, `Cbl/Core/Coupling/*` | Kernel position/velocity used; trajectory from steering/gait target; facing host-owned; animation phase gates force; several host paths write canonical velocity/impulse |
| Force | `Demo/App/AnimationLab/Lab/LabKernel.h`, `Animation/Types.h`, `Cbl/Core/Coupling/Contract.h` | Per-leg force displayed; not a query/report channel; only animation-to-kernel impulses exist |
| Terrain | `Animation/FootGrounding.*`, `Demo/App/AnimationLab/Lab/LabFootGrounding.*`, `Docs/Testing/AnimationLab.md`, `Docs/Architecture/SlipMetric.md` | Display grounding/foot lock/rebase patches; vertical body height is host ground-follow; known terrain limits; absolute slip fixed for force gate and dedicated probes only |

### Data and representation

The borrowed runtime is a classic Motion Matching retriever: a nominally 57-feature vector (39 base and 18 environment), a two-level AABB search, and a UAL database of about 3.6-3.9k frames / 40-48 clips (the repository reference measurement is 3621 frames; the adapter replay is about 3.9k). The 18 "environment" dimensions repeat trajectory position and body height, the environment cost reads the proxies directly, and only feet 0 and 1 enter the search; the effective control is closer to 30 unique values. The database stores dense full-pose frames (~11-12 MB, ~85% pose bytes), and each runtime owns its database by value; 100 characters would duplicate about 1.1 GB. There is no coverage grid, no quality-vs-clips curve, no compact basis, and no shared prior. The continuous direction layer is a 1-D 8-loop blend, not a general feature-space field. The animation representation is humanoid-specific: the search uses two feet, the adapter hard-codes left/right chains, and the solver has one active foot anchor, despite the 8-channel kernel contract.

**Goal 1: not met as an architecture; only partial raw-size credit.**

### Performance

The measured animation-owned cost is about 24 us/character on the flat scene and 69-82 us/character on the course scene. Search alone costs 26.7-31.7 us/tick at the current 10 Hz rate, which is 1.8-2.1x the entire 15 us budget before pose, query, grounding, or report. One hundred characters therefore cost roughly 2.4-8.2 ms for the animation portion alone, before the kernel and rendering: 1.6-5.4x the 1.5 ms target. Each runtime owns its database by value; 100 copies would be about 1.1 GB and a long startup. Display grounding performs about 9 probes per foot per pass (18 probes/tick flat, 34-52 on slopes), not the documented 3-7 rays per foot. The runtime performs 2 FK passes per tick, and the fused path can reach 4-8 FK passes. LOD currently disables search and IK, not pose evaluation or data sharing. The gap is structural, not tuning.

**Goal 2: not met.**

### Physics authority and force feedback

In the fused demo the kernel writes horizontal position/velocity, and the canonical state is mostly kernel-owned. The authority is not complete:

- `Physics::CanonicalState` has no facing field; `Movement.Yaw` is written by the host/animation layer, and root-motion turn clips can write it too. The docs' "facing is kernel-owned" claim is false.
- The animation support phase gates the kernel force: `Stance = Supported && authoredSupport`; a swing-phase report can veto a physical contact for a tick, and the animation cannot be overridden by the kernel.
- Several default host paths write canonical velocity or impulses outside the contact solve: sprint Lean yaw rotation, sprint windup hold, forced launch without stance, brake forced impulse, auto-resync, and the optional contact-impulse seed. These are accounted channels, but they contradict "only contact impulses move the body" unless explicitly stated.
- The query trajectory is predicted from host steering/gait target, one acceleration/deceleration/turn set, not from the kernel's authority, impulse schedule, support transitions, and force budget. The predictor has no gravity, force, friction, contact, windup, or support term; it can be about 0.1 s stale. The real query is built ad hoc; the documented bridge downlink is not used in the runtime.
- `MotionQuery`, `MotionReport`, `FootChannel`, and `AnimGaitState` carry no load, normal/tangential force, impulse, force charge, traction, authority, or contact budget. The only impulse crossing is animation-to-kernel (`--contact-impulse`). Per-leg force, load share, windup, and available traction are HUD diagnostics. A `LoadShare` pivot pick and a slip-fraction playback gate are the only force links.
- The one-tick latch is not actually used by the production path: `Serve()` has no production caller, the produced `GaitState` is latched but the served copy is bypassed, and the demo projects the same-tick state to the kernel next tick. The scheduler's teleport/stale branches never trigger because the flags are not set.
- The coupling report's world anchors are authored local positions when foot lock is off; `BalanceProjection` is the query position, not a CoM; `HeightRequest` and `Coupled` mode have no consumer; the yaw residual does not subtract kernel yaw.

**Goal 3: partial, not met as stated. Goal 4: not met.**

### Terrain response

The current response is Motion Matching plus a post-hoc display solve, not a contact-constrained response:

- Horizontal body: kernel-driven. Vertical body: a host containment sweep directly writes the ground-follow height after the step; a stair is a one-tick 0.18 m state jump, and the display root absorbs it. This contradicts the paper's "every meter of body displacement comes from the contact-impulse solve" and the claim that the kernel alone writes body height.
- Display grounding uses scene raycasts, not kernel contact; kernel support planes are built but consumed mainly by disabled foot-lock/rebase paths. The animation's display corrections feed the next tick's kernel foot probes, so the animation layer is not purely cosmetic. This creates two contact truths.
- There is no horizontal stance anchor in the default path; a foot skate can pass every numeric gate. The absolute-slip fix covers the per-leg force gate, governor, and dedicated probes, but display grounding and several motion-quality probes remain speed-based.
- No body lean or pelvis shift from terrain/load: the humanoid pattern declares `Balance=None`, `Posture=Locked`, `Angular=None`; `BalanceProjection` is not a CoM. The only crouch is a scalar display-root offset.
- Slopes/stairs/rough/moving platform: reported 32-degree sideways strafe penetration 8.3 cm; 32-degree sprint stance float 67 mm; stair sole gap up to 0.104 m, 2.3 cm sole penetration, visible steps 27 mm walk / 88 mm sprint up / 135 mm down; no nosing pitch, no swing-clearance channel, a swing foot can pass through a riser; no rough-terrain scene; no moving-platform animation support; no rendered non-humanoid character.
- Foot IK clamps and leg-length limits can stretch/fold the leg; reported display joint acceleration 407 m/s^2 on a start, with known-exception pass-throughs; the start/turn/camera-turn probes contain literal/known-exception gates.

**Goal 5: not met. Flat is partial; slopes, stairs, rough, moving platform, and non-humanoid are not certified.**

### Claim corrections

The review found docs/paper statements that the code does not support. The new documentation must correct them:

- "Every meter of body displacement comes from the contact-impulse solve": vertical terrain height is a host containment/ground-follow path in the reference demo. The current claim is horizontal/contact displacement; moving the height plan into the kernel is a target.
- "Facing is kernel-owned": the canonical state has no facing field; facing is host/animation-owned.
- "The downlink carries load share": the contract has no load/force field; this is target-only.
- "The report carries a center-of-mass projection": `BalanceProjection` is the body/query position, not a CoM.
- "Rough terrain": the reference demo has slope/stair scenes, not a rough-terrain scene.
- "Visible stair step 65 mm": the current reported values are 27 mm walk / 88 mm sprint up / 135 mm down.
- "Animation costs 20/60 us": the animation-owned measured range is about 24/69-82 us.
- "The one-tick latch is active": the production path bypasses the served report; the latch is a design/contract, not the observed data path.

## Reference directions

### The Last of Us Part II: MotionModel and future trajectory

Public GDC material describes an intent layer that simulates desired movement with damped springs per direction (acceleration, deceleration, maximum speed, turn speed) and predicts a future trajectory. CBL already has a physical movement model that is richer than a synthetic spring model: authority grants, wind-up, turn limits, impulse profiles, contact budget, friction, and per-leg force sites. The target should use that model to predict a future trajectory and support transitions, rather than a separate spring layer. The query then carries a force-limited, reachable trajectory, not an input-only wish.

### Red Dead Redemption 2: continuous feature-space Motion Matching

The RDR2 reference direction organizes motion in a continuous multi-dimensional feature space (angular velocity, linear velocity XY, lateral velocity) and blends/interpolates in that space. CBL's kernel exposes more physical dimensions than a traditional controller: per-leg force, support load, slip, slope, contact phase. A compact **motion field** can use those dimensions and blend a small basis of poses, instead of searching thousands of frames and patching transitions. The same control vector can serve multi-limb/non-humanoid characters.

### Horizon Forbidden West: torso-facing strafe

The Horizon strafe direction separates torso aim from movement direction and lets the query select a natural pose with torso-facing and future-trajectory features, instead of hand-authoring a transition graph. CBL has facing, steering, and turn-in-place data; the target adds an explicit torso/aim channel to the query and splits the lower-body movement from the upper-body aim in the pose solve.

These are high-level public directions and the owner's reference notes, not proprietary implementations. Any concrete algorithm or data requires independent implementation and legal/patent review.

## Target architecture: physics-coupled motion field (PCMF)

```text
Physics kernel
  canonical state, authority, impulse schedule, support planes, per-leg force
        |
        | kernel-predicted trajectory, support transitions, force schedule
        v
Query builder
  body state, predicted trajectory, per-leg force/impulse, supports, torso/aim
        |
        v
Compact motion field
  small basis (canonical cycles/poses) + continuous feature-space weights
        |
        v
Contact/pose solve
  anchors, support planes, IK reach, root height, torso/aim split, lean, transitions
        |
        v
MotionReport + force feedback
```

### Data

The field is a small, retargetable basis: canonical idle/walk/jog/run/turn cycles, transition bases, and style coefficients. Terrain and morphology variation come from the contact solve and the kernel data, not from a terrain-specific clip for every gait and direction. The initial prototype gate is at most 20 clips / 300 key poses / 2 MB, with a 95% coverage grid and quality within a stated review delta of the current baseline. The data review proposes a quality-vs-clips and coverage-vs-clips curve, leave-one-clip-out tests, and a plateau test.

### Performance

A 15 us/character budget is tight. A plausible allocation is:

| Stage | Budget |
|---|---|
| Query and predicted trajectory | 3 us |
| Feature extraction and field weights | 4 us |
| Pose evaluation and transition | 4 us |
| Contact/IK solve (2-8 limbs) | 3 us |
| Report, LOD, and bookkeeping | 1 us |

The field basis and environment query are shared work, not per-character work; characters use LOD, temporal amortization, and a deterministic job/stagger model. The performance reviewer's conditional path: search at most 4 us/character, pose at most 4 us, grounding at most 2 us, no per-tick allocations, one shared immutable database, and engine pose/matrix work on workers or the GPU. If "100 high-precision" means all 100 at full detail, 10 Hz, multi-pass grounding, and 4-8 FK passes on one core, the target is not plausible; a declared LOD or a different animation architecture is required. The target is conditional: if the benchmark cannot hold 15 us/character at the declared quality, the architecture is not approved for the 100-character scenario.

### Physics authority and force feedback

The query is built from the kernel's predicted state under the current authority and impulse schedule. The animation layer cannot write displacement. Per-leg force/impulse data enters the query and feeds phase rate and footfall timing, pelvis/root lean and torso counter-lean, foot pitch/roll and contact load, swing clearance and landing anticipation, and arm/torso counter-motion. The feedback is a pose/phase response, not a displacement response. A force step must produce a measurable, bounded pose/phase change without changing the canonical state. The force data must be filtered and aggregated per limb; a naive per-leg tracking path has a documented negative result.

### Terrain

One contact-constrained solve replaces display grounding, foot lock, and rebase. Support planes, contact points, and force sites come from the kernel; the solve enforces anchors, contact, IK reach, root height, torso/aim, and transition continuity. Slope body lean comes from the support normal and the force/contact load, not a separate cosmetic curve. Moving platforms use the support-plane velocity. A non-humanoid character uses the same per-limb interface and a retarget map.

## Validation plan

| Area | Test |
|---|---|
| Data | Fixed review set; clips/key poses/memory vs coverage and quality; basis-size ablation; leave-one-clip-out; plateau |
| Performance | `AnimCrowdBench`: 100 runtimes, one shared database, course scene, fixed script, stage p50/p95/p99 (query, search, pose, contact, grounding, apply, bridge), allocations, memory, 1/2/4/8-thread scaling; quality gates at the same LOD; no frozen/shared poses or suppressed searches |
| Authority | Input disabled; kernel state drives the query and pose; replay/determinism; no animation displacement write; kernel phase can override a mismatched animation phase |
| Force feedback | Per-leg force step response; lean/phase causality; no body displacement; stale/teleport fallback |
| Continuity | Transition, turn, stop, start, strafe; no force hole/phase flicker/pop; contact survives the blend; one ledger |
| Terrain | Flat, 12/22/32-degree slopes, stairs, platform, ridge/beam, rough, moving platform; contact gap/penetration/slip, body lean, IK reach, joint limits, no floating/teleport/distortion; independent probe, not self-reported debug values |
| Independent review | Golden scenes, A/B against the current stack, blind visual review by reviewers who did not write the solver; thresholds frozen before implementation |

## Conditions of approval

The PCMF is conditionally approved for a prototype only if all of the following hold:

1. The 100-character benchmark measures at most 1.5 ms animation CPU at a declared LOD and quality.
2. The compact field uses at most 20 clips / 300 key poses / 2 MB at equal review quality, with a coverage grid and a quality-vs-clips curve.
3. The query trajectory comes from the kernel's predicted physical state, not input-only steering, and an input-off test proves the kernel authority; the animation phase cannot veto a valid kernel contact.
4. A per-leg force step changes pose/phase without writing displacement.
5. The terrain acceptance matrix passes, including slopes, stairs, and moving platform; rough and non-humanoid are explicitly scoped.
6. An independent review of the prototype repeats the measurements and visual checks; the authors do not approve their own system.

## Roadmap

| Phase | Work | Gate |
|---|---|---|
| A | Baseline measurement: 100-character animation benchmark, data/quality baseline, authority/force tests, claim corrections | Reproducible baseline |
| B | Compact motion field and basis build; shared prior; remove per-character database search | Data and performance gates |
| C | Kernel-predicted query and per-leg force feedback | Authority and force gates |
| D | One contact/pose solve on slopes, stairs, rough, moving platform | Terrain gate |
| E | 100-character performance and LOD | 1.5 ms gate |
| F | Independent validation and A/B review | Approval gate |

## Open questions

- What exactly counts as "high precision" for the 100-character benchmark (skeleton count, mesh LOD, IK chains, skinning budget)?
- Is the 1.5 ms a CPU budget, a total frame budget, or a per-frame budget with a specific core count?
- What is the minimum visual quality bar for the data-efficiency claim, and who signs off?
- Which parts of the three reference techniques are public and independently implementable? A legal/patent review is required before copying any concrete algorithm or data.
- Does the target include non-humanoid production assets, or is the six-leg slice still the boundary?

## Sources

- Naughty Dog, GDC 2021, *Motion Matching in The Last of Us Part II*: <https://www.naughtydog.com/blog/naughty_dog_at_gdc_2021>
- GDC, *Making the Believable Horses of Red Dead Redemption II*: <https://gdconf.com/article/hoof-it-to-gdc-and-see-how-red-dead-redemption-2-s-horses-were-brought-to-life/>
- GDC Vault, *Evolving the Horizon Series: Animating Believable Robots and Characters*: <https://gdcvault.com/play/1027894/Evolving-the-Horizon-Series-Animating>
- [AAA locomotion and Motion Matching](../Research/aaa-locomotion-and-mm.md)
- [Motion adaptation](MotionAdaptation.md)

## Related documents

- [Motion adaptation](MotionAdaptation.md): the target design this review extends.
- [Animation](Animation.md): current borrowed runtime.
- [Latency](Latency.md): one-tick report target.
- [Positioning](Positioning.md): claim boundary.
- [Performance budget](../Reference/PerformanceBudget.md): measured ranges.
- [Borrowed components](../Reference/BorrowedComponents.md): what the demo reuses.
- [Foot slip metric](SlipMetric.md): the absolute-slip fix and remaining speed-based gates.
