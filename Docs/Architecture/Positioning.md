# Positioning

This page states the target architecture, the claim boundary, and what is borrowed. It describes the system the project is building. The reference implementation is a baseline for comparison, not the design.

## Target architecture

CBL has three layers:

| Layer | Responsibility | Target interface |
|---|---|---|
| Physical kernel | Canonical state, authority, contact budget, friction, impulse, energy, collision, vertical height plan, facing | Owns body position, velocity, facing, height, contact schedule, force, impulse |
| Physics-coupled motion field (PCMF) | Pose, phase proposal, anchors, root report | Reads the kernel query; writes pose and a proposal, never body state |
| Coupling and bridge | Typed contract, schedule, prediction, correction, ledger | Transports data and bounded corrections; never a second body writer |

The kernel is the only writer of body state. The PCMF writes pose, foot anchors, and a phase proposal. The coupling layer predicts and corrects; it cannot add energy or teleport the body.

## What the project claims

| Claim | Status |
|---|---|
| A deterministic contact-impulse kernel produces body displacement from authority, load, friction, power, and collision | Kernel core implemented and verified; contract v2 extends facing/height/force |
| Vertical height is a contact/step plan, and facing is a kernel-owned quantity | Target architecture |
| Input produces intent and a traction request; it does not write displacement | Target architecture |
| The animation layer is replaceable behind a typed contract | Target contract; reference backend exists |
| The animation system is a compact physics-coupled motion field with one contact solve and per-limb force feedback | PCMF specified; implementation target |
| A compact field meets the quality bar with at most 20 cycles / 300 key poses / 2 MB | Design gate |
| 100 high-precision characters run within 1.5 ms animation CPU | Design gate |
| One-tick report staleness is removed by prediction plus correction | Target design |
| The kernel and coupling contract are morphology-neutral across two to eight limbs | Kernel boundary implemented; PCMF target |
| Displacement cost is small, fixed per tick, and independent of a learned model | Kernel measured; no learned comparison |

"Implemented and verified" means the kernel tests and measurements support it. "Target architecture" means the design is specified and accepted for implementation; it is not a measured PCMF result. The paper states the same boundary.

## What "fully physical" means

"Fully physical" is the target for body state, not a claim that every current path is finished:

- The kernel writes canonical position, velocity, facing, and vertical height. Height comes from a contact/step plan, not a host snap.
- Input produces a `MotionIntent` and a traction request. The PCMF produces pose, foot phase proposal, anchors, and contact geometry. Neither writes body state.
- The forces that move the body are contact impulses after authority, contact budget, friction cone, power budget, and collision. There is no root-motion injection, animation-distance shortcut, or host velocity/impulse write outside accounted channels.
- Animation phase is a proposal. The kernel's contact and force state is authoritative; a phase report cannot veto a valid contact.
- The pose is animation-driven. "Fully physical" does not mean "no animation"; it means the animation cannot move the body by itself and cannot override the contact state.

## What CBL does not claim

- It is not a general rigid-body simulator, a ragdoll, or a full contact-dynamics engine. It solves a locomotion-specific contact problem with a small contact set and a known support phase.
- It is not a replacement for Motion Matching, an animation database product, or a character-controller product.
- It does not claim visual parity with learned motion synthesis. The performance claim is about the movement kernel and the PCMF budget, not about matching a large learned model.
- It does not claim a complete non-humanoid game. The six-leg slice proves the kernel and coupling path; a rendered non-humanoid asset is separate.
- It does not claim credit for Motion Matching, inertialization, two-bone foot IK, foot lock, ground rebase, capsule movement, or the animation assets. See [Borrowed components](../Reference/BorrowedComponents.md).

## Contact programs

A movement technique is a **contact program**, not a transition graph:

| Part | Data | Effect |
|---|---|---|
| Locomotion pattern | Contact-driven or non-contact, balance constraint, posture and angular freedom, target speed, force and power envelope, traction coefficient, contact gate, support policy | Selects the physical regime; no species branch |
| Turn constraint | `a(v) = A0 + A1 v + A2 v²`, pivot acceleration, pivot speed, yaw-rate cap | Sets how fast the technique may turn at a given speed |
| Impulse profile | Force cap, charge time, minimum hold, target speed, release policy, budget owner, phase mask | Sets the feel of a push, brake, jump, or burst |
| Per-limb force site | Force, direction, wind-up, follow-through, brake coefficient, slip limit | Loads one limb differently; carried to the PCMF as a force/impulse channel |
| Medium and surface | Gravity, buoyancy, drag, friction, resistance | Makes the same technique behave differently on asphalt, grass, sand, or ice |
| Per-limb contact channel | Phase, anchor, planted point, normal, ground offset | Expresses the technique for two, four, six, or eight limbs |

The designer states the physical intent; the kernel produces the response. Balance is explicit: the authority grant, normal load, friction capacity, and power budget explain why the character accelerates, stops, or slides.

## Motion adaptation: PCMF

The PCMF replaces clip search plus foot-lock, display-grounding, and ground-rebase patches with:

1. a compact field of phase-parameterized motion primitives;
2. a kernel-predicted, force-limited query;
3. one contact-constrained pose solve;
4. per-limb force feedback that shapes pose/phase and never writes displacement.

The field is evaluated by continuous weights in a control space (velocity, yaw rate, aim, support normal, step height, phase, load, style). The solve enforces anchors, support planes, reach, root height, torso/aim, and force response in one deterministic pass. The detailed representation, equations, data construction, performance budget, and validation are in [Motion adaptation](MotionAdaptation.md).

## Morphology

The coupling contract has eight limb channels. Each carries phase, anchor, planted point, support plane, and quality flags. The budget, support frame, and solve do not know whether the channels are legs, arms, or something else.

- The six-leg stance runs through the same budget, support frame, solve, and coupling path.
- A gait is data: phase offsets, duty factors, stride, support polygon.
- A non-humanoid asset needs a skeleton, a field prior, contact annotation, and a retarget map; the kernel and PCMF interface do not need a species branch.

## The three layers

| Layer | Code | May write | Must not write |
|---|---|---|---|
| Physics kernel | `Cbl/` | Body position, velocity, facing, height, contact geometry, force/impulse | Pose, animation phase |
| PCMF | `Animation/` or a replacement backend | Pose, phase proposal, anchors, report | Body state |
| Coupling and bridge | `Bridge/`, `Cbl/Core/Coupling` | Schedule, mode, prediction, bounded pose/contact correction | Body state, pose itself |

The contract types live in the kernel install tree because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The PCMF is replaceable behind that contract.

## Latency and coupling

The target schedule predicts the current report from the last actual report, the state, intent, and force plan, and uses it for the kernel's next contact/phase input. After the animation, it compares the predicted and actual reports, applies a bounded pose correction before the snapshot, and sends a bounded contact/force correction forward. The kernel remains the only body writer. See [Latency](Latency.md).

## Performance

The kernel is a small deterministic model: no neural network, no training data, no per-character policy, and no inference. Its cost scales with contact and primitive count, not with an animation database or model size.

The PCMF budget is 15 us/character: query 1 us, field 4 us, pose/transition 3 us, contact/IK 4 us, FK/report 2 us, slack 1 us. At 60 Hz, 100 characters is 1.5 ms animation CPU. The field is shared; characters use LOD, one FK, one contact pass, no per-tick allocation, and deterministic job stagger. See [Performance budget](../Reference/PerformanceBudget.md).

The animation budget is separate from the kernel. No learned-motion baseline is measured in this repository; a like-for-like comparison is future work.

## How to falsify these claims

| Claim | Falsification |
|---|---|
| Contact is the only propulsion | Remove support; the body must not gain speed. A loaded foot must not drive without a valid contact. |
| Fully physical body state | Replace the PCMF backend; the kernel output must be unchanged for the same contact input. Inspect that no host path writes position, velocity, facing, or height outside the kernel. |
| Morphology neutrality | Run a six-leg stance through the same budget, solve, and coupling path; require no species branch. |
| Designer-authored technique | Change only the pattern, turn curve, impulse profile, or force site; the resulting movement must change without a code change. |
| Three-layer decoupling | Build and test the kernel without the PCMF; replace the PCMF behind the C ABI. |
| Latency target | Measure contact-input age, correction magnitude, and input-to-visible response; reject if it injects energy, oscillates, or hides a stale fallback. |
| PCMF data gate | At most 20 cycles / 300 key poses / 2 MB; 95% coverage; quality-vs-clips and leave-one-clip-out within the declared delta. |
| PCMF performance gate | 100 characters, animation CPU <=1.5 ms at p95 and <=2.0 ms at p99 on a named host, declared LOD, one FK, no per-tick allocation. |
| PCMF force gate | A per-leg force step changes pose/phase and does not move the body except through the kernel force. |
| PCMF terrain gate | Flat, slopes, stairs, rough, moving platform; bounded slip, penetration, floating, reach, lean; no teleport or limb stretch. |

## Related documents

- [Overview](Overview.md): layers, ownership, tick flow.
- [Kernel](Kernel.md): physical state, contact model, target coupling contract.
- [Animation](Animation.md): PCMF layer summary.
- [Motion adaptation](MotionAdaptation.md): full PCMF specification and computation.
- [Animation system review](AnimationSystemReview.md): design review and approval conditions.
- [Coupling](Coupling.md): query/report v2, schedule, prediction, ledger.
- [Latency](Latency.md): predictor-corrector.
- [Performance budget](../Reference/PerformanceBudget.md): kernel measurements and PCMF budget.
- [Borrowed components](../Reference/BorrowedComponents.md): what is not ours.
- [Paper](../Paper/README.md): the normative long form in English and Chinese.
