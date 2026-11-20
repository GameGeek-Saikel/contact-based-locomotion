# Positioning

This page states what CBL claims, what it borrows, and what is still a target. It is the reference for the README, the paper, and review discussions. When this page disagrees with an implementation document, the implementation document is correct and this page is stale.

## The commodity baseline

Animation-first locomotion is mature. Motion Matching selects poses from a database; a capsule controller resolves input, slope, step, and collision; root motion and motion warping align clips; foot IK and display grounding hide the mismatch. These components ship in Unreal Engine, Unity, Godot, and the physics middlewares.

| Baseline capability | Representative implementation | What it solves | What it does not answer |
|---|---|---|---|
| Pose retrieval | UE5.9 Motion Matching, Unity and Godot animation trees | Plausible pose from a clip library | Why the body accelerates, brakes, or slips |
| Capsule movement | Unreal `CharacterMovementComponent` and Mover, Unity `CharacterController`, Jolt `CharacterVirtual`, Rapier | Sweep, slope limit, step offset, snap to ground | Contact load, friction, impulse authority |
| Root motion and warping | Unreal root motion, motion warping, distance matching | Align clip displacement to a target | A movement result that is independent of the clip library |
| Foot IK and grounding | Two-bone IK, foot lock, UE Foot Placement, display rebase | Keep a foot near a surface | Whether the support foot should carry the body at all |

These are necessary to ship a complete demo, and CBL's reference demo uses them. They are not the project's contribution.

## What CBL claims

**CBL's contribution is a fully physical displacement kernel for the contact/support/horizontal part of locomotion, plus a designer-facing contact-programming model.** The kernel owns horizontal body displacement, velocity, and contact support. The animation layer describes pose, support phase, and contact geometry. A typed coupling layer carries the description in both directions and accounts for the disagreement. The reference demo is not fully physical in every axis: vertical terrain height is still a host containment/ground-follow path, and the borrowed animation stack is not approved against the animation-system requirements (see [Animation system review](AnimationSystemReview.md)).

| Claim | Status | Evidence |
|---|---|---|
| Horizontal body displacement, velocity, and support come from the contact-impulse solve; input and animation do not write the horizontal canonical state | Implemented for the horizontal/contact path | Fused demo, `Kernel.Step`, `Test/Acceptance/NoSpeedGainTest.cpp`, contact-gate probes |
| Vertical terrain height comes from the contact solve | Not met; the reference host still writes a ground-follow height after the step | [Animation system review](AnimationSystemReview.md); target is a contact/step height plan |
| A swing foot cannot propel the body; a loaded foot needs animation support plus kernel contact | Implemented, but animation phase can veto kernel force for a tick | Contact budget and gate tests, fused contact probes; see review for the phase-authority gap |
| Movement techniques are data: pattern, turn curve, impulse profile, support policy, per-limb force site | Partially implemented; per-limb force site is a debug override, not a runtime animation channel | LDF schema, `LocomotionPattern`, `ImpulseProfile`, demo per-leg overrides; no single authoring tool |
| The contact contract is morphology-neutral; a six-leg body uses the same budget, solve, and coupling path | Implemented at the kernel boundary; animation representation is still humanoid | `Test/Morphology/HexapodTest.cpp`, eight-channel `AnimGaitState`; see review |
| The three layers are logically separate and replaceable | Implemented in code and contract; the demo animation stack is borrowed and not approved as the final architecture | `Cbl/`, `Animation/`, `Bridge/`, animation-independent kernel build |
| The one-tick report staleness is removed by prediction plus correction | Target; the reference pipeline still latches one tick and the production path bypasses the served report | [Latency](Latency.md); [Animation system review](AnimationSystemReview.md) |
| A contact-constrained motion adaptation layer replaces per-problem foot lock and grounding patches | Target; the demo uses the borrowed Motion Matching plus foot lock and display rebase | [Motion adaptation](MotionAdaptation.md) |
| The foot health gate uses absolute contact-to-anchor distance, not a drift rate | Implemented for the demo per-leg force cut, governor, and dedicated slip probes; display grounding and the camera-turn/start/turn motion-quality probes still use sole-speed diagnostics | [Foot slip metric](SlipMetric.md) |
| The animation system meets the five owner requirements | Not met by the borrowed Motion Matching stack; the physics-coupled motion field is conditionally approved for a prototype | [Animation system review](AnimationSystemReview.md) |
| Displacement cost is small, fixed per tick, and independent of a learned model | Measured for the kernel; no measured comparison with learned motion | [Performance budget](../Reference/PerformanceBudget.md) |
| The fixed-point path is bitwise reproducible across platforms | Implemented and guarded | Golden vectors, replay hashes |

## What CBL does not claim

- It is not a general rigid-body simulator, a ragdoll, or a full contact-dynamics engine. It solves a locomotion-specific contact problem with a small contact set and a known support phase.
- It is not a replacement for Motion Matching, an animation database product, or a character-controller product. The borrowed stack is the reference baseline; it is not approved as the final animation architecture against the five owner requirements.
- It does not claim the current reference demo is fully physical in every axis. Vertical terrain height is a host ground-follow path, facing is host/animation-owned, animation phase can gate kernel force, and several host paths write velocity/impulse outside the contact solve. These are stated implementation boundaries, not the target.
- It does not claim visual parity with learned motion synthesis. The performance claim is about the movement kernel, not about pose fidelity.
- It does not claim that the reference demo is a complete non-humanoid game. The hexapod slice proves the kernel and coupling path, not an animation asset pipeline or a rendered non-humanoid character.
- It does not claim credit for Motion Matching, inertialization, two-bone foot IK, foot lock, ground rebase, capsule movement, or the animation assets. See [Borrowed components](../Reference/BorrowedComponents.md).

## What "fully physical" means

"Fully physical" is the target for displacement, not a description of every current code path:

- The target kernel writes canonical position, velocity, and facing; vertical terrain height comes from a contact/step height plan, not a host snap.
- Input produces a `MotionIntent` and a traction request. Animation produces pose, foot phase, anchors, and contact geometry. Neither writes horizontal displacement.
- The forces that move the body are contact impulses after authority, contact budget, friction cone, power budget, and collision. There is no root-motion injection, no animation-distance shortcut, and no host velocity/impulse write outside the accounted channels.
- The pose is still animation-driven. "Fully physical" does not mean "no animation"; it means the animation cannot move the body by itself and cannot veto a valid kernel contact.

**Current implementation boundary (important):**

- Horizontal body position/velocity and contact support are kernel-written in the fused default.
- Vertical terrain height is a host containment/ground-follow path after the step; a stair is a one-tick 0.18 m state jump, hidden by the display root. This is not a contact impulse.
- `Physics::CanonicalState` has no facing field; `Movement.Yaw` is host/animation-owned.
- Animation phase gates kernel force (`Stance = Supported && authoredSupport`); the kernel cannot override a swing-phase report for that tick.
- Several host paths write canonical velocity or impulses outside the contact solve: sprint Lean yaw rotation, sprint windup hold, forced launch without stance, brake forced impulse, auto-resync, and the optional contact-impulse seed.
- The `Coupled` compatibility mode is not exercised by the reference demo; its coupled request has no consumer.

The target removes these boundaries: vertical height becomes a contact/step plan, facing becomes a kernel-owned quantity or an explicit contract field, animation phase becomes a proposal that cannot veto a valid contact, and the host velocity/impulse paths become accounted authority channels or are removed.

## Designer-authored movement techniques

A movement technique is a **contact program**, not a transition graph. The current authoring surface has these parts:

| Part | Data | Effect |
|---|---|---|
| Locomotion pattern | Contact-driven or non-contact, balance constraint, posture and angular freedom, target speed, force and power envelope, traction coefficient, contact gate, support policy | Selects the physical regime; no species branch in the solver |
| Turn constraint | `a(v) = A0 + A1 v + A2 v²`, pivot acceleration, pivot speed, yaw-rate cap | Sets how fast the technique may turn at a given speed |
| Impulse profile | Force cap, charge time, minimum hold, target speed, release policy, budget owner, phase mask | Sets the feel of a push, brake, jump, or burst |
| Per-limb force site | Force (N), direction, wind-up, follow-through, brake coefficient, slip limit | Lets a designer load one leg differently from another; the current demo exposes it as a debug override, and a runtime force channel is a target contract-v2 field |
| Medium and surface | Gravity, buoyancy, drag, friction, resistance | Makes the same technique behave differently on asphalt, grass, sand, or ice |
| Per-limb contact channel | Phase, anchor, planted point, normal, ground offset | Expresses the same technique for two, four, six, or eight limbs |

The designer states the physical intent; the kernel produces the response. Balance is therefore explicit: the authority grant, normal load, friction capacity, and power budget explain why the character accelerates, stops, or slides. It is not hidden in a clip blend or a capsule parameter.

Current limits: the LDF and the demo per-leg overrides are separate authoring paths; there is no unified visual editor, no runtime hot reload of a contact program, and no authored non-humanoid character. The per-limb force site is not yet a runtime animation feedback channel. These are product work, not kernel claims.

## Morphology neutrality

The coupling contract has eight limb channels. Each channel carries phase, anchor, planted point, support plane, and quality flags. The budget, support frame, and solve iterate contacts; they do not know whether the channels are legs, arms, or something else.

- `Test/Morphology/HexapodTest.cpp` runs a six-leg stance through budget, support frame, solve, and the one-tick coupling latch. The test asserts that no new kernel code path is needed.
- `LocomotionPattern::MakeHexapodPattern` is data: six force points, support-polygon balance, full posture and angular freedom.
- The humanoid and hexapod patterns share the same gate mask and the same contact kinds.

The limit is asset-side: the demo has humanoid animation. A non-humanoid production still needs retargeting, contact annotation, and a pose source for that body.

## The three layers

| Layer | Responsibility | Code | May write | Must not write |
|---|---|---|---|---|
| Physics kernel | Canonical state, authority, contact budget, friction, impulse, energy, collision | `Cbl/` | Horizontal body state, contact geometry; vertical height is host ground-follow in the reference demo | Pose, animation phase |
| Animation | Pose, Motion Matching or another pose source, foot lock, grounding | `Animation/`; demo adapter in `Demo/Animation` | Pose, foot phase, anchors, report | Horizontal displacement, kernel state; current phase can gate force |
| Coupling and bridge | Typed contract, fixed tick, authority mode, latch or prediction, residual ledger | `Bridge/` and the contract in `Cbl/Core/Coupling` | Schedule, mode, residual, pose offset request | Body state, pose itself |

The contract types live in the kernel install tree because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The animation layer in the reference demo is a borrowed implementation; a host may replace it without changing the kernel.

The decoupling rule is one writer per quantity. The coupling layer never becomes a second displacement writer: it can request a pose offset, release anchors, or clamp a residual, but it cannot add energy or teleport the body. The review found that the current contract's `Coupled` mode has no consumer and `HeightRequest` is unused; the reference path hardcodes `Blended`.

## Latency, motion adaptation, and animation review

Parts of the target architecture are not in the reference implementation yet:

- **Latency.** The current pipeline latches `MotionReport N` to tick `N+1`; the production path bypasses the served report. The target replaces the stale report with a predicted current report and corrects against the actual report in the same frame and the next step. See [Latency](Latency.md).
- **Motion adaptation.** The current demo uses Motion Matching, foot lock, and display grounding. The target is a compact physics-coupled motion field (PCMF) with one contact-constrained solve that treats sliding, foot reach, and contact as one problem. See [Motion adaptation](MotionAdaptation.md).
- **Animation review.** The independent four-role review finds the borrowed Motion Matching stack does not meet data efficiency, the 100-character performance target, force feedback, or a physics-authoritative trajectory, and only partially meets terrain response. The PCMF is conditionally approved for a prototype. See [Animation system review](AnimationSystemReview.md).

These pages mark the implemented and target parts explicitly. Do not cite a target part as a result.

## Performance position

The kernel is a small deterministic model: no neural network, no training data, no per-character policy, and no inference. Its cost scales with the contact and primitive count, not with an animation database or model size.

| Measurement | Reference range |
|---|---|
| Kernel, common humanoid | 0.07-0.15 ms per character per tick (budget) |
| Kernel, complex motion | 0.15-0.35 ms (budget) |
| Fused demo, flat | 31-33 µs total; kernel `move` 6.9-7.6 µs; animation-owned 23.9-24.7 µs |
| Fused demo, course | 108-113 µs total; kernel `move` 31-38 µs; animation-owned 68.6-81.5 µs |
| Animation, 100 characters | 2.4 ms flat / 6.1-8.2 ms course, over the 1.5 ms animation target |

The animation stack is a separate cost and is borrowed. The project's performance claim is that the displacement layer is cheap, bounded, and model-free, not that the whole demo is faster than a learned animation system. No learned-motion baseline was measured in this repository; such a comparison is future work. The 100-character animation target is not met; see the review for the conditional path.

## How to falsify these claims

| Claim | Falsification |
|---|---|
| Contact is the only propulsion | Remove support; the body must not gain speed. Remove the animation support flag; the loaded foot must not drive. |
| Fully physical displacement | Replace the animation stack; the horizontal kernel output must be unchanged for the same contact input. Inspect that no host path writes horizontal position, that vertical height comes from a contact/step plan, and that facing has a defined kernel authority. The reference demo currently fails the vertical/facing parts. |
| Morphology neutrality | Run a six-leg stance through the same budget, solve, and coupling path; require no species branch. The animation representation is still humanoid and is reviewed separately. |
| Designer-authored technique | Change only the pattern, turn curve, impulse profile, or force site; the resulting movement must change without a code change. |
| Three-layer decoupling | Build and test the kernel without the animation runtime; replace the animation runtime behind the C ABI. |
| Latency target | Measure contact-input age, correction magnitude, and input-to-visible response for the predictor; reject if it injects energy, oscillates, or hides a stale fallback. The production path currently bypasses the served report. |
| Motion adaptation target | Use one walk prior on flat ground, stairs, and slopes; require contact-consistent feet without a stair-specific clip or per-problem patch. The current stack fails the goal-5 matrix. |
| Animation-system target | Measure 100-character animation CPU (<=1.5 ms), data budget (20 clips / 300 poses / 2 MB), force causality, kernel-predicted query, and the terrain matrix; independently review. The current stack fails data, performance, and force feedback. |
| Performance | Show that the kernel cost is independent of database and model size; compare only like-for-like movement generation. Do not read single-character animation numbers as 100-character scalability. |

## Related documents

- [Overview](Overview.md): layers, ownership, tick flow.
- [Kernel](Kernel.md): displacement authority, contact model, guarantees.
- [Coupling](Coupling.md): contract, scheduler, modes, residual ledger.
- [Latency](Latency.md): one-tick problem and predictor-corrector design.
- [Motion adaptation](MotionAdaptation.md): target physics-coupled motion field.
- [Animation system review](AnimationSystemReview.md): independent verdict, conditions, and validation matrix.
- [Foot slip metric](SlipMetric.md): absolute contact-to-anchor slip, implementation status, remaining speed gates.
- [Borrowed components](../Reference/BorrowedComponents.md): what is not ours.
- [Performance budget](../Reference/PerformanceBudget.md): measured ranges and budgets.
- [Paper](../Paper/README.md): the normative long form in English and Chinese.
