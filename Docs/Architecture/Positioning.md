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

**CBL is a fully physical displacement kernel with a designer-facing contact-programming model.** The kernel owns body displacement. The animation layer describes pose, support phase, and contact geometry. A typed coupling layer carries the description in both directions and accounts for the disagreement.

| Claim | Status | Evidence |
|---|---|---|
| Every meter of body displacement comes from the contact-impulse solve; input and animation never write the canonical state | Implemented | Fused demo, `Kernel.Step`, `Test/Acceptance/NoSpeedGainTest.cpp`, contact-gate probes |
| A swing foot cannot propel the body; a loaded foot needs animation support plus kernel contact | Implemented | Contact budget and gate tests, fused contact probes |
| Movement techniques are data: pattern, turn curve, impulse profile, support policy, per-limb force site | Partially implemented | LDF schema, `LocomotionPattern`, `ImpulseProfile`, demo per-leg overrides; no single authoring tool |
| The contact contract is morphology-neutral; a six-leg body uses the same budget, solve, and coupling path | Implemented at the kernel boundary; no rendered six-leg demo | `Test/Morphology/HexapodTest.cpp`, eight-channel `AnimGaitState` |
| The three layers are logically separate and replaceable | Implemented in code and contract; the demo animation stack is borrowed | `Cbl/`, `Animation/`, `Bridge/`, animation-independent kernel build |
| The one-tick report staleness is removed by prediction plus correction | Target; the reference pipeline still latches one tick | [Latency](Latency.md) |
| A contact-constrained motion adaptation layer replaces per-problem foot lock and grounding patches | Target; the demo uses the borrowed Motion Matching plus foot lock and display rebase | [Motion adaptation](MotionAdaptation.md) |
| The foot health gate uses absolute contact-to-anchor distance, not a drift rate | Implemented for the demo per-leg force cut, governor, and dedicated slip probes; display grounding and the camera-turn/start/turn motion-quality probes still use sole-speed diagnostics | [Foot slip metric](SlipMetric.md) |
| Displacement cost is small, fixed per tick, and independent of a learned model | Measured for the kernel; no measured comparison with learned motion | [Performance budget](../Reference/PerformanceBudget.md) |
| The fixed-point path is bitwise reproducible across platforms | Implemented and guarded | Golden vectors, replay hashes |

## What CBL does not claim

- It is not a general rigid-body simulator, a ragdoll, or a full contact-dynamics engine. It solves a locomotion-specific contact problem with a small contact set and a known support phase.
- It is not a replacement for Motion Matching, an animation database product, or a character-controller product. The borrowed stack remains a legitimate choice.
- It does not claim visual parity with learned motion synthesis. The performance claim is about the movement kernel, not about pose fidelity.
- It does not claim that the reference demo is a complete non-humanoid game. The hexapod slice proves the kernel and coupling path, not an asset pipeline.
- It does not claim credit for Motion Matching, inertialization, two-bone foot IK, foot lock, ground rebase, capsule movement, or the animation assets. See [Borrowed components](../Reference/BorrowedComponents.md).

## What "fully physical" means

Fully physical refers to **displacement**, not to the whole character:

- The canonical body state (position, velocity, facing, angular velocity) is written only by the kernel solve.
- Input produces a `MotionIntent` and a traction request. Animation produces pose, foot phase, anchors, and contact geometry. Neither writes displacement.
- The forces that move the body are contact impulses after authority, contact budget, friction cone, power budget, and collision. There is no scripted translation, no root-motion injection, and no animation-distance shortcut.
- The pose is still animation-driven. "Fully physical" does not mean "no animation"; it means the animation cannot move the body by itself.

The `Coupled` scheduler mode, where animation root motion owns displacement for compatibility, is outside this claim. The fused demo, and the kernel-authority modes, are inside it.

## Designer-authored movement techniques

A movement technique is a **contact program**, not a transition graph. The current authoring surface has these parts:

| Part | Data | Effect |
|---|---|---|
| Locomotion pattern | Contact-driven or non-contact, balance constraint, posture and angular freedom, target speed, force and power envelope, traction coefficient, contact gate, support policy | Selects the physical regime; no species branch in the solver |
| Turn constraint | `a(v) = A0 + A1 v + A2 v²`, pivot acceleration, pivot speed, yaw-rate cap | Sets how fast the technique may turn at a given speed |
| Impulse profile | Force cap, charge time, minimum hold, target speed, release policy, budget owner, phase mask | Sets the feel of a push, brake, jump, or burst |
| Per-limb force site | Force (N), direction, wind-up, follow-through, brake coefficient, slip limit | Lets a designer load one leg differently from another |
| Medium and surface | Gravity, buoyancy, drag, friction, resistance | Makes the same technique behave differently on asphalt, grass, sand, or ice |
| Per-limb contact channel | Phase, anchor, planted point, normal, ground offset | Expresses the same technique for two, four, six, or eight limbs |

The designer states the physical intent; the kernel produces the response. Balance is therefore explicit: the authority grant, normal load, friction capacity, and power budget explain why the character accelerates, stops, or slides. It is not hidden in a clip blend or a capsule parameter.

Current limits: the LDF and the demo per-leg overrides are separate authoring paths; there is no unified visual editor, no runtime hot reload of a contact program, and no authored non-humanoid character. These are product work, not kernel claims.

## Morphology neutrality

The coupling contract has eight limb channels. Each channel carries phase, anchor, planted point, support plane, and quality flags. The budget, support frame, and solve iterate contacts; they do not know whether the channels are legs, arms, or something else.

- `Test/Morphology/HexapodTest.cpp` runs a six-leg stance through budget, support frame, solve, and the one-tick coupling latch. The test asserts that no new kernel code path is needed.
- `LocomotionPattern::MakeHexapodPattern` is data: six force points, support-polygon balance, full posture and angular freedom.
- The humanoid and hexapod patterns share the same gate mask and the same contact kinds.

The limit is asset-side: the demo has humanoid animation. A non-humanoid production still needs retargeting, contact annotation, and a pose source for that body.

## The three layers

| Layer | Responsibility | Code | May write | Must not write |
|---|---|---|---|---|
| Physics kernel | Canonical state, authority, contact budget, friction, impulse, energy, collision | `Cbl/` | Body state, contact geometry | Pose, animation phase |
| Animation | Pose, Motion Matching or another pose source, foot lock, grounding | `Animation/`; demo adapter in `Demo/Animation` | Pose, foot phase, anchors, report | Body displacement, kernel state |
| Coupling and bridge | Typed contract, fixed tick, authority mode, latch or prediction, residual ledger | `Bridge/` and the contract in `Cbl/Core/Coupling` | Schedule, mode, residual, pose offset request | Body state, pose itself |

The contract types live in the kernel install tree because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The animation layer in the reference demo is a borrowed implementation; a host may replace it without changing the kernel.

The decoupling rule is one writer per quantity. The coupling layer never becomes a second displacement writer: it can request a pose offset, release anchors, or clamp a residual, but it cannot add energy or teleport the body.

## Latency and motion adaptation

Two parts of the target architecture are not in the reference implementation yet:

- **Latency.** The current pipeline latches `MotionReport N` to tick `N+1`. The target replaces the stale report with a predicted current report and corrects against the actual report in the same frame and the next step. See [Latency](Latency.md).
- **Motion adaptation.** The current demo uses Motion Matching, foot lock, and display grounding. The target adds one contact-constrained adaptation solve that treats sliding, foot reach, and contact as one problem instead of separate patches. See [Motion adaptation](MotionAdaptation.md).

Both pages mark the implemented and target parts explicitly. Do not cite a target part as a result.

## Performance position

The kernel is a small deterministic model: no neural network, no training data, no per-character policy, and no inference. Its cost scales with the contact and primitive count, not with an animation database or model size.

| Measurement | Reference range |
|---|---|
| Kernel, common humanoid | 0.07-0.15 ms per character per tick |
| Kernel, complex motion | 0.15-0.35 ms |
| Fused demo, flat | 31-33 µs per tick total; kernel step about 12 µs |
| Fused demo, course | 108-113 µs per tick total; kernel step about 45 µs |

The animation stack is a separate cost and is borrowed. The project's performance claim is that the displacement layer is cheap, bounded, and model-free, not that the whole demo is faster than a learned animation system. No learned-motion baseline was measured in this repository; such a comparison is future work.

## How to falsify these claims

| Claim | Falsification |
|---|---|
| Contact is the only propulsion | Remove support; the body must not gain speed. Remove the animation support flag; the loaded foot must not drive. |
| Fully physical displacement | Replace the animation stack; the kernel output must be unchanged for the same contact input. Inspect that no host path writes position outside the kernel. |
| Morphology neutrality | Run a six-leg stance through the same budget, solve, and coupling path; require no species branch. |
| Designer-authored technique | Change only the pattern, turn curve, impulse profile, or force site; the resulting movement must change without a code change. |
| Three-layer decoupling | Build and test the kernel without the animation runtime; replace the animation runtime behind the C ABI. |
| Latency target | Measure contact-input age, correction magnitude, and input-to-visible response for the predictor; reject if it injects energy, oscillates, or hides a stale fallback. |
| Motion adaptation target | Use one walk prior on flat ground, stairs, and slopes; require contact-consistent feet without a stair-specific clip or per-problem patch. |
| Performance | Show that the kernel cost is independent of database and model size; compare only like-for-like movement generation. |

## Related documents

- [Overview](Overview.md): layers, ownership, tick flow.
- [Kernel](Kernel.md): displacement authority, contact model, guarantees.
- [Coupling](Coupling.md): contract, scheduler, modes, residual ledger.
- [Latency](Latency.md): one-tick problem and predictor-corrector design.
- [Motion adaptation](MotionAdaptation.md): target animation adaptation layer.
- [Foot slip metric](SlipMetric.md): absolute contact-to-anchor slip, implementation status, remaining speed gates.
- [Borrowed components](../Reference/BorrowedComponents.md): what is not ours.
- [Performance budget](../Reference/PerformanceBudget.md): measured ranges and budgets.
- [Paper](../Paper/README.md): the normative long form in English and Chinese.
